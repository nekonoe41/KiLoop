#!/usr/bin/env python3
"""Unit tests for Phase 14 Unified CLI (`pcb/engine/cli.py`).

Verifies:
  1. Exact exit code contracts: `0 = PASS`, `1 = GATE_FAIL`, `2 = BLOCKED`.
  2. `preflight`: source-lock verification, read-only upstream check, kicad-happy
     pin, hygiene scan, and fail-closed `rc=2` on tampered blob / `photon_exp1` /
     missing source-lock.
  3. `constraints`: deterministic Phase 11 `HARD`/`SOFT`/`UNKNOWN` compilation and
     fail-closed `rc=2` when authority is missing under `--strict` or non-general
     `--claim-scope`.
  4. `verify`: fail-closed `rc=2` on missing DRC JSON, stale DRC JSON (predating
     routed PCB), hash mismatch, invalid DRC schema, and board mismatch; `rc=1` on
     new DRC error or unconnected item; `rc=0` on clean fresh DRC + optional P13
     `MODEL`-tagged electrical summary.
  5. `route` + `run_manifest.json` on `sparkfun_lis3dh_micro` via real CLI
     entrypoint `python3 -m pcb.engine.cli`, verifying stem rule
     `<out_dir>/<method>/routed_<board>_s<seed>.kicad_pcb`, SHA-256 integrity,
     stage timings, and `run` fail-closed behavior when official DRC is absent.
"""
from __future__ import annotations

import copy
import io
import json
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from typing import Any, Dict, List, Optional, Tuple
from unittest.mock import patch

ENGINE_DIR = pathlib.Path(__file__).resolve().parent
LAB_ROOT = ENGINE_DIR.parent.parent
if str(LAB_ROOT) not in sys.path:
    sys.path.insert(0, str(LAB_ROOT))

from pcb.engine import cli  # noqa: E402
from pcb.engine import p10_router as p10  # noqa: E402
from pcb.engine import p12_codesign as p12  # noqa: E402


def _run_cli_inproc(argv: List[str]) -> Tuple[int, Dict[str, Any]]:
    buf = io.StringIO()
    with redirect_stdout(buf):
        rc = cli.main(argv)
    payload = json.loads(buf.getvalue())
    return rc, payload


def _make_drc_json(
    source_name: str,
    *,
    violations: Optional[List[Dict[str, Any]]] = None,
    unconnected: Optional[List[Dict[str, Any]]] = None,
    kicad_version: str = "10.0.8",
) -> Dict[str, Any]:
    return {
        "$schema": "https://schemas.kicad.org/drc.v1.json",
        "coordinate_units": "mm",
        "kicad_version": kicad_version,
        "source": source_name,
        "violations": list(violations or []),
        "unconnected_items": list(unconnected or []),
        "schematic_parity": [],
    }


class TestCliPreflight(unittest.TestCase):
    def test_preflight_pass_and_manifest_determinism(self) -> None:
        with tempfile.TemporaryDirectory(prefix="p14_pre_") as td:
            m1_path = pathlib.Path(td) / "manifest1.json"
            m2_path = pathlib.Path(td) / "manifest2.json"

            rc1, out1 = _run_cli_inproc(["preflight", "--manifest", str(m1_path)])
            rc2, out2 = _run_cli_inproc(["preflight", "--manifest", str(m2_path)])

            self.assertEqual(rc1, cli.RC_PASS, f"Unexpected preflight failure: {out1.get('reasons')}")
            self.assertEqual(rc2, cli.RC_PASS)
            self.assertEqual(out1["status"], "PASS")
            self.assertEqual(out1["exit_code"], 0)
            self.assertTrue(m1_path.is_file())
            self.assertEqual(out1["deterministic_core_sha256"], out2["deterministic_core_sha256"])

            pre = out1["summaries"]["preflight"]
            self.assertTrue(pre["source_lock"]["valid_json"])
            self.assertTrue(pre["source_lock"]["photon_exp1_not_adopted"])
            self.assertEqual(pre["source_lock"]["sources"]["phase7"]["required_blobs_verified"], 7)
            self.assertEqual(pre["source_lock"]["sources"]["wave3"]["required_blobs_verified"], 2)
            self.assertTrue(pre["kicad_happy"]["verified"])
            self.assertTrue(pre["restricted_id_scan"]["passed"])

    def test_preflight_blocks_on_source_lock_tampering_and_missing_file(self) -> None:
        orig_lock = json.loads(cli.DEFAULT_SOURCE_LOCK.read_text(encoding="utf-8"))
        with tempfile.TemporaryDirectory(prefix="p14_pre_bad_") as td:
            td_p = pathlib.Path(td)

            # 1. Tampered required runtime blob hash -> rc=2 BLOCKED
            bad_blob_lock = copy.deepcopy(orig_lock)
            bad_blob_lock["sources"][0]["git_blobs"][
                "contrib/gemini/issue33/G75/p5_circuit_mechanics/real_board_eval.py"
            ] = "0" * 40
            bad_blob_path = td_p / "bad_blob_lock.json"
            bad_blob_path.write_text(json.dumps(bad_blob_lock), encoding="utf-8")

            rc, out = _run_cli_inproc(["preflight", "--source-lock", str(bad_blob_path)])
            self.assertEqual(rc, cli.RC_BLOCKED)
            self.assertEqual(out["status"], "BLOCKED")
            self.assertTrue(any("required_blob_hash_mismatch" in r for r in out["reasons"]))

            # 2. Governance violation: photon_exp1 != NOT_ADOPTED -> rc=2 BLOCKED
            bad_gov_lock = copy.deepcopy(orig_lock)
            bad_gov_lock["negative_results"]["photon_exp1"] = "ADOPTED"
            bad_gov_path = td_p / "bad_gov_lock.json"
            bad_gov_path.write_text(json.dumps(bad_gov_lock), encoding="utf-8")

            rc2, out2 = _run_cli_inproc(["preflight", "--source-lock", str(bad_gov_path)])
            self.assertEqual(rc2, cli.RC_BLOCKED)
            self.assertTrue(any("photon_exp1" in r for r in out2["reasons"]))

            # 3. Missing source-lock file -> rc=2 BLOCKED
            rc3, out3 = _run_cli_inproc(["preflight", "--source-lock", str(td_p / "nonexistent.json")])
            self.assertEqual(rc3, cli.RC_BLOCKED)
            self.assertTrue(any("missing_source_lock" in r for r in out3["reasons"]))


class TestCliConstraints(unittest.TestCase):
    def test_constraints_subcommand_and_missing_authority_blocking(self) -> None:
        with tempfile.TemporaryDirectory(prefix="p14_con_") as td:
            td_p = pathlib.Path(td)
            # Emit a clean deterministic schematic/PCB/PRO from P12 nominal Arm A
            st = p12.synthesize_arm_design(p12.ARM_SPECS[0])
            arts = p12.emit_design_artifacts_atomic(st, td_p / "design")

            out_dir = td_p / "out_general"
            rc, out = _run_cli_inproc(
                [
                    "constraints",
                    "--schematic",
                    str(arts["sch"]),
                    "--pcb",
                    str(arts["pcb"]),
                    "--pro",
                    str(arts["pro"]),
                    "--out-dir",
                    str(out_dir),
                ]
            )
            self.assertEqual(rc, cli.RC_PASS, f"Unexpected constraints failure: {out.get('reasons')}")
            self.assertEqual(out["status"], "PASS")
            self.assertTrue((out_dir / "constraints.json").is_file())
            self.assertTrue((out_dir / "run_manifest.json").is_file())

            cs = out["summaries"]["constraints"]
            self.assertGreater(cs["hard_count"], 0)
            self.assertEqual(cs["heuristic_rules_in_hard"], 0)
            self.assertEqual(cs["provenance_coverage_pct"], 100.0)
            self.assertIn("constraints_json", out["outputs"])
            self.assertEqual(
                out["outputs"]["constraints_json"]["sha256"],
                cli.sha256_file(out_dir / "constraints.json"),
            )

            # Missing explicit stackup dielectric authority (no --pcb) under --claim-scope high_speed
            # or --strict MUST fail closed with rc=2 BLOCKED
            rc_hs, out_hs = _run_cli_inproc(
                [
                    "constraints",
                    "--schematic",
                    str(arts["sch"]),
                    "--pro",
                    str(arts["pro"]),
                    "--claim-scope",
                    "high_speed",
                    "--out-dir",
                    str(td_p / "out_hs"),
                ]
            )
            self.assertEqual(rc_hs, cli.RC_BLOCKED)
            self.assertEqual(out_hs["status"], "BLOCKED")
            self.assertTrue(any("missing_authority_signoff_blocked" in r for r in out_hs["reasons"]))

            rc_strict, out_strict = _run_cli_inproc(
                [
                    "constraints",
                    "--schematic",
                    str(arts["sch"]),
                    "--pro",
                    str(arts["pro"]),
                    "--strict",
                    "--out-dir",
                    str(td_p / "out_strict"),
                ]
            )
            self.assertEqual(rc_strict, cli.RC_BLOCKED)
            self.assertEqual(out_strict["status"], "BLOCKED")
            self.assertGreaterEqual(out_strict["summaries"]["constraints"]["sign_off_blocking_unknown_count"], 1)

            # Missing schematic file -> rc=2 BLOCKED
            rc_miss, out_miss = _run_cli_inproc(
                ["constraints", "--schematic", str(td_p / "does_not_exist.kicad_sch")]
            )
            self.assertEqual(rc_miss, cli.RC_BLOCKED)
            self.assertTrue(any("missing_schematic" in r for r in out_miss["reasons"]))


class TestCliVerifyContracts(unittest.TestCase):
    def setUp(self) -> None:
        self._td = tempfile.TemporaryDirectory(prefix="p14_ver_")
        self.td = pathlib.Path(self._td.name)
        upcb, upro = p10.resolve_board_inputs("sparkfun_lis3dh_micro")
        self.unrouted_pcb = upcb
        # Create an isolated routed copy with canonical stem
        self.routed_pcb = self.td / "adaptive_photon_none" / "routed_sparkfun_lis3dh_micro_s42.kicad_pcb"
        self.routed_pcb.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(upcb, self.routed_pcb)
        shutil.copy2(upro, self.routed_pcb.with_suffix(".kicad_pro"))
        self.routed_sha = cli.sha256_file(self.routed_pcb)

        self.base_drc = self.td / "drc_baseline.json"
        self.after_drc = self.td / "drc_after.json"
        self.prov_manifest = self.td / "drc_provenance.json"

    def tearDown(self) -> None:
        self._td.cleanup()

    def _write_fresh_drc(
        self,
        *,
        base_source: str = "SparkFun_LIS3DH_Micro_unrouted.kicad_pcb",
        after_source: str = "routed_sparkfun_lis3dh_micro_s42.kicad_pcb",
        base_violations: Optional[List[Dict[str, Any]]] = None,
        after_violations: Optional[List[Dict[str, Any]]] = None,
        after_unconnected: Optional[List[Dict[str, Any]]] = None,
        write_provenance: bool = True,
    ) -> None:
        self.base_drc.write_text(
            json.dumps(_make_drc_json(base_source, violations=base_violations, unconnected=[{"items": []}])),
            encoding="utf-8",
        )
        self.after_drc.write_text(
            json.dumps(_make_drc_json(after_source, violations=after_violations, unconnected=after_unconnected)),
            encoding="utf-8",
        )
        # Ensure fresh mtime strictly >= routed_pcb mtime
        fresh_t = self.routed_pcb.stat().st_mtime + 5.0
        os.utime(self.base_drc, (fresh_t, fresh_t))
        os.utime(self.after_drc, (fresh_t, fresh_t))
        if write_provenance:
            self._write_provenance_manifest()

    def _write_provenance_manifest(
        self,
        *,
        routed_pcb: Optional[pathlib.Path] = None,
        unrouted_pcb: Optional[pathlib.Path] = None,
        base_drc: Optional[pathlib.Path] = None,
        after_drc: Optional[pathlib.Path] = None,
        out_path: Optional[pathlib.Path] = None,
    ) -> pathlib.Path:
        rp = routed_pcb or self.routed_pcb
        up = unrouted_pcb or self.unrouted_pcb
        bd = base_drc or self.base_drc
        ad = after_drc or self.after_drc
        rp_pro = rp.with_suffix(".kicad_pro")
        rp_dru = rp.with_suffix(".kicad_dru")
        up_pro = up.with_suffix(".kicad_pro")
        up_dru = up.with_suffix(".kicad_dru")
        refilled_up = self.td / "unrouted_refilled.kicad_pcb"
        refilled_rp = self.td / "routed_refilled.kicad_pcb"
        refilled_up.write_bytes(up.read_bytes())
        if up_pro.is_file():
            refilled_up.with_suffix(".kicad_pro").write_bytes(up_pro.read_bytes())
        if up_dru.is_file():
            refilled_up.with_suffix(".kicad_dru").write_bytes(up_dru.read_bytes())
        refilled_rp.write_bytes(rp.read_bytes())
        if rp_pro.is_file():
            refilled_rp.with_suffix(".kicad_pro").write_bytes(rp_pro.read_bytes())
        if rp_dru.is_file():
            refilled_rp.with_suffix(".kicad_dru").write_bytes(rp_dru.read_bytes())
        base_rec = {
            "attempt_id": "test_base",
            "board_id": "sparkfun_lis3dh_micro",
            "input_pcb_path": str(up),
            "input_pcb_sha256": cli.sha256_file(up),
            "input_pro_path": str(up_pro) if up_pro.is_file() else None,
            "input_pro_sha256": cli.sha256_file(up_pro) if up_pro.is_file() else None,
            "input_dru_path": str(up_dru) if up_dru.is_file() else None,
            "input_dru_sha256": cli.sha256_file(up_dru) if up_dru.is_file() else None,
            "pro_copied": up_pro.is_file(),
            "dru_copied": up_dru.is_file(),
            "command": ["kicad-cli", "pcb", "drc", "--format", "json", "--severity-all", "--refill-zones", "--save-board", "--exit-code-violations", "--output", str(bd), str(refilled_up)],
            "returncode": 5,
            "timed_out": False,
            "execution_log": "kicad-cli pcb drc baseline ok",
            "kicad_cli_version": "10.0.9",
            "drc_json_path": str(bd),
            "drc_json_sha256": cli.sha256_file(bd),
            "refilled_pcb_path": str(refilled_up),
            "refilled_pcb_sha256": cli.sha256_file(refilled_up),
        }
        after_rec = {
            "attempt_id": "test_after",
            "board_id": "sparkfun_lis3dh_micro",
            "input_pcb_path": str(rp),
            "input_pcb_sha256": cli.sha256_file(rp),
            "input_pro_path": str(rp_pro) if rp_pro.is_file() else None,
            "input_pro_sha256": cli.sha256_file(rp_pro) if rp_pro.is_file() else None,
            "input_dru_path": str(rp_dru) if rp_dru.is_file() else None,
            "input_dru_sha256": cli.sha256_file(rp_dru) if rp_dru.is_file() else None,
            "pro_copied": rp_pro.is_file(),
            "dru_copied": rp_dru.is_file(),
            "command": ["kicad-cli", "pcb", "drc", "--format", "json", "--severity-all", "--refill-zones", "--save-board", "--exit-code-violations", "--output", str(ad), str(refilled_rp)],
            "returncode": 0,
            "timed_out": False,
            "execution_log": "kicad-cli pcb drc after ok",
            "kicad_cli_version": "10.0.9",
            "drc_json_path": str(ad),
            "drc_json_sha256": cli.sha256_file(ad),
            "refilled_pcb_path": str(refilled_rp),
            "refilled_pcb_sha256": cli.sha256_file(refilled_rp),
        }
        prov = cli.build_drc_provenance_manifest(
            run_id="test_run",
            board_id="sparkfun_lis3dh_micro",
            baseline_record=base_rec,
            after_record=after_rec,
        )
        target = out_path or self.prov_manifest
        target.write_text(cli.serialize_deterministic_json(prov), encoding="utf-8")
        return target


    def test_r3_g1_two_hash_bypass_rejected_without_provenance(self) -> None:
        """G1-A: Passing expected_routed_pcb_sha256 + expected_after_drc_sha256 without provenance MUST be BLOCKED."""
        self._write_fresh_drc(write_provenance=False)
        rc, out = _run_cli_inproc(
            [
                "verify",
                "--routed-pcb",
                str(self.routed_pcb),
                "--unrouted-pcb",
                str(self.unrouted_pcb),
                "--baseline-drc",
                str(self.base_drc),
                "--after-drc",
                str(self.after_drc),
                "--expected-routed-pcb-sha256",
                cli.sha256_file(self.routed_pcb),
                "--expected-after-drc-sha256",
                cli.sha256_file(self.after_drc),
                "--skip-p9",
                "--skip-p13",
            ]
        )
        self.assertEqual(rc, cli.RC_BLOCKED)
        self.assertEqual(out["status"], "BLOCKED")
        self.assertTrue(any("missing_drc_provenance_manifest" in r for r in out["reasons"]))

    def test_r3_g1_missing_refilled_pcb_hash_rejected(self) -> None:
        """G1-B: Provenance missing refilled_pcb_sha256 or refilled_pcb_path MUST be BLOCKED."""
        self._write_fresh_drc(write_provenance=True)
        prov = json.loads(self.prov_manifest.read_text(encoding="utf-8"))
        del prov["after"]["refilled_pcb_sha256"]
        self.prov_manifest.write_text(json.dumps(prov), encoding="utf-8")
        rc, out = _run_cli_inproc(
            [
                "verify",
                "--routed-pcb",
                str(self.routed_pcb),
                "--unrouted-pcb",
                str(self.unrouted_pcb),
                "--baseline-drc",
                str(self.base_drc),
                "--after-drc",
                str(self.after_drc),
                "--drc-provenance",
                str(self.prov_manifest),
                "--skip-p9",
                "--skip-p13",
            ]
        )
        self.assertEqual(rc, cli.RC_BLOCKED)
        self.assertTrue(any("refilled_pcb_sha256" in r for r in out["reasons"]))

    def test_r3_g1_official_drc_callback_normalization_and_fail_propagation(self) -> None:
        """G1-C: Incomplete callback returns BLOCKED; official DRC FAIL propagates in run_route."""
        incomplete = cli.normalize_official_drc_callback_result({"closed_pass": True})
        self.assertEqual(incomplete["status"], "BLOCKED")
        self.assertFalse(incomplete["closed_pass"])

        with tempfile.TemporaryDirectory(prefix="r3_route_off_fail_") as td:
            def _fake_fail_drc(pcb_path):
                return {
                    "status": "GATE_FAIL",
                    "closed_pass": False,
                    "new_errors": 2,
                    "unconnected": 0,
                    "returncode": 5,
                    "drc_json_sha256": "a" * 64,
                    "refilled_pcb_sha256": "b" * 64,
                    "reason": "official_drc_new_violations",
                }
            rc, manifest, _ = cli.run_route(
                board_id="sparkfun_lis3dh_micro",
                method="adaptive_photon_none",
                seed=42,
                out_dir=pathlib.Path(td),
                official_drc_validator=_fake_fail_drc,
            )
            self.assertEqual(rc, cli.RC_GATE_FAIL)
            self.assertEqual(manifest["summaries"]["route"]["py_drc_status"], "PASS")
            self.assertEqual(manifest["summaries"]["route"]["official_drc_status"], "GATE_FAIL")
            self.assertFalse(manifest["summaries"]["route"]["official_closed_pass"])

    def test_verify_rc0_pass_and_optional_p13_model_summary(self) -> None:
        self._write_fresh_drc()
        mpath = self.td / "verify_pass_manifest.json"
        rc, out = _run_cli_inproc(
            [
                "verify",
                "--routed-pcb",
                str(self.routed_pcb),
                "--unrouted-pcb",
                str(self.unrouted_pcb),
                "--board",
                "sparkfun_lis3dh_micro",
                "--baseline-drc-json",
                str(self.base_drc),
                "--after-drc-json",
                str(self.after_drc),
                "--drc-provenance-manifest",
                str(self.prov_manifest),
                "--expected-routed-pcb-sha256",
                self.routed_sha,
                "--skip-p9",
                "--manifest",
                str(mpath),
            ]
        )
        self.assertEqual(rc, cli.RC_PASS, f"Unexpected verify fail: {out.get('reasons')}")
        self.assertEqual(out["status"], "PASS")
        self.assertTrue(mpath.is_file())
        self.assertEqual(out["summaries"]["drc_diff"]["verdict"], "PASS")
        self.assertEqual(out["summaries"]["drc_diff"]["new_errors"], 0)
        self.assertEqual(out["summaries"]["drc_diff"]["unconnected"], 0)
        self.assertTrue(out["summaries"]["drc_diff"]["freshness_ok"])
        self.assertTrue(out["summaries"]["drc_diff"]["provenance_verified"])
        self.assertEqual(out["summaries"]["model"]["verification_tier"], "MODEL_LUMPED_PROXY")
        p13_s = out["summaries"]["model"]["p13_electrical"]
        self.assertIn("MODEL", p13_s["verification_tier"])

    def test_verify_rc1_gate_fail_on_new_drc_error_and_unconnected(self) -> None:
        # Case A: new error violation (`starved_thermal`)
        new_err = [
            {
                "type": "starved_thermal",
                "severity": "error",
                "description": "Thermal relief connection to zone incomplete",
                "items": [{"uuid": "u1", "description": "PTH pad 1 [GND] of J5", "pos": {"x": 144.145, "y": 116.205}}],
            }
        ]
        self._write_fresh_drc(after_violations=new_err)
        rc, out = _run_cli_inproc(
            [
                "verify",
                "--routed-pcb",
                str(self.routed_pcb),
                "--unrouted-pcb",
                str(self.unrouted_pcb),
                "--board",
                "sparkfun_lis3dh_micro",
                "--baseline-drc-json",
                str(self.base_drc),
                "--after-drc-json",
                str(self.after_drc),
                "--drc-provenance-manifest",
                str(self.prov_manifest),
                "--skip-p9",
                "--skip-p13",
            ]
        )
        self.assertEqual(rc, cli.RC_GATE_FAIL, f"Unexpected verify reasons: {out.get('reasons')}")
        self.assertEqual(out["status"], "GATE_FAIL")
        self.assertEqual(out["summaries"]["drc_diff"]["new_errors"], 1)

        # Case B: unconnected_items > 0
        self._write_fresh_drc(after_unconnected=[{"description": "Unconnected items", "items": []}])
        rc_u, out_u = _run_cli_inproc(
            [
                "verify",
                "--routed-pcb",
                str(self.routed_pcb),
                "--unrouted-pcb",
                str(self.unrouted_pcb),
                "--board",
                "sparkfun_lis3dh_micro",
                "--baseline-drc-json",
                str(self.base_drc),
                "--after-drc-json",
                str(self.after_drc),
                "--drc-provenance-manifest",
                str(self.prov_manifest),
                "--skip-p9",
                "--skip-p13",
            ]
        )
        self.assertEqual(rc_u, cli.RC_GATE_FAIL, f"Unexpected verify reasons: {out_u.get('reasons')}")
        self.assertEqual(out_u["status"], "GATE_FAIL")
        self.assertEqual(out_u["summaries"]["drc_diff"]["unconnected"], 1)

    def test_verify_rc2_blocked_missing_stale_hash_and_board_mismatch(self) -> None:
        # 1. Missing DRC JSONs -> rc=2 BLOCKED
        rc_miss, out_miss = _run_cli_inproc(
            ["verify", "--routed-pcb", str(self.routed_pcb), "--skip-p9", "--skip-p13"]
        )
        self.assertEqual(rc_miss, cli.RC_BLOCKED)
        self.assertTrue(any("missing_official_kicad_drc" in r for r in out_miss["reasons"]))

        # 2. Stale DRC JSON (predates routed PCB) -> rc=2 BLOCKED
        self._write_fresh_drc()
        stale_t = self.routed_pcb.stat().st_mtime - 60.0
        os.utime(self.after_drc, (stale_t, stale_t))
        rc_stale, out_stale = _run_cli_inproc(
            [
                "verify",
                "--routed-pcb",
                str(self.routed_pcb),
                "--board",
                "sparkfun_lis3dh_micro",
                "--baseline-drc-json",
                str(self.base_drc),
                "--after-drc-json",
                str(self.after_drc),
                "--skip-p9",
                "--skip-p13",
            ]
        )
        self.assertEqual(rc_stale, cli.RC_BLOCKED)
        self.assertTrue(any("stale_drc_json" in r for r in out_stale["reasons"]))

        # 3. Routed PCB SHA-256 mismatch -> rc=2 BLOCKED
        self._write_fresh_drc()
        rc_hash, out_hash = _run_cli_inproc(
            [
                "verify",
                "--routed-pcb",
                str(self.routed_pcb),
                "--baseline-drc-json",
                str(self.base_drc),
                "--after-drc-json",
                str(self.after_drc),
                "--expected-routed-pcb-sha256",
                "f" * 64,
                "--skip-p9",
                "--skip-p13",
            ]
        )
        self.assertEqual(rc_hash, cli.RC_BLOCKED)
        self.assertTrue(any("routed_pcb_hash_mismatch" in r for r in out_hash["reasons"]))

        # 4. Cross-board DRC mismatch -> rc=2 BLOCKED
        self._write_fresh_drc(after_source="routed_wrong_board_s42.kicad_pcb")
        rc_bm, out_bm = _run_cli_inproc(
            [
                "verify",
                "--routed-pcb",
                str(self.routed_pcb),
                "--board",
                "sparkfun_lis3dh_micro",
                "--baseline-drc-json",
                str(self.base_drc),
                "--after-drc-json",
                str(self.after_drc),
                "--skip-p9",
                "--skip-p13",
            ]
        )
        self.assertEqual(rc_bm, cli.RC_BLOCKED)
        self.assertTrue(any("board_mismatch" in r for r in out_bm["reasons"]))

        # 5. Empty / invalid DRC JSON schema -> rc=2 BLOCKED
        self.after_drc.write_text("{}", encoding="utf-8")
        fresh_t = self.routed_pcb.stat().st_mtime + 10.0
        os.utime(self.after_drc, (fresh_t, fresh_t))
        rc_inv, out_inv = _run_cli_inproc(
            [
                "verify",
                "--routed-pcb",
                str(self.routed_pcb),
                "--baseline-drc-json",
                str(self.base_drc),
                "--after-drc-json",
                str(self.after_drc),
                "--skip-p9",
                "--skip-p13",
            ]
        )
        self.assertEqual(rc_inv, cli.RC_BLOCKED)
        self.assertTrue(any("invalid_drc_json_schema" in r for r in out_inv["reasons"]))


class TestCliG1FailClosedProvenanceAndLocalDrc(unittest.TestCase):
    """Mandatory G1 negative & positive tests: provenance binding, local DRC isolation, DRU copy, --strict-model."""

    def setUp(self) -> None:
        self._td = tempfile.TemporaryDirectory(prefix="p14_g1_")
        self.td = pathlib.Path(self._td.name)
        self.unrouted_pcb = self.td / "sparkfun_qwiic_dpad_unrouted.kicad_pcb"
        self.routed_pcb = self.td / "routed_sparkfun_qwiic_dpad_s42.kicad_pcb"
        self.unrouted_pcb.write_text("(kicad_pcb (version 20240108) (generator pcbnew) (comment unrouted))\n", encoding="utf-8")
        self.routed_pcb.write_text("(kicad_pcb (version 20240108) (generator pcbnew) (comment routed))\n", encoding="utf-8")
        for p in (self.unrouted_pcb, self.routed_pcb):
            p.with_suffix(".kicad_pro").write_text('{"meta": {"version": 1}}\n', encoding="utf-8")
            p.with_suffix(".kicad_dru").write_text('(version 1)\n(rule "mandatory" (constraint clearance (min 0.2mm)))\n', encoding="utf-8")

        self.base_drc = self.td / "baseline.drc.json"
        self.after_drc = self.td / "after.drc.json"
        self.base_drc.write_text(
            json.dumps(_make_drc_json(self.unrouted_pcb.name, unconnected=[{"description": "u", "items": []}])),
            encoding="utf-8",
        )
        self.after_drc.write_text(
            json.dumps(_make_drc_json(self.routed_pcb.name, violations=[], unconnected=[])),
            encoding="utf-8",
        )
        fresh_t = self.routed_pcb.stat().st_mtime + 10.0
        os.utime(self.base_drc, (fresh_t, fresh_t))
        os.utime(self.after_drc, (fresh_t, fresh_t))

    def tearDown(self) -> None:
        self._td.cleanup()

    def _build_valid_provenance(self) -> pathlib.Path:
        def _rec(pcb_p: pathlib.Path, drc_p: pathlib.Path, rc_val: int) -> Dict[str, Any]:
            pro_p = pcb_p.with_suffix(".kicad_pro")
            dru_p = pcb_p.with_suffix(".kicad_dru")
            ref_p = self.td / f"{pcb_p.stem}_refilled.kicad_pcb"
            ref_p.write_bytes(pcb_p.read_bytes())
            if pro_p.is_file():
                ref_p.with_suffix(".kicad_pro").write_bytes(pro_p.read_bytes())
            if dru_p.is_file():
                ref_p.with_suffix(".kicad_dru").write_bytes(dru_p.read_bytes())
            return {
                "attempt_id": f"att_{pcb_p.stem}",
                "board_id": "sparkfun_qwiic_dpad",
                "input_pcb_path": str(pcb_p),
                "input_pcb_sha256": cli.sha256_file(pcb_p),
                "input_pro_path": str(pro_p) if pro_p.is_file() else None,
                "input_pro_sha256": cli.sha256_file(pro_p) if pro_p.is_file() else None,
                "input_dru_path": str(dru_p) if dru_p.is_file() else None,
                "input_dru_sha256": cli.sha256_file(dru_p) if dru_p.is_file() else None,
                "pro_copied": pro_p.is_file(),
                "dru_copied": dru_p.is_file(),
                "command": ["kicad-cli", "pcb", "drc", "--format", "json", "--severity-all", "--refill-zones", "--save-board", "--exit-code-violations", "--output", str(drc_p), str(ref_p)],
                "returncode": rc_val,
                "timed_out": False,
                "execution_log": "kicad-cli pcb drc ok",
                "kicad_cli_version": "10.0.9",
                "drc_json_path": str(drc_p),
                "drc_json_sha256": cli.sha256_file(drc_p),
                "refilled_pcb_path": str(ref_p),
                "refilled_pcb_sha256": cli.sha256_file(ref_p),
            }

        prov = cli.build_drc_provenance_manifest(
            run_id="g1_test_run",
            baseline_record=_rec(self.unrouted_pcb, self.base_drc, 5),
            after_record=_rec(self.routed_pcb, self.after_drc, 0),
        )
        p_path = self.td / "drc_provenance.json"
        p_path.write_text(cli.serialize_deterministic_json(prov), encoding="utf-8")
        return p_path

    def test_g1_mismatched_pcb_with_old_json_blocked(self) -> None:
        # 1. Without provenance manifest: filename + fresh mtime MUST NOT pass!
        rc, man = cli.run_verify(
            routed_pcb=self.routed_pcb,
            unrouted_pcb=self.unrouted_pcb,
            board_id="sparkfun_qwiic_dpad",
            baseline_drc_json=self.base_drc,
            after_drc_json=self.after_drc,
            skip_p9=True,
            skip_p13=True,
        )
        self.assertEqual(rc, cli.RC_BLOCKED)
        self.assertEqual(man["status"], "BLOCKED")
        self.assertFalse(man["summaries"]["drc_diff"]["freshness_ok"])
        self.assertFalse(man["summaries"]["drc_diff"]["provenance_verified"])
        self.assertTrue(any("missing_drc_provenance_manifest" in r for r in man["reasons"]))

        # 2. With provenance manifest, mutating routed PCB bytes AFTER DRC JSON -> BLOCKED
        prov_p = self._build_valid_provenance()
        self.routed_pcb.write_text("(kicad_pcb (version 20240108) (generator pcbnew) (comment TAMPERED))\n", encoding="utf-8")
        fresh_t = self.routed_pcb.stat().st_mtime + 10.0
        os.utime(self.after_drc, (fresh_t, fresh_t))
        rc2, man2 = cli.run_verify(
            routed_pcb=self.routed_pcb,
            unrouted_pcb=self.unrouted_pcb,
            board_id="sparkfun_qwiic_dpad",
            baseline_drc_json=self.base_drc,
            after_drc_json=self.after_drc,
            drc_provenance_manifest=prov_p,
            skip_p9=True,
            skip_p13=True,
        )
        self.assertEqual(rc2, cli.RC_BLOCKED)
        self.assertTrue(any("drc_provenance_routed_pcb_hash_mismatch" in r for r in man2["reasons"]))

    def test_g1_swapped_pro_and_dru_blocked(self) -> None:
        prov_p = self._build_valid_provenance()

        # Baseline sanity check: valid provenance passes
        rc_ok, man_ok = cli.run_verify(
            routed_pcb=self.routed_pcb,
            unrouted_pcb=self.unrouted_pcb,
            board_id="sparkfun_qwiic_dpad",
            baseline_drc_json=self.base_drc,
            after_drc_json=self.after_drc,
            drc_provenance_manifest=prov_p,
            skip_p9=True,
            skip_p13=True,
        )
        self.assertEqual(rc_ok, cli.RC_PASS, f"Expected valid provenance PASS, got: {man_ok.get('reasons')}")

        # Swap .kicad_pro content -> BLOCKED
        orig_pro = self.routed_pcb.with_suffix(".kicad_pro").read_text(encoding="utf-8")
        self.routed_pcb.with_suffix(".kicad_pro").write_text('{"meta": {"version": 999, "swapped": true}}\n', encoding="utf-8")
        rc_pro, man_pro = cli.run_verify(
            routed_pcb=self.routed_pcb,
            unrouted_pcb=self.unrouted_pcb,
            board_id="sparkfun_qwiic_dpad",
            baseline_drc_json=self.base_drc,
            after_drc_json=self.after_drc,
            drc_provenance_manifest=prov_p,
            skip_p9=True,
            skip_p13=True,
        )
        self.assertEqual(rc_pro, cli.RC_BLOCKED)
        self.assertTrue(any("kicad_pro_hash_mismatch" in r for r in man_pro["reasons"]))
        self.routed_pcb.with_suffix(".kicad_pro").write_text(orig_pro, encoding="utf-8")

        # Swap .kicad_dru content -> BLOCKED
        self.routed_pcb.with_suffix(".kicad_dru").write_text('(version 1)\n(rule "weakened" (constraint clearance (min 0.01mm)))\n', encoding="utf-8")
        rc_dru, man_dru = cli.run_verify(
            routed_pcb=self.routed_pcb,
            unrouted_pcb=self.unrouted_pcb,
            board_id="sparkfun_qwiic_dpad",
            baseline_drc_json=self.base_drc,
            after_drc_json=self.after_drc,
            drc_provenance_manifest=prov_p,
            skip_p9=True,
            skip_p13=True,
        )
        self.assertEqual(rc_dru, cli.RC_BLOCKED)
        self.assertTrue(any("kicad_dru_hash_mismatch" in r for r in man_dru["reasons"]))

    def test_g1_swapped_baseline_after_blocked(self) -> None:
        prov_p = self._build_valid_provenance()
        # Pass after_drc as baseline_drc_json and base_drc as after_drc_json -> BLOCKED
        rc_sw, man_sw = cli.run_verify(
            routed_pcb=self.routed_pcb,
            unrouted_pcb=self.unrouted_pcb,
            board_id="sparkfun_qwiic_dpad",
            baseline_drc_json=self.after_drc,
            after_drc_json=self.base_drc,
            drc_provenance_manifest=prov_p,
            skip_p9=True,
            skip_p13=True,
        )
        self.assertEqual(rc_sw, cli.RC_BLOCKED)
        self.assertTrue(any("swapped_baseline_after_drc" in r for r in man_sw["reasons"]))
        self.assertTrue(any("drc_provenance_baseline_drc_hash_mismatch" in r for r in man_sw["reasons"]))

        # Even with explicit hash-pinned args (no provenance manifest), swapped baseline/after -> BLOCKED
        rc_sw2, man_sw2 = cli.run_verify(
            routed_pcb=self.routed_pcb,
            unrouted_pcb=self.unrouted_pcb,
            board_id="sparkfun_qwiic_dpad",
            baseline_drc_json=self.after_drc,
            after_drc_json=self.base_drc,
            expected_routed_pcb_sha256=cli.sha256_file(self.routed_pcb),
            expected_after_drc_sha256=cli.sha256_file(self.base_drc),
            skip_p9=True,
            skip_p13=True,
        )
        self.assertEqual(rc_sw2, cli.RC_BLOCKED)
        self.assertTrue(any("swapped_baseline_after_drc" in r for r in man_sw2["reasons"]))

    def test_g1_local_drc_rc2_failure_with_preexisting_json_blocked_and_dru_copied(self) -> None:
        out_dir = self.td / "local_drc_fail"
        out_dir.mkdir()
        # Pre-populate preexisting valid DRC JSONs at legacy output filenames
        pre_b = out_dir / f"drc_baseline_{self.unrouted_pcb.stem}.json"
        pre_a = out_dir / f"drc_after_{self.routed_pcb.stem}.json"
        shutil.copyfile(self.base_drc, pre_b)
        shutil.copyfile(self.after_drc, pre_a)
        future_t = self.routed_pcb.stat().st_mtime + 20.0
        os.utime(pre_b, (future_t, future_t))
        os.utime(pre_a, (future_t, future_t))

        captured: List[Dict[str, Any]] = []

        def fake_fail_rc2(cmd: List[str], **kw: Any) -> subprocess.CompletedProcess[str]:
            if "--version" in cmd:
                return subprocess.CompletedProcess(cmd, 0, "10.0.8\n", "")
            work = pathlib.Path(cmd[-1])
            captured.append(
                {
                    "input_pcb_exists": work.is_file(),
                    "pro_copied": work.with_suffix(".kicad_pro").is_file(),
                    "dru_copied": work.with_suffix(".kicad_dru").is_file(),
                }
            )
            return subprocess.CompletedProcess(cmd, 2, "", "injected kicad-cli rc=2 failure, no JSON")

        orig_which = shutil.which
        with (
            patch.object(cli.shutil, "which", side_effect=lambda n: "/fake/kicad-cli" if n == "kicad-cli" else orig_which(n)),
            patch.object(cli.subprocess, "run", side_effect=fake_fail_rc2),
        ):
            rc, man = cli.run_verify(
                routed_pcb=self.routed_pcb,
                unrouted_pcb=self.unrouted_pcb,
                board_id="sparkfun_qwiic_dpad",
                run_local_drc=True,
                skip_p9=True,
                skip_p13=True,
                out_dir=out_dir,
            )

        self.assertEqual(rc, cli.RC_BLOCKED)
        self.assertEqual(man["status"], "BLOCKED")
        self.assertEqual(man["summaries"]["drc_diff"]["authority_mode"], "LOCAL_KICAD_CLI_FAILED")
        self.assertTrue(any("local_kicad_drc_failed" in r for r in man["reasons"]))
        self.assertGreaterEqual(len(captured), 1)
        self.assertTrue(captured[0]["input_pcb_exists"])
        self.assertTrue(captured[0]["pro_copied"])
        self.assertTrue(captured[0]["dru_copied"])

        # Direct helper must also raise KiCadDrcExecutionError (never silently return)
        with (
            patch.object(cli.shutil, "which", return_value="/fake/kicad-cli"),
            patch.object(cli.subprocess, "run", side_effect=fake_fail_rc2),
        ):
            with self.assertRaises(cli.KiCadDrcExecutionError) as ctx:
                cli._run_local_kicad_drc(self.routed_pcb, pre_a)
            self.assertEqual(ctx.exception.record["returncode"], 2)
            self.assertTrue(ctx.exception.record["dru_copied"])

    def test_g1_local_drc_timeout_and_corrupt_empty_json_blocked(self) -> None:
        orig_which = shutil.which

        # 1. Timeout -> BLOCKED
        def fake_timeout(cmd: List[str], **kw: Any) -> subprocess.CompletedProcess[str]:
            if "--version" in cmd:
                return subprocess.CompletedProcess(cmd, 0, "10.0.8\n", "")
            raise subprocess.TimeoutExpired(cmd=cmd, timeout=0.5, output="", stderr="timeout")

        with (
            patch.object(cli.shutil, "which", side_effect=lambda n: "/fake/kicad-cli" if n == "kicad-cli" else orig_which(n)),
            patch.object(cli.subprocess, "run", side_effect=fake_timeout),
        ):
            rc_to, man_to = cli.run_verify(
                routed_pcb=self.routed_pcb,
                unrouted_pcb=self.unrouted_pcb,
                board_id="sparkfun_qwiic_dpad",
                run_local_drc=True,
                skip_p9=True,
                skip_p13=True,
                out_dir=self.td / "to_out",
                local_drc_timeout_s=0.5,
            )
        self.assertEqual(rc_to, cli.RC_BLOCKED)
        self.assertTrue(any("timed out" in r for r in man_to["reasons"]))
        self.assertTrue(man_to["summaries"]["drc_diff"]["local_drc_executions"]["baseline"]["timed_out"])

        # 2. Empty JSON with rc=0 -> BLOCKED
        def fake_empty_json(cmd: List[str], **kw: Any) -> subprocess.CompletedProcess[str]:
            if "--version" in cmd:
                return subprocess.CompletedProcess(cmd, 0, "10.0.8\n", "")
            out_idx = cmd.index("-o") + 1
            pathlib.Path(cmd[out_idx]).write_text("", encoding="utf-8")
            return subprocess.CompletedProcess(cmd, 0, "", "")

        with (
            patch.object(cli.shutil, "which", side_effect=lambda n: "/fake/kicad-cli" if n == "kicad-cli" else orig_which(n)),
            patch.object(cli.subprocess, "run", side_effect=fake_empty_json),
        ):
            rc_emp, man_emp = cli.run_verify(
                routed_pcb=self.routed_pcb,
                unrouted_pcb=self.unrouted_pcb,
                board_id="sparkfun_qwiic_dpad",
                run_local_drc=True,
                skip_p9=True,
                skip_p13=True,
                out_dir=self.td / "emp_out",
            )
        self.assertEqual(rc_emp, cli.RC_BLOCKED)
        self.assertTrue(any("missing or empty DRC JSON" in r for r in man_emp["reasons"]))

        # 3. Corrupt JSON with rc=0 -> BLOCKED
        def fake_corrupt_json(cmd: List[str], **kw: Any) -> subprocess.CompletedProcess[str]:
            if "--version" in cmd:
                return subprocess.CompletedProcess(cmd, 0, "10.0.8\n", "")
            out_idx = cmd.index("-o") + 1
            pathlib.Path(cmd[out_idx]).write_text("{corrupt_not_json", encoding="utf-8")
            return subprocess.CompletedProcess(cmd, 0, "", "")

        with (
            patch.object(cli.shutil, "which", side_effect=lambda n: "/fake/kicad-cli" if n == "kicad-cli" else orig_which(n)),
            patch.object(cli.subprocess, "run", side_effect=fake_corrupt_json),
        ):
            rc_cor, man_cor = cli.run_verify(
                routed_pcb=self.routed_pcb,
                unrouted_pcb=self.unrouted_pcb,
                board_id="sparkfun_qwiic_dpad",
                run_local_drc=True,
                skip_p9=True,
                skip_p13=True,
                out_dir=self.td / "cor_out",
            )
        self.assertEqual(rc_cor, cli.RC_BLOCKED)
        self.assertTrue(any("corrupt DRC JSON" in r for r in man_cor["reasons"]))

    def test_g1_local_drc_valid_current_run_pass_and_dru_copied(self) -> None:
        out_dir = self.td / "valid_local"
        captured: List[Dict[str, Any]] = []

        def fake_valid_kicad(cmd: List[str], **kw: Any) -> subprocess.CompletedProcess[str]:
            if "--version" in cmd:
                return subprocess.CompletedProcess(cmd, 0, "10.0.8\n", "")
            out_idx = cmd.index("-o") + 1
            out_json = pathlib.Path(cmd[out_idx])
            work_pcb = pathlib.Path(cmd[-1])
            captured.append(
                {
                    "pcb_name": work_pcb.name,
                    "pro_copied": work_pcb.with_suffix(".kicad_pro").is_file(),
                    "dru_copied": work_pcb.with_suffix(".kicad_dru").is_file(),
                }
            )
            # Simulate --refill-zones + --save-board updating work_pcb
            work_pcb.write_text(work_pcb.read_text(encoding="utf-8") + "; refilled\n", encoding="utf-8")
            if "unrouted" in work_pcb.name:
                out_json.write_text(
                    json.dumps(_make_drc_json(work_pcb.name, unconnected=[{"description": "u", "items": []}])),
                    encoding="utf-8",
                )
                return subprocess.CompletedProcess(cmd, 5, "violations found\n", "")
            out_json.write_text(
                json.dumps(_make_drc_json(work_pcb.name, violations=[], unconnected=[])),
                encoding="utf-8",
            )
            return subprocess.CompletedProcess(cmd, 0, "clean\n", "")

        orig_which = shutil.which
        with (
            patch.object(cli.shutil, "which", side_effect=lambda n: "/fake/kicad-cli" if n == "kicad-cli" else orig_which(n)),
            patch.object(cli.subprocess, "run", side_effect=fake_valid_kicad),
        ):
            rc, man = cli.run_verify(
                routed_pcb=self.routed_pcb,
                unrouted_pcb=self.unrouted_pcb,
                board_id="sparkfun_qwiic_dpad",
                run_local_drc=True,
                skip_p9=True,
                skip_p13=True,
                out_dir=out_dir,
            )

        self.assertEqual(rc, cli.RC_PASS, f"Expected PASS, got: {man.get('reasons')}")
        self.assertEqual(man["status"], "PASS")
        self.assertEqual(man["summaries"]["drc_diff"]["authority_mode"], "local_kicad_cli")
        self.assertTrue(man["summaries"]["drc_diff"]["provenance_verified"])
        self.assertTrue(man["summaries"]["drc_diff"]["freshness_ok"])
        self.assertEqual(len(captured), 2)
        for cap in captured:
            self.assertTrue(cap["pro_copied"])
            self.assertTrue(cap["dru_copied"])
        self.assertIn("drc_provenance_manifest", man["outputs"])
        self.assertIn("refilled_routed_pcb", man["outputs"])
        execs = man["summaries"]["drc_diff"]["local_drc_executions"]
        self.assertTrue(execs["baseline"]["dru_copied"])
        self.assertTrue(execs["after"]["dru_copied"])
        self.assertEqual(execs["baseline"]["returncode"], 5)
        self.assertEqual(execs["after"]["returncode"], 0)

    def test_g1_strict_model_gating(self) -> None:
        prov_p = self._build_valid_provenance()

        # 1. --strict-model with --skip-p9 --skip-p13 -> BLOCKED
        rc_sk, man_sk = cli.run_verify(
            routed_pcb=self.routed_pcb,
            unrouted_pcb=self.unrouted_pcb,
            board_id="sparkfun_qwiic_dpad",
            baseline_drc_json=self.base_drc,
            after_drc_json=self.after_drc,
            drc_provenance_manifest=prov_p,
            strict_model=True,
            skip_p9=True,
            skip_p13=True,
        )
        self.assertEqual(rc_sk, cli.RC_BLOCKED)
        self.assertTrue(any("strict_model_blocked" in r for r in man_sk["reasons"]))

        # 2. Mock P9=PASS and P13=FAIL:
        #    - non-strict: rc=0 PASS (DRC_ONLY_PASS) while electrical_model=GATE_FAIL
        #    - --strict-model: rc=1 GATE_FAIL
        p9_pass = {
            "verification_tier": "MODEL_LUMPED_PROXY",
            "deterministic_sha256": "a" * 64,
            "summary": {"overall_status": "PASS", "finding_counts_by_severity": {}, "unknown_count": 0, "rule_ids": []},
        }
        p13_fail = {"available": True, "verification_tier": "MODEL_LUMPED_PROXY", "status": "FAIL", "summary": {}}
        p13_unknown = {"available": True, "verification_tier": "MODEL_LUMPED_PROXY", "status": "UNKNOWN", "summary": {}}
        p13_pass = {"available": True, "verification_tier": "MODEL_LUMPED_PROXY", "status": "PASS", "summary": {}}

        from pcb.engine import p9_kicad_happy_adapter as p9_mod

        with (
            patch.object(p9_mod, "analyze_design", return_value=p9_pass),
            patch.object(cli, "_invoke_optional_p13", return_value=p13_fail),
        ):
            rc_ns, man_ns = cli.run_verify(
                routed_pcb=self.routed_pcb,
                unrouted_pcb=self.unrouted_pcb,
                board_id="sparkfun_qwiic_dpad",
                baseline_drc_json=self.base_drc,
                after_drc_json=self.after_drc,
                drc_provenance_manifest=prov_p,
                strict_model=False,
            )
            self.assertEqual(rc_ns, cli.RC_PASS)
            self.assertEqual(man_ns["status_domains"]["electrical_model"], "GATE_FAIL")
            self.assertEqual(man_ns["status_domains"]["integration_status"], "DRC_ONLY_PASS")

            rc_sf, man_sf = cli.run_verify(
                routed_pcb=self.routed_pcb,
                unrouted_pcb=self.unrouted_pcb,
                board_id="sparkfun_qwiic_dpad",
                baseline_drc_json=self.base_drc,
                after_drc_json=self.after_drc,
                drc_provenance_manifest=prov_p,
                strict_model=True,
            )
            self.assertEqual(rc_sf, cli.RC_GATE_FAIL)
            self.assertTrue(any("strict_model_p13_fail" in r for r in man_sf["reasons"]))

        # 3. --strict-model with P13=UNKNOWN -> rc=2 BLOCKED
        with (
            patch.object(p9_mod, "analyze_design", return_value=p9_pass),
            patch.object(cli, "_invoke_optional_p13", return_value=p13_unknown),
        ):
            rc_su, man_su = cli.run_verify(
                routed_pcb=self.routed_pcb,
                unrouted_pcb=self.unrouted_pcb,
                board_id="sparkfun_qwiic_dpad",
                baseline_drc_json=self.base_drc,
                after_drc_json=self.after_drc,
                drc_provenance_manifest=prov_p,
                strict_model=True,
            )
            self.assertEqual(rc_su, cli.RC_BLOCKED)
            self.assertTrue(any("strict_model_p13_unknown" in r for r in man_su["reasons"]))

        # 4. --strict-model with P9=PASS and P13=PASS -> rc=0 PASS
        with (
            patch.object(p9_mod, "analyze_design", return_value=p9_pass),
            patch.object(cli, "_invoke_optional_p13", return_value=p13_pass),
        ):
            rc_sp, man_sp = cli.run_verify(
                routed_pcb=self.routed_pcb,
                unrouted_pcb=self.unrouted_pcb,
                board_id="sparkfun_qwiic_dpad",
                baseline_drc_json=self.base_drc,
                after_drc_json=self.after_drc,
                drc_provenance_manifest=prov_p,
                strict_model=True,
            )
            self.assertEqual(rc_sp, cli.RC_PASS, f"Unexpected strict-model fail: {man_sp.get('reasons')}")
            self.assertEqual(man_sp["status_domains"]["electrical_model"], "PASS")

    def test_g1_local_drc_rc5_new_error_is_gate_fail_and_refilled_pcb_reaches_p13(self) -> None:
        orig_which = shutil.which

        # 1. rc=5 with --exit-code-violations and 1 new error -> GATE_FAIL (rc=1), NOT BLOCKED!
        def fake_rc5_viol(cmd: List[str], **kw: Any) -> subprocess.CompletedProcess[str]:
            if "--version" in cmd:
                return subprocess.CompletedProcess(cmd, 0, "10.0.9\n", "")
            self.assertIn("--exit-code-violations", cmd)
            out_idx = cmd.index("-o") + 1
            work_pcb = pathlib.Path(cmd[-1])
            is_after = work_pcb.name == self.routed_pcb.name
            viols = (
                [
                    {
                        "type": "clearance",
                        "severity": "error",
                        "description": "Clearance violation",
                        "items": [{"uuid": "u99", "description": "Track [SDA]", "pos": {"x": 1.0, "y": 2.0}}],
                    }
                ]
                if is_after
                else []
            )
            pathlib.Path(cmd[out_idx]).write_text(
                json.dumps(
                    _make_drc_json(
                        work_pcb.name,
                        violations=viols,
                        unconnected=[] if is_after else [{"description": "u", "items": []}],
                        kicad_version="10.0.9",
                    )
                ),
                encoding="utf-8",
            )
            return subprocess.CompletedProcess(cmd, 5, "", "")

        with (
            patch.object(cli.shutil, "which", side_effect=lambda n: "/fake/kicad-cli" if n == "kicad-cli" else orig_which(n)),
            patch.object(cli.subprocess, "run", side_effect=fake_rc5_viol),
        ):
            rc5, man5 = cli.run_verify(
                routed_pcb=self.routed_pcb,
                unrouted_pcb=self.unrouted_pcb,
                board_id="sparkfun_qwiic_dpad",
                run_local_drc=True,
                skip_p9=True,
                skip_p13=True,
                out_dir=self.td / "rc5_gate_fail",
            )
        self.assertEqual(rc5, cli.RC_GATE_FAIL)
        self.assertEqual(man5["status_domains"]["routing_legality"], "GATE_FAIL")
        self.assertEqual(man5["summaries"]["drc_diff"]["new_errors"], 1)

        # 2. Valid local DRC persists refilled PCB and passes EXACT refilled SHA-256 to downstream P13
        seen_p13: List[str] = []

        def fake_refill_clean(cmd: List[str], **kw: Any) -> subprocess.CompletedProcess[str]:
            if "--version" in cmd:
                return subprocess.CompletedProcess(cmd, 0, "10.0.9\n", "")
            out_idx = cmd.index("-o") + 1
            work_pcb = pathlib.Path(cmd[-1])
            work_pcb.write_text(work_pcb.read_text(encoding="utf-8") + "; refilled_zone_bytes\n", encoding="utf-8")
            is_after = work_pcb.name == self.routed_pcb.name
            pathlib.Path(cmd[out_idx]).write_text(
                json.dumps(
                    _make_drc_json(
                        work_pcb.name,
                        violations=[],
                        unconnected=[] if is_after else [{"description": "u", "items": []}],
                        kicad_version="10.0.9",
                    )
                ),
                encoding="utf-8",
            )
            return subprocess.CompletedProcess(cmd, 0 if is_after else 5, "", "")

        def fake_p13(**kwargs: Any) -> Dict[str, Any]:
            seen_p13.append(cli.sha256_file(pathlib.Path(kwargs["routed_pcb"])))
            return {"available": True, "verification_tier": "MODEL_LUMPED_PROXY", "status": "PASS", "summary": {}}

        with (
            patch.object(cli.shutil, "which", side_effect=lambda n: "/fake/kicad-cli" if n == "kicad-cli" else orig_which(n)),
            patch.object(cli.subprocess, "run", side_effect=fake_refill_clean),
            patch.object(cli, "_invoke_optional_p13", side_effect=fake_p13),
        ):
            rc_ok, man_ok = cli.run_verify(
                routed_pcb=self.routed_pcb,
                unrouted_pcb=self.unrouted_pcb,
                board_id="sparkfun_qwiic_dpad",
                run_local_drc=True,
                skip_p9=True,
                skip_p13=False,
                out_dir=self.td / "refill_p13",
            )
        self.assertEqual(rc_ok, cli.RC_PASS, f"Unexpected failure: {man_ok.get('reasons')}")
        ref_sha = man_ok["outputs"]["refilled_routed_pcb"]["sha256"]
        self.assertNotEqual(ref_sha, cli.sha256_file(self.routed_pcb))
        self.assertEqual(seen_p13, [ref_sha])
        self.assertEqual(man_ok["summaries"]["model"]["analyzed_routed_pcb"]["sha256"], ref_sha)

    def test_g4_cli_route_enforces_hard_constraints_and_blocks_unsupported(self) -> None:
        def _valid_prov(detail: str) -> Dict[str, Any]:
            return {
                "authority_kind": "human_rule",
                "input_authority": "human_rule",
                "applicability_scope": "board_routing",
                "is_authoritative": True,
                "is_heuristic": False,
                "source": "test_human_rules.json",
                "detail": detail,
                "formula_source": None,
                "assumptions": [],
            }

        # 1. Supported HARD width constraint in constraints.json actually widens SDA tracks
        con_ok = self.td / "constraints_supported.json"
        con_ok.write_text(
            json.dumps(
                {
                    "schema_version": 1,
                    "constraints": {
                        "hard": [
                            {
                                "id": "H-TEST-001",
                                "tier": "HARD",
                                "constraint_type": "net_track_width_min",
                                "enforcement": "DRC_MANDATORY_FAIL_ON_VIOLATION",
                                "nets": ["SDA"],
                                "components": [],
                                "parameters": {"min_width_mm": 0.30},
                                "provenance": _valid_prov("Explicit 0.30mm width on SDA"),
                            }
                        ],
                        "soft": [],
                        "unknown": [],
                    },
                    "gate": {
                        "sign_off_status": "READY",
                        "feasibility_claims_allowed": True,
                    },
                    "summary": {
                        "hard_count": 1,
                        "soft_count": 0,
                        "unknown_count": 0,
                        "sign_off_blocking_unknown_count": 0,
                        "advisory_unknown_count": 0,
                        "heuristic_rules_in_hard": 0,
                        "provenance_coverage_pct": 100.0,
                    },
                }
            ),
            encoding="utf-8",
        )
        rc_ok, man_ok, rp_out = cli.run_route(
            out_dir=self.td / "route_hard_ok",
            board_id="sparkfun_lis3dh_micro",
            method="adaptive_photon_none",
            seed=42,
            constraints_path=con_ok,
        )
        self.assertEqual(rc_ok, cli.RC_PASS, f"Expected PASS with supported HARD width, got {man_ok.get('reasons')}")
        self.assertIsNotNone(rp_out)
        self.assertTrue(man_ok["summaries"]["route"]["hard_constraints_applied"])
        routed_b = p10.load_kicad_board("sparkfun_lis3dh_micro", str(rp_out), str(rp_out.with_suffix(".kicad_pro")))
        sda_segs = [s for s in routed_b.segments if s.net_name == "SDA"]
        self.assertGreater(len(sda_segs), 0)
        for s in sda_segs:
            self.assertGreaterEqual(s.width, 0.299)

        # 2. Unsupported HARD constraint (`diff_pair_skew_max`) MUST return BLOCKED (rc=2)
        con_bad = self.td / "constraints_unsupported.json"
        con_bad.write_text(
            json.dumps(
                {
                    "schema_version": 1,
                    "constraints": {
                        "hard": [
                            {
                                "id": "H-TEST-002",
                                "tier": "HARD",
                                "constraint_type": "diff_pair_skew_max",
                                "enforcement": "DRC_MANDATORY_FAIL_ON_VIOLATION",
                                "nets": ["USB_DP", "USB_DM"],
                                "components": [],
                                "parameters": {"max_skew_ps": 25.0},
                                "provenance": _valid_prov("Explicit diff pair skew limit"),
                            }
                        ],
                        "soft": [],
                        "unknown": [],
                    },
                    "gate": {
                        "sign_off_status": "READY",
                        "feasibility_claims_allowed": True,
                    },
                    "summary": {
                        "hard_count": 1,
                        "soft_count": 0,
                        "unknown_count": 0,
                        "sign_off_blocking_unknown_count": 0,
                        "advisory_unknown_count": 0,
                        "heuristic_rules_in_hard": 0,
                        "provenance_coverage_pct": 100.0,
                    },
                }
            ),
            encoding="utf-8",
        )
        rc_bad, man_bad, rp_bad = cli.run_route(
            out_dir=self.td / "route_hard_bad",
            board_id="sparkfun_lis3dh_micro",
            method="adaptive_photon_none",
            seed=42,
            constraints_path=con_bad,
        )
        self.assertEqual(rc_bad, cli.RC_BLOCKED)
        self.assertIsNone(rp_bad)
        self.assertTrue(any("unsupported_hard_constraint" in r for r in man_bad["reasons"]))


class TestCliRouteAndRunOnLis3dh(unittest.TestCase):
    def test_route_subprocess_and_manifest_on_sparkfun_lis3dh_micro(self) -> None:
        with tempfile.TemporaryDirectory(prefix="p14_route_lis3dh_") as td:
            out_dir = pathlib.Path(td)
            cmd = [
                sys.executable,
                "-m",
                "pcb.engine.cli",
                "route",
                "--board",
                "sparkfun_lis3dh_micro",
                "--method",
                "adaptive_photon_none",
                "--seed",
                "42",
                "--out-dir",
                str(out_dir),
            ]
            proc = subprocess.run(cmd, cwd=str(LAB_ROOT), capture_output=True, text=True, timeout=120)
            self.assertEqual(proc.returncode, cli.RC_PASS, f"CLI stderr:\n{proc.stderr}\nstdout:\n{proc.stdout}")

            manifest_stdout = json.loads(proc.stdout)
            manifest_path = out_dir / "run_manifest.json"
            self.assertTrue(manifest_path.is_file())
            manifest_disk = json.loads(manifest_path.read_text(encoding="utf-8"))
            self.assertEqual(manifest_stdout["deterministic_core_sha256"], manifest_disk["deterministic_core_sha256"])

            # Verify canonical stem rule: <out_dir>/<method>/routed_<board>_s<seed>.kicad_pcb
            expected_pcb = out_dir / "adaptive_photon_none" / "routed_sparkfun_lis3dh_micro_s42.kicad_pcb"
            expected_pro = expected_pcb.with_suffix(".kicad_pro")
            self.assertTrue(expected_pcb.is_file())
            self.assertTrue(expected_pro.is_file())

            # Verify input/output SHA-256s and routing metrics
            self.assertEqual(manifest_disk["outputs"]["routed_pcb"]["sha256"], cli.sha256_file(expected_pcb))
            self.assertEqual(manifest_disk["outputs"]["routed_pro"]["sha256"], cli.sha256_file(expected_pro))
            rsum = manifest_disk["summaries"]["route"]
            self.assertEqual(rsum["board_id"], "sparkfun_lis3dh_micro")
            self.assertEqual(rsum["canonical_board_id"], "sparkfun_lis3dh_micro")
            self.assertTrue(rsum["input_hashes_unchanged"])
            self.assertEqual(rsum["completion_pct"], 100.0)
            self.assertEqual(rsum["py_drc_violations"], 0)
            self.assertEqual(rsum["py_starved_thermal"], 0)
            self.assertTrue(rsum["within_wall_budget"])
            self.assertGreater(manifest_disk["stage_timings_ms"]["route_ms"], 0.0)
            self.assertGreater(manifest_disk["peak_rss_mb"], 0.0)

            # Route hash-pin mismatch must fail closed with rc=2 immediately
            rc_bad, out_bad = _run_cli_inproc(
                [
                    "route",
                    "--board",
                    "sparkfun_lis3dh_micro",
                    "--method",
                    "adaptive_photon_none",
                    "--seed",
                    "42",
                    "--out-dir",
                    str(out_dir / "bad_pin"),
                    "--expected-input-pcb-sha256",
                    "0" * 64,
                ]
            )
            self.assertEqual(rc_bad, cli.RC_BLOCKED)
            self.assertTrue(any("input_pcb_hash_mismatch" in r for r in out_bad["reasons"]))

    def test_run_pipeline_fails_closed_without_official_drc(self) -> None:
        with tempfile.TemporaryDirectory(prefix="p14_run_nodrc_") as td:
            out_dir = pathlib.Path(td)
            rc, out = _run_cli_inproc(
                [
                    "run",
                    "--board",
                    "sparkfun_lis3dh_micro",
                    "--method",
                    "adaptive_photon_none",
                    "--seed",
                    "42",
                    "--out-dir",
                    str(out_dir),
                    "--skip-p9",
                    "--skip-p13",
                ]
            )
            # Without official KiCad DRC JSON (and without kicad-cli installed), `run` MUST return rc=2 BLOCKED
            self.assertEqual(rc, cli.RC_BLOCKED)
            self.assertEqual(out["status"], "BLOCKED")
            self.assertTrue(any("missing_official_kicad_drc" in r for r in out["reasons"]))
            self.assertEqual(out["summaries"]["route"]["completion_pct"], 100.0)
            self.assertTrue((out_dir / "run_manifest.json").is_file())


if __name__ == "__main__":
    unittest.main()
