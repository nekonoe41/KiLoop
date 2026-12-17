#!/usr/bin/env python3
"""Round 4 P0 Acceptance Tests (G1 Official DRC Verification Contract & G2 HARD Constraint Consistency)."""
from __future__ import annotations

import json
import pathlib
import shutil
import tempfile
import unittest

from pcb.engine import cli, p9_kicad_happy_adapter as p9, p10_router as p10


def _make_valid_manifest_fixture(tmp_dir: pathlib.Path) -> dict:
    """Create a complete, self-consistent on-disk PCB + PRO + DRC + Refilled PCB + Provenance fixture."""
    unr_pcb = tmp_dir / "board_unrouted.kicad_pcb"
    unr_pro = tmp_dir / "board_unrouted.kicad_pro"
    rtd_pcb = tmp_dir / "routed_board_s42.kicad_pcb"
    rtd_pro = tmp_dir / "routed_board_s42.kicad_pro"
    ref_pcb = tmp_dir / "routed_board_s42_refilled.kicad_pcb"
    ref_pro = tmp_dir / "routed_board_s42_refilled.kicad_pro"
    base_drc = tmp_dir / "base_drc.json"
    after_drc = tmp_dir / "after_drc.json"

    unr_pcb.write_text("(kicad_pcb (version 20240108) (general))\n", encoding="utf-8")
    unr_pro.write_text('{"board":{"design_settings":{}}}\n', encoding="utf-8")
    rtd_pcb.write_text("(kicad_pcb (version 20240108) (segment))\n", encoding="utf-8")
    rtd_pro.write_text('{"board":{"design_settings":{}}}\n', encoding="utf-8")
    ref_pcb.write_text("(kicad_pcb (version 20240108) (segment) (filled_polygon))\n", encoding="utf-8")
    ref_pro.write_text('{"board":{"design_settings":{}}}\n', encoding="utf-8")

    base_drc.write_text(json.dumps({"$schema": "https://schemas.kicad.org/drc.v1.json", "coordinate_units": "mm", "date": "2026-12-14T00:00:00+0000", "source": unr_pcb.name, "kicad_version": "10.0.9", "violations": [], "unconnected_items": [], "schematic_parity": []}), encoding="utf-8")
    after_drc.write_text(json.dumps({"$schema": "https://schemas.kicad.org/drc.v1.json", "coordinate_units": "mm", "date": "2026-12-14T00:00:00+0000", "source": rtd_pcb.name, "kicad_version": "10.0.9", "violations": [], "unconnected_items": [], "schematic_parity": []}), encoding="utf-8")

    sl_sha = cli.sha256_file(cli.DEFAULT_SOURCE_LOCK)
    base_rec = {
        "attempt_id": "att_base_1",
        "input_pcb_path": str(unr_pcb),
        "input_pcb_sha256": cli.sha256_file(unr_pcb),
        "input_pro_path": str(unr_pro),
        "input_pro_sha256": cli.sha256_file(unr_pro),
        "input_dru_path": None,
        "input_dru_sha256": None,
        "source_lock_sha256": sl_sha,
        "kicad_cli_version": "10.0.9",
        "command": ["kicad-cli", "pcb", "drc", "--refill-zones", "--save-board", "-o", str(base_drc), str(unr_pcb)],
        "returncode": 0,
        "timed_out": False,
        "stdout": "DRC clean",
        "stderr": "",
        "refilled_pcb_path": str(unr_pcb),
        "refilled_pcb_sha256": cli.sha256_file(unr_pcb),
        "refilled_pro_sha256": cli.sha256_file(unr_pro),
        "refilled_dru_sha256": None,
        "drc_json_path": str(base_drc),
        "drc_json_sha256": cli.sha256_file(base_drc),
    }
    after_rec = {
        "attempt_id": "att_after_1",
        "input_pcb_path": str(rtd_pcb),
        "input_pcb_sha256": cli.sha256_file(rtd_pcb),
        "input_pro_path": str(rtd_pro),
        "input_pro_sha256": cli.sha256_file(rtd_pro),
        "input_dru_path": None,
        "input_dru_sha256": None,
        "source_lock_sha256": sl_sha,
        "kicad_cli_version": "10.0.9",
        "command": ["kicad-cli", "pcb", "drc", "--refill-zones", "--save-board", "-o", str(after_drc), str(rtd_pcb)],
        "returncode": 0,
        "timed_out": False,
        "stdout": "DRC clean",
        "stderr": "",
        "refilled_pcb_path": str(ref_pcb),
        "refilled_pcb_sha256": cli.sha256_file(ref_pcb),
        "refilled_pro_path": str(ref_pro),
        "refilled_pro_sha256": cli.sha256_file(ref_pro),
        "refilled_dru_path": None,
        "refilled_dru_sha256": None,
        "drc_json_path": str(after_drc),
        "drc_json_sha256": cli.sha256_file(after_drc),
    }
    manifest = cli.build_drc_provenance_manifest(
        run_id="run_r4_test_01",
        baseline_record=base_rec,
        after_record=after_rec,
        board_id="board",
        attempt_id="att_after_1",
        manifest_dir=tmp_dir,
    )
    return {
        "unr_pcb": unr_pcb,
        "rtd_pcb": rtd_pcb,
        "ref_pcb": ref_pcb,
        "ref_pro": ref_pro,
        "base_drc": base_drc,
        "after_drc": after_drc,
        "base_rec": base_rec,
        "after_rec": after_rec,
        "manifest": manifest,
    }


class TestR4G1OfficialDrcContract(unittest.TestCase):
    def test_g1_manifest_roundtrip_and_relocation_pass(self) -> None:
        with tempfile.TemporaryDirectory() as td1, tempfile.TemporaryDirectory() as td2:
            d1 = pathlib.Path(td1)
            fix = _make_valid_manifest_fixture(d1)
            # Round-trip in original dir
            ok, errs, ref_p = cli.validate_drc_provenance_manifest(
                fix["manifest"],
                routed_pcb=fix["rtd_pcb"],
                routed_pcb_sha=cli.sha256_file(fix["rtd_pcb"]),
                unrouted_pcb=fix["unr_pcb"],
                unrouted_pcb_sha=cli.sha256_file(fix["unr_pcb"]),
                baseline_drc_sha=cli.sha256_file(fix["base_drc"]),
                after_drc_sha=cli.sha256_file(fix["after_drc"]),
                manifest_dir=d1,
                expected_board_id="board",
                expected_run_id="run_r4_test_01",
                expected_attempt_id="att_after_1",
                expected_kicad_version="10.0.9",
            )
            self.assertTrue(ok, f"Expected valid manifest PASS, got errs={errs}")
            self.assertEqual(ref_p, fix["ref_pcb"].resolve())

            # Copy everything to a brand-new directory td2 and delete td1 files to prove pure relocation!
            d2 = pathlib.Path(td2) / "relocated"
            shutil.copytree(d1, d2)
            for f in d1.iterdir():
                if f.is_file():
                    f.unlink()
            ok2, errs2, ref_p2 = cli.validate_drc_provenance_manifest(
                fix["manifest"],
                routed_pcb=d2 / fix["rtd_pcb"].name,
                routed_pcb_sha=cli.sha256_file(d2 / fix["rtd_pcb"].name),
                unrouted_pcb=d2 / fix["unr_pcb"].name,
                unrouted_pcb_sha=cli.sha256_file(d2 / fix["unr_pcb"].name),
                baseline_drc_sha=cli.sha256_file(d2 / fix["base_drc"].name),
                after_drc_sha=cli.sha256_file(d2 / fix["after_drc"].name),
                manifest_dir=d2,
                expected_board_id="board",
            )
            self.assertTrue(ok2, f"Expected relocated manifest PASS, got errs={errs2}")
            self.assertEqual(ref_p2, (d2 / fix["ref_pcb"].name).resolve())

    def test_g1_b_refill_sidecar_pro_swap_and_dru_injection_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = pathlib.Path(td)
            fix = _make_valid_manifest_fixture(d)
            # 1. Swap refilled .kicad_pro while keeping refilled PCB untouched
            fix["ref_pro"].write_text('{"board":{"design_settings":{"rules":{"min_clearance":0.01}}}}\n', encoding="utf-8")
            ok_pro, errs_pro, _ = cli.validate_drc_provenance_manifest(
                fix["manifest"],
                routed_pcb=fix["rtd_pcb"],
                routed_pcb_sha=cli.sha256_file(fix["rtd_pcb"]),
                unrouted_pcb=fix["unr_pcb"],
                unrouted_pcb_sha=cli.sha256_file(fix["unr_pcb"]),
                baseline_drc_sha=cli.sha256_file(fix["base_drc"]),
                after_drc_sha=cli.sha256_file(fix["after_drc"]),
                manifest_dir=d,
            )
            self.assertFalse(ok_pro)
            self.assertTrue(any("after_refilled_kicad_pro_hash_mismatch" in e for e in errs_pro), errs_pro)

            # 2. Restore refilled .kicad_pro, inject unexpected .kicad_dru next to refilled PCB
            fix["ref_pro"].write_text('{"board":{"design_settings":{}}}\n', encoding="utf-8")
            ref_dru = fix["ref_pcb"].with_suffix(".kicad_dru")
            ref_dru.write_text("(version 1)\n(rule relax (constraint clearance (min 0.01mm)))\n", encoding="utf-8")
            ok_dru, errs_dru, _ = cli.validate_drc_provenance_manifest(
                fix["manifest"],
                routed_pcb=fix["rtd_pcb"],
                routed_pcb_sha=cli.sha256_file(fix["rtd_pcb"]),
                unrouted_pcb=fix["unr_pcb"],
                unrouted_pcb_sha=cli.sha256_file(fix["unr_pcb"]),
                baseline_drc_sha=cli.sha256_file(fix["base_drc"]),
                after_drc_sha=cli.sha256_file(fix["after_drc"]),
                manifest_dir=d,
            )
            self.assertFalse(ok_dru)
            self.assertTrue(any("after_refilled_kicad_dru_unbound" in e for e in errs_dru), errs_dru)

    def test_g1_a_callback_rejects_candidate_mismatch_missing_rc_and_sidecar_tamper(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = pathlib.Path(td)
            fix = _make_valid_manifest_fixture(d)
            base_cb = {
                "status": "PASS",
                "closed_pass": True,
                "new_errors": 0,
                "unconnected": 0,
                "returncode": 0,
                "schema_version": cli.SCHEMA_VERSION,
                "board_id": "board",
                "run_id": "run_1",
                "attempt_id": "att_1",
                "kicad_cli_version": "10.0.9",
                "source_lock_sha256": cli.sha256_file(cli.DEFAULT_SOURCE_LOCK),
                "input_pcb_sha256": cli.sha256_file(fix["rtd_pcb"]),
                "input_pro_sha256": cli.sha256_file(fix["rtd_pcb"].with_suffix(".kicad_pro")),
                "input_dru_sha256": None,
                "baseline_pcb_sha256": cli.sha256_file(fix["unr_pcb"]),
                "baseline_drc_sha256": cli.sha256_file(fix["base_drc"]),
                "drc_json_path": str(fix["after_drc"]),
                "drc_json_sha256": cli.sha256_file(fix["after_drc"]),
                "refilled_pcb_path": str(fix["ref_pcb"]),
                "refilled_pcb_sha256": cli.sha256_file(fix["ref_pcb"]),
                "refilled_pro_sha256": cli.sha256_file(fix["ref_pro"]),
                "refilled_dru_sha256": None,
            }
            # Valid callback PASS
            res_ok = cli.normalize_official_drc_callback_result(
                base_cb,
                expected_candidate_pcb_sha256=base_cb["input_pcb_sha256"],
                expected_candidate_pro_sha256=base_cb["input_pro_sha256"],
                expected_candidate_dru_sha256=None,
                check_candidate_sidecars=True,
                expected_board_id="board",
                expected_run_id="run_1",
                expected_attempt_id="att_1",
                expected_baseline_pcb_sha256=base_cb["baseline_pcb_sha256"],
                expected_baseline_drc_sha256=base_cb["baseline_drc_sha256"],
                expected_kicad_version="10.0.9",
            )
            self.assertTrue(res_ok["closed_pass"], res_ok)

            # Candidate A's DRC supplied for Candidate B -> REJECTED!
            res_wrong_cand = cli.normalize_official_drc_callback_result(
                base_cb,
                expected_candidate_pcb_sha256="deadbeef" * 8,
            )
            self.assertFalse(res_wrong_cand["closed_pass"])
            self.assertEqual(res_wrong_cand["status"], "BLOCKED")
            self.assertIn("callback_candidate_pcb_hash_mismatch", res_wrong_cand["reason"])

            # Missing returncode -> REJECTED!
            cb_no_rc = {k: v for k, v in base_cb.items() if k != "returncode"}
            res_no_rc = cli.normalize_official_drc_callback_result(cb_no_rc)
            self.assertFalse(res_no_rc["closed_pass"])
            self.assertEqual(res_no_rc["status"], "BLOCKED")

            # Unsupported schema_version -> REJECTED!
            cb_bad_schema = {**base_cb, "schema_version": "0.0-bogus"}
            res_bad_schema = cli.normalize_official_drc_callback_result(cb_bad_schema)
            self.assertFalse(res_bad_schema["closed_pass"])
            self.assertEqual(res_bad_schema["status"], "BLOCKED")

            # Wrong board_id / run_id / kicad_version -> REJECTED!
            for kw in (
                {"expected_board_id": "other_board"},
                {"expected_run_id": "other_run"},
                {"expected_attempt_id": "other_att"},
                {"expected_kicad_version": "9.0.0"},
                {"expected_baseline_drc_sha256": "0" * 64},
            ):
                r = cli.normalize_official_drc_callback_result(base_cb, **kw)
                self.assertFalse(r["closed_pass"], kw)
                self.assertEqual(r["status"], "BLOCKED", kw)


class TestR4G2HardConstraintsAndAuthority(unittest.TestCase):
    def test_g2_a_cross_verify_usb_unspecified_no_hard_defect(self) -> None:
        """Exact R4 repro: USB_DP=18.5mm, USB_DM=10.0mm, unspecified USB speed/stackup/skew."""
        sch_json = {
            "design_analysis": {
                "differential_pairs": [
                    {"positive": "USB_DP", "negative": "USB_DM", "type": "USB", "shared_ics": ["U1"]}
                ]
            }
        }
        pcb_json = {
            "setup": {"stackup": []},
            "net_lengths": [
                {"net": "USB_DP", "total_length_mm": 18.5},
                {"net": "USB_DM", "total_length_mm": 10.0},
            ],
        }
        cv_json = {
            "diff_pair_routing": [
                {
                    "positive": "USB_DP",
                    "negative": "USB_DM",
                    "status": "fail",
                    "delta_mm": 8.5,
                    "tolerance_mm": 1.0,
                    "message": "USB_DP/USB_DM length delta 8.5 mm exceeds 1.0 mm",
                }
            ],
            "decoupling_placement": [
                {"ic": "U1", "status": "fail", "message": "Decoupling cap > 5mm from U1"}
            ],
            "component_matching": {
                "orphans": [{"ref": "R99", "status": "error", "message": "Orphan R99 on PCB"}]
            },
        }
        findings = p9._collect_kh_findings(
            pcb_json=pcb_json,
            sch_json=sch_json,
            emc_json=None,
            cross_json=None,
            cv_json=cv_json,
        )
        by_id = {f["rule_id"]: f for f in findings}
        self.assertIn("CV-DP-001", by_id)
        self.assertIn("P9-DP-SKEW", by_id)
        # Neither CV-DP-001 nor P9-DP-SKEW may be HARD_DEFECT when speed/stackup/skew are unspecified!
        self.assertEqual(by_id["CV-DP-001"]["status_tier"], "UNKNOWN")
        self.assertEqual(by_id["P9-DP-SKEW"]["status_tier"], "UNKNOWN")
        self.assertEqual(by_id["CV-DEC-001"]["status_tier"], "DIAGNOSTIC_MODEL_PROXY")
        # True structural mismatch remains HARD_DEFECT
        self.assertEqual(by_id["CV-ORPHAN"]["status_tier"], "HARD_DEFECT")

    def test_g2_b_thermal_independent_readback_honors_min_resolved_spokes(self) -> None:
        """Verify 2-spoke fixture is rejected when min_resolved_spokes=4 and accepted when 2."""
        # Build a minimal KiCad PCB with 1 GND zone + 2 GND PTH pads (connected so no isolated island)
        # and 2 foreign traces blocking 2 of the 4 thermal spokes on Pad 1 -> exactly 2 spokes survive!
        pcb_text = """(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers
    (0 "F.Cu" signal)
    (31 "B.Cu" signal)
    (44 "Edge.Cuts" user)
  )
  (setup (pad_to_mask_clearance 0.05))
  (net 0 "")
  (net 1 "GND")
  (net 2 "SIG1")
  (gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type default)) (layer "Edge.Cuts"))
  (footprint "Test:PTH" (layer "F.Cu") (at 6 10)
    (pad "1" thru_hole circle (at 0 0) (size 1.6 1.6) (drill 0.8) (layers "*.Cu" "*.Mask") (net 1 "GND") (zone_connect 2))
  )
  (footprint "Test:PTH" (layer "F.Cu") (at 14 10)
    (pad "1" thru_hole circle (at 0 0) (size 1.6 1.6) (drill 0.8) (layers "*.Cu" "*.Mask") (net 1 "GND") (zone_connect 2))
  )
  (zone (net 1) (net_name "GND") (layer "F.Cu") (connect_pads (clearance 0.3))
    (min_thickness 0.25)
    (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))
    (polygon (pts (xy 1 1) (xy 19 1) (xy 19 19) (xy 1 19)))
  )
  (segment (start 6.5 11.1) (end 7.1 10.5) (width 0.25) (layer "F.Cu") (net 2))
  (segment (start 5.5 11.1) (end 4.9 10.5) (width 0.25) (layer "F.Cu") (net 2))
)
"""
        pro_text = json.dumps({"board": {"design_settings": {"rules": {"min_clearance": 0.2, "min_track_width": 0.15}}}})
        with tempfile.TemporaryDirectory() as td:
            d = pathlib.Path(td)
            pcb_f = d / "thermal_test.kicad_pcb"
            pro_f = d / "thermal_test.kicad_pro"
            pcb_f.write_text(pcb_text, encoding="utf-8")
            pro_f.write_text(pro_text, encoding="utf-8")

            # With min_resolved_spokes=2: 2 surviving spokes on Pad 1 -> PASS (0 starved)
            drc_2 = p10.run_independent_drc_p10(
                str(pcb_f), str(pro_f), "thermal_test", check_thermal=True,
                hard_constraints={"min_resolved_spokes": 2},
            )
            self.assertEqual(drc_2["min_resolved_spokes_required"], 2)
            self.assertEqual(drc_2["py_starved_thermal"], 0, drc_2["py_starved_thermal_details"])

            # With min_resolved_spokes=4: 2 surviving spokes on Pad 1 -> REJECTED (>0 starved)!
            drc_4 = p10.run_independent_drc_p10(
                str(pcb_f), str(pro_f), "thermal_test", check_thermal=True,
                hard_constraints={"min_resolved_spokes": 4},
            )
            self.assertEqual(drc_4["min_resolved_spokes_required"], 4)
            self.assertGreater(drc_4["py_starved_thermal"], 0, "Expected starved_thermal when 4 spokes required on 2-spoke fixture")

            # Remove the 2 blocking segments -> 4 spokes survive -> ACCEPTED even with min_resolved_spokes=4!
            pcb_clean = pcb_text.split("  (segment")[0] + ")\n"
            pcb_f2 = d / "thermal_clean.kicad_pcb"
            pro_f2 = d / "thermal_clean.kicad_pro"
            pcb_f2.write_text(pcb_clean, encoding="utf-8")
            pro_f2.write_text(pro_text, encoding="utf-8")
            drc_4_ok = p10.run_independent_drc_p10(
                str(pcb_f2), str(pro_f2), "thermal_clean", check_thermal=True,
                hard_constraints={"min_resolved_spokes": 4},
            )
            self.assertEqual(drc_4_ok["py_starved_thermal"], 0, drc_4_ok["py_starved_thermal_details"])

    def test_g2_b_invalid_hard_constraints_raise(self) -> None:
        for bad in (
            {"min_resolved_spokes": 0},
            {"min_resolved_spokes": 5},
            {"min_resolved_spokes": float("nan")},
            {"unknown_hard_rule_xyz": 1.0},
            {"min_trace_width_mm": float("nan")},
            {"min_clearance_mm": -0.1},
        ):
            with self.assertRaises(p10.UnsupportedHardConstraintError, msg=f"Should reject {bad}"):
                p10.compile_router_hard_constraints(bad)



    def test_g1_a_callback_rejects_self_diff_baseline_bypass(self) -> None:
        """G7 audit blocker #1: callback passing candidate DRC with errors as both baseline & after must fail closed."""
        with tempfile.TemporaryDirectory() as td:
            d = pathlib.Path(td)
            fix = _make_valid_manifest_fixture(d)
            # Inject a real error violation into after_drc
            err_drc = d / "routed_board_s42_err.drc.json"
            err_drc.write_text(json.dumps({
                "source": "routed_board_s42.kicad_pcb",
                "kicad_version": "10.0.9",
                "violations": [{"type": "clearance", "severity": "error", "description": "Clearance violation", "items": [{"pos": {"x": 1.0, "y": 2.0}}]}],
                "unconnected_items": [],
                "schematic_parity": [],
            }), encoding="utf-8")
            cb_self_diff = {
                "status": "PASS",
                "closed_pass": True,
                "new_errors": 0,
                "unconnected": 0,
                "returncode": 0,
                "schema_version": cli.SCHEMA_VERSION,
                "board_id": "board",
                "source_lock_sha256": cli.sha256_file(cli.DEFAULT_SOURCE_LOCK),
                "input_pcb_sha256": cli.sha256_file(fix["rtd_pcb"]),
                "input_pro_sha256": cli.sha256_file(fix["rtd_pcb"].with_suffix(".kicad_pro")),
                "input_dru_sha256": None,
                "baseline_pcb_sha256": cli.sha256_file(fix["unr_pcb"]),
                "baseline_drc_json_path": str(err_drc),
                "baseline_drc_sha256": cli.sha256_file(err_drc),
                "drc_json_path": str(err_drc),
                "drc_json_sha256": cli.sha256_file(err_drc),
                "refilled_pcb_path": str(fix["ref_pcb"]),
                "refilled_pcb_sha256": cli.sha256_file(fix["ref_pcb"]),
                "refilled_pro_sha256": cli.sha256_file(fix["ref_pro"]),
                "refilled_dru_sha256": None,
            }
            res = cli.normalize_official_drc_callback_result(
                cb_self_diff,
                expected_candidate_pcb_sha256=cb_self_diff["input_pcb_sha256"],
                expected_candidate_pro_sha256=cb_self_diff["input_pro_sha256"],
                expected_candidate_dru_sha256=None,
                check_candidate_sidecars=True,
                expected_board_id="board",
            )
            self.assertFalse(res["closed_pass"], res)
            self.assertEqual(res["status"], "BLOCKED")
            self.assertIn("self_diff", str(res.get("reason", "")))



    def test_g1_a_callback_positive_distinct_baseline_and_negative_whitespace_self_diff(self) -> None:
        """G7 re-verify: positive PASS with distinct baseline+after DRC AND negative whitespace self-diff / missing baseline sha."""
        with tempfile.TemporaryDirectory() as td:
            d = pathlib.Path(td)
            fix = _make_valid_manifest_fixture(d)
            # Positive case: distinct unrouted baseline DRC & routed after DRC -> PASS!
            cb_pos = {
                "status": "PASS",
                "closed_pass": True,
                "new_errors": 0,
                "unconnected": 0,
                "returncode": 0,
                "schema_version": cli.SCHEMA_VERSION,
                "board_id": "board",
                "source_lock_sha256": cli.sha256_file(cli.DEFAULT_SOURCE_LOCK),
                "input_pcb_sha256": cli.sha256_file(fix["rtd_pcb"]),
                "input_pro_sha256": cli.sha256_file(fix["rtd_pcb"].with_suffix(".kicad_pro")),
                "input_dru_sha256": None,
                "baseline_pcb_sha256": cli.sha256_file(fix["unr_pcb"]),
                "baseline_drc_json_path": str(fix["base_drc"]),
                "baseline_drc_sha256": cli.sha256_file(fix["base_drc"]),
                "drc_json_path": str(fix["after_drc"]),
                "drc_json_sha256": cli.sha256_file(fix["after_drc"]),
                "refilled_pcb_path": str(fix["ref_pcb"]),
                "refilled_pcb_sha256": cli.sha256_file(fix["ref_pcb"]),
                "refilled_pro_sha256": cli.sha256_file(fix["ref_pro"]),
                "refilled_dru_sha256": None,
            }
            res_pos = cli.normalize_official_drc_callback_result(
                cb_pos,
                expected_candidate_pcb_sha256=cb_pos["input_pcb_sha256"],
                expected_candidate_pro_sha256=cb_pos["input_pro_sha256"],
                expected_candidate_dru_sha256=None,
                check_candidate_sidecars=True,
                expected_board_id="board",
            )
            self.assertTrue(res_pos["closed_pass"], res_pos)
            self.assertEqual(res_pos["status"], "PASS", res_pos)

            # Negative 1: whitespace-copied candidate DRC with real error as baseline (different path & hash, same routed source) -> BLOCKED!
            err_payload = {
                "source": "routed_board_s42.kicad_pcb",
                "kicad_version": "10.0.9",
                "violations": [{"type": "clearance", "severity": "error", "description": "Clearance", "items": [{"pos": {"x": 1.0, "y": 2.0}}]}],
                "unconnected_items": [],
                "schematic_parity": [],
            }
            a_err = d / "after_err.drc.json"
            b_copy = d / "fake_base_copy.drc.json"
            a_err.write_text(json.dumps(err_payload), encoding="utf-8")
            b_copy.write_text(json.dumps(err_payload) + "\n  \n", encoding="utf-8")
            cb_ws = dict(cb_pos, baseline_drc_json_path=str(b_copy), baseline_drc_sha256=cli.sha256_file(b_copy), drc_json_path=str(a_err), drc_json_sha256=cli.sha256_file(a_err))
            res_ws = cli.normalize_official_drc_callback_result(
                cb_ws,
                expected_candidate_pcb_sha256=cb_ws["input_pcb_sha256"],
                expected_candidate_pro_sha256=cb_ws["input_pro_sha256"],
                expected_candidate_dru_sha256=None,
                check_candidate_sidecars=True,
                expected_board_id="board",
            )
            self.assertFalse(res_ws["closed_pass"], res_ws)
            self.assertEqual(res_ws["status"], "BLOCKED")
            self.assertIn("self_diff", str(res_ws.get("reason", "")))

            # Negative 2: missing baseline_drc_sha256 when baseline_drc_json_path is provided -> BLOCKED!
            cb_no_bsha = dict(cb_pos)
            cb_no_bsha.pop("baseline_drc_sha256")
            res_no_bsha = cli.normalize_official_drc_callback_result(
                cb_no_bsha,
                expected_candidate_pcb_sha256=cb_no_bsha["input_pcb_sha256"],
                expected_candidate_pro_sha256=cb_no_bsha["input_pro_sha256"],
                expected_candidate_dru_sha256=None,
                check_candidate_sidecars=True,
                expected_board_id="board",
            )
            self.assertFalse(res_no_bsha["closed_pass"], res_no_bsha)
            self.assertIn("callback_missing_baseline_drc_sha256", str(res_no_bsha.get("reason", "")))

            # Negative 3: _make_local_official_drc_validator with board_id=None invokes canonical_board_id without NameError
            from unittest import mock
            val_fn = cli._make_local_official_drc_validator(
                unrouted_pcb=fix["unr_pcb"],
                board_id=None,
                attempt_root=d / "att_none_bid",
                source_lock_path=cli.DEFAULT_SOURCE_LOCK,
            )
            def _fake_local_drc(pcb_p, out_j, **kw):
                is_base = (pathlib.Path(pcb_p).resolve() == fix["unr_pcb"].resolve())
                src_j = fix["base_drc"] if is_base else fix["after_drc"]
                shutil.copyfile(src_j, out_j)
                ref_out = kw.get("refilled_pcb_out")
                if ref_out:
                    shutil.copyfile(pcb_p, ref_out)
                    if pathlib.Path(pcb_p).with_suffix(".kicad_pro").is_file():
                        shutil.copyfile(pathlib.Path(pcb_p).with_suffix(".kicad_pro"), pathlib.Path(ref_out).with_suffix(".kicad_pro"))
                ref_p = pathlib.Path(ref_out) if ref_out else pathlib.Path(pcb_p)
                return {
                    "ok": True, "returncode": 0, "kicad_cli_version": "10.0.9",
                    "input_pcb_sha256": cli.sha256_file(pcb_p),
                    "input_pro_sha256": cli.sha256_file(pathlib.Path(pcb_p).with_suffix(".kicad_pro")),
                    "input_dru_sha256": None,
                    "drc_json_path": str(out_j), "drc_json_sha256": cli.sha256_file(out_j),
                    "refilled_pcb_path": str(ref_p), "refilled_pcb_sha256": cli.sha256_file(ref_p),
                    "refilled_pro_sha256": cli.sha256_file(ref_p.with_suffix(".kicad_pro")),
                    "refilled_dru_sha256": None,
                    "source_lock_sha256": cli.sha256_file(cli.DEFAULT_SOURCE_LOCK),
                }
            with mock.patch.object(cli, "_run_local_kicad_drc", side_effect=_fake_local_drc):
                out_val = val_fn(fix["rtd_pcb"], fix["rtd_pcb"].with_suffix(".kicad_pro"), 30.0)
            self.assertEqual(out_val.get("board_id"), "board", out_val)
            self.assertTrue(out_val.get("closed_pass"), out_val)


if __name__ == "__main__":
    unittest.main()


class TestR4Stage1AuditCounterexamples(unittest.TestCase):
    """Regression tests for all 8 adversarial counterexamples from Round 4 independent audit."""

    def test_defect1_and_2_callback_blocks_failing_drc_replay_relaxed_dru_omitted_meta(self) -> None:
        with tempfile.TemporaryDirectory(prefix="r4_s1_d2_") as td:
            d = pathlib.Path(td)
            cand_pcb = d / "routed_board_b_s0.kicad_pcb"
            cand_pro = d / "routed_board_b_s0.kicad_pro"
            cand_dru = d / "routed_board_b_s0.kicad_dru"
            cand_pcb.write_text("(kicad_pcb (version 20240108))\n", encoding="utf-8")
            cand_pro.write_text('{"board":{"design_settings":{}}}', encoding="utf-8")
            cand_dru.write_text('(version 1)\n(rule "strict" (constraint clearance (min 0.25mm)))\n', encoding="utf-8")

            ref_pcb = d / "routed_board_b_s0_refilled.kicad_pcb"
            ref_pcb.write_text("(kicad_pcb (version 20240108) (filled))\n", encoding="utf-8")
            ref_pcb.with_suffix(".kicad_pro").write_text(cand_pro.read_text(encoding="utf-8"), encoding="utf-8")
            ref_pcb.with_suffix(".kicad_dru").write_text('(version 1)\n(rule "relaxed" (constraint clearance (min 0.05mm)))\n', encoding="utf-8")

            bad_drc = d / "cand_a_fail.drc.json"
            bad_drc.write_text(json.dumps({
                "$schema": "https://schemas.kicad.org/drc.v1.json",
                "coordinate_units": "mm",
                "date": "2026-12-14T00:00:00+0000",
                "kicad_version": "10.0.9",
                "source": "routed_foreign_board_s0.kicad_pcb",
                "violations": [{"type": "clearance", "severity": "error", "description": "bad", "items": []}],
                "unconnected_items": [{"type": "unconnected_items", "severity": "error", "description": "open", "items": []}],
                "schematic_parity": [],
            }), encoding="utf-8")

            forged = {
                "closed_pass": True,
                "status": "PASS",
                "new_errors": 0,
                "unconnected": 0,
                "returncode": 0,
                "input_pcb_sha256": cli.sha256_file(cand_pcb),
                "refilled_pcb_path": str(ref_pcb),
                "refilled_pcb_sha256": cli.sha256_file(ref_pcb),
                "refilled_dru_sha256": cli.sha256_file(ref_pcb.with_suffix(".kicad_dru")),
                "drc_json_path": str(bad_drc),
                "drc_json_sha256": cli.sha256_file(bad_drc),
            }
            res = cli.normalize_official_drc_callback_result(
                forged,
                expected_candidate_pcb_sha256=cli.sha256_file(cand_pcb),
                expected_candidate_pro_sha256=cli.sha256_file(cand_pro),
                expected_candidate_dru_sha256=cli.sha256_file(cand_dru),
                check_candidate_sidecars=True,
                expected_board_id="board_b",
            )
            self.assertFalse(res["closed_pass"])
            self.assertEqual(res["status"], "BLOCKED")
            reason = res["reason"]
            for expected_tok in (
                "missing_or_unsupported_schema_version",
                "callback_missing_board_id",
                "callback_missing_source_lock_sha256",
                "callback_missing_explicit_input_pro_sha256_binding",
                "callback_missing_explicit_input_dru_sha256_binding",
                "callback_drc_json_source_board_mismatch",
                "callback_drc_json_has_unconnected",
                "callback_drc_json_has_errors_without_baseline",
                "callback_refilled_dru_input_mismatch",
            ):
                self.assertIn(expected_tok, reason)

    def test_defect3_manifest_rejects_refilled_dru_deleted_or_swapped_even_if_manifest_updated(self) -> None:
        with tempfile.TemporaryDirectory(prefix="r4_s1_d3_") as td:
            d = pathlib.Path(td)
            routed = d / "routed_b.kicad_pcb"
            routed.write_text("(kicad_pcb)\n", encoding="utf-8")
            routed.with_suffix(".kicad_pro").write_text("{}", encoding="utf-8")
            routed.with_suffix(".kicad_dru").write_text('(version 1)\n(rule "strict")\n', encoding="utf-8")

            ref = d / "routed_b_refilled.kicad_pcb"
            ref.write_text("(kicad_pcb (filled))\n", encoding="utf-8")
            ref.with_suffix(".kicad_pro").write_text("{}", encoding="utf-8")
            b_drc = d / "base.drc.json"
            a_drc = d / "after.drc.json"
            b_drc.write_text("{}", encoding="utf-8")
            a_drc.write_text("{}", encoding="utf-8")

            def _rec(pcb_p: pathlib.Path, ref_p: pathlib.Path, drc_p: pathlib.Path, ref_dru_sha):
                return {
                    "input_pcb_path": str(pcb_p),
                    "input_pcb_sha256": cli.sha256_file(pcb_p),
                    "input_pro_sha256": cli.sha256_file(pcb_p.with_suffix(".kicad_pro")),
                    "input_dru_sha256": cli.sha256_file(pcb_p.with_suffix(".kicad_dru")),
                    "refilled_pcb_path": str(ref_p),
                    "refilled_pcb_sha256": cli.sha256_file(ref_p),
                    "refilled_pro_sha256": cli.sha256_file(ref_p.with_suffix(".kicad_pro")),
                    "refilled_dru_sha256": ref_dru_sha,
                    "drc_json_path": str(drc_p),
                    "drc_json_sha256": cli.sha256_file(drc_p),
                    "command": ["kicad-cli", "pcb", "drc", "--refill-zones", "--save-board"],
                    "returncode": 0,
                    "timed_out": False,
                    "execution_log": "ok",
                    "kicad_cli_version": "10.0.9",
                }

            prov_del = cli.build_drc_provenance_manifest(
                run_id="r1",
                board_id="b",
                baseline_record=_rec(routed, ref, b_drc, None),
                after_record=_rec(routed, ref, a_drc, None),
                manifest_dir=d,
            )
            ok_del, errs_del, _ = cli.validate_drc_provenance_manifest(
                prov_del,
                routed_pcb=routed,
                routed_pcb_sha=cli.sha256_file(routed),
                unrouted_pcb=routed,
                unrouted_pcb_sha=cli.sha256_file(routed),
                baseline_drc_sha=cli.sha256_file(b_drc),
                after_drc_sha=cli.sha256_file(a_drc),
                manifest_dir=d,
                expected_board_id="b",
            )
            self.assertFalse(ok_del)
            self.assertTrue(any("refilled_dru_input_mismatch" in e for e in errs_del))

            ref.with_suffix(".kicad_dru").write_text('(version 1)\n(rule "relaxed")\n', encoding="utf-8")
            relaxed_sha = cli.sha256_file(ref.with_suffix(".kicad_dru"))
            prov_swap = cli.build_drc_provenance_manifest(
                run_id="r1",
                board_id="b",
                baseline_record=_rec(routed, ref, b_drc, relaxed_sha),
                after_record=_rec(routed, ref, a_drc, relaxed_sha),
                manifest_dir=d,
            )
            ok_swap, errs_swap, _ = cli.validate_drc_provenance_manifest(
                prov_swap,
                routed_pcb=routed,
                routed_pcb_sha=cli.sha256_file(routed),
                unrouted_pcb=routed,
                unrouted_pcb_sha=cli.sha256_file(routed),
                baseline_drc_sha=cli.sha256_file(b_drc),
                after_drc_sha=cli.sha256_file(a_drc),
                manifest_dir=d,
                expected_board_id="b",
            )
            self.assertFalse(ok_swap)
            self.assertTrue(any("refilled_dru_input_mismatch" in e for e in errs_swap))

    def test_defect5_and_6_p9_error_status_cv_none_and_invalid_speed_grade(self) -> None:
        sch = {"design_analysis": {"differential_pairs": [{"positive": "USB_DP", "negative": "USB_DM", "type": "USB", "speed_grade": "INVALID_SPEED"}]}}
        pcb = {"net_lengths": [{"net": "USB_DP", "total_length_mm": 18.5}, {"net": "USB_DM", "total_length_mm": 10.0}], "setup": {"stackup": [{"epsilon_r": 4.5}], "stackup_source": "explicit"}}
        cv = {
            "diff_pair_routing": [{"positive": "USB_DP", "negative": "USB_DM", "status": "error", "delta_mm": 8.5}],
            "decoupling_placement": [{"ic": "U1", "status": "error", "message": "Cap far"}],
        }
        findings = p9._collect_kh_findings(pcb_json=pcb, sch_json=sch, emc_json=None, cross_json=None, cv_json=cv)
        by_id = {f["rule_id"]: f for f in findings}
        self.assertIn("CV-DP-001", by_id)
        self.assertIn("CV-DEC-001", by_id)
        self.assertIn("P9-DP-SKEW", by_id)
        self.assertEqual(by_id["CV-DP-001"]["status_tier"], "UNKNOWN")
        self.assertEqual(by_id["P9-DP-SKEW"]["status_tier"], "UNKNOWN")
        self.assertEqual(by_id["CV-DEC-001"]["status_tier"], "DIAGNOSTIC_MODEL_PROXY")

        findings_no_cv = p9._collect_kh_findings(pcb_json=pcb, sch_json=sch, emc_json=None, cross_json=None, cv_json=None)
        self.assertTrue(any(f["rule_id"] == "P9-DP-SKEW" and f["status_tier"] == "UNKNOWN" for f in findings_no_cv))

    def test_defect7_and_8_thermal_ctx_override_and_case1_validation(self) -> None:
        for bad in (0, 5, True, float("nan"), None, 2.5):
            with self.assertRaises(p10.UnsupportedHardConstraintError):
                p10.compile_router_hard_constraints({
                    "hard": [{
                        "tier": "HARD",
                        "constraint_type": "board_thermal_spokes_min",
                        "parameters": {"min_resolved_spokes": bad},
                    }]
                })
        ok_c1 = p10.compile_router_hard_constraints({
            "hard": [{
                "tier": "HARD",
                "constraint_type": "board_thermal_spokes_min",
                "parameters": {"min_resolved_spokes": 4},
            }]
        })
        self.assertEqual(ok_c1["min_resolved_spokes"], 4)

        with tempfile.TemporaryDirectory(prefix="r4_s1_d7_") as td:
            d = pathlib.Path(td)
            pcb_f = d / "two_spoke.kicad_pcb"
            pro_f = d / "two_spoke.kicad_pro"
            pcb_f.write_text(
                """(kicad_pcb (version 20240108) (generator "test")
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (net 0 "") (net 1 "GND") (net 2 "SIG")
  (gr_rect (start 0 0) (end 20 20) (stroke (width 0.1)) (layer "Edge.Cuts"))
  (footprint "Test:PTH" (layer "F.Cu") (at 10 10)
    (property "Reference" "J1")
    (pad "1" thru_hole circle (at 0 0) (size 1.6 1.6) (drill 0.9) (layers "*.Cu" "*.Mask") (net 1 "GND"))
  )
  (footprint "Test:PTH2" (layer "F.Cu") (at 16 10)
    (property "Reference" "J2")
    (pad "1" thru_hole circle (at 0 0) (size 1.6 1.6) (drill 0.9) (layers "*.Cu" "*.Mask") (net 1 "GND"))
  )
  (segment (start 9.0 8.95) (end 11.0 8.95) (width 0.25) (layer "B.Cu") (net 2))
  (segment (start 9.0 11.05) (end 11.0 11.05) (width 0.25) (layer "B.Cu") (net 2))
  (zone (net 1) (net_name "GND") (layer "B.Cu") (hatch edge 0.5)
    (connect_pads (clearance 0.25))
    (min_thickness 0.2)
    (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))
    (polygon (pts (xy 1 1) (xy 19 1) (xy 19 19) (xy 1 19)))
  )
)
""",
                encoding="utf-8",
            )
            pro_f.write_text(json.dumps({"board": {"design_settings": {"rules": {"min_resolved_spokes": 4}}}}), encoding="utf-8")
            board = p10.load_kicad_board("two_spoke", str(pcb_f), str(pro_f))
            v_direct = p10.check_starved_thermals(board)
            self.assertGreaterEqual(v_direct["py_starved_thermal"], 1)
            self.assertEqual(v_direct["py_starved_thermal_details"][0]["min_spokes"], 4)
            ctx2 = p10.build_thermal_guard_context(board, min_resolved_spokes=2)
            v_override = p10.check_starved_thermals(board, ctx=ctx2, min_resolved_spokes=4)
            self.assertGreaterEqual(v_override["py_starved_thermal"], 1)
            self.assertEqual(v_override["py_starved_thermal_details"][0]["min_spokes"], 4)

