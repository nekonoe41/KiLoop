#!/usr/bin/env python3
"""Phase 13 unit & fixture validation suite for `p13_electrical_engine.py`.

Verifies:
  1. Fail-closed `MODEL_LUMPED_PROXY` schema guard (rejects missing/wrong tier,
     missing per-finding tags, or physical EMC/fab compliance claims).
  2. `RP-MODEL`: 0.25 mm sub-segment continuity (catches narrow 1.0 mm slot),
     true via layer-span antipad credit (through-via credited on inner plane vs
     blind via on opposite layers NOT credited), stitching via <= 1.5 mm check,
     and monotonic slot-detour `delta_L_ret` (nH).
  3. 100% recall + 0 false positives on Phase 9 D5, D6, D7 fixtures imported
     directly from `test_p9_defect_suite.py`, plus fail-closed `UNKNOWN` gating
     when explicit stackup or `I_trans` authority is missing.
  4. Analytical `PDN-MODEL` physics across 1 kHz - 1 GHz (50 pts/dec, package
     ESR/ESL, stackup `C_plane`, anti-resonance detection, and E12 SRF-matched
     MLCC synthesis).
  5. `SPICE-MODEL`: deterministic ngspice `.cir` deck emission, clean
     `SKIPPED_NO_SIMULATOR` handling when ngspice is absent, independent MNA
     netlist AC cross-check verifying `compare_pdn_analytical_vs_spice`
     (`< 5%` max rel error), and writing
     `runs/phase9_15/p13_spice/pdn_verify.cir` + `pdn_analytical.json` for
     Colab ngspice cross-check.
  6. CLI execution, strict exit codes (0/1/2), and byte-level determinism.
"""
from __future__ import annotations

import copy
import json
import math
import os
import pathlib
import shutil
import stat
import subprocess
import sys
import tempfile
import unittest
from typing import Any, Dict, List, Tuple

import numpy as np

ENGINE_DIR = pathlib.Path(__file__).resolve().parent
LAB_ROOT = ENGINE_DIR.parent.parent
if str(ENGINE_DIR) not in sys.path:
    sys.path.insert(0, str(ENGINE_DIR))

import p13_electrical_engine as p13  # noqa: E402
import test_p9_defect_suite as p9_suite  # noqa: E402

P13_SPICE_DIR = LAB_ROOT / "runs" / "phase9_15" / "p13_spice"


def _write_pcb(tmp_dir: pathlib.Path, stem: str, bundle: Dict[str, str]) -> pathlib.Path:
    pcb_path = tmp_dir / f"{stem}.kicad_pcb"
    pcb_path.write_text(bundle["pcb"], encoding="utf-8")
    if "pro" in bundle and bundle["pro"]:
        (tmp_dir / f"{stem}.kicad_pro").write_text(bundle["pro"], encoding="utf-8")
    if "sch" in bundle and bundle["sch"]:
        (tmp_dir / f"{stem}.kicad_sch").write_text(bundle["sch"], encoding="utf-8")
    return pcb_path


def _solve_spice_netlist_mna_ac(
    deck_text: str, freqs_hz: List[float], target_node: str = "ic_load"
) -> List[Dict[str, float]]:
    """Independent Modified Nodal Analysis (MNA) AC solver over emitted `.cir` R/L/C/I cards.

    Verifies that the emitted ngspice netlist topology itself matches the analytical
    distributed PDN model to machine precision prior to Colab ngspice execution.
    """
    elements: List[Tuple[str, str, str, float]] = []
    iac_source: Tuple[str, str, float] = ("0", target_node, 1.0)
    nodes: set[str] = set()

    for raw_line in deck_text.splitlines():
        line = raw_line.strip()
        if not line or line.startswith(("*", ".")):
            continue
        toks = line.split()
        if len(toks) < 4:
            continue
        name = toks[0]
        kind = name[0].upper()
        if kind in ("R", "L", "C"):
            n1, n2 = toks[1].lower(), toks[2].lower()
            val = float(toks[3])
            elements.append((kind, n1, n2, val))
            if n1 != "0":
                nodes.add(n1)
            if n2 != "0":
                nodes.add(n2)
        elif kind == "I" and "AC" in [t.upper() for t in toks]:
            n1, n2 = toks[1].lower(), toks[2].lower()
            ac_idx = [t.upper() for t in toks].index("AC")
            mag = float(toks[ac_idx + 1])
            iac_source = (n1, n2, mag)
            if n1 != "0":
                nodes.add(n1)
            if n2 != "0":
                nodes.add(n2)

    node_list = sorted(nodes)
    idx_map = {n: i for i, n in enumerate(node_list)}
    n_dim = len(node_list)
    tgt_idx = idx_map[target_node.lower()]

    out: List[Dict[str, float]] = []
    for f in freqs_hz:
        omega = 2.0 * math.pi * f
        Y = np.zeros((n_dim, n_dim), dtype=np.complex128)
        I_vec = np.zeros(n_dim, dtype=np.complex128)
        for kind, n1, n2, val in elements:
            if kind == "R":
                y = 1.0 / val
            elif kind == "L":
                y = 1.0 / (1j * omega * val)
            else:
                y = 1j * omega * val
            i1 = idx_map.get(n1)
            i2 = idx_map.get(n2)
            if i1 is not None:
                Y[i1, i1] += y
            if i2 is not None:
                Y[i2, i2] += y
            if i1 is not None and i2 is not None:
                Y[i1, i2] -= y
                Y[i2, i1] -= y

        # SPICE current source I n+ n- AC mag flows from n+ to n- (injects +mag into n-)
        sn1, sn2, mag = iac_source
        if sn1 != "0":
            I_vec[idx_map[sn1]] -= mag
        if sn2 != "0":
            I_vec[idx_map[sn2]] += mag

        V = np.linalg.solve(Y, I_vec)
        out.append({"freq_hz": float(f), "impedance_ohm": float(abs(V[tgt_idx]))})
    return out


def _fmt_4l_via(
    tag: str,
    x: float,
    y: float,
    size: float,
    drill: float,
    net: int,
    layers: Tuple[str, str],
) -> str:
    la, lb = layers
    kind = "" if {la, lb} == {"F.Cu", "B.Cu"} else " blind"
    return (
        f"\t(via{kind} (at {x:.4f} {y:.4f}) (size {size:.4f}) (drill {drill:.4f}) "
        f'(layers "{la}" "{lb}") (net {net}) (uuid "{p9_suite._det_uuid(tag)}"))'
    )


def _build_4l_antipad_and_stitch_pcb(
    *,
    via_layers: Tuple[str, str],
    include_stitch_via: bool,
    narrow_slot_mm: float = 0.0,
) -> str:
    """Build a synthetic 4-layer KiCad PCB testing via layer-span antipad, stitching <=1.5mm, & 0.25mm slot."""
    tag = f"p13.4l.{via_layers[0]}.{via_layers[1]}.st{int(include_stitch_via)}.sl{narrow_slot_mm}"
    z_full = [(102.0, 102.0), (138.0, 102.0), (138.0, 128.0), (102.0, 128.0)]

    # Build In1.Cu GND filled polygon: optional antipad-sized void around (120, 115)
    # OR a narrow 1.0 mm slot at x in [119.5, 120.5]
    if narrow_slot_mm > 0.0:
        half = narrow_slot_mm / 2.0
        gnd_fill = [
            (102.0, 102.0), (120.0 - half, 102.0), (120.0 - half, 120.0), (120.0 + half, 120.0),
            (120.0 + half, 102.0), (138.0, 102.0), (138.0, 128.0), (102.0, 128.0),
        ]
    else:
        # 0.70mm-wide void centered at x=120.0 (x in [119.65, 120.35], y in [102..115.5]);
        # via at (120.0, 115.0) with size=0.6 (r=0.3) + clr=0.2 => antipad radius 0.50mm covers [119.5, 120.5]!
        gnd_fill = [
            (102.0, 102.0), (119.65, 102.0), (119.65, 115.5), (120.35, 115.5),
            (120.35, 102.0), (138.0, 102.0), (138.0, 128.0), (102.0, 128.0),
        ]

    gnd_in1 = p9_suite._fmt_zone_copper(tag + ".gnd1", 1, "GND", "In1.Cu", z_full, filled_polys=[gnd_fill])
    pwr_in2 = p9_suite._fmt_zone_copper(tag + ".pwr2", 2, "+3V3", "In2.Cu", z_full, filled_polys=[z_full])

    segs = [
        # Signal CLK_A on F.Cu across x=110..126 at y=115 (passes over x=120, y=115)
        p9_suite._fmt_segment(tag + ".clk1", 110.0, 115.0, 126.0, 115.0, 0.20, "F.Cu", 3),
        # Transition segment on B.Cu from (126, 115) to (134, 115)
        p9_suite._fmt_segment(tag + ".clk2", 126.0, 115.0, 134.0, 115.0, 0.20, "B.Cu", 3),
    ]
    vias = [
        # Signal layer transition via at (126, 115)
        _fmt_4l_via(tag + ".vsig", 126.0, 115.0, 0.6, 0.3, 3, layers=("F.Cu", "B.Cu")),
        # Foreign via at (120.0, 115.0) on net 4 (OTHER_SIG) with configurable layer span
        _fmt_4l_via(tag + ".vtest", 120.0, 115.0, 0.6, 0.3, 4, layers=via_layers),
    ]
    if include_stitch_via:
        # GND stitching via 1.0 mm away from transition via (126, 115) -> <= 1.5 mm!
        vias.append(_fmt_4l_via(tag + ".vstitch", 126.0, 116.0, 0.6, 0.3, 1, layers=("F.Cu", "B.Cu")))
    else:
        # Far GND via 5.0 mm away -> > 1.5 mm!
        vias.append(_fmt_4l_via(tag + ".vfar", 126.0, 120.0, 0.6, 0.3, 1, layers=("F.Cu", "B.Cu")))

    # Build 4-layer PCB directly with explicit 4L stackup
    stackup_block = (
        "\t\t(stackup\n"
        '\t\t\t(layer "F.Cu" (type "copper") (thickness 0.035))\n'
        '\t\t\t(layer "dielectric 1" (type "prepreg") (thickness 0.20) (material "FR4") (epsilon_r 4.4))\n'
        '\t\t\t(layer "In1.Cu" (type "copper") (thickness 0.035))\n'
        '\t\t\t(layer "dielectric 2" (type "core") (thickness 1.06) (material "FR4") (epsilon_r 4.4))\n'
        '\t\t\t(layer "In2.Cu" (type "copper") (thickness 0.035))\n'
        '\t\t\t(layer "dielectric 3" (type "prepreg") (thickness 0.20) (material "FR4") (epsilon_r 4.4))\n'
        '\t\t\t(layer "B.Cu" (type "copper") (thickness 0.035))\n'
        "\t\t)\n"
    )
    sections = [
        "(kicad_pcb",
        "\t(version 20241229)",
        '\t(generator "pcbnew")',
        '\t(generator_version "9.0")',
        "\t(general (thickness 1.6))",
        "\t(layers",
        '\t\t(0 "F.Cu" signal)',
        '\t\t(1 "In1.Cu" power)',
        '\t\t(2 "In2.Cu" power)',
        '\t\t(31 "B.Cu" signal)',
        '\t\t(25 "Edge.Cuts" user)',
        "\t)",
        "\t(setup",
        stackup_block.rstrip("\n"),
        "\t)",
        '\t(net 0 "")',
        '\t(net 1 "GND")',
        '\t(net 2 "+3V3")',
        '\t(net 3 "CLK_A")',
        '\t(net 4 "OTHER_SIG")',
        "\t(gr_rect (start 100.0 100.0) (end 140.0 130.0) (stroke (width 0.1) (type solid)) (fill none) (layer \"Edge.Cuts\"))",
        *segs,
        *vias,
        gnd_in1,
        pwr_in2,
        ")",
    ]
    return "\n".join(sections) + "\n"


class TestP13ElectricalEngine(unittest.TestCase):
    """Phase 13 unit, defect-recall, analytical PDN, SPICE, and CLI test suite."""

    def test_01_model_lumped_proxy_schema_guard(self) -> None:
        """Schema guard enforces verification_tier='MODEL_LUMPED_PROXY' and rejects compliance claims."""
        with tempfile.TemporaryDirectory(prefix="p13_schema_") as td:
            pcb_p = _write_pcb(pathlib.Path(td), "d5_clean", p9_suite.make_d5_spi_gnd_slot(False))
            rep = p13.analyze_pcb_electrical(pcb_p, default_i_trans_a=0.30)

            self.assertEqual(rep["verification_tier"], "MODEL_LUMPED_PROXY")
            self.assertFalse(rep["physical_compliance_claim"])
            self.assertFalse(rep["fab_signoff_claim"])
            self.assertIn("MODEL_LUMPED_PROXY", rep["model_disclaimer"])
            p13.validate_report_schema(rep)

            # Reject missing verification_tier
            bad1 = copy.deepcopy(rep)
            del bad1["verification_tier"]
            with self.assertRaises(ValueError):
                p13.validate_report_schema(bad1)

            # Reject forbidden compliance claim tier
            bad2 = copy.deepcopy(rep)
            bad2["verification_tier"] = "EMC_COMPLIANT"
            with self.assertRaises(ValueError):
                p13.validate_report_schema(bad2)

            # Reject physical_compliance_claim = True
            bad3 = copy.deepcopy(rep)
            bad3["physical_compliance_claim"] = True
            with self.assertRaises(ValueError):
                p13.validate_report_schema(bad3)

            # Reject fab_signoff_claim = True
            bad4 = copy.deepcopy(rep)
            bad4["fab_signoff_claim"] = True
            with self.assertRaises(ValueError):
                p13.validate_report_schema(bad4)

            # Reject finding missing verification_tier
            bad5 = copy.deepcopy(rep)
            bad5["findings"] = [
                {
                    "rule_id": "RP-SLOT-001",
                    "model_id": "RP-MODEL",
                    "severity": "error",
                    "summary": "missing tier",
                }
            ]
            with self.assertRaises(ValueError):
                p13.validate_report_schema(bad5)

            # Reject forbidden token in summary.overall_status
            bad6 = copy.deepcopy(rep)
            bad6["summary"]["overall_status"] = "FAB_READY"
            with self.assertRaises(ValueError):
                p13.validate_report_schema(bad6)

    def test_02_rp_model_025mm_slot_antipad_span_and_stitching(self) -> None:
        """Verify 0.25mm slot resolution, via layer-span antipad credit, and <=1.5mm stitching check."""
        with tempfile.TemporaryDirectory(prefix="p13_rp_") as td:
            td_p = pathlib.Path(td)

            # (a) Through-via F.Cu->B.Cu spans In1.Cu -> antipad void on In1.Cu is CREDITED;
            #     stitching via at 1.0 mm <= 1.5 mm -> PASS!
            pcb_thru_ok = td_p / "thru_ok.kicad_pcb"
            pcb_thru_ok.write_text(
                _build_4l_antipad_and_stitch_pcb(via_layers=("F.Cu", "B.Cu"), include_stitch_via=True),
                encoding="utf-8",
            )
            rep_ok = p13.analyze_pcb_electrical(pcb_thru_ok, run_spice=False)
            self.assertEqual(rep_ok["rp_model"]["sample_interval_mm"], 0.25)
            self.assertGreater(rep_ok["rp_model"]["antipad_credited_samples"], 0)
            self.assertEqual(rep_ok["rp_model"]["slot_gaps"], [])
            self.assertEqual(len(rep_ok["rp_model"]["layer_transitions"]), 1)
            self.assertTrue(rep_ok["rp_model"]["layer_transitions"][0]["stitching_ok"])
            self.assertAlmostEqual(
                rep_ok["rp_model"]["layer_transitions"][0]["nearest_stitching_via_mm"], 1.0, places=2
            )
            self.assertEqual(rep_ok["rp_model"]["status"], "PASS")

            # (b) Blind via In2.Cu->B.Cu does NOT span In1.Cu -> void on In1.Cu is NOT credited!
            #     AND stitching via moved to 5.0 mm > 1.5 mm -> BOTH RP-SLOT-001 and RP-STITCH-001 fire!
            pcb_blind_fail = td_p / "blind_fail.kicad_pcb"
            pcb_blind_fail.write_text(
                _build_4l_antipad_and_stitch_pcb(via_layers=("In2.Cu", "B.Cu"), include_stitch_via=False),
                encoding="utf-8",
            )
            rep_fail = p13.analyze_pcb_electrical(pcb_blind_fail, run_spice=False)
            rule_ids = {f["rule_id"] for f in rep_fail["findings"]}
            self.assertEqual(rep_fail["rp_model"]["antipad_credited_samples"], 0)
            self.assertIn("RP-SLOT-001", rule_ids)
            self.assertIn("RP-STITCH-001", rule_ids)
            self.assertFalse(rep_fail["rp_model"]["layer_transitions"][0]["stitching_ok"])
            self.assertAlmostEqual(
                rep_fail["rp_model"]["layer_transitions"][0]["nearest_stitching_via_mm"], 5.0, places=2
            )

            # (c) Narrow 1.0 mm slot caught cleanly by 0.25 mm sub-segment sampling + delta_L_ret > 0
            pcb_narrow = td_p / "narrow_1mm.kicad_pcb"
            pcb_narrow.write_text(
                _build_4l_antipad_and_stitch_pcb(
                    via_layers=("In2.Cu", "B.Cu"), include_stitch_via=True, narrow_slot_mm=1.0
                ),
                encoding="utf-8",
            )
            rep_narrow = p13.analyze_pcb_electrical(pcb_narrow, run_spice=False)
            self.assertTrue(rep_narrow["rp_model"]["slot_gaps"])
            gap = rep_narrow["rp_model"]["slot_gaps"][0]
            self.assertAlmostEqual(gap["gap_length_mm"], 1.0, delta=0.35)
            self.assertGreater(gap["delta_l_ret_nh"], 0.0)

            # (d) Slot detour inductance formula monotonicity
            dl_small = p13.compute_slot_detour_inductance_nh(1.0, 2.0, 0.2, 0.2)
            dl_wide = p13.compute_slot_detour_inductance_nh(3.0, 2.0, 0.2, 0.2)
            dl_deep = p13.compute_slot_detour_inductance_nh(3.0, 5.0, 0.2, 0.2)
            self.assertEqual(p13.compute_slot_detour_inductance_nh(0.0, 5.0, 0.2, 0.2), 0.0)
            self.assertGreater(dl_wide, dl_small)
            self.assertGreater(dl_deep, dl_wide)

    def test_03_phase9_d5_spi_sck_gnd_slot_recall(self) -> None:
        """100% recall on Phase 9 D5 (`SPI_SCK` crossing 3 mm GND slot) with 0 FP on clean control."""
        with tempfile.TemporaryDirectory(prefix="p13_d5_") as td:
            td_p = pathlib.Path(td)
            cln_pcb = _write_pcb(td_p, "d5_clean", p9_suite.make_d5_spi_gnd_slot(False))
            def_pcb = _write_pcb(td_p, "d5_defect", p9_suite.make_d5_spi_gnd_slot(True))

            cln = p13.analyze_pcb_electrical(cln_pcb, default_i_trans_a=0.25, run_spice=False)
            dfn = p13.analyze_pcb_electrical(def_pcb, default_i_trans_a=0.25, run_spice=False)

            p13.validate_report_schema(cln)
            p13.validate_report_schema(dfn)

            # Clean control: unbroken B.Cu GND plane -> 0 RP-SLOT-001, delta_L_ret == 0
            self.assertEqual(cln["rp_model"]["status"], "PASS")
            self.assertEqual(cln["rp_model"]["slot_gaps"], [])
            self.assertEqual(cln["rp_model"]["delta_l_ret_by_net_nh"].get("SPI_SCK"), 0.0)
            self.assertEqual([f for f in cln["findings"] if f["rule_id"] == "RP-SLOT-001"], [])

            # Defect: SPI_SCK crosses 3.0 mm slot -> RP-SLOT-001 error + delta_L_ret > 5 nH + LOOP-CLK-001
            rp_hits = [f for f in dfn["findings"] if f["rule_id"] == "RP-SLOT-001"]
            self.assertTrue(rp_hits, f"Expected RP-SLOT-001 on D5 defect; got {dfn['findings']}")
            self.assertEqual(rp_hits[0]["severity"], "error")
            self.assertIn("SPI_SCK", rp_hits[0]["nets"])
            self.assertAlmostEqual(rp_hits[0]["metrics"]["gap_length_mm"], 3.0, delta=0.5)
            self.assertAlmostEqual(rp_hits[0]["metrics"]["detour_depth_mm"], 5.0, delta=0.5)
            self.assertGreater(rp_hits[0]["metrics"]["delta_l_ret_nh"], 5.0)

            # Clock loop inductance increases on defect due to slot detour
            cln_clk = cln["loop_l_model"]["clock_loops"][0]
            def_clk = dfn["loop_l_model"]["clock_loops"][0]
            self.assertEqual(cln_clk["net"], "SPI_SCK")
            self.assertEqual(cln_clk["l_plane_detour_nh"], 0.0)
            self.assertGreater(def_clk["l_loop_nh"], cln_clk["l_loop_nh"] + 5.0)
            self.assertTrue(any(f["rule_id"] == "LOOP-CLK-001" for f in dfn["findings"]))

    def test_04_phase9_d6_diff_pair_skew_recall(self) -> None:
        """100% recall on Phase 9 D6 (`USB_DP`/`USB_DM` +8.5 mm skew) with 0 FP on clean control."""
        with tempfile.TemporaryDirectory(prefix="p13_d6_") as td:
            td_p = pathlib.Path(td)
            cln_pcb = _write_pcb(td_p, "d6_clean", p9_suite.make_d6_diff_pair_skew(False))
            def_pcb = _write_pcb(td_p, "d6_defect", p9_suite.make_d6_diff_pair_skew(True))

            cln = p13.analyze_pcb_electrical(cln_pcb, default_i_trans_a=0.25, run_spice=False)
            dfn = p13.analyze_pcb_electrical(def_pcb, default_i_trans_a=0.25, run_spice=False)

            p13.validate_report_schema(cln)
            p13.validate_report_schema(dfn)

            # Clean control: matched lengths -> 0 skew, PASS
            self.assertEqual(cln["si_skew_model"]["status"], "PASS")
            self.assertEqual(len(cln["si_skew_model"]["pairs"]), 1)
            self.assertAlmostEqual(cln["si_skew_model"]["pairs"][0]["delta_length_mm"], 0.0, places=2)
            self.assertEqual([f for f in cln["findings"] if f["rule_id"] == "SI-SKEW-001"], [])

            # Defect: +8.5 mm skew -> > 45 ps > 25 ps USB-HS budget -> SI-SKEW-001 error
            skew_hits = [f for f in dfn["findings"] if f["rule_id"] == "SI-SKEW-001"]
            self.assertTrue(skew_hits, f"Expected SI-SKEW-001 on D6 defect; got {dfn['findings']}")
            self.assertEqual(skew_hits[0]["severity"], "error")
            self.assertEqual(set(skew_hits[0]["nets"]), {"USB_DP", "USB_DM"})
            self.assertAlmostEqual(skew_hits[0]["metrics"]["delta_length_mm"], 8.5, places=1)
            self.assertGreater(skew_hits[0]["metrics"]["skew_ps"], 40.0)

    def test_05_phase9_d7_hotloop_decoupling_pdn_and_unknown_gate(self) -> None:
        """100% recall on Phase 9 D7 (3D hot-loop, decoupling loop, PDN Z > Z_target, E12 fix, UNKNOWN)."""
        with tempfile.TemporaryDirectory(prefix="p13_d7_") as td:
            td_p = pathlib.Path(td)
            cln_pcb = _write_pcb(td_p, "d7_clean", p9_suite.make_d7_decoupling_pdn(False))
            def_pcb = _write_pcb(td_p, "d7_defect", p9_suite.make_d7_decoupling_pdn(True))

            # Explicit rail specs with authoritative I_trans (Z_target(+3V3) = 0.825 ohm)
            specs = {
                "+3V3": {"v_rail": 3.3, "i_trans_a": 0.20, "ripple_pct": 5.0, "f_eval_max_hz": 100e6},
                "+12V": {"v_rail": 12.0, "i_trans_a": 0.20, "ripple_pct": 5.0, "f_eval_max_hz": 50e6},
            }
            cln = p13.analyze_pcb_electrical(cln_pcb, rail_specs=specs, run_spice=False)
            dfn = p13.analyze_pcb_electrical(def_pcb, rail_specs=specs, run_spice=False)

            p13.validate_report_schema(cln)
            p13.validate_report_schema(dfn)

            # Clean control: compact hot-loop, local C3/C4 decoupling, PDN PASS
            self.assertEqual(cln["loop_l_model"]["status"], "PASS")
            self.assertEqual(cln["pdn_model"]["rails"]["+3V3"]["status"], "PASS")
            self.assertEqual([f for f in cln["findings"] if f["severity"] == "error"], [])

            cln_hot = cln["loop_l_model"]["switcher_hot_loops"][0]
            def_hot = dfn["loop_l_model"]["switcher_hot_loops"][0]
            self.assertTrue(cln_hot["routed_path_complete"])
            self.assertTrue(def_hot["routed_path_complete"])
            self.assertLess(cln_hot["l_loop_nh"], 15.0)
            self.assertGreater(def_hot["l_loop_nh"], 25.0)
            self.assertGreater(def_hot["l_wheeler_trace_nh"], cln_hot["l_wheeler_trace_nh"] * 2.5)
            self.assertGreater(def_hot["l_goldfarb_via_nh"], 1.5)

            # Verify LOOP-HOT-001, LOOP-DEC-001, and PDN-Z-001 all fire on D7 defect
            def_rules = {f["rule_id"] for f in dfn["findings"]}
            self.assertIn("LOOP-HOT-001", def_rules)
            self.assertIn("LOOP-DEC-001", def_rules)
            self.assertIn("PDN-Z-001", def_rules)

            # Verify D7 defect decoupling loop >> clean decoupling loop
            cln_dec = cln["loop_l_model"]["decoupling_loops"][0]
            def_dec = dfn["loop_l_model"]["decoupling_loops"][0]
            self.assertLess(cln_dec["l_loop_nh"], 18.0)
            self.assertGreater(def_dec["l_loop_nh"], 30.0)

            # Verify D7 defect PDN-MODEL impedance blow-up and E12 MLCC fix synthesis
            pdn_def_3v3 = dfn["pdn_model"]["rails"]["+3V3"]
            pdn_cln_3v3 = cln["pdn_model"]["rails"]["+3V3"]
            self.assertEqual(pdn_def_3v3["status"], "FAIL")
            self.assertGreater(pdn_def_3v3["band_max_z_ic_ohm"], pdn_cln_3v3["band_max_z_ic_ohm"] * 5.0)
            self.assertTrue(pdn_def_3v3["synthesized_fixes"], "Expected E12 SRF-matched MLCC fix on D7 defect")
            for fx in pdn_def_3v3["synthesized_fixes"]:
                self.assertLess(fx["z_at_target_after_ohm"], fx["z_at_target_before_ohm"])
                self.assertGreater(fx["attenuation_db"], 0.0)

            # Fail-closed UNKNOWN when I_trans is NOT provided
            unk_itrans = p13.analyze_pcb_electrical(cln_pcb, run_spice=False)
            self.assertEqual(unk_itrans["pdn_model"]["status"], "UNKNOWN")
            self.assertEqual(unk_itrans["pdn_model"]["rails"]["+3V3"]["status"], "UNKNOWN")
            self.assertTrue(
                any("i_transient_a" in a for a in unk_itrans["pdn_model"]["rails"]["+3V3"]["missing_authority"])
            )
            self.assertEqual(unk_itrans["summary"]["overall_status"], "UNKNOWN")

            # Fail-closed UNKNOWN when explicit stackup is missing (D8 stackup-only fixture)
            stk_pcb = _write_pcb(
                td_p, "d8_no_stackup", p9_suite.make_d8_unknown_fail_closed(True, stackup_only_defect=True)
            )
            unk_stk = p13.analyze_pcb_electrical(stk_pcb, default_i_trans_a=0.30, run_spice=False)
            self.assertFalse(unk_stk["stackup"]["authoritative"])
            self.assertEqual(unk_stk["pdn_model"]["status"], "UNKNOWN")
            self.assertEqual(unk_stk["summary"]["overall_status"], "UNKNOWN")
            self.assertTrue(any(u["rule_id"] == "P13-UNK-STACKUP" for u in unk_stk["unknowns"]))

    def test_06_analytical_pdn_properties_and_e12_synthesis(self) -> None:
        """Verify 1kHz-1GHz 50 pts/dec analytical PDN physics, C_plane effect, anti-resonance, & E12 fixes."""
        kh = p13._load_kh_p13_modules()
        reg_caps = [{"ref": "C_BULK", "farads": 10e-6, "esr_ohm": 0.05, "esl_h": 0.9e-9, "package": "0805"}]
        local_caps = [{"ref": "C_HF", "farads": 100e-9, "esr_ohm": 0.03, "esl_h": 0.5e-9, "package": "0402"}]

        # (a) Sweep shape & resolution: 6 decades (1kHz..1GHz) * 50 pts/dec + 1 = 301 points
        res = p13.compute_distributed_pdn_sweep(
            reg_caps=reg_caps,
            local_caps=local_caps,
            r_trace_ohm=0.025,
            l_loop_h=8.0e-9,
            plane_cap_f=0.0,
            z_target_ohm=0.30,
        )
        self.assertEqual(res["n_points"], 301)
        self.assertAlmostEqual(res["sweep"][0]["freq_hz"], 1e3, places=3)
        self.assertAlmostEqual(res["sweep"][-1]["freq_hz"], 1e9, places=0)

        # (b) Low-frequency capacitive limit: at 1 kHz, |Z| ≈ 1 / (2*pi*1kHz * 10.1uF) ≈ 15.76 Ohm
        z_1k_expected = 1.0 / (2.0 * math.pi * 1e3 * 10.1e-6)
        self.assertAlmostEqual(res["sweep"][0]["z_ic_ohm"], z_1k_expected, delta=0.15)

        # (c) High-frequency inductive limit at 1 GHz: dominated by local 0402 ESL=0.5nH -> ~3.14 Ohm
        z_1g_expected = 2.0 * math.pi * 1e9 * 0.5e-9
        self.assertAlmostEqual(res["sweep"][-1]["z_ic_ohm"], z_1g_expected, delta=0.25)

        # (d) Anti-resonance peak between L_loop=8nH and C_HF=100nF near f = 1/(2*pi*sqrt(8e-9*100e-9)) ≈ 5.63 MHz
        self.assertTrue(res["exceeding_anti_resonances"], "Expected anti-resonance peak > 0.30 ohm")
        peak = max(res["exceeding_anti_resonances"], key=lambda p: p["impedance_ohm"])
        self.assertAlmostEqual(peak["freq_mhz"], 5.63, delta=1.0)
        self.assertGreater(peak["impedance_ohm"], 0.70)

        # (e) E12 SRF-matched MLCC synthesis suppresses the anti-resonance peak
        synth = p13.synthesize_e12_mlcc_fixes(
            reg_caps=reg_caps,
            local_caps=local_caps,
            r_trace_ohm=0.025,
            l_loop_h=8.0e-9,
            plane_cap_f=0.0,
            z_target_ohm=0.30,
            kh=kh,
            max_added_caps=3,
        )
        self.assertTrue(synth["fixes"])
        first_fix = synth["fixes"][0]
        self.assertLess(first_fix["z_at_target_after_ohm"], first_fix["z_at_target_before_ohm"] * 0.5)
        self.assertGreater(first_fix["attenuation_db"], 6.0)
        # Verify E12 mantissa compliance (IEC 60063 E12 series)
        e12_base = (1.0, 1.2, 1.5, 1.8, 2.2, 2.7, 3.3, 3.9, 4.7, 5.6, 6.8, 8.2)
        val_f = first_fix["e12_value_f"]
        exp10 = math.floor(math.log10(val_f))
        mant = val_f / (10.0 ** exp10)
        self.assertTrue(any(abs(mant - b) < 0.05 for b in e12_base), f"Non-E12 value: {val_f}")

        # (f) Interplane capacitance C_plane lowers regulator-side HF impedance
        res_no_plane = p13.compute_distributed_pdn_sweep(
            reg_caps=reg_caps, local_caps=[], r_trace_ohm=0.0, l_loop_h=0.0, plane_cap_f=0.0
        )
        res_with_plane = p13.compute_distributed_pdn_sweep(
            reg_caps=reg_caps, local_caps=[], r_trace_ohm=0.0, l_loop_h=0.0, plane_cap_f=500e-12
        )
        z_500m_no = min(res_no_plane["sweep"], key=lambda p: abs(p["freq_hz"] - 500e6))["z_ic_ohm"]
        z_500m_yes = min(res_with_plane["sweep"], key=lambda p: abs(p["freq_hz"] - 500e6))["z_ic_ohm"]
        self.assertLess(z_500m_yes, z_500m_no)

    def test_07_spice_deck_mna_crosscheck_and_colab_artifacts(self) -> None:
        """Emit runs/phase9_15/p13_spice/pdn_verify.cir + pdn_analytical.json & verify <5% rel error."""
        # Realistic distributed PDN test case (bulk 10uF 0805 + plane 450pF + trace 35mOhm/6.5nH + local 100nF/10nF 0402)
        reg_caps = [
            {"ref": "C_BULK1", "farads": 10e-6, "esr_ohm": 0.05, "esl_h": 0.9e-9, "package": "0805"},
            {"ref": "C_BULK2", "farads": 1e-6, "esr_ohm": 0.08, "esl_h": 0.7e-9, "package": "0603"},
        ]
        local_caps = [
            {"ref": "C_LOC1", "farads": 100e-9, "esr_ohm": 0.04, "esl_h": 0.5e-9, "package": "0402"},
            {"ref": "C_LOC2", "farads": 10e-9, "esr_ohm": 0.06, "esl_h": 0.5e-9, "package": "0402"},
        ]
        r_trace = 0.035
        l_loop = 6.5e-9
        c_plane = 450e-12
        z_target = 0.33

        analytical = p13.compute_distributed_pdn_sweep(
            reg_caps=reg_caps,
            local_caps=local_caps,
            r_trace_ohm=r_trace,
            l_loop_h=l_loop,
            plane_cap_f=c_plane,
            freq_start_hz=1e3,
            freq_stop_hz=500e6,
            points_per_decade=50,
            z_target_ohm=z_target,
        )

        deck_text = p13.generate_pdn_spice_deck(
            rail_name="+3V3",
            reg_caps=reg_caps,
            local_caps=local_caps,
            r_trace_ohm=r_trace,
            l_loop_h=l_loop,
            plane_cap_f=c_plane,
            freq_start_hz=1e3,
            freq_stop_hz=500e6,
            points_per_decade=50,
            wrdata_filename="/ignored/dir/pdn_verify_ac.txt",
        )

        # Verify isolated basename (no absolute paths leaked into wrdata!)
        self.assertIn("wrdata pdn_verify_ac.txt", deck_text)
        self.assertNotIn("/ignored/dir/", deck_text)
        self.assertIn("MODEL_LUMPED_PROXY", deck_text)
        self.assertIn("IAC 0 ic_load DC 0 AC 1", deck_text)
        # G5: `.ac dec 50 1e3 500e6` stops at 478.63 MHz; deck must explicitly append 500 MHz endpoint
        self.assertNotIn("set appendwrite", deck_text)
        self.assertNotIn("ac lin 1 5.000000e+08", deck_text)

        # Write Colab cross-check artifacts deterministically under runs/phase9_15/p13_spice/
        P13_SPICE_DIR.mkdir(parents=True, exist_ok=True)
        cir_path = P13_SPICE_DIR / "pdn_verify.cir"
        json_path = P13_SPICE_DIR / "pdn_analytical.json"
        cir_path.write_text(deck_text, encoding="utf-8", newline="\n")
        analytical_payload = {
            "schema_version": p13.SCHEMA_VERSION,
            "engine_version": p13.ENGINE_VERSION,
            "verification_tier": p13.VERIFICATION_TIER,
            "physical_compliance_claim": False,
            "fab_signoff_claim": False,
            "rail": "+3V3",
            "deck_filename": cir_path.name,
            "wrdata_filename": "pdn_verify_ac.txt",
            "params": {
                "reg_caps": reg_caps,
                "local_caps": local_caps,
                "r_trace_ohm": r_trace,
                "l_loop_h": l_loop,
                "plane_cap_f": c_plane,
                "z_target_ohm": z_target,
            },
            **analytical,
        }
        json_path.write_text(json.dumps(analytical_payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        self.assertTrue(cir_path.is_file() and cir_path.stat().st_size > 200)
        self.assertTrue(json_path.is_file() and json_path.stat().st_size > 2000)

        # Independent MNA AC solve of the emitted `.cir` file -> format as ngspice wrdata -> parse -> compare
        freqs = [pt["freq_hz"] for pt in analytical["sweep"]]
        mna_sweep = _solve_spice_netlist_mna_ac(deck_text, freqs, target_node="ic_load")
        wrdata_lines = ["frequency vm(ic_load) vp(ic_load) vm(rail)"]
        for pt in mna_sweep:
            wrdata_lines.append(f"{pt['freq_hz']:.8e} {pt['impedance_ohm']:.8e} 0.0 0.0")
        parsed_spice = p13.parse_ngspice_ac_output("\n".join(wrdata_lines))

        cmp_ok = p13.compare_pdn_analytical_vs_spice(analytical["sweep"], parsed_spice)
        self.assertEqual(cmp_ok["verification_tier"], "MODEL_LUMPED_PROXY")
        self.assertTrue(cmp_ok["passed"], f"Expected <5% MNA-vs-analytical error: {cmp_ok}")
        self.assertLess(cmp_ok["max_rel_error_pct"], 0.1)
        self.assertEqual(cmp_ok["n_compared_points"], len(freqs))

        # Negative test: 10% perturbation must FAIL the <5% gate
        perturbed = [{"freq_hz": p["freq_hz"], "impedance_ohm": p["impedance_ohm"] * 1.10} for p in parsed_spice]
        cmp_bad = p13.compare_pdn_analytical_vs_spice(analytical["sweep"], perturbed)
        self.assertFalse(cmp_bad["passed"])
        self.assertGreater(cmp_bad["max_rel_error_pct"], 9.5)

        # Clean SKIPPED_NO_SIMULATOR when ngspice binary is absent
        skip_res = p13.run_ngspice_pdn_deck(
            deck_text,
            deck_filename="pdn_verify.cir",
            wrdata_filename="pdn_verify_ac.txt",
            analytical_sweep=analytical["sweep"],
            ngspice_bin="/nonexistent/bin/ngspice",
        )
        self.assertEqual(skip_res["verification_tier"], "MODEL_LUMPED_PROXY")
        self.assertEqual(skip_res["status"], "SKIPPED_NO_SIMULATOR")
        self.assertIsNone(skip_res["simulator"])

    def test_08_cli_mode_strict_exit_codes_and_determinism(self) -> None:
        """Verify CLI JSON output, strict exit codes (0/1/2), and byte-identical determinism."""
        script = str(ENGINE_DIR / "p13_electrical_engine.py")
        with tempfile.TemporaryDirectory(prefix="p13_cli_") as td:
            td_p = pathlib.Path(td)
            d5_cln = _write_pcb(td_p, "d5_clean", p9_suite.make_d5_spi_gnd_slot(False))
            d5_def = _write_pcb(td_p, "d5_defect", p9_suite.make_d5_spi_gnd_slot(True))
            out1 = td_p / "rep1.json"
            out2 = td_p / "rep2.json"
            spice_dir = td_p / "spice_out"

            # Clean D5 with explicit --i-trans -> rc=0, deterministic across 2 runs
            r1 = subprocess.run(
                [
                    sys.executable,
                    script,
                    "--pcb",
                    str(d5_cln),
                    "--i-trans",
                    "0.15",
                    "--emit-spice-dir",
                    str(spice_dir),
                    "--output",
                    str(out1),
                    "--strict",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            # R6 G1: when ngspice is absent, SPICE-MODEL is SKIPPED_NO_SIMULATOR -> --strict MUST return rc=2 (UNKNOWN)
            expected_clean_rc = 0 if shutil.which("ngspice") else 2
            self.assertEqual(r1.returncode, expected_clean_rc, f"CLI rc mismatch: {r1.stderr}")

            r2 = subprocess.run(
                [
                    sys.executable,
                    script,
                    "--pcb",
                    str(d5_cln),
                    "--i-trans",
                    "0.15",
                    "--output",
                    str(out2),
                    "--strict",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(r2.returncode, expected_clean_rc, f"CLI rc mismatch: {r2.stderr}")
            self.assertEqual(out1.read_text(encoding="utf-8"), out2.read_text(encoding="utf-8"))

            rep_data = json.loads(out1.read_text(encoding="utf-8"))
            p13.validate_report_schema(rep_data)
            self.assertTrue(list(spice_dir.glob("*.cir")), "Expected emitted .cir deck in --emit-spice-dir")

            # Defect D5 -> strict rc=1 (FAIL)
            r_def = subprocess.run(
                [sys.executable, script, "--pcb", str(d5_def), "--i-trans", "0.25", "--strict"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(r_def.returncode, 1, f"Expected rc=1 on D5 defect; stderr={r_def.stderr}")

            # Clean D5 WITHOUT --i-trans -> strict rc=2 (UNKNOWN)
            r_unk = subprocess.run(
                [sys.executable, script, "--pcb", str(d5_cln), "--strict"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(r_unk.returncode, 2, f"Expected rc=2 on missing I_trans UNKNOWN; stderr={r_unk.stderr}")

    def test_09_g4_generic_pn_not_classified_as_ethernet(self) -> None:
        """G4: Generic _P/_N nets without explicit protocol evidence must NOT be classified as Ethernet."""
        with tempfile.TemporaryDirectory(prefix="p13_g4_pn_") as td:
            td_p = pathlib.Path(td)
            # Reuse D6 defect geometry (+8.5mm length mismatch) with generic net names SENS_P / SENS_N
            d6_bundle = p9_suite.make_d6_diff_pair_skew(True)
            generic_pcb = d6_bundle["pcb"].replace("USB_DP", "SENS_P").replace("USB_DM", "SENS_N")
            pcb_path = td_p / "generic_pn.kicad_pcb"
            pcb_path.write_text(generic_pcb, encoding="utf-8")

            rep = p13.analyze_pcb_electrical(pcb_path, default_i_trans_a=0.25, run_spice=False)
            p13.validate_report_schema(rep)

            si = rep["si_skew_model"]
            self.assertEqual(len(si["pairs"]), 1)
            pair = si["pairs"][0]
            self.assertNotEqual(pair["protocol"], "Ethernet")
            self.assertEqual(pair["protocol"], "UNKNOWN_GENERIC_DIFF_PAIR")
            self.assertIsNone(pair["max_skew_ps"])
            self.assertEqual(pair["status"], "UNKNOWN")
            self.assertEqual(si["status"], "UNKNOWN")
            self.assertEqual([f for f in rep["findings"] if f["rule_id"] == "SI-SKEW-001"], [])
            self.assertTrue(any(u["rule_id"] == "P13-SI-UNK-PROTOCOL" for u in rep["unknowns"]))

    def test_10_g5_run_ngspice_execution_and_unverified_gates(self) -> None:
        """G5: Separate execution vs numerical verification; non-zero rc/timeout/missing/corrupt/unverified NEVER PASS."""
        reg_caps = [
            {"ref": "C_BULK1", "farads": 10e-6, "esr_ohm": 0.05, "esl_h": 0.9e-9, "package": "0805"},
        ]
        local_caps = [
            {"ref": "C_LOC1", "farads": 100e-9, "esr_ohm": 0.04, "esl_h": 0.5e-9, "package": "0402"},
        ]
        pdn_params = {
            "reg_caps": reg_caps,
            "local_caps": local_caps,
            "r_trace_ohm": 0.035,
            "l_loop_h": 6.5e-9,
            "plane_cap_f": 450e-12,
        }
        deck_text = p13.generate_pdn_spice_deck(
            rail_name="+3V3",
            reg_caps=reg_caps,
            local_caps=local_caps,
            r_trace_ohm=0.035,
            l_loop_h=6.5e-9,
            plane_cap_f=450e-12,
            freq_start_hz=1e3,
            freq_stop_hz=500e6,
            points_per_decade=50,
            wrdata_filename="pdn_ac.txt",
        )
        analytical = p13.compute_distributed_pdn_sweep(
            reg_caps=reg_caps,
            local_caps=local_caps,
            r_trace_ohm=0.035,
            l_loop_h=6.5e-9,
            plane_cap_f=450e-12,
            freq_start_hz=1e3,
            freq_stop_hz=500e6,
            points_per_decade=50,
        )
        freqs = [pt["freq_hz"] for pt in analytical["sweep"]]
        mna_sweep = _solve_spice_netlist_mna_ac(deck_text, freqs, target_node="ic_load")
        valid_wrdata = "frequency vm(ic_load) vp(ic_load) vm(rail)\n" + "\n".join(
            f"{pt['freq_hz']:.8e} {pt['impedance_ohm']:.8e} 0.0 0.0" for pt in mna_sweep
        ) + "\n"

        def _make_mock_sim(td_p: pathlib.Path, name: str, script_body: str) -> str:
            sim_path = td_p / name
            sim_path.write_text("#!/bin/sh\n" + script_body + "\n", encoding="utf-8")
            sim_path.chmod(sim_path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
            return str(sim_path)

        with tempfile.TemporaryDirectory(prefix="p13_g5_sim_") as td:
            td_p = pathlib.Path(td)

            # (a) Exact probe injection: rc=7 with 2-point AC file & no analytical comparison -> MUST FAIL (never PASS!)
            sim_rc7 = _make_mock_sim(
                td_p,
                "mock_rc7.sh",
                "cat > pdn_ac.txt <<'EOF'\nfrequency vm(ic_load)\n1000 10.0\n2000 5.0\nEOF\necho 'simulated failure' >&2\nexit 7",
            )
            res_rc7 = p13.run_ngspice_pdn_deck(
                deck_text,
                wrdata_filename="pdn_ac.txt",
                analytical_sweep=None,
                ngspice_bin=sim_rc7,
            )
            self.assertNotEqual(res_rc7["status"], "PASS")
            self.assertEqual(res_rc7["status"], "SIMULATION_FAILED")
            self.assertEqual(res_rc7["execution_status"], "FAILED_NONZERO_EXIT")
            self.assertEqual(res_rc7["verification_status"], "NOT_VERIFIED")
            self.assertEqual(res_rc7["returncode"], 7)

            # (b) Simulator timeout -> SIMULATION_TIMEOUT
            sim_to = _make_mock_sim(td_p, "mock_timeout.sh", "sleep 5")
            res_to = p13.run_ngspice_pdn_deck(
                deck_text,
                wrdata_filename="pdn_ac.txt",
                analytical_sweep=analytical["sweep"],
                ngspice_bin=sim_to,
                timeout_s=0.3,
            )
            self.assertEqual(res_to["status"], "SIMULATION_TIMEOUT")
            self.assertEqual(res_to["execution_status"], "TIMEOUT")
            self.assertEqual(res_to["verification_status"], "NOT_VERIFIED")

            # (c) rc=0 with missing output file -> SIMULATION_FAILED
            sim_missing = _make_mock_sim(td_p, "mock_missing.sh", "exit 0")
            res_missing = p13.run_ngspice_pdn_deck(
                deck_text,
                wrdata_filename="pdn_ac.txt",
                analytical_sweep=analytical["sweep"],
                ngspice_bin=sim_missing,
            )
            self.assertEqual(res_missing["status"], "SIMULATION_FAILED")
            self.assertEqual(res_missing["execution_status"], "FAILED_MISSING_OUTPUT")

            # (d) rc=0 with empty output file -> SIMULATION_FAILED
            sim_empty = _make_mock_sim(td_p, "mock_empty.sh", ": > pdn_ac.txt\nexit 0")
            res_empty = p13.run_ngspice_pdn_deck(
                deck_text,
                wrdata_filename="pdn_ac.txt",
                analytical_sweep=analytical["sweep"],
                ngspice_bin=sim_empty,
            )
            self.assertEqual(res_empty["status"], "SIMULATION_FAILED")
            self.assertEqual(res_empty["execution_status"], "FAILED_MISSING_OUTPUT")

            # (e) rc=0 with corrupt non-numeric AC output -> PARSE_ERROR
            sim_corrupt = _make_mock_sim(
                td_p,
                "mock_corrupt.sh",
                "printf 'frequency vm(ic_load)\\n1000 BAD_TOKEN\\n' > pdn_ac.txt\nexit 0",
            )
            res_corrupt = p13.run_ngspice_pdn_deck(
                deck_text,
                wrdata_filename="pdn_ac.txt",
                analytical_sweep=analytical["sweep"],
                ngspice_bin=sim_corrupt,
            )
            self.assertEqual(res_corrupt["status"], "PARSE_ERROR")
            self.assertEqual(res_corrupt["execution_status"], "FAILED_PARSE_ERROR")

            # (f) rc=0 with valid AC output but NO analytical reference -> SIMULATED_UNVERIFIED (NEVER PASS!)
            valid_file = td_p / "valid_wrdata.txt"
            valid_file.write_text(valid_wrdata, encoding="utf-8")
            sim_ok = _make_mock_sim(
                td_p,
                "mock_ok.sh",
                f"cp '{valid_file}' pdn_ac.txt\nexit 0",
            )
            res_unver = p13.run_ngspice_pdn_deck(
                deck_text,
                wrdata_filename="pdn_ac.txt",
                analytical_sweep=None,
                ngspice_bin=sim_ok,
            )
            self.assertNotEqual(res_unver["status"], "PASS")
            self.assertEqual(res_unver["status"], "SIMULATED_UNVERIFIED")
            self.assertEqual(res_unver["execution_status"], "OK")
            self.assertEqual(res_unver["verification_status"], "UNVERIFIED")

            # (g) rc=0 + valid full-band MNA output + pdn_params direct analytical evaluation -> PASS!
            res_pass = p13.run_ngspice_pdn_deck(
                deck_text,
                wrdata_filename="pdn_ac.txt",
                pdn_params=pdn_params,
                ngspice_bin=sim_ok,
            )
            self.assertEqual(res_pass["status"], "PASS")
            self.assertEqual(res_pass["execution_status"], "OK")
            self.assertEqual(res_pass["verification_status"], "PASS")
            self.assertEqual(res_pass["comparison"]["evaluation_mode"], "direct_analytical")
            self.assertLess(res_pass["comparison"]["max_rel_error_pct"], 0.1)

    def test_11_g5_compare_pdn_all_mandatory_negative_and_full_band_pass(self) -> None:
        """G5: Exhaustive negative tests for compare_pdn_analytical_vs_spice + full-band valid PASS."""
        reg_caps = [
            {"ref": "C_BULK1", "farads": 10e-6, "esr_ohm": 0.05, "esl_h": 0.9e-9, "package": "0805"},
        ]
        local_caps = [
            {"ref": "C_LOC1", "farads": 100e-9, "esr_ohm": 0.04, "esl_h": 0.5e-9, "package": "0402"},
        ]
        pdn_params = {
            "reg_caps": reg_caps,
            "local_caps": local_caps,
            "r_trace_ohm": 0.035,
            "l_loop_h": 6.5e-9,
            "plane_cap_f": 450e-12,
        }
        analytical = p13.compute_distributed_pdn_sweep(
            reg_caps=reg_caps,
            local_caps=local_caps,
            r_trace_ohm=0.035,
            l_loop_h=6.5e-9,
            plane_cap_f=450e-12,
            freq_start_hz=1e3,
            freq_stop_hz=500e6,
            points_per_decade=50,
        )
        full_spice = [
            {"freq_hz": float(pt["freq_hz"]), "impedance_ohm": float(pt["z_ic_ohm"])}
            for pt in analytical["sweep"]
        ]

        # 1. Valid full-band PASS (1 kHz - 500 MHz) with direct analytical evaluation AND interpolated sweep
        ok_direct = p13.compare_pdn_analytical_vs_spice(None, full_spice, pdn_params=pdn_params)
        self.assertTrue(ok_direct["passed"], f"Expected direct PASS: {ok_direct}")
        self.assertEqual(ok_direct["status"], "PASS")
        self.assertEqual(ok_direct["evaluation_mode"], "direct_analytical")
        self.assertLess(ok_direct["max_rel_error_pct"], 1e-3)

        ok_interp = p13.compare_pdn_analytical_vs_spice(analytical["sweep"], full_spice)
        self.assertTrue(ok_interp["passed"], f"Expected interp PASS: {ok_interp}")
        self.assertEqual(ok_interp["status"], "PASS")
        self.assertEqual(ok_interp["evaluation_mode"], "interpolated_sweep")

        # 2. Truncated 10-point 1.0-1.9 kHz grid (exact model_review_probes.py injection) -> FAIL
        trunc_10 = [
            {"freq_hz": 1000.0 + i * 100.0, "impedance_ohm": float(
                abs(p13.evaluate_distributed_pdn_at_freq(1000.0 + i * 100.0, **pdn_params)[0])
            )}
            for i in range(10)
        ]
        res_trunc = p13.compare_pdn_analytical_vs_spice(analytical["sweep"], trunc_10, pdn_params=pdn_params)
        self.assertFalse(res_trunc["passed"])
        self.assertEqual(res_trunc["status"], "FAIL")

        # 3. Start endpoint gap (starts at 5 kHz instead of 1 kHz) -> FAIL
        start_gap = [pt for pt in full_spice if pt["freq_hz"] >= 5e3]
        res_start = p13.compare_pdn_analytical_vs_spice(analytical["sweep"], start_gap, pdn_params=pdn_params)
        self.assertFalse(res_start["passed"])
        self.assertTrue(any("start_endpoint_gap" in r for r in res_start["failure_reasons"]))

        # 4. End endpoint gap (ngspice `.ac dec 50 1e3 500e6` stopping at 478.63 MHz < 500 MHz!) -> FAIL
        ng_285_freqs = [1000.0 * (10.0 ** (k / 50.0)) for k in range(285)]  # last = 478.63 MHz
        ng_285_spice = [
            {"freq_hz": f, "impedance_ohm": float(abs(p13.evaluate_distributed_pdn_at_freq(f, **pdn_params)[0]))}
            for f in ng_285_freqs
        ]
        res_end = p13.compare_pdn_analytical_vs_spice(analytical["sweep"], ng_285_spice, pdn_params=pdn_params)
        self.assertFalse(res_end["passed"])
        self.assertTrue(any("end_endpoint_gap" in r for r in res_end["failure_reasons"]))

        # 5. Mid-band gap (drop points between 100 kHz and 1 MHz) -> FAIL
        mid_gap = [pt for pt in full_spice if not (1e5 < pt["freq_hz"] < 1e6)]
        res_mid = p13.compare_pdn_analytical_vs_spice(analytical["sweep"], mid_gap, pdn_params=pdn_params)
        self.assertFalse(res_mid["passed"])
        self.assertTrue(any("mid_band_gap_exceeded" in r for r in res_mid["failure_reasons"]))

        # 6. Duplicate frequency -> FAIL
        dup_spice = list(full_spice)
        dup_spice.insert(50, dict(dup_spice[50]))
        res_dup = p13.compare_pdn_analytical_vs_spice(analytical["sweep"], dup_spice, pdn_params=pdn_params)
        self.assertFalse(res_dup["passed"])
        self.assertTrue(any("duplicate_frequency" in r for r in res_dup["failure_reasons"]))

        # 7. Descending / non-monotonic frequency -> FAIL
        desc_spice = list(full_spice)
        desc_spice[80], desc_spice[81] = desc_spice[81], desc_spice[80]
        res_desc = p13.compare_pdn_analytical_vs_spice(analytical["sweep"], desc_spice, pdn_params=pdn_params)
        self.assertFalse(res_desc["passed"])
        self.assertTrue(any("non_monotonic_descending_frequency" in r for r in res_desc["failure_reasons"]))

        # 8. NaN and Inf values (verify parse_ngspice_ac_output preserves them & compare rejects them!)
        nan_spice = [dict(pt) for pt in full_spice]
        nan_spice[40]["impedance_ohm"] = float("nan")
        res_nan = p13.compare_pdn_analytical_vs_spice(analytical["sweep"], nan_spice, pdn_params=pdn_params)
        self.assertFalse(res_nan["passed"])
        self.assertTrue(any("non_finite_value" in r for r in res_nan["failure_reasons"]))

        inf_spice = [dict(pt) for pt in full_spice]
        inf_spice[41]["impedance_ohm"] = float("inf")
        res_inf = p13.compare_pdn_analytical_vs_spice(analytical["sweep"], inf_spice, pdn_params=pdn_params)
        self.assertFalse(res_inf["passed"])
        self.assertTrue(any("non_finite_value" in r for r in res_inf["failure_reasons"]))

        parsed_nan = p13.parse_ngspice_ac_output("frequency vm(ic_load)\n1000 nan\n2000 inf\n", strict=True)
        self.assertEqual(len(parsed_nan), 2)
        self.assertTrue(math.isnan(parsed_nan[0]["impedance_ohm"]))
        self.assertTrue(math.isinf(parsed_nan[1]["impedance_ohm"]))

        # 9. Out-of-band point (never silently dropped!) -> FAIL
        oob_spice = [{"freq_hz": 100.0, "impedance_ohm": 100.0}] + list(full_spice)
        res_oob = p13.compare_pdn_analytical_vs_spice(analytical["sweep"], oob_spice, pdn_params=pdn_params)
        self.assertFalse(res_oob["passed"])
        self.assertTrue(any("out_of_band_points" in r for r in res_oob["failure_reasons"]))

        # 10. Localized >5% error (single point perturbed +8%) -> FAIL
        loc_err = [dict(pt) for pt in full_spice]
        loc_err[120]["impedance_ohm"] *= 1.08
        res_loc = p13.compare_pdn_analytical_vs_spice(analytical["sweep"], loc_err, pdn_params=pdn_params)
        self.assertFalse(res_loc["passed"])
        self.assertGreater(res_loc["max_rel_error_pct"], 7.5)
        self.assertTrue(any("max_rel_error_exceeded" in r for r in res_loc["failure_reasons"]))


if __name__ == "__main__":
    unittest.main()
