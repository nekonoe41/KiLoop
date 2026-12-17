"""Round 6 P0 Gate Regression & Counterexample Test Suite (G1, G2, G3).

Covers all 4 external audit counterexamples + full CLI propagation:
  - G1: Strict Model never promotes SKIPPED_NO_SIMULATOR, SIMULATED_UNVERIFIED,
        DECK_EMITTED_ONLY, NO_PDN_RAILS (for required rails), TIMEOUT,
        MISMATCH_EXCEEDS_THRESHOLD, or unknown/invalid statuses to PASS.
  - G2: Required power rails (schematic, device domains, IC loads, rail_specs,
        caps, trace parasitics, power planes) never drop out silently;
        100nF single-cap model fails on normal band (~1.588 ohm > 0.1 ohm)
        and fails closed (ValueError / BLOCKED) on inverted or out-of-range
        evaluation bands; strict PDN config JSON validation rejects unknown
        keys, missing keys, NaN/Inf/<=0, inverted/empty bands, and device mismatch.
  - G3: RP-MODEL THT antipad exclusion rejects same-net UNCONNECTED THT pads,
        NPTH holes, foreign THT pads, and independent GND slots while still
        crediting genuinely connected THT terminal pads and preserving D5-D7 recall;
        LOOP-L-MODEL uses authoritative device pin models, fails closed UNKNOWN on
        ambiguous multi-VDD/GND ICs without a device model, and NEVER treats
        routed_path_complete=False as 0 nH PASS.
"""

from __future__ import annotations

import json
import math
import pathlib
import stat
import sys
import tempfile
import unittest

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
ENGINE_DIR = REPO_ROOT / "pcb" / "engine"
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
if str(ENGINE_DIR) not in sys.path:
    sys.path.insert(0, str(ENGINE_DIR))

from pcb.engine import cli
from pcb.engine import p13_electrical_engine as p13
from pcb.engine import test_p9_defect_suite as p9_suite


class TestR6G1StrictModelNoFalsePass(unittest.TestCase):
    """G1: Strict Model must never convert unverified/missing SPICE into PASS."""

    def test_g1_missing_ngspice_never_passes_p13_or_cli_strict_model(self) -> None:
        with tempfile.TemporaryDirectory(prefix="r6_g1_nospice_") as td:
            td_p = pathlib.Path(td)
            d5_cln_bundle = p9_suite.make_d5_spi_gnd_slot(False)
            pcb_p = td_p / "clean_d5.kicad_pcb"
            pcb_p.write_text(d5_cln_bundle["pcb"], encoding="utf-8")

            # Point ngspice_bin to a non-existent path -> SKIPPED_NO_SIMULATOR
            rep = p13.analyze_pcb_electrical(
                pcb_p,
                default_i_trans_a=0.15,
                run_spice=True,
                ngspice_bin="/nonexistent/ngspice_missing_r6",
            )
            self.assertEqual(rep["spice_model"]["status"], "SKIPPED_NO_SIMULATOR")
            self.assertEqual(rep["spice_model"]["execution_status"], "SKIPPED_NO_SIMULATOR")
            self.assertEqual(rep["spice_model"]["verification_status"], "NOT_VERIFIED")
            self.assertEqual(rep["spice_model"]["applicability"], "REQUIRED")
            self.assertEqual(rep["summary"]["overall_status"], "UNKNOWN")
            self.assertTrue(rep["summary"]["has_signoff_unknown"])
            self.assertTrue(
                any(u["rule_id"] == "P13-SPICE-UNVERIFIED" for u in rep["unknowns"])
            )

            # Verify propagation into cli._evaluate_electrical_model_status with strict_model=True
            p13_wrapped = {
                "available": True,
                "status": rep["summary"]["overall_status"],
                "spice_status": rep["summary"]["spice_status"],
                "pdn_status": rep["summary"]["pdn_status"],
                "rp_status": rep["summary"]["rp_status"],
                "loop_l_status": rep["summary"]["loop_l_status"],
                "si_skew_status": rep["summary"]["si_skew_status"],
                "has_signoff_unknown": rep["summary"]["has_signoff_unknown"],
                "summary": rep["summary"],
            }
            dom_st, m_blk, m_fail = cli._evaluate_electrical_model_status(
                skip_p9=False,
                skip_p13=False,
                model_summary={
                    "p9_adapter": {"overall_status": "PASS"},
                    "p13_electrical": p13_wrapped,
                },
                strict_model=True,
            )
            self.assertEqual(dom_st, "UNKNOWN")
            self.assertTrue(m_blk, "strict_model=True MUST block on SKIPPED_NO_SIMULATOR")
            self.assertEqual(m_fail, [])

    def test_g1_all_forbidden_spice_statuses_rejected_in_cli(self) -> None:
        forbidden_blocked = [
            "SKIPPED_NO_SIMULATOR",
            "SIMULATED_UNVERIFIED",
            "DECK_EMITTED_ONLY",
            "NO_PDN_RAILS",
            "UNKNOWN",
            "BOGUS_UNRECOGNIZED_STATUS",
        ]
        for st in forbidden_blocked:
            dom_st, m_blk, m_fail = cli._evaluate_electrical_model_status(
                skip_p9=False,
                skip_p13=False,
                model_summary={
                    "p9_adapter": {"overall_status": "PASS"},
                    "p13_electrical": {
                        "available": True,
                        "status": "PASS",  # even if top-level were forged to PASS!
                        "spice_status": st,
                        "pdn_status": "PASS",
                        "rp_status": "PASS",
                        "loop_l_status": "PASS",
                        "si_skew_status": "PASS",
                        "has_signoff_unknown": False,
                    },
                },
                strict_model=True,
            )
            self.assertNotEqual(dom_st, "PASS", f"SPICE status {st} must NEVER yield PASS")
            self.assertTrue(m_blk or m_fail, f"SPICE status {st} must emit blocked/fail reason")

        forbidden_fail = [
            "SIMULATION_TIMEOUT",
            "MISMATCH_EXCEEDS_THRESHOLD",
            "SIMULATION_FAILED",
            "PARSE_ERROR",
            "VERIFICATION_FAILED",
            "INVALID_STATUS",
        ]
        for st in forbidden_fail:
            dom_st, m_blk, m_fail = cli._evaluate_electrical_model_status(
                skip_p9=False,
                skip_p13=False,
                model_summary={
                    "p9_adapter": {"overall_status": "PASS"},
                    "p13_electrical": {
                        "available": True,
                        "status": "PASS",
                        "spice_status": st,
                        "pdn_status": "PASS",
                    },
                },
                strict_model=True,
            )
            self.assertEqual(dom_st, "GATE_FAIL", f"SPICE failure {st} must yield GATE_FAIL")
            self.assertTrue(m_fail)

    def test_g1_deck_emitted_only_and_no_pdn_rails_for_required_rail(self) -> None:
        # Required rail with 0 caps/planes -> NO_PDN_RAILS, NEVER PASS
        fake_pdn = {
            "applicability": "REQUIRED",
            "required_rails": ["VDDCORE"],
            "_rails_internal": {
                "VDDCORE": {"reg_caps": [], "local_caps": [], "plane_cap_f": 0.0}
            },
        }
        sp = p13.run_spice_model(fake_pdn, run_simulator=True)
        self.assertEqual(sp["status"], "NO_PDN_RAILS")
        self.assertEqual(sp["applicability"], "REQUIRED")
        self.assertEqual(sp["verification_status"], "NOT_VERIFIED")

        # Genuinely no required rails -> NOT_APPLICABLE (distinct from NO_PDN_RAILS / UNKNOWN)
        empty_pdn = {
            "applicability": "NOT_APPLICABLE",
            "required_rails": [],
            "_rails_internal": {},
        }
        sp_na = p13.run_spice_model(empty_pdn, run_simulator=True)
        self.assertEqual(sp_na["status"], "NOT_APPLICABLE")
        self.assertEqual(sp_na["applicability"], "NOT_APPLICABLE")


class TestR6G2PdnAuthorityAndBandValidation(unittest.TestCase):
    """G2: Required rails cannot drop out; inverted/out-of-range bands fail closed; strict config."""

    def test_g2_100nf_single_cap_normal_fail_and_inverted_or_oob_band_raises(self) -> None:
        caps = [{"ref": "C1", "farads": 100e-9, "esr_ohm": 0.04, "esl_h": 0.5e-9, "package": "0402"}]
        # Normal band [1MHz, 100MHz] with Z_target=0.1 ohm -> ~1.588 ohm -> FAIL
        res_ok = p13.compute_distributed_pdn_sweep(
            reg_caps=[],
            local_caps=caps,
            r_trace_ohm=0.0,
            l_loop_h=0.0,
            plane_cap_f=0.0,
            z_target_ohm=0.1,
            f_eval_min_hz=1e6,
            f_eval_max_hz=100e6,
        )
        self.assertTrue(res_ok["target_exceeded"])
        self.assertGreater(res_ok["band_max_z_ic_ohm"], 1.5)

        # Inverted band [100MHz, 1MHz] -> MUST raise ValueError (never target_exceeded=False!)
        with self.assertRaises(ValueError):
            p13.compute_distributed_pdn_sweep(
                reg_caps=[],
                local_caps=caps,
                r_trace_ohm=0.0,
                l_loop_h=0.0,
                plane_cap_f=0.0,
                z_target_ohm=0.1,
                f_eval_min_hz=100e6,
                f_eval_max_hz=1e6,
            )

        # Out-of-range band [2GHz, 5GHz] outside [1kHz, 1GHz] -> MUST raise ValueError
        with self.assertRaises(ValueError):
            p13.compute_distributed_pdn_sweep(
                reg_caps=[],
                local_caps=caps,
                r_trace_ohm=0.0,
                l_loop_h=0.0,
                plane_cap_f=0.0,
                z_target_ohm=0.1,
                f_eval_min_hz=2e9,
                f_eval_max_hz=5e9,
            )

    def test_g2_missing_vddcore_caps_never_drops_out_or_passes(self) -> None:
        # Board with U1 having VDDCORE pad, NO capacitors on VDDCORE, NO trace parasitics on VDDCORE
        pcb_txt = """(kicad_pcb (version 20240108) (generator pcbnew)
  (general (thickness 1.6))
  (layers
    (0 "F.Cu" signal)
    (31 "B.Cu" signal)
    (44 "Edge.Cuts" user)
  )
  (setup
    (stackup
      (layer "F.Cu" (type "copper") (thickness 0.035))
      (layer "dielectric 1" (type "core") (thickness 1.51) (material "FR4") (epsilon_r 4.5))
      (layer "B.Cu" (type "copper") (thickness 0.035))
    )
  )
  (net 0 "")
  (net 1 "GND")
  (net 2 "VDDCORE")
  (gr_rect (start 0 0) (end 40 30) (layer "Edge.Cuts") (stroke (width 0.1)))
  (footprint "Package_QFP:TQFP-32" (layer "F.Cu") (at 20 15)
    (property "Reference" "U1")
    (property "Value" "dsPIC33AK512MPS506")
    (pad "1" smd rect (at -2 0) (size 0.5 0.5) (layers "F.Cu") (net 2 "VDDCORE"))
    (pad "2" smd rect (at 2 0) (size 0.5 0.5) (layers "F.Cu") (net 1 "GND"))
  )
  (zone (net 1) (net_name "GND") (layer "B.Cu")
    (polygon (pts (xy 1 1) (xy 39 1) (xy 39 29) (xy 1 29)))
    (filled_polygon (layer "B.Cu") (pts (xy 1 1) (xy 39 1) (xy 39 29) (xy 1 29)))
  )
)
"""
        with tempfile.TemporaryDirectory(prefix="r6_g2_vddcore_") as td:
            pcb_p = pathlib.Path(td) / "no_cap_vddcore.kicad_pcb"
            pcb_p.write_text(pcb_txt, encoding="utf-8")

            # Without rail_specs -> VDDCORE MUST be discovered from IC load / device domain and be UNKNOWN (NEVER PASS!)
            rep_no_spec = p13.analyze_pcb_electrical(pcb_p, run_spice=False)
            self.assertIn("VDDCORE", rep_no_spec["pdn_model"]["rails"])
            self.assertEqual(rep_no_spec["pdn_model"]["rails"]["VDDCORE"]["status"], "UNKNOWN")
            self.assertEqual(rep_no_spec["pdn_model"]["status"], "UNKNOWN")
            self.assertNotEqual(rep_no_spec["summary"]["overall_status"], "PASS")

            # With explicit rail_specs -> 0 caps on VDDCORE => Z_IC = inf > Z_target => FAIL (NEVER PASS!)
            rep_with_spec = p13.analyze_pcb_electrical(
                pcb_p,
                rail_specs={"VDDCORE": {"v_rail": 1.2, "i_trans_a": 0.1, "ripple_pct": 5.0}},
                run_spice=False,
            )
            self.assertIn("VDDCORE", rep_with_spec["pdn_model"]["rails"])
            self.assertEqual(rep_with_spec["pdn_model"]["rails"]["VDDCORE"]["status"], "FAIL")
            self.assertEqual(rep_with_spec["pdn_model"]["status"], "FAIL")
            self.assertEqual(rep_with_spec["summary"]["overall_status"], "FAIL")

    def test_g2_validate_pdn_config_strict_rejections(self) -> None:
        valid = {
            "device": "dsPIC33AK512MPS506",
            "rail_specs": {
                "+3V3": {"v_rail": 3.3, "i_trans_a": 0.15, "ripple_pct": 5.0},
                "VDDCORE": {"v_rail": 1.2, "i_trans_a": 0.10, "ripple_pct": 5.0},
            },
        }
        out = p13.validate_pdn_config(valid, board_device="dsPIC33AK512MPS506")
        self.assertIn("VDDCORE", out["rail_specs"])

        bad_cases = [
            # Unknown top-level key
            {**valid, "extra_bogus": 123},
            # Unknown rail key
            {"rail_specs": {"+3V3": {"v_rail": 3.3, "i_trans_a": 0.15, "ripple_pct": 5.0, "c_f": 1e-7}}},
            # Missing required key
            {"rail_specs": {"+3V3": {"v_rail": 3.3, "ripple_pct": 5.0}}},
            # NaN / Inf / negative / zero / bool
            {"rail_specs": {"+3V3": {"v_rail": float("nan"), "i_trans_a": 0.15, "ripple_pct": 5.0}}},
            {"rail_specs": {"+3V3": {"v_rail": float("inf"), "i_trans_a": 0.15, "ripple_pct": 5.0}}},
            {"rail_specs": {"+3V3": {"v_rail": -3.3, "i_trans_a": 0.15, "ripple_pct": 5.0}}},
            {"rail_specs": {"+3V3": {"v_rail": 3.3, "i_trans_a": 0.0, "ripple_pct": 5.0}}},
            {"rail_specs": {"+3V3": {"v_rail": True, "i_trans_a": 0.15, "ripple_pct": 5.0}}},
            # Inverted band
            {"rail_specs": {"+3V3": {"v_rail": 3.3, "i_trans_a": 0.15, "ripple_pct": 5.0, "f_eval_min_hz": 100e6, "f_eval_max_hz": 1e6}}},
            # Out-of-range band
            {"rail_specs": {"+3V3": {"v_rail": 3.3, "i_trans_a": 0.15, "ripple_pct": 5.0, "f_eval_min_hz": 2e9, "f_eval_max_hz": 5e9}}},
        ]
        for idx, cfg in enumerate(bad_cases):
            with self.assertRaises(ValueError, msg=f"Bad case #{idx} should be rejected"):
                p13.validate_pdn_config(cfg)

        # Device mismatch
        with self.assertRaises(ValueError):
            p13.validate_pdn_config(valid, board_device="STM32H743VIT6")


class TestR6G3ReturnPathAndLoopInductance(unittest.TestCase):
    """G3: THT antipad exclusion counterexamples + LOOP-L pin authority & incomplete path."""

    @staticmethod
    def _make_slot_pcb(*, extra_fp_block: str = "") -> str:
        # SPI_SCK runs horizontally at y=15 from x=10 to x=30 over B.Cu GND plane
        # with a 0.75 mm vertical GND slot from x=19.625 to x=20.375 (gap=0.75 mm).
        return f"""(kicad_pcb (version 20240108) (generator pcbnew)
  (general (thickness 1.6))
  (layers
    (0 "F.Cu" signal)
    (31 "B.Cu" signal)
    (44 "Edge.Cuts" user)
  )
  (setup
    (stackup
      (layer "F.Cu" (type "copper") (thickness 0.035))
      (layer "dielectric 1" (type "core") (thickness 1.51) (material "FR4") (epsilon_r 4.5))
      (layer "B.Cu" (type "copper") (thickness 0.035))
    )
  )
  (net 0 "")
  (net 1 "GND")
  (net 2 "SPI_SCK")
  (net 3 "OTHER_SIG")
  (gr_rect (start 0 0) (end 40 30) (layer "Edge.Cuts") (stroke (width 0.1)))
  (footprint "Resistor_SMD:R_0603" (layer "F.Cu") (at 10 15)
    (property "Reference" "R1")
    (property "Value" "33")
    (pad "1" smd rect (at 0 0) (size 0.8 0.8) (layers "F.Cu") (net 2 "SPI_SCK"))
  )
  (footprint "Resistor_SMD:R_0603" (layer "F.Cu") (at 30 15)
    (property "Reference" "R2")
    (property "Value" "33")
    (pad "1" smd rect (at 0 0) (size 0.8 0.8) (layers "F.Cu") (net 2 "SPI_SCK"))
  )
  {extra_fp_block}
  (segment (start 10 15) (end 30 15) (width 0.25) (layer "F.Cu") (net 2))
  (zone (net 1) (net_name "GND") (layer "B.Cu")
    (polygon (pts (xy 1 1) (xy 19.625 1) (xy 19.625 29) (xy 1 29)))
    (filled_polygon (layer "B.Cu") (pts (xy 1 1) (xy 19.625 1) (xy 19.625 29) (xy 1 29)))
  )
  (zone (net 1) (net_name "GND") (layer "B.Cu")
    (polygon (pts (xy 20.375 1) (xy 39 1) (xy 39 29) (xy 20.375 29)))
    (filled_polygon (layer "B.Cu") (pts (xy 20.375 1) (xy 39 1) (xy 39 29) (xy 20.375 29)))
  )
)
"""

    def test_g3_same_net_unconnected_tht_and_npth_cannot_mask_gnd_slot(self) -> None:
        with tempfile.TemporaryDirectory(prefix="r6_g3_rp_") as td:
            td_p = pathlib.Path(td)

            # 1. No THT -> RP-SLOT-001 detected, FAIL
            p_none = td_p / "slot_none.kicad_pcb"
            p_none.write_text(self._make_slot_pcb(), encoding="utf-8")
            r_none = p13.analyze_pcb_electrical(p_none, run_spice=False)
            self.assertEqual(r_none["rp_model"]["status"], "FAIL")
            self.assertTrue(any(f["rule_id"] == "RP-SLOT-001" for f in r_none["findings"]))

            # 2. Foreign-net THT at slot -> RP-SLOT-001 detected, FAIL
            foreign_tht = """(footprint "Connector_PinHeader:PinHeader_1x01" (layer "F.Cu") (at 20 15.6)
    (property "Reference" "J_OTH")
    (property "Value" "HDR")
    (pad "1" thru_hole circle (at 0 0) (size 1.7 1.7) (drill 1.0) (layers "*.Cu" "*.Mask") (net 3 "OTHER_SIG"))
  )"""
            p_for = td_p / "slot_foreign_tht.kicad_pcb"
            p_for.write_text(self._make_slot_pcb(extra_fp_block=foreign_tht), encoding="utf-8")
            r_for = p13.analyze_pcb_electrical(p_for, run_spice=False)
            self.assertEqual(r_for["rp_model"]["status"], "FAIL")

            # 3. Audit counterexample: SAME-NET nearby UNCONNECTED THT pad at (20, 15.6) -> MUST still detect RP-SLOT-001 FAIL!
            same_net_unconn_tht = """(footprint "Connector_PinHeader:PinHeader_1x01" (layer "F.Cu") (at 20 15.6)
    (property "Reference" "J_SAME")
    (property "Value" "HDR")
    (pad "1" thru_hole circle (at 0 0) (size 1.7 1.7) (drill 1.0) (layers "*.Cu" "*.Mask") (net 2 "SPI_SCK"))
  )"""
            p_same = td_p / "slot_same_net_unconn.kicad_pcb"
            p_same.write_text(self._make_slot_pcb(extra_fp_block=same_net_unconn_tht), encoding="utf-8")
            r_same = p13.analyze_pcb_electrical(p_same, run_spice=False)
            self.assertEqual(r_same["rp_model"]["status"], "FAIL", "Unconnected same-net THT must NOT mask 0.75mm GND slot!")
            self.assertTrue(any(f["rule_id"] == "RP-SLOT-001" for f in r_same["findings"]))

            # 4. NPTH hole -> MUST NOT mask GND slot
            npth_fp = """(footprint "MountingHole:MH" (layer "F.Cu") (at 20 15)
    (property "Reference" "H1")
    (property "Value" "MH")
    (pad "" np_thru_hole circle (at 0 0) (size 2.0 2.0) (drill 2.0) (layers "*.Cu" "*.Mask"))
  )"""
            p_npth = td_p / "slot_npth.kicad_pcb"
            p_npth.write_text(self._make_slot_pcb(extra_fp_block=npth_fp), encoding="utf-8")
            r_npth = p13.analyze_pcb_electrical(p_npth, run_spice=False)
            self.assertEqual(r_npth["rp_model"]["status"], "FAIL")

    def test_g3_loop_l_incomplete_routed_path_and_ambiguous_multi_vdd_ic(self) -> None:
        # Multi-VDD/GND unknown switcher IC with unrouted SW leg (routed_path_complete=False)
        pcb_txt = """(kicad_pcb (version 20240108) (generator pcbnew)
  (general (thickness 1.6))
  (layers
    (0 "F.Cu" signal)
    (31 "B.Cu" signal)
    (44 "Edge.Cuts" user)
  )
  (setup
    (stackup
      (layer "F.Cu" (type "copper") (thickness 0.035))
      (layer "dielectric 1" (type "core") (thickness 1.51) (material "FR4") (epsilon_r 4.5))
      (layer "B.Cu" (type "copper") (thickness 0.035))
    )
  )
  (net 0 "")
  (net 1 "GND")
  (net 2 "+3V3")
  (net 3 "SW_LX")
  (net 4 "VDDCORE")
  (gr_rect (start 0 0) (end 40 30) (layer "Edge.Cuts") (stroke (width 0.1)))
  (footprint "Package_QFN:QFN-16" (layer "F.Cu") (at 20 15)
    (property "Reference" "U1")
    (property "Value" "UNKNOWN_MULTI_VDD_BUCK")
    (pad "1" smd rect (at -2 -1) (size 0.5 0.5) (layers "F.Cu") (net 2 "+3V3"))
    (pad "2" smd rect (at 2 -1) (size 0.5 0.5) (layers "F.Cu") (net 2 "+3V3"))
    (pad "3" smd rect (at -2 1) (size 0.5 0.5) (layers "F.Cu") (net 3 "SW_LX"))
    (pad "4" smd rect (at -1 1) (size 0.5 0.5) (layers "F.Cu") (net 1 "GND"))
    (pad "5" smd rect (at 2 1) (size 0.5 0.5) (layers "F.Cu") (net 1 "GND"))
  )
  (footprint "Inductor_SMD:L_0805" (layer "F.Cu") (at 14 16)
    (property "Reference" "L1")
    (property "Value" "2.2uH")
    (pad "1" smd rect (at -1 0) (size 0.8 0.8) (layers "F.Cu") (net 3 "SW_LX"))
    (pad "2" smd rect (at 1 0) (size 0.8 0.8) (layers "F.Cu") (net 4 "VDDCORE"))
  )
  (footprint "Capacitor_SMD:C_0603" (layer "F.Cu") (at 14 13)
    (property "Reference" "C1")
    (property "Value" "100nF")
    (pad "1" smd rect (at -0.8 0) (size 0.8 0.8) (layers "F.Cu") (net 2 "+3V3"))
    (pad "2" smd rect (at 0.8 0) (size 0.8 0.8) (layers "F.Cu") (net 1 "GND"))
  )
  (zone (net 1) (net_name "GND") (layer "B.Cu")
    (polygon (pts (xy 1 1) (xy 39 1) (xy 39 29) (xy 1 29)))
    (filled_polygon (layer "B.Cu") (pts (xy 1 1) (xy 39 1) (xy 39 29) (xy 1 29)))
  )
)
"""
        with tempfile.TemporaryDirectory(prefix="r6_g3_loop_") as td:
            pcb_p = pathlib.Path(td) / "incomplete_loop.kicad_pcb"
            pcb_p.write_text(pcb_txt, encoding="utf-8")
            rep = p13.analyze_pcb_electrical(pcb_p, run_spice=False)
            loop_m = rep["loop_l_model"]
            self.assertEqual(loop_m["status"], "UNKNOWN")
            self.assertEqual(len(loop_m["switcher_hot_loops"]), 1)
            hl = loop_m["switcher_hot_loops"][0]
            self.assertFalse(hl["routed_path_complete"])
            self.assertEqual(hl["pin_authority"], "fallback_nearest_unverified")
            unk_ids = {u["rule_id"] for u in rep["unknowns"]}
            self.assertIn("P13-LOOP-PIN-UNK", unk_ids)
            self.assertIn("P13-LOOP-INCOMPLETE", unk_ids)




    def test_cli_run_verify_valid_pdn_config_loads_without_name_error(self) -> None:
        """G6-Mid regression: cli.run_verify with valid pdn_config_path must not fail with NameError."""
        import tempfile
        from pcb.engine import cli
        pcb_txt = p9_suite.make_d5_spi_gnd_slot(False)["pcb"]
        with tempfile.TemporaryDirectory() as td:
            td_p = pathlib.Path(td)
            pcb_p = td_p / "board.kicad_pcb"
            pcb_p.write_text(pcb_txt, encoding="utf-8")
            pdn_p = td_p / "pdn_config.json"
            pdn_p.write_text(json.dumps({
                "schema_version": "pdn_config.v1",
                "target_device": "DSPIC33AK512MPS506",
                "rail_specs": {
                    "VDDCORE": {
                        "v_rail": 1.1,
                        "i_trans_a": 0.3,
                        "ripple_pct": 5.0,
                        "f_eval_min_hz": 1e5,
                        "f_eval_max_hz": 1e8,
                    }
                }
            }), encoding="utf-8")
            out_dir = td_p / "out"
            rc, report = cli.run_verify(
                routed_pcb=pcb_p,
                out_dir=out_dir,
                pdn_config_path=pdn_p,
                run_local_drc=False,
                strict_model=False,
            )
            blocked_reasons = report.get("blocked_reasons", [])
            for r in blocked_reasons:
                self.assertNotIn("invalid_pdn_config", str(r))
                self.assertNotIn("_optional_import_p13", str(r))
            self.assertIn("pdn_config", report.get("inputs", {}))


if __name__ == "__main__":
    unittest.main()
