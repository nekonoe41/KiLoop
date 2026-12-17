#!/usr/bin/env python3
"""Unit tests for Round 5 (R5) improvements: adaptive_auto scheduler & p13 direct_analytical CLI."""
from __future__ import annotations

import json
import pathlib
import tempfile
import unittest
from unittest import mock

from pcb.engine import p10_router as p10
from pcb.engine import p13_electrical_engine as p13


class TestR5Improvements(unittest.TestCase):
    def test_p13_compare_analytical_uses_direct_analytical_when_pdn_params_present(self) -> None:
        pdn_params = {
            "reg_caps": [{"ref": "C_REG", "farads": 10e-6, "esr_ohm": 0.02, "esl_h": 1.2e-9}],
            "local_caps": [
                {"ref": "C_L1", "farads": 100e-9, "esr_ohm": 0.015, "esl_h": 0.6e-9},
                {"ref": "C_L2", "farads": 100e-9, "esr_ohm": 0.015, "esl_h": 0.6e-9},
            ],
            "r_trace_ohm": 0.025,
            "l_loop_h": 1.8e-9,
            "plane_cap_f": 1.5e-9,
            "plane_esr_ohm": 0.005,
            "plane_esl_h": 0.1e-9,
            "vrm_r_ohm": 0.01,
            "vrm_l_h": 5e-9,
        }
        # Sparse analytical sweep (only 10 pts) that would fail or have high interp error without direct_analytical
        import math

        freqs = [10 ** (3.0 + i * (5.69897 / 9.0)) for i in range(10)]
        ana_sweep = []
        for f in freqs:
            z, _ = p13.evaluate_distributed_pdn_at_freq(f, **pdn_params)
            ana_sweep.append({"freq_hz": f, "z_ic_ohm": abs(z)})

        # Synthetic dense ngspice AC output matching exact analytical impedance at 240 points
        import cmath
        sp_lines = [" frequency       vm(ic_load)     vp(ic_load)     vm(rail)"]
        for i in range(240):
            f = 10 ** (3.0 + i * (5.69897 / 239.0))
            z, _ = p13.evaluate_distributed_pdn_at_freq(f, **pdn_params)
            sp_lines.append(f" {f:.8e}  {abs(z):.8e}  {cmath.phase(z):.8e}  {abs(z)*0.5:.8e}")

        with tempfile.TemporaryDirectory() as td:
            td_p = pathlib.Path(td)
            ana_p = td_p / "ana.json"
            sp_p = td_p / "ac.txt"
            out_p = td_p / "cmp.json"
            ana_p.write_text(json.dumps({"pdn_params": pdn_params, "sweep": ana_sweep}), encoding="utf-8")
            sp_p.write_text("\n".join(sp_lines) + "\n", encoding="utf-8")

            rc = p13.main([
                "--compare-analytical",
                str(ana_p),
                "--compare-spice-output",
                str(sp_p),
                "--output",
                str(out_p),
            ])
            self.assertEqual(rc, 0)
            rep = json.loads(out_p.read_text(encoding="utf-8"))
            self.assertEqual(rep["evaluation_mode"], "direct_analytical")
            self.assertTrue(rep["passed"])
            self.assertLess(rep["max_rel_error_pct"], 0.01)

    def test_p10_adaptive_auto_selects_order_by_board_density_and_reserves_drc(self) -> None:
        class _DummyBoard:
            def __init__(self, layers, n_pads):
                self.copper_layers = list(layers)
                self.layers = list(layers)
                self.pads = [object() for _ in range(n_pads)]
                self.keepouts = []
                self.raw_text = ""

                class _R:
                    min_copper_edge_clearance = 0.2

                self.rules = _R()

        calls = []

        def _fake_router(board, **kwargs):
            calls.append((kwargs["guidance_mode"], kwargs["wall_deadline"]))
            return [], [], {
                "signal_subnets_total": 10,
                "signal_subnets_routed": 10,
                "deadline_exceeded": False,
                "timing_ms": {},
            }

        def _fake_eval(*args, **kwargs):
            return {
                "total_connections": 10,
                "routed_connections": 10,
                "independent_python_drc_violations": 0,
                "py_starved_thermal": 0,
                "total_wirelength_mm": 12.0,
                "via_count": 2,
            }, {"closed_pass": True, "unconnected": 0, "new_errors": 0}

        def _fake_val(*args, **kwargs):
            return {"closed_pass": True, "unconnected": 0, "new_errors": 0}

        with mock.patch.object(p10, "_build_p10_router", return_value=_fake_router), mock.patch.object(
            p10, "_evaluate_routed_in_temp", side_effect=_fake_eval
        ):
            # 1. Small 2L board -> photon first, drc_reserve_s > 0
            calls.clear()
            _, _, meta_2l = p10.route_board_p10(
                _DummyBoard(["F.Cu", "B.Cu"], 50),
                mode="adaptive_auto",
                wall_budget_s=60.0,
                official_drc_validator=_fake_val,
            )
            self.assertEqual(calls[0][0], "photon")
            pol_2l = meta_2l["adaptive_schedule_policy"]
            self.assertEqual(pol_2l["first_mode"], "photon")
            self.assertFalse(pol_2l["is_dense_or_multilayer"])
            self.assertGreater(pol_2l["drc_reserve_s"], 0.0)

            # 2. 4L board -> none first
            calls.clear()
            _, _, meta_4l = p10.route_board_p10(
                _DummyBoard(["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"], 80),
                mode="adaptive_auto",
                wall_budget_s=120.0,
                official_drc_validator=_fake_val,
            )
            self.assertEqual(calls[0][0], "none")
            pol_4l = meta_4l["adaptive_schedule_policy"]
            self.assertEqual(pol_4l["first_mode"], "none")
            self.assertTrue(pol_4l["is_dense_or_multilayer"])
            self.assertEqual(pol_4l["drc_reserve_s"], 15.0)


if __name__ == "__main__":
    unittest.main()


class TestR5Phase2StrictModelFixes(unittest.TestCase):
    def test_p13_pdn_excludes_oscillator_nets_and_fails_closed_without_specs(self):
        from pcb.engine import p13_electrical_engine as p13
        pcb_p = pathlib.Path("runs/r4/g6_e2e/dspic33ak_arm_d_s42/drc_run_497c225248ac/routed_dspic33ak_carrier_arm_d_s42_refilled.kicad_pcb")
        if not pcb_p.is_file():
            self.skipTest("R4 arm_d routed PCB not present")
        # Without rail_specs: OSCI/OSCO must NOT appear as PDN rails, while +3V3/VDDCORE stay fail-closed UNKNOWN
        res_unk = p13.analyze_pcb_electrical(pcb_p, run_spice=False)
        rails_unk = set(res_unk["pdn_model"]["rails"].keys())
        self.assertNotIn("OSCI", rails_unk)
        self.assertNotIn("OSCO", rails_unk)
        self.assertIn("+3V3", rails_unk)
        self.assertIn("VDDCORE", rails_unk)
        self.assertEqual(res_unk["summary"]["pdn_status"], "UNKNOWN")

        # With explicit rail_specs: PDN passes and hot-loop picks nearest C4 (not C1)
        specs = {
            "+3V3": {"v_rail": 3.3, "i_trans_a": 0.15, "ripple_pct": 5.0},
            "VDDCORE": {"v_rail": 1.2, "i_trans_a": 0.10, "ripple_pct": 5.0},
        }
        res_ok = p13.analyze_pcb_electrical(pcb_p, rail_specs=specs, run_spice=False)
        self.assertEqual(res_ok["summary"]["pdn_status"], "PASS")
        self.assertEqual(len([u for u in res_ok["unknowns"] if u.get("domain") != "spice_model"]), 0)
        hot = res_ok["loop_l_model"]["switcher_hot_loops"]
        self.assertEqual(len(hot), 1)
        self.assertEqual(hot[0]["input_cap_ref"], "C4")
        # Own THT terminal pad antipad on SPI1_SCK (J2_COMMS pin 6) must not trigger RP-SLOT-001 error
        rp_errs = [f for f in res_ok["findings"] if f["rule_id"] == "RP-SLOT-001" and f["severity"] == "error"]
        self.assertEqual(rp_errs, [])

    def test_p12_fiducials_satisfy_fd001_with_zero_errors(self):
        from pcb.engine import p12_codesign as p12
        from pcb.engine import p9_kicad_happy_adapter as p9_adapter
        with tempfile.TemporaryDirectory() as td:
            td_p = pathlib.Path(td)
            st = p12.build_nominal_carrier_state()
            st.arm_id = "arm_e_fid_test"
            sch_txt, sch_uuids = p12.build_carrier_kicad_sch_and_uuids(st)
            pcb_txt = p12.build_carrier_kicad_pcb(st, sch_uuids)
            sch_p = td_p / "board.kicad_sch"
            pcb_p = td_p / "board.kicad_pcb"
            sch_p.write_text(sch_txt, encoding="utf-8")
            pcb_p.write_text(pcb_txt, encoding="utf-8")
            rep = p9_adapter.analyze_design(pcb_path=pcb_p, schematic_path=sch_p)
            fd_findings = [f for f in rep.get("findings", []) if f.get("rule_id") == "FD-001"]
            self.assertEqual(fd_findings, [], f"Expected 0 FD-001 findings, got {fd_findings}")
            non_rt_errs = [f for f in rep.get("findings", []) if f.get("severity") == "error" and f.get("rule_id") != "RT-001"]
            self.assertEqual(non_rt_errs, [], f"Unexpected non-routing P9 errors: {non_rt_errs}")

    def test_cli_pdn_config_fail_closed_on_missing_or_invalid(self):
        from pcb.engine import cli
        with tempfile.TemporaryDirectory() as td:
            td_p = pathlib.Path(td)
            dummy_pcb = td_p / "dummy.kicad_pcb"
            dummy_pcb.write_text("(kicad_pcb (version 20241229))\n", encoding="utf-8")
            rc_m, m_m = cli.run_verify(
                routed_pcb=dummy_pcb,
                pdn_config_path=td_p / "nonexistent.json",
                skip_p9=True,
                skip_p13=True,
            )
            self.assertEqual(rc_m, cli.RC_BLOCKED)
            self.assertTrue(any("missing_pdn_config" in r for r in m_m["reasons"]))

            bad_cfg = td_p / "bad.json"
            bad_cfg.write_text("{not valid json", encoding="utf-8")
            rc_b, m_b = cli.run_verify(
                routed_pcb=dummy_pcb,
                pdn_config_path=bad_cfg,
                skip_p9=True,
                skip_p13=True,
            )
            self.assertEqual(rc_b, cli.RC_BLOCKED)
            self.assertTrue(any("invalid_pdn_config" in r for r in m_b["reasons"]))

