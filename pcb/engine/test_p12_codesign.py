#!/usr/bin/env python3
"""Unit tests for Phase 12 Authoritative 64-pin dsPIC33AK512MPS506 Co-Design Engine.

Validates:
  1. Authoritative 64-pin dsPIC33AK512MPS506 device model (`p12_device_dspic33ak512mps506.py`):
       - DFP v1.6.273 SHA-256 provenance & live ATDF/PIC/header cross-verification.
       - All 64 pins verified against independent DS70005591C Table 5 expected table
         (including key checkpoints: pin1=RA0/RP1/PGD2, pin3=RA1/RP2/PGC2,
         pin4=VSS, pin5=VDD, pin18=VSS, pin19=VDD, pin25=VSS, pin26=VDD,
         pin39=RC0/RP33/OSCO, pin56=VDDCORE, pin64=MCLR).
       - Explicit diff ledger vs upstream read-only N36 (without mutating N36).
       - Strict validator rejecting ANY PPS assignment to power/GND/AVDD/AVSS/
         SWVDD/SWVSS/Lx/VDDCORE/MCLR/locked-OSC/locked-DBG/non-5V-tolerant pins.
  2. Authoritative r2 carrier board geometry across Arms A-E:
       - Genuine PPS crossings at nominal placement/pinout, 0 crossings under
         crossing-aware legal PPS (Arms D & E), fixed connectors across all arms,
         and strict courtyard legality.
       - Bounded G75 + electrical constraint placement gains (Arms C & E vs Arm B).
  3. Atomic emission of matching `.kicad_sch` + `.kicad_pcb` + `.kicad_pro` +
     real DFP C99 (`RPORxBits.RPyR = _RPOUT_*` / `RPINRxBits.*`) + `pps_mapping_*.json`,
     100% SCH <-> PCB <-> C <-> mapping JSON consistency, and fail-closed mismatch detection.
  4. Real `xc-dsc-gcc` + `dsPIC33AK-MP_DFP` compile/link producing C + mapping JSON +
     ELF + map artifacts, plus deterministic `BLOCKED_NO_TOOLCHAIN` check.
  5. Clear labeling that prior r1 A-E results were `synthetic_geometry_fixture_r1`,
     plus isolated Arm D routing verification.
"""
from __future__ import annotations

import json
import pathlib
import sys
import tempfile
import unittest

ENGINE_DIR = pathlib.Path(__file__).resolve().parent
LAB_ROOT = ENGINE_DIR.parent.parent
if str(LAB_ROOT) not in sys.path:
    sys.path.insert(0, str(LAB_ROOT))

from pcb.engine import p12_codesign as p12  # noqa: E402
from pcb.engine import p12_device_dspic33ak512mps506 as dspic_dev  # noqa: E402


class TestP12AuthoritativeDeviceModelAndLegality(unittest.TestCase):

    def test_r3_g2_m7_footprint_and_power_circuit(self) -> None:
        state = p12.build_nominal_carrier_state("arm_a")
        u1 = state.components["U1"]
        geom = p12.verify_qfn64_m7_geometry(u1.pads)
        self.assertTrue(geom["passed"], f"QFN64 M7 geometry mismatch: {geom}")
        self.assertEqual(u1.pin_nets.get("65"), "GND")
        self.assertEqual(state.components["C_VCORE"].value, "10uF")
        self.assertEqual(state.components["L_CORE"].value, "10uH")

    def test_dfp_provenance_and_all_64_pins_verified(self) -> None:
        self.assertEqual(dspic_dev.MODEL_REVISION, "dspic33ak512mps506_dfp_1_6_273_r2")
        self.assertEqual(p12.MODEL_REVISION, "dspic33ak512mps506_dfp_1_6_273_r2")
        self.assertEqual(p12.PRIOR_SYNTHETIC_FIXTURE_REVISION, "synthetic_geometry_fixture_r1")
        self.assertEqual(len(dspic_dev.DEVICE_PIN_TABLE), 64)

        # Independent DS70005591C Table 5 verification
        ind = dspic_dev.verify_pin_table_against_independent_expected()
        self.assertTrue(ind["passed"], ind["errors"])
        self.assertEqual(ind["checked_pin_count"], 64)

        # Explicit DS70005591C Table 5 checkpoints
        self.assertEqual(dspic_dev.PIN_BY_NUMBER[1].primary_name, "RA0")
        self.assertEqual(dspic_dev.PIN_BY_NUMBER[1].rp_num, 1)
        self.assertEqual(dspic_dev.PIN_BY_NUMBER[1].debug_func, "PGD2")
        self.assertEqual(dspic_dev.PIN_BY_NUMBER[3].primary_name, "RA1")
        self.assertEqual(dspic_dev.PIN_BY_NUMBER[3].rp_num, 2)
        self.assertEqual(dspic_dev.PIN_BY_NUMBER[3].debug_func, "PGC2")
        for vss_pin in (4, 18, 25, 37, 47, 57):
            self.assertEqual(dspic_dev.PIN_BY_NUMBER[vss_pin].primary_name, "VSS")
            self.assertFalse(dspic_dev.PIN_BY_NUMBER[vss_pin].pps_capable)
        for vdd_pin in (5, 19, 26, 38, 48, 58):
            self.assertEqual(dspic_dev.PIN_BY_NUMBER[vdd_pin].primary_name, "VDD")
            self.assertFalse(dspic_dev.PIN_BY_NUMBER[vdd_pin].pps_capable)
        self.assertEqual(dspic_dev.PIN_BY_NUMBER[39].primary_name, "RC0")
        self.assertEqual(dspic_dev.PIN_BY_NUMBER[39].rp_num, 33)
        self.assertEqual(dspic_dev.PIN_BY_NUMBER[39].osc_func, "OSCO")
        self.assertEqual(dspic_dev.PIN_BY_NUMBER[56].primary_name, "VDDCORE")
        self.assertFalse(dspic_dev.PIN_BY_NUMBER[56].pps_capable)
        self.assertEqual(dspic_dev.PIN_BY_NUMBER[64].primary_name, "MCLR")
        self.assertFalse(dspic_dev.PIN_BY_NUMBER[64].pps_capable)

        # Live DFP XML/H verification when Microchip DFP is installed on host
        if dspic_dev.DEFAULT_DFP_DIR.is_dir():
            live = dspic_dev.verify_against_live_dfp()
            self.assertTrue(live["passed"], live["errors"])
            self.assertTrue(live["provenance"]["verified"])
            self.assertEqual(live["verified_pin_count"], 64)
            self.assertEqual(live["verified_rpor_count"], 45)
            self.assertEqual(live["verified_rpout_code_count"], 97)

    def test_n36_source_lock_unmutated_and_explicit_diff_ledger(self) -> None:
        lock = json.loads((LAB_ROOT / "pcb" / "source-lock.json").read_text(encoding="utf-8"))
        wave3 = next(s for s in lock["sources"] if s["id"] == "wave3")
        expected_blob = wave3["git_blobs"][
            "contrib/gemini/issue33/n50/cluster_cpsat_opt/n36_pin_pps_reassign.py"
        ]
        self.assertEqual(p12.git_blob_sha1(p12.N36_SCRIPT_PATH), expected_blob)

        ledger = p12.get_n36_diff_ledger()
        self.assertFalse(ledger["upstream_mutated"])
        self.assertEqual(ledger["authoritative_pin_count"], 64)
        self.assertEqual(ledger["n36_pin_count"], 29)
        self.assertEqual(ledger["missing_from_n36_count"], 35)
        coll_pins = {c["pkg_pin"] for c in ledger["critical_power_collisions"]}
        self.assertEqual(coll_pins, {18, 19, 25, 26})

    def test_strict_validator_rejects_power_vddcore_mclr_and_fixed_pins(self) -> None:
        # Every single hardware non-PPS pin (all 19, explicitly including power 4,5,18,19,25,26, VDDCORE 56, MCLR 64) MUST be rejected for PPS
        non_pps_pins = [p.pkg_pin for p in dspic_dev.DEVICE_PIN_TABLE if not p.pps_capable]
        self.assertEqual(len(non_pps_pins), 19)
        self.assertTrue({4, 5, 18, 19, 25, 26, 56, 64}.issubset(set(non_pps_pins)))
        for bad_pin in non_pps_pins:
            with self.assertRaises(ValueError, msg=f"Pin {bad_pin} must be rejected"):
                dspic_dev.validate_pps_assignment(
                    pkg_pin=bad_pin,
                    sig_id="BAD_SIG",
                    direction="OUT",
                    rpout_func="U1TX",
                    raise_on_error=True,
                )

        # Applying a PPS solution targeting power/VDDCORE/MCLR pins to carrier state MUST fail closed
        nom = p12.build_nominal_carrier_state("reject_power_probe")
        for forbidden_pin in (4, 5, 18, 19, 25, 26, 56, 64):
            bad_sol = {
                "feasible": True,
                "assignments": [
                    {
                        "sig_id": "UART1_TX",
                        "direction": "OUT",
                        "connector": "J2_COMMS",
                        "pkg_pin": forbidden_pin,
                        "rpout_func": "U1TX",
                    }
                ],
            }
            with self.assertRaises(ValueError, msg=f"apply_pps_solution_to_state must reject pin {forbidden_pin}"):
                p12.apply_pps_solution_to_state(nom, bad_sol)

        # Board-locked fixed pins (PGD2=1, PGC2=3, AN0=12, AN1=14, OSCO=39, OSCI=40) must also be rejected
        for fixed_pin in (1, 3, 12, 14, 39, 40):
            with self.assertRaises(ValueError, msg=f"Locked board pin {fixed_pin} must be rejected"):
                dspic_dev.validate_pps_assignment(
                    pkg_pin=fixed_pin,
                    sig_id="BAD_FIXED",
                    direction="OUT",
                    rpout_func="SCK1",
                    locked_board_pins=p12.LOCKED_MCU_PIN_SET,
                    raise_on_error=True,
                )

        # Analog-capable 3.3V-only pin (e.g. pin 20 RB0/RP17) must be rejected when needs_5v_tol=True
        with self.assertRaises(ValueError):
            dspic_dev.validate_pps_assignment(
                pkg_pin=20,
                sig_id="SPI1_SCK",
                direction="OUT",
                needs_5v_tol=True,
                rpout_func="SCK1",
                locked_board_pins=p12.LOCKED_MCU_PIN_SET,
                raise_on_error=True,
            )

        # Invalid _RPOUT_ function or RPINR bitfield must be rejected
        with self.assertRaises(ValueError):
            dspic_dev.validate_pps_assignment(
                pkg_pin=33, sig_id="BAD_FUNC", direction="OUT", rpout_func="NONEXISTENT_OUT"
            )
        with self.assertRaises(ValueError):
            dspic_dev.validate_pps_assignment(
                pkg_pin=33, sig_id="BAD_IN", direction="IN", rpinr_field="NONEXISTENT_IN"
            )

    def test_unsat_negative_cases(self) -> None:
        nom = p12.build_nominal_carrier_state("test_unsat")
        res = p12.run_unsat_negative_cases(nom)
        self.assertTrue(res["passed"])
        self.assertEqual(res["crossing_aware_status"], "INFEASIBLE")
        self.assertFalse(res["crossing_aware_feasible"])
        self.assertTrue(all(res["power_and_fixed_pin_rejections"].values()))

        # Signal on nonexistent connector -> INFEASIBLE
        bad_sigs = list(p12.build_authoritative_pps_signals()) + [
            p12.AuthoritativePpsSignal("ILLEGAL_CONN_SIG", "OUT", "J99_MISSING", 33, False, rpout_func="U2TX")
        ]
        bad_res = p12.solve_crossing_aware_pps(nom, signals=bad_sigs)
        self.assertFalse(bad_res["feasible"])
        self.assertEqual(bad_res["status"], "INFEASIBLE")

    def test_pps_legality_and_locked_pins_across_all_arms(self) -> None:
        pin_by_num = {p.pkg_pin: p for p in p12.build_authoritative_pps_pin_table()}
        sig_by_id = {s.sig_id: s for s in p12.build_authoritative_pps_signals()}

        for sp in p12.ARM_SPECS:
            st = p12.synthesize_arm_design(sp)
            self.assertEqual(st.model_revision, "dspic33ak512mps506_dfp_1_6_273_r2")
            u1 = st.components["U1"]
            sol = st.pps_solution
            self.assertTrue(sol["feasible"], sp["arm_id"])
            self.assertEqual(sol["model_revision"], "dspic33ak512mps506_dfp_1_6_273_r2")
            self.assertEqual(len(sol["assignments"]), 11)

            # Locked non-PPS MCU pins must NEVER be modified
            for pnum, (_pname, expected_net, _cat) in p12.LOCKED_MCU_PINS.items():
                self.assertEqual(
                    u1.pin_nets[str(pnum)],
                    expected_net,
                    f"{sp['arm_id']}: locked pin U1.{pnum} changed",
                )

            # All 11 PPS assignments must pass authoritative 64-pin validator
            ok, errs = dspic_dev.validate_pps_solution(
                sol["assignments"], locked_board_pins=p12.LOCKED_MCU_PIN_SET, raise_on_error=False
            )
            self.assertTrue(ok, f"{sp['arm_id']} legality failed: {errs}")
            used_pins = set()
            for a in sol["assignments"]:
                pn = int(a["pkg_pin"])
                self.assertNotIn(pn, used_pins)
                self.assertNotIn(pn, p12.LOCKED_MCU_PINS)
                used_pins.add(pn)
                pkg_pin = pin_by_num[pn]
                sig = sig_by_id[a["sig_id"]]
                self.assertEqual(pkg_pin.category, "PPS")
                self.assertEqual(pkg_pin.rp_num, dspic_dev.PIN_BY_NUMBER[pn].rp_num)
                self.assertEqual(pkg_pin.connector, sig.connector)
                if sig.needs_5v_tol:
                    self.assertTrue(pkg_pin.five_v_tolerant)
                self.assertEqual(u1.pin_nets[str(pn)], sig.sig_id)


class TestP12GeometryPlacementAndCrossings(unittest.TestCase):
    def test_nominal_congestion_and_crossing_elimination(self) -> None:
        st_b = p12.synthesize_arm_design(p12.ARM_SPECS[1])  # Arm B
        st_d = p12.synthesize_arm_design(p12.ARM_SPECS[3])  # Arm D
        st_e = p12.synthesize_arm_design(p12.ARM_SPECS[4])  # Arm E

        rat_b = p12.compute_pps_ratline_metrics(st_b)
        rat_d = p12.compute_pps_ratline_metrics(st_d)
        rat_e = p12.compute_pps_ratline_metrics(st_e)

        self.assertGreaterEqual(rat_b["total_pps_crossings"], 10)
        self.assertGreater(rat_b["crossings_by_connector"]["J1_MOTOR"], 0)
        self.assertGreater(rat_b["crossings_by_connector"]["J2_COMMS"], 0)
        self.assertGreater(rat_b["crossings_by_connector"]["J3_AUX"], 0)

        self.assertEqual(rat_d["total_pps_crossings"], 0)
        self.assertEqual(rat_e["total_pps_crossings"], 0)

    def test_connectors_fixed_and_courtyards_legal_all_arms(self) -> None:
        nom = p12.build_nominal_carrier_state("ref_nom")
        fixed_refs = ("J_DBG", "J1_MOTOR", "J2_COMMS", "J3_AUX")
        for sp in p12.ARM_SPECS:
            st = p12.synthesize_arm_design(sp)
            legal, errs = p12.check_placement_legality(st)
            self.assertTrue(legal, f"{sp['arm_id']} illegal placement: {errs}")
            for cref in fixed_refs:
                self.assertEqual(st.components[cref].x, nom.components[cref].x)
                self.assertEqual(st.components[cref].y, nom.components[cref].y)
                self.assertEqual(st.components[cref].rotation, nom.components[cref].rotation)
                self.assertEqual(st.components[cref].pin_nets, nom.components[cref].pin_nets)

    def test_bounded_placement_improves_electrical_and_g75_metrics(self) -> None:
        st_b = p12.synthesize_arm_design(p12.ARM_SPECS[1])  # Arm B
        st_c = p12.synthesize_arm_design(p12.ARM_SPECS[2])  # Arm C
        st_e = p12.synthesize_arm_design(p12.ARM_SPECS[4])  # Arm E

        el_b = p12.compute_electrical_layout_metrics(st_b)
        el_c = p12.compute_electrical_layout_metrics(st_c)
        el_e = p12.compute_electrical_layout_metrics(st_e)
        g_b = p12.evaluate_g75_field_metrics(st_b)
        g_c = p12.evaluate_g75_field_metrics(st_c)
        g_e = p12.evaluate_g75_field_metrics(st_e)

        self.assertLess(el_c["decoupling_max_mm"], el_b["decoupling_max_mm"])
        self.assertLess(el_e["decoupling_max_mm"], el_b["decoupling_max_mm"])
        self.assertLess(el_c["crystal_loop_proxy_mm"], el_b["crystal_loop_proxy_mm"])
        self.assertLess(el_e["crystal_loop_proxy_mm"], el_b["crystal_loop_proxy_mm"])
        self.assertLess(g_c["g75_raw_wl_mm"], g_b["g75_raw_wl_mm"])
        self.assertLess(g_e["g75_raw_wl_mm"], g_b["g75_raw_wl_mm"])


class TestP12EmissionParityAndXcDscLink(unittest.TestCase):
    def test_atomic_emission_and_100pct_sch_pcb_c_mapping_parity_all_arms(self) -> None:
        with tempfile.TemporaryDirectory(prefix="p12_test_emit_") as td:
            td_path = pathlib.Path(td)
            for sp in p12.ARM_SPECS:
                st = p12.synthesize_arm_design(sp)
                arts = p12.emit_design_artifacts_atomic(st, td_path / sp["arm_id"])
                for k in ("sch", "pcb", "pro", "c", "mapping_json"):
                    self.assertTrue(arts[k].is_file(), f"Missing {k} for {sp['arm_id']}")
                par = p12.verify_sch_pcb_parity(
                    arts["sch"],
                    arts["pcb"],
                    arts["pro"],
                    st.pps_solution,
                    c_path=arts["c"],
                    mapping_json_path=arts["mapping_json"],
                )
                self.assertTrue(par["passed"], f"{sp['arm_id']} parity failed: {par}")
                self.assertTrue(par["authoritative_legality_ok"])
                self.assertEqual(par["parity_pct"], 100.0)
                self.assertEqual(par["pin_mismatches"], [])
                self.assertEqual(par["locked_pin_mismatches"], [])
                self.assertEqual(par["pps_pin_mismatches"], [])
                self.assertEqual(par["c_consistency_mismatches"], [])
                self.assertEqual(par["mapping_json_mismatches"], [])
                cm = par["cross_verify_component_matching"]
                self.assertEqual(cm["orphans"], 0)
                self.assertEqual(cm["missing"], 0)
                self.assertEqual(cm["value_mismatches"], 0)

    def test_parity_verifier_catches_mutated_pcb_net_and_mutated_c_register(self) -> None:
        with tempfile.TemporaryDirectory(prefix="p12_test_mut_") as td:
            st = p12.synthesize_arm_design(p12.ARM_SPECS[3])  # Arm D
            arts = p12.emit_design_artifacts_atomic(st, pathlib.Path(td))
            raw_pcb = arts["pcb"].read_text(encoding="utf-8")
            mutated = raw_pcb.replace('"SPI1_SCK"', '"SPI1_SCK_TAMPERED"', 2)
            self.assertNotEqual(mutated, raw_pcb)
            arts["pcb"].write_text(mutated, encoding="utf-8")
            par = p12.verify_sch_pcb_parity(
                arts["sch"],
                arts["pcb"],
                arts["pro"],
                st.pps_solution,
                c_path=arts["c"],
                mapping_json_path=arts["mapping_json"],
            )
            self.assertFalse(par["passed"])
            self.assertGreater(len(par["pin_mismatches"]), 0)

            # Restore PCB and tamper with generated C _RPOUT_ macro -> must fail closed!
            arts["pcb"].write_text(raw_pcb, encoding="utf-8")
            raw_c = arts["c"].read_text(encoding="utf-8")
            arts["c"].write_text(raw_c.replace("_RPOUT_SCK1", "_RPOUT_SCK2"), encoding="utf-8")
            par_c = p12.verify_sch_pcb_parity(
                arts["sch"],
                arts["pcb"],
                arts["pro"],
                st.pps_solution,
                c_path=arts["c"],
                mapping_json_path=arts["mapping_json"],
            )
            self.assertFalse(par_c["passed"])
            self.assertTrue(par_c["c_consistency_mismatches"])

    def test_xc_dsc_compile_produces_elf_and_map_and_blocked_when_absent(self) -> None:
        with tempfile.TemporaryDirectory(prefix="p12_test_c99_") as td:
            tdp = pathlib.Path(td)
            st = p12.synthesize_arm_design(p12.ARM_SPECS[4])  # Arm E
            arts = p12.emit_design_artifacts_atomic(st, tdp)
            c_txt = arts["c"].read_text(encoding="utf-8")
            self.assertIn("RPOR", c_txt)
            self.assertIn("RPINR", c_txt)
            self.assertIn("_RPOUT_SCK1", c_txt)
            self.assertIn("_RPOUT_CAN1TX", c_txt)
            self.assertIn("_RPOUT_PEVTA", c_txt)
            self.assertIn("RPINR9bits.QEIA1R", c_txt)
            self.assertIn("p12_apply_pps_config", c_txt)

            res = p12.compile_pps_c99(arts["c"], out_dir=tdp)
            self.assertIn(res["status"], ("PASS", "BLOCKED_NO_TOOLCHAIN"))
            self.assertTrue(res["has_rpor_writes"])
            self.assertTrue(res["has_rpinr_writes"])
            self.assertTrue(res["c99_syntax_check"]["passed"])
            if pathlib.Path(p12.DEFAULT_XC_DSC_GCC_CANDIDATES[0]).is_file():
                self.assertEqual(res["status"], "PASS", res.get("stderr"))
                self.assertEqual(res["returncode"], 0)
                self.assertEqual(res["unresolved_symbols"], 0)
                self.assertIsNotNone(res["elf_path"])
                self.assertIsNotNone(res["map_path"])
                self.assertTrue(pathlib.Path(res["elf_path"]).is_file())
                self.assertTrue(pathlib.Path(res["map_path"]).is_file())
                self.assertGreater(res["elf_bytes"], 1000)
                self.assertGreater(res["map_bytes"], 1000)
                self.assertEqual(len(res["elf_sha256"]), 64)
                self.assertEqual(len(res["map_sha256"]), 64)

            # Deterministic missing-toolchain test
            blocked = p12.compile_pps_c99(
                arts["c"],
                xc_dsc_gcc_override="/nonexistent/bin/xc-dsc-gcc",
                dfp_xc16_override="/nonexistent/dfp/xc16",
            )
            self.assertEqual(blocked["status"], "BLOCKED_NO_TOOLCHAIN")
            self.assertIsNone(blocked["returncode"])
            self.assertIsNone(blocked["elf_sha256"])
            self.assertIsNone(blocked["map_sha256"])
            self.assertTrue(blocked["c99_syntax_check"]["passed"])

    def test_canonical_board_id_stem_invariants(self) -> None:
        for sp in p12.ARM_SPECS:
            aid = sp["arm_id"]
            unrouted = f"dspic33ak_carrier_{aid}_unrouted.kicad_pcb"
            for seed in p12.DEFAULT_SEEDS:
                routed = f"routed_dspic33ak_carrier_{aid}_s{seed}.kicad_pcb"
                self.assertEqual(
                    p12.canonical_board_id(unrouted),
                    p12.canonical_board_id(routed),
                )


class TestP12LegacyR1PreservationAndIsolatedRoute(unittest.TestCase):
    def test_legacy_r1_ablation_preserved_separately(self) -> None:
        # Prior r1 ablation JSON is preserved as synthetic_geometry_fixture_r1 and NEVER overwritten by r2 default path
        self.assertNotEqual(p12.DEFAULT_OUT_JSON, p12.LEGACY_R1_OUT_JSON)
        self.assertEqual(p12.PRIOR_SYNTHETIC_FIXTURE_REVISION, "synthetic_geometry_fixture_r1")
        if p12.LEGACY_R1_OUT_JSON.is_file():
            rep = json.loads(p12.LEGACY_R1_OUT_JSON.read_text(encoding="utf-8"))
            self.assertEqual(rep["phase"], "phase12_codesign_ablation")
            self.assertEqual(rep["target_mcu"], "dsPIC33AK512MPS506")

    def test_single_arm_route_and_sha_integrity_isolated(self) -> None:
        with tempfile.TemporaryDirectory(prefix="p12_test_route_") as td:
            sp = p12.ARM_SPECS[3]  # Arm D (authoritative 64-pin crossing-aware legal PPS)
            st = p12.synthesize_arm_design(sp)
            arts = p12.emit_design_artifacts_atomic(st, pathlib.Path(td) / sp["arm_id"])
            rec = p12.run_single_arm_seed(st, sp, arts, seed=42, wall_budget_s=120.0)
            self.assertEqual(rec["model_revision"], "dspic33ak512mps506_dfp_1_6_273_r2")
            routed_path = pathlib.Path(rec["routed_pcb"])
            self.assertTrue(routed_path.is_file())
            self.assertEqual(p12.sha256_file(routed_path), rec["routed_pcb_sha256"])
            self.assertEqual(rec["completion_pct"], 100.0)
            self.assertEqual(rec["py_drc_violations"], 0)
            self.assertEqual(rec["py_starved_thermal"], 0)
            self.assertTrue(rec["vm_internal_clean"])


if __name__ == "__main__":
    unittest.main()
