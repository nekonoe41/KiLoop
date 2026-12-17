"""Round 6 G4 Gate Test Suite: Real dsPIC33AK512MPS506 QFN64 M7 Carrier (DS70005591D §2.4–2.7)."""

from __future__ import annotations

import json
import pathlib
import sys
import tempfile
import unittest

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
ENGINE_DIR = REPO_ROOT / "pcb" / "engine"
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
if str(ENGINE_DIR) not in sys.path:
    sys.path.insert(0, str(ENGINE_DIR))

from pcb.engine import p12_codesign as p12


class TestR6G4RealCarrier(unittest.TestCase):
    """Verify DS70005591D §2.4-2.7 compliance, BOM ratings, QFN64 EP paste/vias, and XC-DSC build."""

    def test_ds70005591d_buck_and_power_components_present_and_legal(self) -> None:
        st_a = p12.synthesize_arm_design(p12.ARM_SPECS[0])
        st_e = p12.synthesize_arm_design(p12.ARM_SPECS[4])

        required = {
            "U1", "L_CORE", "C_VCORE", "C_VCORE_HF", "C_SWVDD_BULK", "C_SWVDD_HF",
            "C_AVDD", "C1", "C2", "C3", "C4", "R1", "Y1", "C5", "C6",
            "J_DBG", "J1_MOTOR", "J2_COMMS", "J3_AUX",
        }
        self.assertTrue(required.issubset(set(st_e.components.keys())))

        ok_a, errs_a = p12.check_placement_legality(st_a)
        ok_e, errs_e = p12.check_placement_legality(st_e)
        self.assertTrue(ok_a, f"Arm A illegal: {errs_a}")
        self.assertTrue(ok_e, f"Arm E illegal: {errs_e}")

        # Arm E must improve decoupling placement over Arm A
        el_a = p12.compute_electrical_layout_metrics(st_a)
        el_e = p12.compute_electrical_layout_metrics(st_e)
        self.assertLess(el_e["decoupling_max_mm"], el_a["decoupling_max_mm"])
        self.assertLess(el_e["decoupling_mean_mm"], el_a["decoupling_mean_mm"])

    def test_bom_real_mpns_and_table_2_1_ratings(self) -> None:
        st_e = p12.synthesize_arm_design(p12.ARM_SPECS[4])
        bom = p12.build_carrier_bom(st_e)
        self.assertEqual(bom["component_count"], len(st_e.components))
        by_ref = {it["ref"]: it for it in bom["items"]}
        for ref, it in by_ref.items():
            self.assertNotEqual(it["mpn"], "UNSPECIFIED", f"Missing MPN for {ref}")
            self.assertNotEqual(it["manufacturer"], "UNSPECIFIED", f"Missing Manufacturer for {ref}")

        # DS70005591D Table 2-1: L_CORE = 10uH, DCR < 1 ohm, Isat > 300 mA
        lcore = by_ref["L_CORE"]
        self.assertEqual(lcore["inductance_uh"], 10.0)
        self.assertLess(lcore["dcr_max_ohm"], 1.0)
        self.assertGreater(lcore["isat_ma"], 300.0)

        # DS70005591D Section 2.4: VDDCORE & SWVDD bulk >= 4.7 uF effective after DC bias
        self.assertGreaterEqual(by_ref["C_VCORE"]["dc_bias_eff_uf"], 4.7)
        self.assertGreaterEqual(by_ref["C_SWVDD_BULK"]["dc_bias_eff_uf"], 4.7)

    def test_artifacts_parity_qfn_ep_paste_and_xc_dsc_compile(self) -> None:
        st_e = p12.synthesize_arm_design(p12.ARM_SPECS[4])
        with tempfile.TemporaryDirectory(prefix="r6_g4_test_") as td:
            td_p = pathlib.Path(td)
            arts = p12.emit_design_artifacts_atomic(st_e, td_p)
            self.assertTrue(arts["bom_json"].is_file())
            self.assertTrue(arts["bom_csv"].is_file())

            pcb_txt = arts["pcb"].read_text(encoding="utf-8")
            sch_txt = arts["sch"].read_text(encoding="utf-8")
            self.assertIn("solder_paste_margin_ratio -0.2000", pcb_txt)
            self.assertIn("FID1", pcb_txt)
            self.assertIn("FID2", pcb_txt)
            self.assertIn("FID3", pcb_txt)
            self.assertIn("74479777310A", sch_txt)
            self.assertIn("GRM21BR71C106KE15L", sch_txt)
            self.assertIn("CL10B104KB8NNNC", sch_txt)

            par = p12.verify_sch_pcb_parity(
                arts["sch"], arts["pcb"], arts["pro"], st_e.pps_solution,
                c_path=arts["c"], mapping_json_path=arts["mapping_json"],
            )
            self.assertTrue(par["passed"], f"Parity failed: {par}")

            # Verify XC-DSC v4.00 compile/link if installed
            comp = p12.compile_pps_c99(arts["c"])
            if comp.get("xc_dsc_available"):
                self.assertTrue(comp.get("elf_linked"), f"XC-DSC link failed: {comp}")


if __name__ == "__main__":
    unittest.main()
