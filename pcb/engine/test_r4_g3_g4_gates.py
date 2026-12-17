#!/usr/bin/env python3
"""Round 4 G3 (Real dsPIC33AK512MPS506 Carrier) & G4 (Multi-Cap PDN) Gate Tests."""
from __future__ import annotations

import dataclasses
import math
import unittest

from pcb.engine import p12_codesign as p12
from pcb.engine import p12_device_dspic33ak512mps506 as dspic_dev
from pcb.engine import p13_electrical_engine as p13


class TestR4G3RealDsPicCarrier(unittest.TestCase):
    """Adversarial geometry, package-drawing, and 0805 passive verification for G3."""

    def test_g3_m7_official_drawing_unified_c04_483_and_c04_2483(self) -> None:
        self.assertEqual(p12.QFN64_M7_SPEC["package_outline_drawing"], "Microchip C04-483-M7 Rev F")
        self.assertEqual(p12.QFN64_M7_SPEC["land_pattern_drawing"], "Microchip C04-2483-M7 Rev F")
        self.assertEqual(p12.QFN64_M7_SPEC["ep_size_mm"], 5.50)
        self.assertEqual(dspic_dev.DATASHEET_REFERENCE["package_outline_drawing"], "Microchip C04-483-M7 Rev F")
        self.assertEqual(dspic_dev.DATASHEET_REFERENCE["land_pattern_drawing"], "Microchip C04-2483-M7 Rev F")
        # No stale RG/U6B/C04-260A references in QFN64_M7_SPEC
        spec_str = str(p12.QFN64_M7_SPEC)
        for bad in ("C04-260A", "U6B", "4.70"):
            self.assertNotIn(bad, spec_str)

    def test_g3_verify_qfn64_m7_passes_valid_and_rejects_all_adversarial_mutations(self) -> None:
        valid_pads = p12._build_qfn64_pads()
        res_ok = p12.verify_qfn64_m7_geometry(valid_pads)
        self.assertTrue(res_ok["passed"], res_ok)
        self.assertEqual(res_ok["violations"], [])
        self.assertAlmostEqual(res_ok["measured"]["ep_w_mm"], 5.50, places=3)
        self.assertAlmostEqual(res_ok["measured"]["min_pad_to_ep_gap_mm"], 1.275, places=3)

        # Mutation 1: EP shifted +20mm in X
        mut_ep_shift = [
            dataclasses.replace(p, dx=20.0) if p.num == "65" else p
            for p in valid_pads
        ]
        r1 = p12.verify_qfn64_m7_geometry(mut_ep_shift)
        self.assertFalse(r1["passed"])
        self.assertTrue(any("ep_not_centered" in v for v in r1["violations"]))

        # Mutation 2: Pad 32 width blown up to 3.0mm
        mut_pad32_w = [
            dataclasses.replace(p, w=3.0) if p.num == "32" else p
            for p in valid_pads
        ]
        r2 = p12.verify_qfn64_m7_geometry(mut_pad32_w)
        self.assertFalse(r2["passed"])
        self.assertTrue(any("pad_32_mismatch" in v for v in r2["violations"]))

        # Mutation 3: Pad 32 renamed to "31" (duplicate 31, missing 32)
        mut_dup31 = [
            dataclasses.replace(p, num="31") if p.num == "32" else p
            for p in valid_pads
        ]
        r3 = p12.verify_qfn64_m7_geometry(mut_dup31)
        self.assertFalse(r3["passed"])
        self.assertTrue(any("duplicate_pad_numbers" in v for v in r3["violations"]))
        self.assertTrue(any("missing_pad_numbers" in v for v in r3["violations"]))

        # Mutation 4: 90-degree rotated / flipped pad order (swap pad 1 and pad 17)
        p1 = next(p for p in valid_pads if p.num == "1")
        p17 = next(p for p in valid_pads if p.num == "17")
        mut_swap = [
            dataclasses.replace(p17, num="1") if p.num == "1" else (
                dataclasses.replace(p1, num="17") if p.num == "17" else p
            )
            for p in valid_pads
        ]
        r4 = p12.verify_qfn64_m7_geometry(mut_swap)
        self.assertFalse(r4["passed"])
        self.assertTrue(any("pad_1_mismatch" in v for v in r4["violations"]))

    def test_g3_l_core_and_c_vcore_use_real_0805_pads_not_0603(self) -> None:
        comps = p12.build_nominal_carrier_state().components
        for ref, exp_val, exp_fp in (
            ("L_CORE", "10uH", "Inductor_SMD:L_0805_2012Metric"),
            ("C_VCORE", "10uF", "Capacitor_SMD:C_0805_2012Metric"),
        ):
            c = comps[ref]
            self.assertEqual(c.value, exp_val)
            self.assertEqual(c.footprint, exp_fp)
            self.assertEqual(len(c.pads), 2)
            # Real 0805 pads: +/-0.95 mm spacing, 1.00 x 1.45 mm (NOT 0603 +/-0.80, 0.80 x 0.90)
            self.assertAlmostEqual(abs(c.pads[1].dx - c.pads[0].dx), 1.90, places=3)
            self.assertAlmostEqual(c.pads[0].w, 1.00, places=3)
            self.assertAlmostEqual(c.pads[0].h, 1.45, places=3)


class TestR4G4MultiCapPdnStrictSchemaAndParity(unittest.TestCase):
    """Strict PDN schema validation, analytical-SPICE parity, and perturbation sensitivity for G4."""

    def test_g4_rejects_unknown_c_f_key_and_invalid_values(self) -> None:
        # Unknown key 'c_f' (classic silent-drop bug) MUST raise ValueError in both analytical & SPICE
        bad_cf = [{"ref": "C_BULK", "c_f": 10e-6, "esr_ohm": 0.02, "esl_h": 0.8e-9}]
        with self.assertRaises(ValueError):
            p13.compute_distributed_pdn_sweep(
                reg_caps=bad_cf, local_caps=[], r_trace_ohm=0.05, l_loop_h=2e-9
            )
        with self.assertRaises(ValueError):
            p13.generate_pdn_spice_deck(
                rail_name="+3V3", reg_caps=bad_cf, local_caps=[], r_trace_ohm=0.05, l_loop_h=2e-9
            )
        # Missing, zero, negative, NaN, inf, bool values MUST raise ValueError
        for bad_cap in (
            {"ref": "C1"},
            {"ref": "C1", "farads": 0.0},
            {"ref": "C1", "farads": -1e-7},
            {"ref": "C1", "farads": float("nan")},
            {"ref": "C1", "farads": float("inf")},
            {"ref": "C1", "farads": True},
            {"ref": "C1", "farads": 1e-7, "esr_ohm": -0.01},
            {"ref": "C1", "farads": 1e-7, "esl_h": float("nan")},
        ):
            with self.assertRaises(ValueError):
                p13.validate_pdn_cap_list([bad_cap])

    def test_g4_multi_cap_parity_and_perturbation_changes_impedance(self) -> None:
        reg_caps = [
            {"ref": "C_BULK_10U", "farads": 10e-6, "esr_ohm": 0.015, "esl_h": 1.2e-9},
        ]
        local_caps = [
            {"ref": "C_DEC1_100N", "farads": 100e-9, "esr_ohm": 0.04, "esl_h": 0.6e-9},
            {"ref": "C_DEC2_100N", "farads": 100e-9, "esr_ohm": 0.04, "esl_h": 0.6e-9},
            {"ref": "C_HF_500P", "farads": 500e-12, "esr_ohm": 0.08, "esl_h": 0.4e-9},
        ]
        deck = p13.generate_pdn_spice_deck(
            rail_name="+3V3_MULTICAP",
            reg_caps=reg_caps,
            local_caps=local_caps,
            r_trace_ohm=0.08,
            l_loop_h=3.5e-9,
            plane_cap_f=250e-12,
            freq_start_hz=1e3,
            freq_stop_hz=5e8,
            points_per_decade=50,
        )
        parity = p13.verify_pdn_spice_deck_parity(
            deck, reg_caps=reg_caps, local_caps=local_caps, plane_cap_f=250e-12
        )
        self.assertTrue(parity["parity_ok"], parity)
        self.assertEqual(parity["reg_cap_count"], 1)
        self.assertEqual(parity["local_cap_count"], 3)

        # Perturbation proof: removing the 500pF HF cap MUST measurably shift Z_IC at 100 MHz
        z_full, _ = p13.evaluate_distributed_pdn_at_freq(
            100e6, reg_caps=reg_caps, local_caps=local_caps, r_trace_ohm=0.08, l_loop_h=3.5e-9, plane_cap_f=250e-12
        )
        z_no_hf, _ = p13.evaluate_distributed_pdn_at_freq(
            100e6, reg_caps=reg_caps, local_caps=local_caps[:-1], r_trace_ohm=0.08, l_loop_h=3.5e-9, plane_cap_f=250e-12
        )
        assert z_full is not None and z_no_hf is not None
        rel_diff = abs(abs(z_full) - abs(z_no_hf)) / max(abs(z_full), 1e-12)
        self.assertGreater(rel_diff, 0.05, f"Expected >5% Z shift at 100 MHz, got {rel_diff:.4f}")


if __name__ == "__main__":
    unittest.main()
