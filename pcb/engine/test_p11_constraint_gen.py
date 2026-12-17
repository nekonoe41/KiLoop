#!/usr/bin/env python3
"""Comprehensive unit tests for Phase 11 Schematic -> Electrical Constraint Compiler.

Verifies:
  1. Byte-identical determinism across repeated API and CLI executions.
  2. 100% provenance tags on every constraint across HARD, SOFT, and UNKNOWN tiers.
  3. 0 heuristic rules in HARD (enforced by compiler & fail-closed validator).
  4. Fail-closed UNKNOWN quarantine and sign-off blocking (ADVISORY vs SIGN_OFF_BLOCKING,
     including high-speed/USB/stackup/undriven power_in/unverified cross-domain/broken DRU).
  5. Strict offline datasheet cache epistemic gate (`quality >= 75` AND `stale == False`;
     rejects `quality == 74`, hash-mismatched PDF, and missing PDF).
  6. Authoritative `.kicad_pro`, `.kicad_dru`, KiCad schematic directives, and locked
     `dsPIC33AK512MPS506` MCU pin table (fixed non-PPS locks + 5V-tolerance exclusions).
  7. Full 8-class net/component taxonomy + all topology-backed SOFT preferences
     (decoupling loop, buck hot-loop, crystal length, clock return-path continuity).
  8. Human-rule precedence (user rules override derived rules, narrow default netclasses,
     resolve UNKNOWNs, and cannot waive SIGN_OFF_BLOCKING as advisory).
  9. End-to-end testing on Phase 9 fixtures (D5, D6, D7, D8 clean & defect) + CLI rc=0/2.
"""
from __future__ import annotations

import copy
import hashlib
import json
import pathlib
import subprocess
import sys
import tempfile
import unittest
from typing import Any, Dict, List, Optional, Sequence, Tuple

ENGINE_DIR = pathlib.Path(__file__).resolve().parent
if str(ENGINE_DIR) not in sys.path:
    sys.path.insert(0, str(ENGINE_DIR))

import p11_constraint_gen as p11  # noqa: E402
import test_p9_defect_suite as p9_fixtures  # noqa: E402


# ---------------------------------------------------------------------------
# Helpers: offline datasheet cache builder & mixed-signal schematic builder
# ---------------------------------------------------------------------------


def _write_offline_datasheet_cache(
    base_dir: pathlib.Path,
    *,
    mpn: str,
    manufacturer: str = "TestSemi",
    family: str = "generic_ic",
    quality_score: Optional[int] = 85,
    pdf_bytes: bytes = b"%PDF-1.4\n% deterministic test pdf\n",
    write_pdf: bool = True,
    mutate_pdf_after_hash: bool = False,
    pins: Optional[List[Dict[str, Any]]] = None,
    regulator: Optional[Dict[str, Any]] = None,
) -> pathlib.Path:
    """Create an offline `datasheets/extracted/<mpn>.json` + sibling PDF matching `cache_reader.py`."""
    ds_root = base_dir / "datasheets"
    extracted_dir = ds_root / "extracted"
    extracted_dir.mkdir(parents=True, exist_ok=True)

    pdf_name = f"{mpn}.pdf"
    pdf_path = ds_root / pdf_name
    pdf_sha = f"sha256:{hashlib.sha256(pdf_bytes).hexdigest()}"
    if write_pdf:
        pdf_path.write_bytes(pdf_bytes + b"\n% mutated" if mutate_pdf_after_hash else pdf_bytes)

    categories: List[str] = ["regulator"] if regulator is not None else []
    payload: Dict[str, Any] = {
        "schema_version": {
            "base": "1.0",
            "categories": {"regulator": "0.4"} if regulator is not None else {},
        },
        "source": {
            "manufacturer": manufacturer,
            "mpn": mpn,
            "sha256": pdf_sha,
            "local_path": pdf_name,
            "datasheet_revision": "Rev A",
        },
        "extraction": {
            "extracted_at": "2026-01-01T00:00:00Z",
            "extractor_schema_version": "1.0",
            "quality_score": quality_score,
        },
        "base": {
            "family": family,
            "package": {"code": "SOIC-8", "pin_count": 8},
            "absolute_max": {},
            "recommended_operating": {},
            "pinout": pins or [],
        },
        "categories": categories,
    }
    if regulator is not None:
        payload["regulator"] = regulator

    (extracted_dir / f"{mpn}.json").write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return extracted_dir


def _build_full_8class_schematic(*, include_5v_driver_on_non5v_mcu_pin: bool = False) -> Dict[str, str]:
    """Build a deterministic KiCad schematic exercising all 8 taxonomy classes,
    crystal + buck + decoupling + protection + locked dsPIC33AK512MPS506 + name-only rail.
    """
    tag = f"p11.full8.{'5v' if include_5v_driver_on_non5v_mcu_pin else '3v3'}"

    lib_mcu = p9_fixtures._fmt_lib_symbol(
        "MCU_Microchip:dsPIC33AK512MPS506",
        [
            ("5", "VDD_6", "power_in", -10.16, 12.70, 0),
            ("4", "VSS_6", "power_in", -10.16, 7.62, 0),
            ("64", "MCLR", "input", -10.16, 2.54, 0),
            ("3", "RA1_PGC2", "bidirectional", -10.16, -2.54, 0),
            ("40", "RC1_OSCI", "input", -10.16, -7.62, 0),
            ("39", "RC0_OSCO", "output", -10.16, -12.70, 0),
            ("14", "RA4_AD1AN1", "input", 10.16, 12.70, 180),
            ("12", "RA2_AD1AN0", "input", 10.16, 7.62, 180),
            ("33", "RC8_RP41", "output", 10.16, 2.54, 180),
            ("34", "RC9_RP42", "output", 10.16, -2.54, 180),
            ("35", "RC6_RP39", "bidirectional", 10.16, -7.62, 180),
            ("36", "RC7_RP40", "bidirectional", 10.16, -12.70, 180),
        ],
        ref_prefix="U",
    )
    lib_buck = p9_fixtures._fmt_lib_symbol(
        "Regulator_Switching:TPS54302",
        [
            ("1", "GND", "power_in", -7.62, -2.54, 0),
            ("2", "SW", "output", 7.62, 2.54, 180),
            ("3", "VIN", "power_in", -7.62, 2.54, 0),
            ("4", "FB", "input", 7.62, -2.54, 180),
        ],
        ref_prefix="U",
    )
    lib_drv = p9_fixtures._fmt_lib_symbol(
        "Logic:DriverIC",
        [
            ("1", "VDD", "power_in", -7.62, 2.54, 0),
            ("2", "GND", "power_in", -7.62, -2.54, 0),
            ("3", "OUT", "output", 7.62, 0.0, 180),
        ],
        ref_prefix="U",
    )
    lib_xtal = p9_fixtures._fmt_lib_symbol(
        "Device:Crystal",
        [("1", "1", "passive", -2.54, 0.0, 0), ("2", "2", "passive", 2.54, 0.0, 180)],
        ref_prefix="Y",
    )
    lib_c = p9_fixtures._fmt_lib_symbol(
        "Device:C",
        [("1", "~", "passive", 0.0, 2.54, 270), ("2", "~", "passive", 0.0, -2.54, 90)],
        ref_prefix="C",
    )
    lib_l = p9_fixtures._fmt_lib_symbol(
        "Device:L",
        [("1", "1", "passive", -2.54, 0.0, 0), ("2", "2", "passive", 2.54, 0.0, 180)],
        ref_prefix="L",
    )
    lib_r = p9_fixtures._fmt_lib_symbol(
        "Device:R",
        [("1", "~", "passive", -2.54, 0.0, 0), ("2", "~", "passive", 2.54, 0.0, 180)],
        ref_prefix="R",
    )
    lib_fuse = p9_fixtures._fmt_lib_symbol(
        "Device:Fuse",
        [("1", "~", "passive", -2.54, 0.0, 0), ("2", "~", "passive", 2.54, 0.0, 180)],
        ref_prefix="F",
    )
    lib_tvs = p9_fixtures._fmt_lib_symbol(
        "Device:D_TVS",
        [("1", "A1", "passive", 0.0, 2.54, 270), ("2", "A2", "passive", 0.0, -2.54, 90)],
        ref_prefix="D",
    )
    lib_p3v3 = p9_fixtures._fmt_lib_symbol("power:+3V3", [("1", "+3V3", "power_in", 0.0, 0.0, 90)], ref_prefix="#PWR", is_power=True)
    lib_p5v = p9_fixtures._fmt_lib_symbol("power:+5V", [("1", "+5V", "power_in", 0.0, 0.0, 90)], ref_prefix="#PWR", is_power=True)
    lib_p12 = p9_fixtures._fmt_lib_symbol("power:+12V", [("1", "+12V", "power_in", 0.0, 0.0, 90)], ref_prefix="#PWR", is_power=True)
    lib_gnd = p9_fixtures._fmt_lib_symbol("power:GND", [("1", "GND", "power_in", 0.0, 0.0, 90)], ref_prefix="#PWR", is_power=True)
    lib_pflag = p9_fixtures._fmt_lib_symbol("power:PWR_FLAG", [("1", "pwr", "power_out", 0.0, 0.0, 90)], ref_prefix="#FLG", is_power=True)

    # Place symbols cleanly on separate rows so no accidental wire intersections happen
    u1_s, _ = p9_fixtures._fmt_sch_symbol(
        tag + ".u1", "MCU_Microchip:dsPIC33AK512MPS506", "U1", "dsPIC33AK512MPS506",
        "Package_DFN_QFN:QFN-64_9x9mm_P0.5mm", 127.0, 76.2,
        ["5", "4", "64", "3", "40", "39", "14", "12", "33", "34", "35", "36"],
    )
    u2_s, _ = p9_fixtures._fmt_sch_symbol(
        tag + ".u2", "Regulator_Switching:TPS54302", "U2", "TPS54302",
        "Package_TO_SOT_SMD:SOT-23-6", 50.8, 38.1, ["1", "2", "3", "4"],
    )
    l1_s, _ = p9_fixtures._fmt_sch_symbol(
        tag + ".l1", "Device:L", "L1", "4.7uH", "Inductor_SMD:L_0805_2012Metric", 68.58, 35.56, ["1", "2"]
    )
    c1_s, _ = p9_fixtures._fmt_sch_symbol(
        tag + ".c1", "Device:C", "C1", "10uF", "Capacitor_SMD:C_0805_2012Metric", 35.56, 38.1, ["1", "2"]
    )
    c2_s, _ = p9_fixtures._fmt_sch_symbol(
        tag + ".c2", "Device:C", "C2", "100nF", "Capacitor_SMD:C_0402_1005Metric", 96.52, 63.5, ["1", "2"]
    )
    y1_s, _ = p9_fixtures._fmt_sch_symbol(
        tag + ".y1", "Device:Crystal", "Y1", "8MHz", "Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm", 96.52, 86.36, ["1", "2"]
    )
    c3_s, _ = p9_fixtures._fmt_sch_symbol(
        tag + ".c3", "Device:C", "C3", "18pF", "Capacitor_SMD:C_0402_1005Metric", 88.90, 91.44, ["1", "2"]
    )
    c4_s, _ = p9_fixtures._fmt_sch_symbol(
        tag + ".c4", "Device:C", "C4", "18pF", "Capacitor_SMD:C_0402_1005Metric", 104.14, 91.44, ["1", "2"]
    )
    f1_s, _ = p9_fixtures._fmt_sch_symbol(
        tag + ".f1", "Device:Fuse", "F1", "2A", "Fuse:Fuse_1206_3216Metric", 22.86, 35.56, ["1", "2"]
    )
    d1_s, _ = p9_fixtures._fmt_sch_symbol(
        tag + ".d1", "Device:D_TVS", "D1", "SMBJ12A", "Diode_SMD:D_SMB", 27.94, 38.1, ["1", "2"]
    )
    r1_s, _ = p9_fixtures._fmt_sch_symbol(
        tag + ".r1", "Device:R", "R1", "10k", "Resistor_SMD:R_0402_1005Metric", 162.56, 63.5, ["1", "2"]
    )
    # Optional 5V or 3.3V driver IC feeding U1 pin 12 (RB0_RP16, five_v_tolerant=False on dsPIC33AK512MPS506!)
    u3_s, _ = p9_fixtures._fmt_sch_symbol(
        tag + ".u3", "Logic:DriverIC", "U3", "EXT_DRV", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", 177.8, 76.2, ["1", "2", "3"]
    )

    syms = [u1_s, u2_s, l1_s, c1_s, c2_s, y1_s, c3_s, c4_s, f1_s, d1_s, r1_s, u3_s]
    # Power symbols + PWR_FLAGs
    p12_s, _ = p9_fixtures._fmt_sch_symbol(tag + ".p12", "power:+12V", "#PWR01", "+12V", "", 35.56, 30.48, ["1"], is_power=True)
    fl12_s, _ = p9_fixtures._fmt_sch_symbol(tag + ".fl12", "power:PWR_FLAG", "#FLG01", "PWR_FLAG", "", 30.48, 30.48, ["1"], is_power=True)
    p3a_s, _ = p9_fixtures._fmt_sch_symbol(tag + ".p3a", "power:+3V3", "#PWR02", "+3V3", "", 76.20, 30.48, ["1"], is_power=True)
    fl3_s, _ = p9_fixtures._fmt_sch_symbol(tag + ".fl3", "power:PWR_FLAG", "#FLG02", "PWR_FLAG", "", 81.28, 30.48, ["1"], is_power=True)
    p3b_s, _ = p9_fixtures._fmt_sch_symbol(tag + ".p3b", "power:+3V3", "#PWR03", "+3V3", "", 96.52, 55.88, ["1"], is_power=True)
    pg1_s, _ = p9_fixtures._fmt_sch_symbol(tag + ".pg1", "power:GND", "#PWR04", "GND", "", 35.56, 45.72, ["1"], is_power=True)
    flg_s, _ = p9_fixtures._fmt_sch_symbol(tag + ".flg", "power:PWR_FLAG", "#FLG03", "PWR_FLAG", "", 30.48, 45.72, ["1"], is_power=True)
    pg2_s, _ = p9_fixtures._fmt_sch_symbol(tag + ".pg2", "power:GND", "#PWR05", "GND", "", 96.52, 71.12, ["1"], is_power=True)
    pg3_s, _ = p9_fixtures._fmt_sch_symbol(tag + ".pg3", "power:GND", "#PWR06", "GND", "", 96.52, 96.52, ["1"], is_power=True)
    pg4_s, _ = p9_fixtures._fmt_sch_symbol(tag + ".pg4", "power:GND", "#PWR07", "GND", "", 170.18, 81.28, ["1"], is_power=True)

    u3_rail_lib = "power:+5V" if include_5v_driver_on_non5v_mcu_pin else "power:+3V3"
    u3_rail_val = "+5V" if include_5v_driver_on_non5v_mcu_pin else "+3V3"
    p_u3_s, _ = p9_fixtures._fmt_sch_symbol(tag + ".pu3", u3_rail_lib, "#PWR08", u3_rail_val, "", 170.18, 68.58, ["1"], is_power=True)
    syms.extend([p12_s, fl12_s, p3a_s, fl3_s, p3b_s, pg1_s, flg_s, pg2_s, pg3_s, pg4_s, p_u3_s])
    if include_5v_driver_on_non5v_mcu_pin:
        fl5_s, _ = p9_fixtures._fmt_sch_symbol(tag + ".fl5", "power:PWR_FLAG", "#FLG04", "PWR_FLAG", "", 165.10, 68.58, ["1"], is_power=True)
        syms.append(fl5_s)

    wires = [
        # Buck +12V input with fuse F1 & TVS D1 & input cap C1
        p9_fixtures._fmt_wire(tag + ".w12_0", 30.48, 30.48, 35.56, 30.48),
        p9_fixtures._fmt_wire(tag + ".w12_1", 35.56, 30.48, 35.56, 35.56),
        p9_fixtures._fmt_wire(tag + ".w12_2", 35.56, 35.56, 43.18, 35.56),
        p9_fixtures._fmt_wire(tag + ".w12_3", 25.40, 35.56, 27.94, 35.56),
        p9_fixtures._fmt_wire(tag + ".w12_4", 27.94, 35.56, 35.56, 35.56),
        # F1 pin 1 at (20.32, 35.56) -> name-only rail VDD_AUX (NO power symbol!)
        p9_fixtures._fmt_wire(tag + ".waux", 12.70, 35.56, 20.32, 35.56),
        # Buck SW -> L1 -> +3V3
        p9_fixtures._fmt_wire(tag + ".wsw", 58.42, 35.56, 66.04, 35.56),
        p9_fixtures._fmt_wire(tag + ".w3_1", 71.12, 35.56, 73.66, 35.56),
        p9_fixtures._fmt_wire(tag + ".w3_2", 73.66, 35.56, 76.20, 35.56),
        p9_fixtures._fmt_wire(tag + ".w3_3", 76.20, 35.56, 76.20, 30.48),
        p9_fixtures._fmt_wire(tag + ".w3_4", 76.20, 30.48, 81.28, 30.48),
        p9_fixtures._fmt_wire(tag + ".wfb1", 58.42, 40.64, 73.66, 40.64),
        p9_fixtures._fmt_wire(tag + ".wfb2", 73.66, 40.64, 73.66, 35.56),
        # Buck GND
        p9_fixtures._fmt_wire(tag + ".wg1_0", 30.48, 45.72, 35.56, 45.72),
        p9_fixtures._fmt_wire(tag + ".wg1_1", 27.94, 40.64, 27.94, 45.72),
        p9_fixtures._fmt_wire(tag + ".wg1_2", 27.94, 45.72, 35.56, 45.72),
        p9_fixtures._fmt_wire(tag + ".wg1_3", 35.56, 40.64, 35.56, 45.72),
        p9_fixtures._fmt_wire(tag + ".wg1_4", 35.56, 45.72, 43.18, 45.72),
        p9_fixtures._fmt_wire(tag + ".wg1_5", 43.18, 40.64, 43.18, 45.72),
        # MCU U1 power & decoupling C2: U1.1=(116.84, 63.50), U1.2=(116.84, 68.58), C2.1=(96.52, 60.96), C2.2=(96.52, 66.04)
        p9_fixtures._fmt_wire(tag + ".wm3_1", 96.52, 55.88, 96.52, 60.96),
        p9_fixtures._fmt_wire(tag + ".wm3_2", 96.52, 60.96, 116.84, 60.96),
        p9_fixtures._fmt_wire(tag + ".wm3_3", 116.84, 60.96, 116.84, 63.50),
        p9_fixtures._fmt_wire(tag + ".wmg_1", 96.52, 66.04, 96.52, 68.58),
        p9_fixtures._fmt_wire(tag + ".wmg_2", 96.52, 68.58, 96.52, 71.12),
        p9_fixtures._fmt_wire(tag + ".wmg_3", 96.52, 68.58, 116.84, 68.58),
        # MCU Reset/Debug: U1.3=(116.84, 73.66) MCLR, U1.4=(116.84, 78.74) PGC1
        p9_fixtures._fmt_wire(tag + ".wmclr", 106.68, 73.66, 116.84, 73.66),
        p9_fixtures._fmt_wire(tag + ".wpgc1", 106.68, 78.74, 116.84, 78.74),
        # MCU Crystal Y1 + load caps C3/C4: U1.6=(116.84, 83.82) OSCI, U1.7=(116.84, 88.90) OSCO
        # Y1.1=(93.98, 86.36), Y1.2=(99.06, 86.36), C3.1=(88.90, 88.90), C3.2=(88.90, 93.98), C4.1=(104.14, 88.90), C4.2=(104.14, 93.98)
        p9_fixtures._fmt_wire(tag + ".wosci1", 88.90, 83.82, 116.84, 83.82),
        p9_fixtures._fmt_wire(tag + ".wosci2", 88.90, 83.82, 88.90, 86.36),
        p9_fixtures._fmt_wire(tag + ".wosci3", 88.90, 86.36, 93.98, 86.36),
        p9_fixtures._fmt_wire(tag + ".wosci4", 88.90, 86.36, 88.90, 88.90),
        p9_fixtures._fmt_wire(tag + ".wosco1", 99.06, 86.36, 104.14, 86.36),
        p9_fixtures._fmt_wire(tag + ".wosco2", 104.14, 86.36, 104.14, 88.90),
        p9_fixtures._fmt_wire(tag + ".wosco3", 104.14, 88.90, 116.84, 88.90),
        p9_fixtures._fmt_wire(tag + ".wxg1", 88.90, 93.98, 88.90, 96.52),
        p9_fixtures._fmt_wire(tag + ".wxg2", 88.90, 96.52, 96.52, 96.52),
        p9_fixtures._fmt_wire(tag + ".wxg3", 96.52, 96.52, 104.14, 96.52),
        p9_fixtures._fmt_wire(tag + ".wxg4", 104.14, 93.98, 104.14, 96.52),
        # MCU right-side pins: U1.10=(137.16, 63.50) RA0_AN0 -> R1(160.02, 63.50), R1.2=(165.10, 63.50)
        p9_fixtures._fmt_wire(tag + ".wan0", 137.16, 63.50, 160.02, 63.50),
        p9_fixtures._fmt_wire(tag + ".wvref", 165.10, 63.50, 172.72, 63.50),
        # U1.12=(137.16, 68.58) RB0_RP16 <- U3.3=(185.42, 76.20) via named label EXT_SIG
        p9_fixtures._fmt_wire(tag + ".wrb0", 137.16, 68.58, 152.40, 68.58),
        p9_fixtures._fmt_wire(tag + ".wu3out", 185.42, 76.20, 193.04, 76.20),
        # U3 power: U3.1=(170.18, 73.66), U3.2=(170.18, 78.74)
        p9_fixtures._fmt_wire(tag + ".wu3p", 170.18, 68.58, 170.18, 73.66),
        p9_fixtures._fmt_wire(tag + ".wu3g", 170.18, 78.74, 170.18, 81.28),
        # U1.20=(137.16, 73.66) SPI1_SCK, U1.21=(137.16, 78.74) SPI1_MOSI, U1.22=(137.16, 83.82) USB_DP, U1.23=(137.16, 88.90) USB_DM
        p9_fixtures._fmt_wire(tag + ".wsck", 137.16, 73.66, 152.40, 73.66),
        p9_fixtures._fmt_wire(tag + ".wmosi", 137.16, 78.74, 152.40, 78.74),
        p9_fixtures._fmt_wire(tag + ".wudp", 137.16, 83.82, 152.40, 83.82),
        p9_fixtures._fmt_wire(tag + ".wudm", 137.16, 88.90, 152.40, 88.90),
    ]
    if include_5v_driver_on_non5v_mcu_pin:
        wires.append(p9_fixtures._fmt_wire(tag + ".wfl5", 165.10, 68.58, 170.18, 68.58))

    labels = [
        p9_fixtures._fmt_label(tag + ".laux", "VDD_AUX", 15.24, 35.56),
        p9_fixtures._fmt_label(tag + ".lsw", "SW", 62.23, 35.56),
        p9_fixtures._fmt_label(tag + ".lmclr", "MCLR", 109.22, 73.66),
        p9_fixtures._fmt_label(tag + ".lpgc1", "PGC1", 109.22, 78.74),
        p9_fixtures._fmt_label(tag + ".losci", "OSCI", 109.22, 83.82),
        p9_fixtures._fmt_label(tag + ".losco", "OSCO", 109.22, 88.90),
        p9_fixtures._fmt_label(tag + ".lan0", "ADC_IN0", 147.32, 63.50),
        p9_fixtures._fmt_label(tag + ".lvref", "VREF_ADC", 170.18, 63.50),
        p9_fixtures._fmt_label(tag + ".lrb0", "EXT_SIG", 147.32, 68.58),
        p9_fixtures._fmt_label(tag + ".lu3o", "EXT_SIG", 190.50, 76.20),
        p9_fixtures._fmt_label(tag + ".lsck", "SPI1_SCK", 147.32, 73.66),
        p9_fixtures._fmt_label(tag + ".lmosi", "SPI1_MOSI", 147.32, 78.74),
        p9_fixtures._fmt_label(tag + ".ludp", "USB_DP", 147.32, 83.82),
        p9_fixtures._fmt_label(tag + ".ludm", "USB_DM", 147.32, 88.90),
    ]

    sch = p9_fixtures._build_kicad_sch(
        tag,
        [lib_mcu, lib_buck, lib_drv, lib_xtal, lib_c, lib_l, lib_r, lib_fuse, lib_tvs, lib_p3v3, lib_p5v, lib_p12, lib_gnd, lib_pflag],
        syms,
        wires,
        labels,
    )
    return {
        "sch": sch,
        "pro": p9_fixtures._build_kicad_pro(clearance_mm=0.20, min_track_width_mm=0.15),
    }


def _assert_epistemic_invariants(tc: unittest.TestCase, doc: Dict[str, Any]) -> None:
    """Assert universal Phase 11 invariants on every compiled `constraints.json`."""
    p11.validate_constraints_document(doc)
    tc.assertEqual(doc["schema_version"], 1)
    tc.assertTrue(doc["zero_llm"])
    tc.assertEqual(doc["datasheet_min_quality"], 75)
    tc.assertTrue(doc["upstream"]["commit_verified"])
    tc.assertEqual(doc["summary"]["heuristic_rules_in_hard"], 0)
    tc.assertEqual(doc["summary"]["provenance_coverage_pct"], 100.0)

    hard = doc["constraints"]["hard"]
    soft = doc["constraints"]["soft"]
    unk = doc["constraints"]["unknown"]
    ids = [x["id"] for x in hard + soft + unk]
    tc.assertEqual(len(ids), len(set(ids)), "Constraint IDs must be disjoint across tiers")

    for h in hard:
        tc.assertEqual(h["tier"], "HARD")
        tc.assertIn(h["provenance"]["authority_kind"], p11.HARD_AUTHORITY_KINDS)
        tc.assertIn(h["provenance"]["input_authority"], p11.HARD_AUTHORITY_KINDS)
        tc.assertEqual(h["provenance"]["assumptions"], [], f"HARD constraint must have 0 assumptions: {h}")
        tc.assertIn("formula_source", h["provenance"])
        tc.assertTrue(h["provenance"]["applicability_scope"])
        tc.assertTrue(h["provenance"]["is_authoritative"])
        tc.assertFalse(h["provenance"]["is_heuristic"])
    for s in soft:
        tc.assertEqual(s["tier"], "SOFT")
        tc.assertTrue(s["never_overrides_hard"])
        tc.assertGreater(s["weight"], 0.0)
        tc.assertLessEqual(s["weight"], 1.0)
        tc.assertIn("input_authority", s["provenance"])
        tc.assertIn("formula_source", s["provenance"])
        tc.assertIsInstance(s["provenance"]["assumptions"], list)
        tc.assertTrue(s["provenance"]["applicability_scope"])
    for u in unk:
        tc.assertEqual(u["tier"], "UNKNOWN")
        tc.assertTrue(u["missing_authority"])
        tc.assertIn(u["impact"], ("ADVISORY", "SIGN_OFF_BLOCKING"))
        tc.assertIn("input_authority", u["provenance"])
        tc.assertIn("formula_source", u["provenance"])
        tc.assertIsInstance(u["provenance"]["assumptions"], list)
        tc.assertTrue(u["provenance"]["applicability_scope"])


# ---------------------------------------------------------------------------
# Test Suite
# ---------------------------------------------------------------------------


class TestP11ConstraintCompiler(unittest.TestCase):
    def test_byte_identical_determinism_api_and_cli(self) -> None:
        files = p9_fixtures.make_d5_spi_gnd_slot(False)
        with tempfile.TemporaryDirectory(prefix="p11_det_") as td:
            tdp = pathlib.Path(td)
            pcb_p, sch_p = p9_fixtures._write_fixture_pair(tdp, "d5_clean", files)
            assert sch_p is not None

            doc1 = p11.compile_constraints(schematic_path=sch_p, pcb_path=pcb_p)
            doc2 = p11.compile_constraints(schematic_path=sch_p, pcb_path=pcb_p)
            _assert_epistemic_invariants(self, doc1)

            bytes1 = p11.serialize_constraints_json(doc1).encode("utf-8")
            bytes2 = p11.serialize_constraints_json(doc2).encode("utf-8")
            self.assertEqual(bytes1, bytes2, "API serialization must be 100% byte-identical across runs")
            self.assertEqual(doc1["deterministic_sha256"], doc2["deterministic_sha256"])

            # CLI byte-identical check
            out1 = tdp / "out1.json"
            out2 = tdp / "out2.json"
            for out_p in (out1, out2):
                proc = subprocess.run(
                    [
                        sys.executable,
                        str(ENGINE_DIR / "p11_constraint_gen.py"),
                        "--schematic",
                        str(sch_p),
                        "--pcb",
                        str(pcb_p),
                        "--output",
                        str(out_p),
                        "--strict",
                    ],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(proc.returncode, 0, f"CLI failed: {proc.stderr}")
            self.assertEqual(out1.read_bytes(), out2.read_bytes(), "CLI output files must be byte-identical")
            self.assertEqual(out1.read_bytes(), bytes1)

    def test_validator_rejects_heuristic_in_hard_and_missing_provenance(self) -> None:
        files = p9_fixtures.make_d5_spi_gnd_slot(False)
        with tempfile.TemporaryDirectory(prefix="p11_guard_") as td:
            pcb_p, sch_p = p9_fixtures._write_fixture_pair(pathlib.Path(td), "d5", files)
            assert sch_p is not None
            doc = p11.compile_constraints(schematic_path=sch_p, pcb_path=pcb_p)
            _assert_epistemic_invariants(self, doc)

            # Mutate: inject heuristic rule into HARD -> MUST fail closed
            bad_heur = copy.deepcopy(doc)
            bad_heur["constraints"]["hard"].append(
                {
                    "id": "HARD-9999",
                    "tier": "HARD",
                    "enforcement": "DRC_MANDATORY_FAIL_ON_VIOLATION",
                    "constraint_type": "guessed_width",
                    "nets": ["+3V3"],
                    "components": [],
                    "parameters": {"min_width_mm": 0.5},
                    "provenance": {
                        "authority_kind": "name_heuristic",
                        "is_authoritative": False,
                        "is_heuristic": True,
                        "source": "guess",
                        "source_sha256": None,
                        "detail": "heuristic guess",
                    },
                }
            )
            with self.assertRaises(ValueError):
                p11.validate_constraints_document(bad_heur)

            # Mutate: drop provenance -> MUST fail closed
            bad_prov = copy.deepcopy(doc)
            del bad_prov["constraints"]["soft"][0]["provenance"]
            with self.assertRaises(ValueError):
                p11.validate_constraints_document(bad_prov)

            # Mutate: inject assumption-backed rule into HARD -> MUST fail closed (G4)
            bad_assump = copy.deepcopy(doc)
            bad_assump["constraints"]["hard"].append(
                {
                    "id": "HARD-9998",
                    "tier": "HARD",
                    "enforcement": "DRC_MANDATORY_FAIL_ON_VIOLATION",
                    "constraint_type": "power_trace_width_ipc2152",
                    "nets": ["+3V3"],
                    "components": [],
                    "parameters": {"min_width_mm": 0.5},
                    "provenance": {
                        "authority_kind": "human_rule",
                        "input_authority": "human_rule",
                        "formula_source": "IPC-2152/IPC-2221",
                        "assumptions": ["copper_oz=1.0_assumed"],
                        "applicability_scope": "net:+3V3",
                        "is_authoritative": True,
                        "is_heuristic": False,
                        "source": "human",
                        "source_sha256": None,
                        "detail": "assumed copper weight",
                    },
                }
            )
            with self.assertRaises(ValueError):
                p11.validate_constraints_document(bad_assump)

            # Mutate: SIGN_OFF_BLOCKING UNKNOWN with gate == READY -> MUST fail closed
            bad_gate = copy.deepcopy(doc)
            bad_gate["constraints"]["unknown"].append(
                {
                    "id": "UNK-9999",
                    "tier": "UNKNOWN",
                    "constraint_type": "high_speed_interface_grade",
                    "nets": ["USB_DP", "USB_DM"],
                    "components": [],
                    "missing_authority": ["usb_speed"],
                    "impact": "SIGN_OFF_BLOCKING",
                    "reason": "unresolved",
                    "blocks_claims": ["high_speed_signoff"],
                    "provenance": {
                        "authority_kind": "missing_authority",
                        "input_authority": "missing_authority",
                        "formula_source": None,
                        "assumptions": [],
                        "applicability_scope": "unverified_quarantine",
                        "is_authoritative": False,
                        "is_heuristic": False,
                        "source": "test",
                        "source_sha256": None,
                        "detail": "test",
                    },
                }
            )
            bad_gate["gate"]["sign_off_status"] = "READY"
            with self.assertRaises(ValueError):
                p11.validate_constraints_document(bad_gate)

    def test_phase9_d5_spi_fixture(self) -> None:
        files = p9_fixtures.make_d5_spi_gnd_slot(False)
        with tempfile.TemporaryDirectory(prefix="p11_d5_") as td:
            pcb_p, sch_p = p9_fixtures._write_fixture_pair(pathlib.Path(td), "d5", files)
            assert sch_p is not None
            doc = p11.compile_constraints(schematic_path=sch_p, pcb_path=pcb_p)
            _assert_epistemic_invariants(self, doc)

            by_cls = doc["classification"]["by_class"]
            self.assertIn("SPI_SCK", by_cls["clock_high_speed"]["nets"])
            self.assertIn("SPI_SCK", by_cls["communication_bus"]["nets"])
            self.assertIn("+3V3", by_cls["power_gnd"]["nets"])
            self.assertIn("GND", by_cls["power_gnd"]["nets"])
            self.assertTrue({"C1", "C2"} <= set(by_cls["decoupling_protection"]["components"]))

            hard_types = {h["constraint_type"] for h in doc["constraints"]["hard"]}
            self.assertIn("board_min_clearance", hard_types)
            self.assertIn("board_min_track_width", hard_types)
            self.assertIn("net_track_width_min", hard_types)

            soft_types = {s["constraint_type"] for s in doc["constraints"]["soft"]}
            self.assertIn("decoupling_loop_length", soft_types)
            self.assertIn("clock_return_path_continuity", soft_types)

            # With explicit stackup and non-switching rail, only ADVISORY power_rail_current_budget exists
            self.assertEqual(doc["gate"]["sign_off_status"], "READY")
            self.assertEqual(doc["gate"]["sign_off_blocking_unknown_count"], 0)
            self.assertTrue(any(u["constraint_type"] == "power_rail_current_budget" and u["impact"] == "ADVISORY" for u in doc["constraints"]["unknown"]))

    def test_phase9_d6_usb_diff_pair_fail_closed_and_resolution(self) -> None:
        files = p9_fixtures.make_d6_diff_pair_skew(False)
        with tempfile.TemporaryDirectory(prefix="p11_d6_") as td:
            tdp = pathlib.Path(td)
            pcb_p, sch_p = p9_fixtures._write_fixture_pair(tdp, "d6", files)
            assert sch_p is not None

            # Without speed authority -> USB_DP/USB_DM speed MUST be quarantined as SIGN_OFF_BLOCKING UNKNOWN!
            doc_blocked = p11.compile_constraints(schematic_path=sch_p, pcb_path=pcb_p)
            _assert_epistemic_invariants(self, doc_blocked)
            self.assertIn("USB_DP", doc_blocked["classification"]["by_class"]["differential_pair"]["nets"])
            self.assertIn("USB_DM", doc_blocked["classification"]["by_class"]["differential_pair"]["nets"])
            self.assertEqual(doc_blocked["gate"]["sign_off_status"], "BLOCKED")
            self.assertFalse(doc_blocked["gate"]["feasibility_claims_allowed"])

            hs_unks = [u for u in doc_blocked["constraints"]["unknown"] if u["constraint_type"] == "high_speed_interface_grade"]
            self.assertEqual(len(hs_unks), 1)
            self.assertEqual(hs_unks[0]["impact"], "SIGN_OFF_BLOCKING")
            self.assertEqual(hs_unks[0]["nets"], ["USB_DM", "USB_DP"])
            # 0 guessed diff_pair_skew_max in HARD
            self.assertFalse(any(h["constraint_type"] == "diff_pair_skew_max" for h in doc_blocked["constraints"]["hard"]))

            gate_hs = p11.evaluate_signoff_gate(doc_blocked, claim_scope="high_speed")
            self.assertEqual(gate_hs["status"], "BLOCKED")
            self.assertFalse(gate_hs["allowed"])

            # G4: Speed-name-only human declaration MUST NOT promote internal skew table to HARD!
            doc_name_only = p11.compile_constraints(
                schematic_path=sch_p,
                pcb_path=pcb_p,
                human_rules={"author": "rev_lead", "interface_speeds": {"USB_DP/USB_DM": "USB_HS"}},
            )
            _assert_epistemic_invariants(self, doc_name_only)
            self.assertFalse(
                any(h["constraint_type"] == "diff_pair_skew_max" for h in doc_name_only["constraints"]["hard"]),
                "Speed-name-only lookup must NOT be promoted to HARD without explicit numeric rule & conditions",
            )
            skew_soft = [s for s in doc_name_only["constraints"]["soft"] if s["constraint_type"] == "diff_pair_skew_model"]
            self.assertEqual(len(skew_soft), 1)
            self.assertEqual(skew_soft[0]["provenance"]["authority_kind"], "model_proxy")
            self.assertEqual(skew_soft[0]["provenance"]["input_authority"], "human_rule")
            self.assertTrue(skew_soft[0]["provenance"]["assumptions"])
            self.assertTrue(
                any(u["constraint_type"] == "diff_pair_skew_rule_authority" for u in doc_name_only["constraints"]["unknown"])
            )

            # With explicit numeric skew rule AND applicable conditions -> promotes to HARD diff_pair_skew_max!
            doc_resolved = p11.compile_constraints(
                schematic_path=sch_p,
                pcb_path=pcb_p,
                human_rules={
                    "author": "rev_lead",
                    "interface_speeds": {
                        "USB_DP/USB_DM": {
                            "speed_grade": "USB_HS",
                            "max_skew_ps": 25.0,
                            "applicable_conditions": "USB 2.0 HS host-to-PHY, explicit 2L stackup",
                        }
                    },
                },
            )
            _assert_epistemic_invariants(self, doc_resolved)
            self.assertEqual(doc_resolved["gate"]["sign_off_status"], "READY")
            skew_hard = [h for h in doc_resolved["constraints"]["hard"] if h["constraint_type"] == "diff_pair_skew_max"]
            self.assertEqual(len(skew_hard), 1)
            self.assertEqual(skew_hard[0]["parameters"]["max_skew_ps"], 25.0)
            self.assertEqual(skew_hard[0]["parameters"]["speed_grade"], "USB_HS")
            self.assertEqual(skew_hard[0]["provenance"]["authority_kind"], "human_rule")
            self.assertEqual(skew_hard[0]["provenance"]["assumptions"], [])

    def test_phase9_d7_buck_hot_loop_and_datasheet_ipc2152_gate(self) -> None:
        files = p9_fixtures.make_d7_decoupling_pdn(False)
        with tempfile.TemporaryDirectory(prefix="p11_d7_") as td:
            tdp = pathlib.Path(td)
            pcb_p, sch_p = p9_fixtures._write_fixture_pair(tdp, "d7", files)
            assert sch_p is not None

            # Baseline without datasheet cache: buck hot-loop in SOFT, switching output +3V3 I_load in SIGN_OFF_BLOCKING UNKNOWN
            doc_no_ds = p11.compile_constraints(schematic_path=sch_p, pcb_path=pcb_p)
            _assert_epistemic_invariants(self, doc_no_ds)
            self.assertIn("SW", doc_no_ds["classification"]["by_class"]["switching_power"]["nets"])
            self.assertIn("U1", doc_no_ds["classification"]["by_class"]["switching_power"]["components"])
            self.assertIn("L1", doc_no_ds["classification"]["by_class"]["switching_power"]["components"])

            hot_soft = [s for s in doc_no_ds["constraints"]["soft"] if s["constraint_type"] == "buck_hot_loop_perimeter"]
            self.assertEqual(len(hot_soft), 1)
            self.assertIn("U1", hot_soft[0]["components"])
            self.assertIn("L1", hot_soft[0]["components"])
            self.assertEqual(doc_no_ds["gate"]["sign_off_status"], "BLOCKED")
            self.assertTrue(
                any(
                    u["constraint_type"] == "power_rail_current_budget"
                    and u["nets"] == ["+3V3"]
                    and u["impact"] == "SIGN_OFF_BLOCKING"
                    for u in doc_no_ds["constraints"]["unknown"]
                )
            )

            # Now supply offline VERIFIED datasheet for TPS54302 (quality=75 exact boundary, stale=False, iout_max=3.0A)
            reg_block = {
                "topology": "buck",
                "iout_max": [
                    {
                        "unit": "A",
                        "max": 3.0,
                        "evidence": {"page": 1, "confidence": "high", "method": "table"},
                    }
                ],
            }
            cache_dir = _write_offline_datasheet_cache(
                tdp,
                mpn="TPS54302",
                manufacturer="Texas Instruments",
                family="step-down switching regulator",
                quality_score=75,
                regulator=reg_block,
            )
            doc_verified = p11.compile_constraints(
                schematic_path=sch_p, pcb_path=pcb_p, datasheet_cache_dir=cache_dir
            )
            _assert_epistemic_invariants(self, doc_verified)
            self.assertEqual(doc_verified["summary"]["verified_datasheet_count"], 1)
            self.assertEqual(doc_verified["gate"]["sign_off_status"], "READY")

            # G4: Verified datasheet gives Iout_max=3.0A + stackup gives 1oz, but delta_T and layer are unspecified ->
            # MUST emit SOFT model_proxy (NOT HARD!) with explicit assumptions!
            self.assertFalse(
                any(h["constraint_type"] == "power_trace_width_ipc2152" for h in doc_verified["constraints"]["hard"]),
                "IPC-2152 width with assumed delta_T/layer must NOT be promoted to HARD",
            )
            ipc_soft = [s for s in doc_verified["constraints"]["soft"] if s["constraint_type"] == "power_trace_width_ipc2152_model"]
            self.assertEqual(len(ipc_soft), 1)
            self.assertEqual(ipc_soft[0]["nets"], ["+3V3"])
            self.assertEqual(ipc_soft[0]["provenance"]["authority_kind"], "model_proxy")
            self.assertEqual(ipc_soft[0]["provenance"]["input_authority"], "verified_datasheet_cache")
            self.assertEqual(ipc_soft[0]["provenance"]["formula_source"], "IPC-2152/IPC-2221")
            self.assertTrue(ipc_soft[0]["provenance"]["assumptions"])
            expected_w = p11.ipc2152_min_trace_width_mm(3.0, copper_oz=1.0, delta_t_c=10.0)
            self.assertAlmostEqual(ipc_soft[0]["parameters"]["recommended_width_mm"], expected_w, places=3)

            # G4: Human specifying ONLY rail_currents_a (no copper_oz / delta_T / layer) on a schematic without PCB ->
            # MUST NOT promote to HARD! Emits SOFT model_proxy + ADVISORY UNKNOWN for missing copper weight.
            doc_cur_only = p11.compile_constraints(
                schematic_path=sch_p,
                human_rules={"author": "ee", "rail_currents_a": {"+3V3": 2.0}},
            )
            _assert_epistemic_invariants(self, doc_cur_only)
            self.assertFalse(
                any(h["constraint_type"] == "power_trace_width_ipc2152" for h in doc_cur_only["constraints"]["hard"])
            )
            cur_soft = [
                s for s in doc_cur_only["constraints"]["soft"]
                if s["constraint_type"] == "power_trace_width_ipc2152_model" and s["nets"] == ["+3V3"]
            ]
            self.assertEqual(len(cur_soft), 1)
            self.assertEqual(len(cur_soft[0]["provenance"]["assumptions"]), 3)
            self.assertTrue(
                any(u["constraint_type"] == "power_trace_width_copper_weight" and u["nets"] == ["+3V3"] for u in doc_cur_only["constraints"]["unknown"])
            )

            # G4: When ALL 4 IPC-2152 inputs (current, copper_oz, delta_t_c, layer) are explicitly specified -> HARD with 0 assumptions!
            doc_explicit_ipc = p11.compile_constraints(
                schematic_path=sch_p,
                pcb_path=pcb_p,
                human_rules={
                    "author": "ee",
                    "rail_thermal_specs": {
                        "+3V3": {"current_a": 3.0, "copper_oz": 1.0, "delta_t_c": 10.0, "layer": "external"}
                    },
                },
            )
            _assert_epistemic_invariants(self, doc_explicit_ipc)
            ipc_hard = [h for h in doc_explicit_ipc["constraints"]["hard"] if h["constraint_type"] == "power_trace_width_ipc2152"]
            self.assertEqual(len(ipc_hard), 1)
            self.assertEqual(ipc_hard[0]["nets"], ["+3V3"])
            self.assertEqual(ipc_hard[0]["provenance"]["assumptions"], [])
            self.assertAlmostEqual(ipc_hard[0]["parameters"]["min_width_mm"], expected_w, places=3)

            # Reject quality == 74 (< 75) -> quarantined in UNKNOWN, 0 IPC-2152 rules in HARD!
            cache_q74 = _write_offline_datasheet_cache(
                tdp / "q74",
                mpn="TPS54302",
                manufacturer="Texas Instruments",
                quality_score=74,
                regulator=reg_block,
            )
            doc_q74 = p11.compile_constraints(schematic_path=sch_p, pcb_path=pcb_p, datasheet_cache_dir=cache_q74)
            _assert_epistemic_invariants(self, doc_q74)
            self.assertEqual(doc_q74["summary"]["verified_datasheet_count"], 0)
            self.assertEqual(doc_q74["summary"]["untrusted_datasheet_count"], 1)
            self.assertFalse(any(h["constraint_type"] == "power_trace_width_ipc2152" for h in doc_q74["constraints"]["hard"]))
            self.assertTrue(any(u["constraint_type"] == "datasheet_cache_untrusted" for u in doc_q74["constraints"]["unknown"]))
            self.assertEqual(doc_q74["gate"]["sign_off_status"], "BLOCKED")

            # Reject stale PDF (quality == 95, PDF bytes mutated -> sha256 mismatch) -> quarantined in UNKNOWN!
            cache_stale = _write_offline_datasheet_cache(
                tdp / "stale",
                mpn="TPS54302",
                manufacturer="Texas Instruments",
                quality_score=95,
                mutate_pdf_after_hash=True,
                regulator=reg_block,
            )
            doc_stale = p11.compile_constraints(schematic_path=sch_p, pcb_path=pcb_p, datasheet_cache_dir=cache_stale)
            _assert_epistemic_invariants(self, doc_stale)
            self.assertEqual(doc_stale["summary"]["verified_datasheet_count"], 0)
            self.assertEqual(doc_stale["summary"]["untrusted_datasheet_count"], 1)
            self.assertFalse(any(h["constraint_type"] == "power_trace_width_ipc2152" for h in doc_stale["constraints"]["hard"]))
            self.assertEqual(doc_stale["gate"]["sign_off_status"], "BLOCKED")

            # Reject missing PDF (quality == 95, write_pdf=False -> stale) -> quarantined in UNKNOWN!
            cache_nopdf = _write_offline_datasheet_cache(
                tdp / "nopdf",
                mpn="TPS54302",
                manufacturer="Texas Instruments",
                quality_score=95,
                write_pdf=False,
                regulator=reg_block,
            )
            doc_nopdf = p11.compile_constraints(schematic_path=sch_p, pcb_path=pcb_p, datasheet_cache_dir=cache_nopdf)
            _assert_epistemic_invariants(self, doc_nopdf)
            self.assertEqual(doc_nopdf["summary"]["verified_datasheet_count"], 0)
            self.assertEqual(doc_nopdf["summary"]["untrusted_datasheet_count"], 1)
            self.assertEqual(doc_nopdf["gate"]["sign_off_status"], "BLOCKED")

    def test_phase9_d8_unknown_fail_closed_and_verified_5v_exclusion(self) -> None:
        cln_files = p9_fixtures.make_d8_unknown_fail_closed(False)
        def_files = p9_fixtures.make_d8_unknown_fail_closed(True)
        with tempfile.TemporaryDirectory(prefix="p11_d8_") as td:
            tdp = pathlib.Path(td)
            cln_pcb, cln_sch = p9_fixtures._write_fixture_pair(tdp / "cln", "d8_clean", cln_files)
            def_pcb, def_sch = p9_fixtures._write_fixture_pair(tdp / "def", "d8_defect", def_files)
            assert cln_sch is not None and def_sch is not None

            # Clean control -> READY
            doc_cln = p11.compile_constraints(schematic_path=cln_sch, pcb_path=cln_pcb)
            _assert_epistemic_invariants(self, doc_cln)
            self.assertEqual(doc_cln["gate"]["sign_off_status"], "READY")

            # Defect -> BLOCKED with missing stackup, undriven +3V3, and unverified cross-domain TX_SIG
            doc_def = p11.compile_constraints(schematic_path=def_sch, pcb_path=def_pcb)
            _assert_epistemic_invariants(self, doc_def)
            self.assertEqual(doc_def["gate"]["sign_off_status"], "BLOCKED")
            unk_types = {u["constraint_type"] for u in doc_def["constraints"]["unknown"] if u["impact"] == "SIGN_OFF_BLOCKING"}
            self.assertIn("stackup_dielectric_authority", unk_types)
            self.assertIn("power_pin_drive_authority", unk_types)
            self.assertIn("voltage_domain_tolerance", unk_types)
            # Heuristic VM-001 MUST NOT leak into HARD without datasheet/MCU authority!
            self.assertFalse(any(h["constraint_type"] == "voltage_domain_exclusion" for h in doc_def["constraints"]["hard"]))

            # CLI --strict must exit rc=2 when BLOCKED
            proc = subprocess.run(
                [
                    sys.executable,
                    str(ENGINE_DIR / "p11_constraint_gen.py"),
                    "--schematic",
                    str(def_sch),
                    "--pcb",
                    str(def_pcb),
                    "--strict",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 2)

            # Supply verified datasheet for STM32_3V3 (U2 pin 3 is_5v_tolerant=False, quality=92, not stale)
            # -> promotes TX_SIG to HARD `voltage_domain_exclusion`!
            cache_dir = _write_offline_datasheet_cache(
                tdp / "def",
                mpn="STM32_3V3",
                manufacturer="ST",
                family="32-bit MCU",
                quality_score=92,
                pins=[
                    {
                        "numbers": ["3"],
                        "name": "IN",
                        "type": "input",
                        "is_5v_tolerant": False,
                        "evidence": {"page": 42, "confidence": "high", "method": "table"},
                    }
                ],
            )
            doc_excl = p11.compile_constraints(
                schematic_path=def_sch, pcb_path=def_pcb, datasheet_cache_dir=cache_dir
            )
            _assert_epistemic_invariants(self, doc_excl)
            excl_rules = [h for h in doc_excl["constraints"]["hard"] if h["constraint_type"] == "voltage_domain_exclusion"]
            self.assertEqual(len(excl_rules), 1)
            self.assertEqual(excl_rules[0]["nets"], ["TX_SIG"])
            self.assertEqual(excl_rules[0]["provenance"]["authority_kind"], "verified_datasheet_cache")
            self.assertFalse(any(u["constraint_type"] == "voltage_domain_tolerance" for u in doc_excl["constraints"]["unknown"]))

    def test_dru_valid_invalid_and_schematic_directives(self) -> None:
        files = p9_fixtures.make_d6_diff_pair_skew(False)
        # Inject both a KiCad (text "CONSTRAINT: ...") and a KiCad (directive_label ...) into D6 schematic
        self.assertTrue(files["sch"].endswith("\n)\n"))
        sch_with_dir = (
            files["sch"][:-3]
            + '\n\t(text "CONSTRAINT: net=+3V3 current_max_a=1.5 copper_oz=1.0 delta_t_c=10.0 layer=external"\n'
            + '\t\t(at 20.32 20.32 0)\n'
            + '\t\t(effects (font (size 1.27 1.27)))\n'
            + '\t)\n'
            + '\t(directive_label "USB_DP"\n'
            + '\t\t(at 76.20 48.26 0)\n'
            + '\t\t(property "Clearance" "0.25mm")\n'
            + '\t)\n'
            + ")\n"
        )
        files_dir = dict(files, sch=sch_with_dir)

        with tempfile.TemporaryDirectory(prefix="p11_dru_") as td:
            tdp = pathlib.Path(td)
            pcb_p, sch_p = p9_fixtures._write_fixture_pair(tdp, "d6_dir", files_dir)
            assert sch_p is not None

            valid_dru = tdp / "d6_dir.kicad_dru"
            valid_dru.write_text(
                "(version 1)\n"
                '(rule "USB_Skew"\n'
                "  (condition \"A.inDiffPair('USB*')\")\n"
                "  (constraint skew (max 0.5mm))\n"
                ")\n"
                '(rule "Power_Width"\n'
                '  (condition "A.NetName == \'+3V3\'")\n'
                "  (constraint track_width (min 0.40mm))\n"
                ")\n",
                encoding="utf-8",
            )

            doc = p11.compile_constraints(schematic_path=sch_p, pcb_path=pcb_p, dru_path=valid_dru)
            _assert_epistemic_invariants(self, doc)
            self.assertEqual(doc["gate"]["sign_off_status"], "READY")

            # Verify DRU rules in HARD
            dru_hard = [h for h in doc["constraints"]["hard"] if h["provenance"]["authority_kind"] == "kicad_dru"]
            self.assertGreaterEqual(len(dru_hard), 2)
            self.assertTrue(any(h["constraint_type"] == "diff_pair_skew_max" and h["parameters"].get("max_mm") == 0.5 for h in dru_hard))
            self.assertTrue(any(h["constraint_type"] == "net_track_width_min" and "+3V3" in h["nets"] for h in dru_hard))

            # Verify schematic directives produced HARD IPC-2152 width for +3V3 and clearance for USB_DP
            dir_hard = [h for h in doc["constraints"]["hard"] if h["provenance"]["authority_kind"] == "schematic_directive"]
            self.assertTrue(any(h["constraint_type"] == "power_trace_width_ipc2152" and h["nets"] == ["+3V3"] for h in dir_hard))
            self.assertTrue(
                any(
                    h["constraint_type"] == "net_clearance_min"
                    and h["nets"] == ["USB_DP"]
                    and h["parameters"].get("min_clearance_mm") == 0.25
                    for h in dir_hard
                )
            )

            # Malformed DRU -> fail closed! 0 kicad_dru HARD rules + SIGN_OFF_BLOCKING UNKNOWN dru_parse_error
            bad_dru = tdp / "broken.kicad_dru"
            bad_dru.write_text('(rule "MissingVersion" (constraint clearance (min 0.2mm)))\n', encoding="utf-8")
            doc_bad = p11.compile_constraints(schematic_path=sch_p, pcb_path=pcb_p, dru_path=bad_dru)
            _assert_epistemic_invariants(self, doc_bad)
            self.assertEqual(doc_bad["gate"]["sign_off_status"], "BLOCKED")
            self.assertFalse(any(h["provenance"]["authority_kind"] == "kicad_dru" for h in doc_bad["constraints"]["hard"]))
            self.assertTrue(any(u["constraint_type"] == "dru_parse_error" and u["impact"] == "SIGN_OFF_BLOCKING" for u in doc_bad["constraints"]["unknown"]))

    def test_all_8_taxonomy_classes_locked_mcu_and_soft_preferences(self) -> None:
        files = _build_full_8class_schematic(include_5v_driver_on_non5v_mcu_pin=True)
        with tempfile.TemporaryDirectory(prefix="p11_full8_") as td:
            tdp = pathlib.Path(td)
            sch_p = tdp / "full8.kicad_sch"
            sch_p.write_text(files["sch"], encoding="utf-8")
            (tdp / "full8.kicad_pro").write_text(files["pro"], encoding="utf-8")

            doc = p11.compile_constraints(schematic_path=sch_p)
            _assert_epistemic_invariants(self, doc)

            # Verify ALL 8 taxonomy classes are populated
            by_cls = doc["classification"]["by_class"]
            self.assertEqual(set(by_cls.keys()), set(p11.TAXONOMY_CLASSES))
            for cls_name in p11.TAXONOMY_CLASSES:
                total = len(by_cls[cls_name]["nets"]) + len(by_cls[cls_name]["components"])
                self.assertGreater(total, 0, f"Expected non-empty classification for class {cls_name!r}: {by_cls}")

            self.assertIn("+3V3", by_cls["power_gnd"]["nets"])
            self.assertIn("SPI1_SCK", by_cls["clock_high_speed"]["nets"])
            self.assertIn("OSCI", by_cls["clock_high_speed"]["nets"])
            self.assertIn("USB_DP", by_cls["differential_pair"]["nets"])
            self.assertIn("ADC_IN0", by_cls["analog_sensitive"]["nets"])
            self.assertIn("SW", by_cls["switching_power"]["nets"])
            self.assertIn("MCLR", by_cls["reset_debug"]["nets"])
            self.assertIn("PGC1", by_cls["reset_debug"]["nets"])
            self.assertIn("SPI1_MOSI", by_cls["communication_bus"]["nets"])
            self.assertTrue({"C1", "C2", "F1", "D1"} <= set(by_cls["decoupling_protection"]["components"]))

            # Authoritative 64-pin dsPIC33AK512MPS506 MCU table (DFP v1.6.273, NOT N36):
            # fixed_pin_lock AND voltage_domain_exclusion on EXT_SIG (pin 12 RA2/AD1AN0, five_v_tolerant=False)!
            mcu_hard = [h for h in doc["constraints"]["hard"] if h["provenance"]["authority_kind"] == "locked_mcu_table"]
            fpl = [h for h in mcu_hard if h["constraint_type"] == "fixed_pin_lock" and h["components"] == ["U1"]]
            self.assertEqual(len(fpl), 1)
            self.assertIn("p12_device_dspic33ak512mps506.py", fpl[0]["provenance"]["source"])
            self.assertNotIn("n36_pin_pps_reassign.py", fpl[0]["provenance"]["source"])
            locked_pin_nums = {e["pin"] for e in fpl[0]["parameters"]["non_pps_locked_pins"]}
            # Must lock real DS70005591C power/VDDCORE/MCLR/OSC pins (4,5,18,19,25,26,39,40,56,64)
            self.assertTrue({"4", "5", "18", "19", "25", "26", "39", "40", "56", "64"} <= locked_pin_nums)
            excl = [h for h in mcu_hard if h["constraint_type"] == "voltage_domain_exclusion"]
            self.assertEqual(len(excl), 1, f"Expected locked MCU 5V exclusion on EXT_SIG; got {mcu_hard}")
            self.assertEqual(excl[0]["nets"], ["EXT_SIG"])
            self.assertEqual(excl[0]["parameters"]["receiver"], "U1.12")

            # Verify ALL 4 core SOFT topology preferences are emitted
            soft_types = {s["constraint_type"] for s in doc["constraints"]["soft"]}
            self.assertIn("decoupling_loop_length", soft_types)
            self.assertIn("buck_hot_loop_perimeter", soft_types)
            self.assertIn("crystal_trace_length", soft_types)
            self.assertIn("clock_return_path_continuity", soft_types)

            # Name-only heuristic rail VDD_AUX MUST be quarantined in UNKNOWN, never HARD
            rail_unks = [u for u in doc["constraints"]["unknown"] if u["constraint_type"] == "rail_voltage_authority"]
            self.assertTrue(any("VDD_AUX" in u["nets"] for u in rail_unks))

    def test_human_rule_precedence_overrides_derived_and_resolves_unknowns(self) -> None:
        files = p9_fixtures.make_d8_unknown_fail_closed(True)
        with tempfile.TemporaryDirectory(prefix="p11_human_") as td:
            tdp = pathlib.Path(td)
            pcb_p, sch_p = p9_fixtures._write_fixture_pair(tdp, "d8_def", files)
            assert sch_p is not None

            # 1. Verify WAIVE_ADVISORY CANNOT waive SIGN_OFF_BLOCKING UNKNOWN (fail-closed!)
            doc_waive_attempt = p11.compile_constraints(
                schematic_path=sch_p,
                pcb_path=pcb_p,
                human_rules={
                    "author": "reviewer",
                    "resolve_unknowns": [
                        {
                            "constraint_type": "voltage_domain_tolerance",
                            "nets": ["TX_SIG"],
                            "resolution": "WAIVE_ADVISORY",
                            "reason": "Attempted invalid advisory waiver of blocker",
                        }
                    ],
                },
            )
            _assert_epistemic_invariants(self, doc_waive_attempt)
            self.assertEqual(doc_waive_attempt["gate"]["sign_off_status"], "BLOCKED")
            self.assertTrue(
                any(
                    u["constraint_type"] == "voltage_domain_tolerance" and u["impact"] == "SIGN_OFF_BLOCKING"
                    for u in doc_waive_attempt["constraints"]["unknown"]
                )
            )

            # 2. Full human override file:
            #    - overrides derived .kicad_pro Default net_track_width_min on +3V3 (0.25mm -> 0.65mm)
            #    - overrides derived SOFT clock/decoupling weight
            #    - supplies explicit human stackup + resolves voltage_domain_tolerance & power_pin_drive_authority
            hr_path = tdp / "human_rules.json"
            hr_payload = {
                "schema_version": 1,
                "author": "principal_ee",
                "stackup": {"layers": 4, "epsilon_r": 4.2, "dielectric_mm": 0.2, "copper_oz": 1.0},
                "rail_currents_a": {"+3V3": 1.0, "+5V": 0.5},
                "rules": [
                    {
                        "id": "USR-W-3V3",
                        "tier": "HARD",
                        "constraint_type": "net_track_width_min",
                        "nets": ["+3V3"],
                        "parameters": {"min_width_mm": 0.65},
                        "reason": "Manual power bus width override",
                    },
                    {
                        "id": "USR-PWR-DRV",
                        "tier": "HARD",
                        "constraint_type": "power_pin_drive_authority",
                        "nets": ["+3V3"],
                        "parameters": {"external_supply": "bench_3v3_header"},
                        "reason": "Externally supplied off-board rail",
                    },
                    {
                        "id": "USR-DECAP-SOFT",
                        "tier": "SOFT",
                        "constraint_type": "decoupling_loop_length",
                        "nets": ["+3V3", "GND"],
                        "components": ["C2", "U2"],
                        "weight": 0.99,
                        "parameters": {"target_max_routed_mm": 2.0},
                        "reason": "Tighter MCU bypass target",
                    },
                ],
                "resolve_unknowns": [
                    {
                        "constraint_type": "voltage_domain_tolerance",
                        "nets": ["TX_SIG"],
                        "resolution": "HARD_EXCLUDE",
                        "parameters": {"five_v_tolerant": False},
                        "reason": "Vendor errata confirms U2.3 is not 5V tolerant",
                    }
                ],
            }
            hr_path.write_text(json.dumps(hr_payload, indent=2) + "\n", encoding="utf-8")

            doc_overridden = p11.compile_constraints(
                schematic_path=sch_p,
                pcb_path=pcb_p,
                human_rules=hr_path,
            )
            _assert_epistemic_invariants(self, doc_overridden)

            # All SIGN_OFF_BLOCKING unknowns resolved -> READY!
            self.assertEqual(doc_overridden["gate"]["sign_off_status"], "READY")
            self.assertEqual(doc_overridden["gate"]["sign_off_blocking_unknown_count"], 0)
            self.assertTrue(doc_overridden["stackup"]["authoritative"])
            self.assertEqual(doc_overridden["stackup"]["source"], "human_rule")

            # Verify +3V3 width rule ONLY comes from human rule (0.65mm), and Default rule was narrowed off +3V3
            w_rules = [h for h in doc_overridden["constraints"]["hard"] if h["constraint_type"] == "net_track_width_min"]
            p3_w_rules = [h for h in w_rules if "+3V3" in h["nets"]]
            self.assertEqual(len(p3_w_rules), 1)
            self.assertEqual(p3_w_rules[0]["parameters"]["min_width_mm"], 0.65)
            self.assertEqual(p3_w_rules[0]["provenance"]["authority_kind"], "human_rule")
            self.assertTrue(p3_w_rules[0].get("overrides"), "Overriding human rule must log overridden derived rule")

            # Other nets still retain derived .kicad_pro Default width (0.25mm)
            other_w_rules = [h for h in w_rules if "+3V3" not in h["nets"]]
            self.assertTrue(other_w_rules)
            self.assertIn("GND", other_w_rules[0]["nets"])

            # Verify SOFT override won for U2/C2 decoupling
            decap_u2 = [
                s for s in doc_overridden["constraints"]["soft"]
                if s["constraint_type"] == "decoupling_loop_length" and s["components"] == ["C2", "U2"]
            ]
            self.assertEqual(len(decap_u2), 1)
            self.assertEqual(decap_u2[0]["weight"], 0.99)
            self.assertEqual(decap_u2[0]["parameters"]["target_max_routed_mm"], 2.0)
            self.assertEqual(decap_u2[0]["provenance"]["authority_kind"], "human_rule")

            # Verify HARD_EXCLUDE created authoritative voltage_domain_exclusion
            self.assertTrue(
                any(
                    h["constraint_type"] == "voltage_domain_exclusion"
                    and h["nets"] == ["TX_SIG"]
                    and h["provenance"]["authority_kind"] == "human_rule"
                    for h in doc_overridden["constraints"]["hard"]
                )
            )
            self.assertGreaterEqual(doc_overridden["summary"]["human_override_count"], 4)


if __name__ == "__main__":
    unittest.main()
