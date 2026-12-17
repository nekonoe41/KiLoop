#!/usr/bin/env python3
"""Authoritative 64-pin dsPIC33AK512MPS506 Device Model (Microchip DFP v1.6.273).

Primary authority:
  - Installed Microchip DFP `dsPIC33AK-MP_DFP` v1.6.273 (2026-09-04):
      * Microchip.dsPIC33AK-MP_DFP.pdsc
      * atdf/dsPIC33AK512MPS506.atdf   (QFN64 64-pin pinout + RPOR/RPINR registers)
      * edc/DSPIC33AK512MPS506.PIC     (64-pin VirtualPin multiplexing + RemappablePin)
      * xc16/support/dsPIC33A/h/p33AK512MPS506.h (RPOR/RPINR bitfields, _RPOUT_*, ANSEL*)
  - Microchip DS70005591C, Table 5 (64-pin dsPIC33AKXXXMPS506/206):
      * pin  1 = RA0 / RP1 / PGD2
      * pin  3 = RA1 / RP2 / PGC2
      * pin  4 = VSS,  pin  5 = VDD
      * pin 10 = AVSS, pin 11 = AVDD
      * pin 18 = VSS,  pin 19 = VDD
      * pin 25 = VSS,  pin 26 = VDD
      * pin 37 = VSS,  pin 38 = VDD
      * pin 39 = RC0 / RP33 / OSCO
      * pin 40 = RC1 / RP34 / OSCI
      * pin 47 = VSS,  pin 48 = VDD
      * pin 53 = SWVDD, pin 54 = Lx, pin 55 = SWVSS, pin 56 = VDDCORE
      * pin 57 = VSS,  pin 58 = VDD
      * pin 64 = MCLR

This Lab module is the authoritative device model for Phase 11 and Phase 12
(`model_revision = "dspic33ak512mps506_dfp_1_6_273_r2"`). A legacy, optional PPS reference is never mutated; discrepancies are recorded
explicitly in `build_n36_diff_ledger()`. The two external source sets and license
terms for this converted metadata are described in THIRD_PARTY_NOTICES.md.
"""
from __future__ import annotations

import dataclasses
import hashlib
import os
import pathlib
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Any, Dict, Iterable, List, Optional, Sequence, Set, Tuple

PART_NUMBER = "dsPIC33AK512MPS506"
PACKAGE_NAME = "QFN64"
PACKAGE_PIN_COUNT = 64
MODEL_REVISION = "dspic33ak512mps506_dfp_1_6_273_r2"
PRIOR_SYNTHETIC_FIXTURE_REVISION = "synthetic_geometry_fixture_r1"

DEFAULT_DFP_DIR = pathlib.Path(os.environ.get("DSPIC33AK_DFP_DIR", "/opt/microchip/dfp/dsPIC33AK-MP_DFP"))
DFP_VERSION = "1.6.273"
DFP_RELEASE_DATE = "2026-09-04"

DATASHEET_REFERENCE: Dict[str, str] = {
    "document": "DS70005591D",
    "family": "dsPIC33AK512MPS512 Family Data Sheet",
    "table": "Table 5 (64-pin dsPIC33AKXXXMPS506/206) & Packaging Information pp. 2057-2059",
    "package_code": "M7 (64-Lead VQFN 9x9x1.0 mm, 5.4 mm Exposed Pad, Stepped Wettable Flanks)",
    "package_outline_drawing": "Microchip C04-483-M7 Rev F",
    "land_pattern_drawing": "Microchip C04-2483-M7 Rev F",
    "url": (
        "https://ww1.microchip.com/downloads/aemDocuments/documents/MCU16/"
        "ProductDocuments/DataSheets/dsPIC33AK512MPS512-Family-Data-Sheet-DS70005591.pdf"
    ),
}

DFP_PROVENANCE_SHA256: Dict[str, str] = {
    "Microchip.dsPIC33AK-MP_DFP.pdsc": (
        "9c824559b06ac4002b7a308974d4e03932d6635f0dc19b1dacc5fc0691a69c8c"
    ),
    "atdf/dsPIC33AK512MPS506.atdf": (
        "b10b600641108f65ed16e547dc9e9c71fb9557c8bceab2fd7ecd069c15621e57"
    ),
    "edc/DSPIC33AK512MPS506.PIC": (
        "3ce0e87bf1bdd9a01547cd487abc152b51c8aeb3f159daa28d870ecc577e0431"
    ),
    "xc16/support/dsPIC33A/h/p33AK512MPS506.h": (
        "1d62fa432064f76667a3dadbbecf00241f4eb21fce45a21ab0088ace49ba222b"
    ),
}

# Non-PPS fixed hardware pin classes (NEVER assignable to PPS under any condition)
FORBIDDEN_PPS_PIN_CLASSES: frozenset[str] = frozenset(
    {"POWER", "GROUND", "AVDD", "AVSS", "SWVDD", "SWVSS", "VDDCORE", "SMPS_LX", "MCLR"}
)


@dataclass(frozen=True)
class DevicePin:
    """Authoritative 64-pin QFN64/TQFP64 pin definition for dsPIC33AK512MPS506."""

    pkg_pin: int
    pad_name: str               # Exact ATDF pad identifier (e.g. 'RA0', 'VSS6A', 'VDDCOREA', 'NMCLR')
    primary_name: str           # Canonical pin name (e.g. 'RA0', 'VSS', 'VDDCORE', 'MCLR')
    port: Optional[str]         # 'RA0'..'RD8' or None for non-GPIO
    port_group: Optional[str]   # 'A', 'B', 'C', 'D', or None
    rp_num: Optional[int]       # Exact RP number (1..12, 17..28, 33..44, 49..57) or None
    rpor_reg: Optional[str]     # Exact RPORx register (e.g. 'RPOR0') or None
    rpor_bitfield: Optional[str]  # Exact RPORx bitfield (e.g. 'RP1R') or None
    rpor_shift: Optional[int]   # Bit shift within 32-bit RPORx (0, 8, 16, 24) or None
    rpor_mask: Optional[int]    # Bit mask (0x7F << rpor_shift) or None
    power_domain: str           # 'VDD', 'VSS', 'AVDD', 'AVSS', 'SWVDD', 'SWVSS', 'VDDCORE', 'SMPS_LX', 'MCLR', 'VDD_IO', 'AVDD_SHARED_IO'
    pin_class: str              # 'GPIO_PPS', 'POWER', 'GROUND', 'AVDD', 'AVSS', 'SWVDD', 'SWVSS', 'VDDCORE', 'SMPS_LX', 'MCLR'
    pps_capable: bool           # True ONLY for genuine RPn GPIO pins
    has_analog: bool            # True iff ANSELx bit exists (RA0..RA11, RB0..RB11)
    ansel_bit: Optional[str]    # e.g. 'ANSELA0', 'ANSELB5', or None
    debug_func: Optional[str]   # 'PGD2', 'PGC2', 'PGD1', 'PGC1', 'PGC3', 'PGD3', 'TMS', 'TCK', 'TDO', 'TDI', 'MCLR', or None
    osc_func: Optional[str]     # 'OSCO', 'OSCI', or None
    five_v_tolerant: bool       # False for power/MCLR/OSC/analog-capable RA+RB; True for digital-only RC2..RC11 & RD0..RD8
    five_v_tolerance_condition: str
    alt_functions: Tuple[str, ...]


# Pin/PPS metadata converted and combined from Microchip DFP v1.6.273.
# Copyright (c) 2026 Microchip Technology Inc. (upstream data; Apache-2.0).
# KiLoop reorganized these data into Python records and added board-model logic.
# See THIRD_PARTY_NOTICES.md and LICENSES/Apache-2.0.txt.
# Complete 64-pin raw specification extracted directly from Microchip DFP v1.6.273
# (dsPIC33AK512MPS506.atdf + DSPIC33AK512MPS506.PIC + p33AK512MPS506.h)
# Format: (pkg_pin, pad_name, primary_name, port, rp_num, pin_class, power_domain, debug_func, osc_func, alt_functions)
_RAW_64PIN_SPEC: Tuple[
    Tuple[int, str, str, Optional[str], Optional[int], str, str, Optional[str], Optional[str], Tuple[str, ...]],
    ...,
] = (
    (1, "RA0", "RA0", "RA0", 1, "GPIO_PPS", "AVDD_SHARED_IO", "PGD2", None, ("PGD2", "AD3AN5", "CVDAN0", "CMP6A", "RP1", "SCL2", "IOMAF2", "RA0")),
    (2, "RA7", "RA7", "RA7", 8, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("AD5ANN1", "AD5AN0", "CVDAN7", "CMP6B", "RP8", "SDA2", "IOMAF1", "RA7")),
    (3, "RA1", "RA1", "RA1", 2, "GPIO_PPS", "AVDD_SHARED_IO", "PGC2", None, ("PGC2", "DACOUT1", "AD5AN1", "CVDAN1", "CMP4D", "RP2", "RA1")),
    (4, "VSS6A", "VSS", None, None, "GROUND", "VSS", None, None, ("VSS",)),
    (5, "VDD6A", "VDD", None, None, "POWER", "VDD", None, None, ("VDD",)),
    (6, "RA11", "RA11", "RA11", 12, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("AD5ANN2", "AD5AN2", "CVDAN11", "CMPFN", "CMP6C", "RP12", "RA11")),
    (7, "RA8", "RA8", "RA8", 9, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("DACOUT2", "AD5AN3", "CVDAN8", "CMP5A", "IBIAS3", "ISRC3", "RP9", "RA8")),
    (8, "RA9", "RA9", "RA9", 10, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("UREF", "AD1AN3", "CVDAN9", "CMP5B", "CMP7A", "IBIAS2", "ISRC2", "RP10", "RA9")),
    (9, "RA10", "RA10", "RA10", 11, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("AD1ANN1", "AD1AN4", "CVDAN10", "CMPEN", "CMP5C", "RP11", "RA10")),
    (10, "AVSS1A", "AVSS", None, None, "AVSS", "AVSS", None, None, ("AVSS",)),
    (11, "AVDD1A", "AVDD", None, None, "AVDD", "AVDD", None, None, ("AVDD",)),
    (12, "RA2", "RA2", "RA2", 3, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("OA1OUT", "AD1AN0", "CVDAN2", "CMP1A", "RP3", "RA2")),
    (13, "RA3", "RA3", "RA3", 4, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("OA1IN-", "AD1ANN2", "AD1AN2", "CVDAN3", "CMPCN", "CMP1C", "RP4", "RA3")),
    (14, "RA4", "RA4", "RA4", 5, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("OA1IN+", "AD1AN1", "AD5AN4", "CVDAN4", "CMP1B", "RP5", "RA4")),
    (15, "RA5", "RA5", "RA5", 6, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("OA3OUT", "AD3AN0", "CVDAN5", "CMP3A", "RP6", "INT0", "RA5")),
    (16, "RA6", "RA6", "RA6", 7, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("OA3IN-", "AD3ANN2", "AD3AN2", "CVDAN6", "CMPDN", "CMP3C", "RP7", "RA6")),
    (17, "RB5", "RB5", "RB5", 22, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("OA3IN+", "AD3AN1", "AD4AN5", "CVDAN21", "CVDTX5", "CMP3B", "RP22", "RB5")),
    (18, "VSS2A", "VSS", None, None, "GROUND", "VSS", None, None, ("VSS",)),
    (19, "VDD2A", "VDD", None, None, "POWER", "VDD", None, None, ("VDD",)),
    (20, "RB0", "RB0", "RB0", 17, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("OA2OUT", "AD2AN0", "CVDAN16", "CVDTX0", "CMP2A", "RP17", "RB0")),
    (21, "RB1", "RB1", "RB1", 18, "GPIO_PPS", "AVDD_SHARED_IO", "TMS", None, ("TMS", "OA2IN-", "AD2ANN2", "AD2AN2", "CVDAN17", "CVDTX1", "CMP2C", "RP18", "RB1")),
    (22, "RB2", "RB2", "RB2", 19, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("OA2IN+", "AD2AN1", "CVDAN18", "CVDTX2", "CMP2B", "RP19", "RB2")),
    (23, "RB8", "RB8", "RB8", 25, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("AD2AN4", "CVDAN24", "CVDTX8", "CMP2D", "RP25", "RB8")),
    (24, "RB9", "RB9", "RB9", 26, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("AD2ANN1", "AD2AN3", "CVDAN25", "CVDTX9", "CMP8D", "RP26", "RB9")),
    (25, "VSS5A", "VSS", None, None, "GROUND", "VSS", None, None, ("VSS",)),
    (26, "VDD5A", "VDD", None, None, "POWER", "VDD", None, None, ("VDD",)),
    (27, "RB3", "RB3", "RB3", 20, "GPIO_PPS", "AVDD_SHARED_IO", "PGD1", None, ("PGD1", "AD4AN3", "CVDAN19", "CVDTX3", "CMP4A", "RP20", "SDA1", "RB3")),
    (28, "RB4", "RB4", "RB4", 21, "GPIO_PPS", "AVDD_SHARED_IO", "PGC1", None, ("PGC1", "AD4AN0", "CVDAN20", "CVDTX4", "CMP4B", "RP21", "SCL1", "RB4")),
    (29, "RB6", "RB6", "RB6", 23, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("AD4ANN2", "AD4AN1", "CVDAN22", "CVDTX6", "CMP", "CMP7D", "IBIAS0", "ISRC0", "RP23", "RB6")),
    (30, "RB7", "RB7", "RB7", 24, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("AD4ANN1", "AD4AN2", "CVDAN23", "CVDTX7", "CMP4C", "IBIAS1", "ISRC1", "RP24", "IOMAF0", "RB7")),
    (31, "RB10", "RB10", "RB10", 27, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("AD4AN4", "CVDAN26", "CVDTX10", "CMP8A", "RP27", "SCK2", "IOMAF11", "IOMBF11", "RB10")),
    (32, "RB11", "RB11", "RB11", 28, "GPIO_PPS", "AVDD_SHARED_IO", None, None, ("CVDAN27", "CVDTX11", "CMP7B", "RP28", "IOMAF10", "IOMBF10", "SDI2", "RB11")),
    (33, "RC8", "RC8", "RC8", 41, "GPIO_PPS", "VDD_IO", None, None, ("RP41", "APWM1L", "IOMAD8", "IOMBF3", "RC8")),
    (34, "RC9", "RC9", "RC9", 42, "GPIO_PPS", "VDD_IO", None, None, ("RP42", "SDO2", "IOMBF2", "RC9")),
    (35, "RC6", "RC6", "RC6", 39, "GPIO_PPS", "VDD_IO", None, None, ("RP39", "SCL3", "RC6")),
    (36, "RC7", "RC7", "RC7", 40, "GPIO_PPS", "VDD_IO", None, None, ("RP40", "SDA3", "IOMAF7", "RC7")),
    (37, "VSS1A", "VSS", None, None, "GROUND", "VSS", None, None, ("VSS",)),
    (38, "VDD1A", "VDD", None, None, "POWER", "VDD", None, None, ("VDD",)),
    (39, "RC0", "RC0", "RC0", 33, "GPIO_PPS", "VDD_IO", None, "OSCO", ("OSCO", "CLKO", "RP33", "IOMAF5", "RC0")),
    (40, "RC1", "RC1", "RC1", 34, "GPIO_PPS", "VDD_IO", None, "OSCI", ("OSCI", "CLKI", "RP34", "IOMAF6", "RC1")),
    (41, "RC2", "RC2", "RC2", 35, "GPIO_PPS", "VDD_IO", "PGC3", None, ("PGC3", "RP35", "PWM4H", "IOMAD7", "RC2")),
    (42, "RC5", "RC5", "RC5", 38, "GPIO_PPS", "VDD_IO", "PGD3", None, ("PGD3", "RP38", "PWM4L", "IOMAD6", "RC5")),
    (43, "RC3", "RC3", "RC3", 36, "GPIO_PPS", "VDD_IO", None, None, ("RP36", "PWM3H", "IOMAD5", "RC3")),
    (44, "RC4", "RC4", "RC4", 37, "GPIO_PPS", "VDD_IO", None, None, ("RP37", "PWM3L", "IOMAD4", "RC4")),
    (45, "RC10", "RC10", "RC10", 43, "GPIO_PPS", "VDD_IO", None, None, ("RP43", "PWM7H", "IOMBD5", "IOMBF1", "RC10")),
    (46, "RC11", "RC11", "RC11", 44, "GPIO_PPS", "VDD_IO", None, None, ("RP44", "PWM7L", "IOMBD4", "IOMBF0", "RC11")),
    (47, "VSS4A", "VSS", None, None, "GROUND", "VSS", None, None, ("VSS",)),
    (48, "VDD4A", "VDD", None, None, "POWER", "VDD", None, None, ("VDD",)),
    (49, "RD0", "RD0", "RD0", 49, "GPIO_PPS", "VDD_IO", None, None, ("RP49", "PWM2H", "IOMAD3", "RD0")),
    (50, "RD1", "RD1", "RD1", 50, "GPIO_PPS", "VDD_IO", "TCK", None, ("TCK", "RP50", "PWM2L", "IOMAD2", "RD1")),
    (51, "RD2", "RD2", "RD2", 51, "GPIO_PPS", "VDD_IO", "TDO", None, ("TDO", "RP51", "PWM1H", "IOMAD1", "RD2")),
    (52, "RD3", "RD3", "RD3", 52, "GPIO_PPS", "VDD_IO", "TDI", None, ("TDI", "RP52", "PWM1L", "IOMAD0", "RD3")),
    (53, "SWVDDA", "SWVDD", None, None, "SWVDD", "SWVDD", None, None, ("SWVDD",)),
    (54, "LXA", "Lx", None, None, "SMPS_LX", "SMPS_LX", None, None, ("Lx",)),
    (55, "SWVSSA", "SWVSS", None, None, "SWVSS", "SWVSS", None, None, ("SWVSS",)),
    (56, "VDDCOREA", "VDDCORE", None, None, "VDDCORE", "VDDCORE", None, None, ("VDDCORE",)),
    (57, "VSS3A", "VSS", None, None, "GROUND", "VSS", None, None, ("VSS",)),
    (58, "VDD3A", "VDD", None, None, "POWER", "VDD", None, None, ("VDD",)),
    (59, "RD5", "RD5", "RD5", 54, "GPIO_PPS", "VDD_IO", None, None, ("RP54", "PWM5H", "ASCL1", "IOMBD1", "RD5")),
    (60, "RD6", "RD6", "RD6", 55, "GPIO_PPS", "VDD_IO", None, None, ("RP55", "PWM5L", "ASDA1", "IOMBD0", "RD6")),
    (61, "RD4", "RD4", "RD4", 53, "GPIO_PPS", "VDD_IO", None, None, ("CVDTX16", "RP53", "IOMBF6", "RD4")),
    (62, "RD7", "RD7", "RD7", 56, "GPIO_PPS", "VDD_IO", None, None, ("CVDTX17", "RP56", "ASCL2", "IOMAF4", "RD7")),
    (63, "RD8", "RD8", "RD8", 57, "GPIO_PPS", "VDD_IO", None, None, ("CVDTX18", "RP57", "ASDA2", "IOMAF3", "RD8")),
    (64, "NMCLR", "MCLR", None, None, "MCLR", "MCLR", "MCLR", None, ("MCLR",)),
)


def _build_device_pin_table() -> Tuple[DevicePin, ...]:
    pins: List[DevicePin] = []
    for (
        pkg_pin,
        pad_name,
        primary_name,
        port,
        rp_num,
        pin_class,
        power_domain,
        debug_func,
        osc_func,
        alt_funcs,
    ) in _RAW_64PIN_SPEC:
        port_group = port[1] if port else None
        has_analog = port_group in ("A", "B")
        ansel_bit = f"ANSEL{port[1:]}" if (has_analog and port) else None
        pps_capable = (pin_class == "GPIO_PPS") and (rp_num is not None)
        if rp_num is not None:
            rpor_idx = (rp_num - 1) // 4
            rpor_shift = ((rp_num - 1) % 4) * 8
            rpor_reg = f"RPOR{rpor_idx}"
            rpor_bf = f"RP{rp_num}R"
            rpor_mask = 0x7F << rpor_shift
        else:
            rpor_reg = None
            rpor_bf = None
            rpor_shift = None
            rpor_mask = None

        if pin_class in FORBIDDEN_PPS_PIN_CLASSES:
            five_v = False
            five_v_cond = f"not_5v_tolerant_{pin_class.lower()}_pin"
        elif has_analog:
            five_v = False
            five_v_cond = f"not_5v_tolerant_analog_capable_{ansel_bit}_max_vdd_plus_0p3v"
        elif osc_func is not None:
            five_v = False
            five_v_cond = f"not_5v_tolerant_oscillator_pin_{osc_func}_max_vdd_plus_0p3v"
        else:
            # Digital-only Port C (RC2..RC11) and Port D (RD0..RD8): no ANSELC/ANSELD in DFP
            five_v = True
            five_v_cond = "digital_only_no_ansel_5v_tolerant_when_vdd_ge_3p0v_max_5p5v_ds70005591c"

        pins.append(
            DevicePin(
                pkg_pin=pkg_pin,
                pad_name=pad_name,
                primary_name=primary_name,
                port=port,
                port_group=port_group,
                rp_num=rp_num,
                rpor_reg=rpor_reg,
                rpor_bitfield=rpor_bf,
                rpor_shift=rpor_shift,
                rpor_mask=rpor_mask,
                power_domain=power_domain,
                pin_class=pin_class,
                pps_capable=pps_capable,
                has_analog=has_analog,
                ansel_bit=ansel_bit,
                debug_func=debug_func,
                osc_func=osc_func,
                five_v_tolerant=five_v,
                five_v_tolerance_condition=five_v_cond,
                alt_functions=alt_funcs,
            )
        )
    assert len(pins) == PACKAGE_PIN_COUNT
    return tuple(pins)


DEVICE_PIN_TABLE: Tuple[DevicePin, ...] = _build_device_pin_table()
PIN_BY_NUMBER: Dict[int, DevicePin] = {p.pkg_pin: p for p in DEVICE_PIN_TABLE}
PIN_BY_PORT: Dict[str, DevicePin] = {p.port: p for p in DEVICE_PIN_TABLE if p.port is not None}
PIN_BY_RP: Dict[int, DevicePin] = {p.rp_num: p for p in DEVICE_PIN_TABLE if p.rp_num is not None}

# Exact DFP v1.6.273 RPORx mapping for all 45 64-pin RPn pins
RPOR_MAP_BY_RP: Dict[int, Dict[str, Any]] = {
    p.rp_num: {
        "pkg_pin": p.pkg_pin,
        "port": p.port,
        "reg": p.rpor_reg,
        "bitfield": p.rpor_bitfield,
        "shift": p.rpor_shift,
        "mask": p.rpor_mask,
    }
    for p in DEVICE_PIN_TABLE
    if p.rp_num is not None
}

# Exact DFP v1.6.273 _RPOUT_* PPS output function codes (p33AK512MPS506.h + DSPIC33AK512MPS506.PIC)
RPOUT_FUNCTION_CODES: Dict[str, int] = {
    "PWM1H": 1,
    "PWM1L": 2,
    "PWM2H": 3,
    "PWM2L": 4,
    "PWM3H": 5,
    "PWM3L": 6,
    "PWM4H": 7,
    "PWM4L": 8,
    "PWM5H": 9,
    "PWM5L": 10,
    "PWM6H": 11,
    "PWM6L": 12,
    "PWM7H": 13,
    "PWM7L": 14,
    "PWM8H": 15,
    "PWM8L": 16,
    "CAN1TX": 17,
    "CAN2TX": 18,
    "U1TX": 19,
    "U1RTS": 20,
    "U2TX": 21,
    "U2RTS": 22,
    "U3TX": 23,
    "U3RTS": 24,
    "SDO1": 25,
    "SCK1": 26,
    "SS1": 27,
    "SDO2": 28,
    "SCK2": 29,
    "SS2": 30,
    "SDO3": 31,
    "SCK3": 32,
    "SS3": 33,
    "SDO4": 34,
    "SCK4": 35,
    "SS4": 36,
    "REFO1": 37,
    "REFO2": 38,
    "OCM1": 39,
    "OCM2": 40,
    "OCM3": 41,
    "OCM4": 42,
    "OCM5": 43,
    "OCM6": 44,
    "OCM7": 45,
    "OCM8": 46,
    "MCCP9A": 47,
    "MCCP9B": 48,
    "MCCP9C": 49,
    "MCCP9D": 50,
    "MCCP9E": 51,
    "MCCP9F": 52,
    "CMP1": 53,
    "CMP2": 54,
    "CMP3": 55,
    "CMP4": 56,
    "CMP5": 57,
    "CMP6": 58,
    "CMP7": 59,
    "CMP8": 60,
    "PEVTA": 61,
    "PEVTB": 62,
    "PEVTC": 63,
    "PEVTD": 64,
    "QEICMP1": 65,
    "QEICMP2": 66,
    "QEICMP3": 67,
    "QEICMP4": 68,
    "CLC1OUT": 69,
    "CLC2OUT": 70,
    "CLC3OUT": 71,
    "CLC4OUT": 72,
    "CLC5OUT": 73,
    "CLC6OUT": 74,
    "CLC7OUT": 75,
    "CLC8OUT": 76,
    "CLC9OUT": 77,
    "CLC10OUT": 78,
    "PTGTRG24": 79,
    "PTGTRG25": 80,
    "SENT1OUT": 81,
    "SENT2OUT": 82,
    "BISS1MO": 83,
    "BISS1MA": 84,
    "U1DTR": 85,
    "U2DTR": 86,
    "U3DTR": 87,
    "APWM1H": 88,
    "APWM1L": 89,
    "APWM2H": 90,
    "APWM2L": 91,
    "APWM3H": 92,
    "APWM3L": 93,
    "APWM4H": 94,
    "APWM4L": 95,
    "APEVTA": 96,
    "APEVTB": 97,
}

# Exact DFP v1.6.273 RPINRx register/bitfield definitions (dsPIC33AK512MPS506.atdf + p33AK512MPS506.h)
RPINR_INPUT_REGISTERS: Dict[str, Dict[str, Any]] = {
    "INT1R": {"reg": "RPINR0", "bitfield": "INT1R", "shift": 8, "mask": 0x0000FF00},
    "INT2R": {"reg": "RPINR0", "bitfield": "INT2R", "shift": 16, "mask": 0x00FF0000},
    "INT3R": {"reg": "RPINR0", "bitfield": "INT3R", "shift": 24, "mask": 0xFF000000},
    "INT4R": {"reg": "RPINR1", "bitfield": "INT4R", "shift": 0, "mask": 0x000000FF},
    "PCI8R": {"reg": "RPINR8", "bitfield": "PCI8R", "shift": 0, "mask": 0x000000FF},
    "PCI9R": {"reg": "RPINR8", "bitfield": "PCI9R", "shift": 8, "mask": 0x0000FF00},
    "PCI10R": {"reg": "RPINR8", "bitfield": "PCI10R", "shift": 16, "mask": 0x00FF0000},
    "PCI11R": {"reg": "RPINR8", "bitfield": "PCI11R", "shift": 24, "mask": 0xFF000000},
    "QEIA1R": {"reg": "RPINR9", "bitfield": "QEIA1R", "shift": 0, "mask": 0x000000FF},
    "QEIB1R": {"reg": "RPINR9", "bitfield": "QEIB1R", "shift": 8, "mask": 0x0000FF00},
    "QEIINDX1R": {"reg": "RPINR9", "bitfield": "QEIINDX1R", "shift": 16, "mask": 0x00FF0000},
    "QEIHOME1R": {"reg": "RPINR9", "bitfield": "QEIHOME1R", "shift": 24, "mask": 0xFF000000},
    "QEIA2R": {"reg": "RPINR10", "bitfield": "QEIA2R", "shift": 0, "mask": 0x000000FF},
    "QEIB2R": {"reg": "RPINR10", "bitfield": "QEIB2R", "shift": 8, "mask": 0x0000FF00},
    "U1RXR": {"reg": "RPINR13", "bitfield": "U1RXR", "shift": 0, "mask": 0x000000FF},
    "U1DSRR": {"reg": "RPINR13", "bitfield": "U1DSRR", "shift": 8, "mask": 0x0000FF00},
    "U2RXR": {"reg": "RPINR13", "bitfield": "U2RXR", "shift": 16, "mask": 0x00FF0000},
    "U2DSRR": {"reg": "RPINR13", "bitfield": "U2DSRR", "shift": 24, "mask": 0xFF000000},
    "U3RXR": {"reg": "RPINR14", "bitfield": "U3RXR", "shift": 0, "mask": 0x000000FF},
    "U3DSRR": {"reg": "RPINR14", "bitfield": "U3DSRR", "shift": 8, "mask": 0x0000FF00},
    "SDI1R": {"reg": "RPINR14", "bitfield": "SDI1R", "shift": 16, "mask": 0x00FF0000},
    "SCK1R": {"reg": "RPINR14", "bitfield": "SCK1R", "shift": 24, "mask": 0xFF000000},
    "SS1R": {"reg": "RPINR15", "bitfield": "SS1R", "shift": 0, "mask": 0x000000FF},
    "SDI2R": {"reg": "RPINR15", "bitfield": "SDI2R", "shift": 8, "mask": 0x0000FF00},
    "SCK2R": {"reg": "RPINR15", "bitfield": "SCK2R", "shift": 16, "mask": 0x00FF0000},
    "SS2R": {"reg": "RPINR15", "bitfield": "SS2R", "shift": 24, "mask": 0xFF000000},
    "CAN1RXR": {"reg": "RPINR17", "bitfield": "CAN1RXR", "shift": 16, "mask": 0x00FF0000},
    "CAN2RXR": {"reg": "RPINR17", "bitfield": "CAN2RXR", "shift": 24, "mask": 0xFF000000},
    "PCI12R": {"reg": "RPINR19", "bitfield": "PCI12R", "shift": 0, "mask": 0x000000FF},
    "U1CTSR": {"reg": "RPINR23", "bitfield": "U1CTSR", "shift": 16, "mask": 0x00FF0000},
}

# =============================================================================
# Independent Expected Verification Table (DS70005591C Table 5, 64-pin MPS506/206)
# =============================================================================
# Maintained independently from `_RAW_64PIN_SPEC` for generator-independent cross-check.
# Format: pkg_pin -> (primary_name, expected_rp_num, required_functions_subset)
INDEPENDENT_DS70005591C_TABLE5_64PIN: Dict[int, Tuple[str, Optional[int], Tuple[str, ...]]] = {
    1: ("RA0", 1, ("RA0", "RP1", "PGD2")),
    2: ("RA7", 8, ("RA7", "RP8", "AD5AN0")),
    3: ("RA1", 2, ("RA1", "RP2", "PGC2")),
    4: ("VSS", None, ("VSS",)),
    5: ("VDD", None, ("VDD",)),
    6: ("RA11", 12, ("RA11", "RP12", "AD5AN2")),
    7: ("RA8", 9, ("RA8", "RP9", "DACOUT2")),
    8: ("RA9", 10, ("RA9", "RP10", "AD1AN3")),
    9: ("RA10", 11, ("RA10", "RP11", "AD1AN4")),
    10: ("AVSS", None, ("AVSS",)),
    11: ("AVDD", None, ("AVDD",)),
    12: ("RA2", 3, ("RA2", "RP3", "AD1AN0", "OA1OUT")),
    13: ("RA3", 4, ("RA3", "RP4", "AD1AN2")),
    14: ("RA4", 5, ("RA4", "RP5", "AD1AN1")),
    15: ("RA5", 6, ("RA5", "RP6", "AD3AN0")),
    16: ("RA6", 7, ("RA6", "RP7", "AD3AN2")),
    17: ("RB5", 22, ("RB5", "RP22", "AD3AN1")),
    18: ("VSS", None, ("VSS",)),
    19: ("VDD", None, ("VDD",)),
    20: ("RB0", 17, ("RB0", "RP17", "AD2AN0")),
    21: ("RB1", 18, ("RB1", "RP18", "TMS")),
    22: ("RB2", 19, ("RB2", "RP19", "AD2AN1")),
    23: ("RB8", 25, ("RB8", "RP25", "AD2AN4")),
    24: ("RB9", 26, ("RB9", "RP26", "AD2AN3")),
    25: ("VSS", None, ("VSS",)),
    26: ("VDD", None, ("VDD",)),
    27: ("RB3", 20, ("RB3", "RP20", "PGD1")),
    28: ("RB4", 21, ("RB4", "RP21", "PGC1")),
    29: ("RB6", 23, ("RB6", "RP23", "AD4AN1")),
    30: ("RB7", 24, ("RB7", "RP24", "AD4AN2")),
    31: ("RB10", 27, ("RB10", "RP27", "AD4AN4")),
    32: ("RB11", 28, ("RB11", "RP28", "SDI2")),
    33: ("RC8", 41, ("RC8", "RP41")),
    34: ("RC9", 42, ("RC9", "RP42")),
    35: ("RC6", 39, ("RC6", "RP39")),
    36: ("RC7", 40, ("RC7", "RP40")),
    37: ("VSS", None, ("VSS",)),
    38: ("VDD", None, ("VDD",)),
    39: ("RC0", 33, ("RC0", "RP33", "OSCO")),
    40: ("RC1", 34, ("RC1", "RP34", "OSCI")),
    41: ("RC2", 35, ("RC2", "RP35", "PGC3")),
    42: ("RC5", 38, ("RC5", "RP38", "PGD3")),
    43: ("RC3", 36, ("RC3", "RP36", "PWM3H")),
    44: ("RC4", 37, ("RC4", "RP37", "PWM3L")),
    45: ("RC10", 43, ("RC10", "RP43", "PWM7H")),
    46: ("RC11", 44, ("RC11", "RP44", "PWM7L")),
    47: ("VSS", None, ("VSS",)),
    48: ("VDD", None, ("VDD",)),
    49: ("RD0", 49, ("RD0", "RP49", "PWM2H")),
    50: ("RD1", 50, ("RD1", "RP50", "TCK")),
    51: ("RD2", 51, ("RD2", "RP51", "TDO")),
    52: ("RD3", 52, ("RD3", "RP52", "TDI")),
    53: ("SWVDD", None, ("SWVDD",)),
    54: ("Lx", None, ("Lx",)),
    55: ("SWVSS", None, ("SWVSS",)),
    56: ("VDDCORE", None, ("VDDCORE",)),
    57: ("VSS", None, ("VSS",)),
    58: ("VDD", None, ("VDD",)),
    59: ("RD5", 54, ("RD5", "RP54", "PWM5H")),
    60: ("RD6", 55, ("RD6", "RP55", "PWM5L")),
    61: ("RD4", 53, ("RD4", "RP53")),
    62: ("RD7", 56, ("RD7", "RP56")),
    63: ("RD8", 57, ("RD8", "RP57")),
    64: ("MCLR", None, ("MCLR",)),
}

DS70005591C_KEY_CHECKPOINTS: Dict[int, Dict[str, Any]] = {
    1: {"primary_name": "RA0", "rp_num": 1, "debug_func": "PGD2"},
    3: {"primary_name": "RA1", "rp_num": 2, "debug_func": "PGC2"},
    4: {"primary_name": "VSS", "rp_num": None, "pin_class": "GROUND"},
    5: {"primary_name": "VDD", "rp_num": None, "pin_class": "POWER"},
    10: {"primary_name": "AVSS", "rp_num": None, "pin_class": "AVSS"},
    11: {"primary_name": "AVDD", "rp_num": None, "pin_class": "AVDD"},
    18: {"primary_name": "VSS", "rp_num": None, "pin_class": "GROUND"},
    19: {"primary_name": "VDD", "rp_num": None, "pin_class": "POWER"},
    25: {"primary_name": "VSS", "rp_num": None, "pin_class": "GROUND"},
    26: {"primary_name": "VDD", "rp_num": None, "pin_class": "POWER"},
    37: {"primary_name": "VSS", "rp_num": None, "pin_class": "GROUND"},
    38: {"primary_name": "VDD", "rp_num": None, "pin_class": "POWER"},
    39: {"primary_name": "RC0", "rp_num": 33, "osc_func": "OSCO"},
    40: {"primary_name": "RC1", "rp_num": 34, "osc_func": "OSCI"},
    47: {"primary_name": "VSS", "rp_num": None, "pin_class": "GROUND"},
    48: {"primary_name": "VDD", "rp_num": None, "pin_class": "POWER"},
    53: {"primary_name": "SWVDD", "rp_num": None, "pin_class": "SWVDD"},
    54: {"primary_name": "Lx", "rp_num": None, "pin_class": "SMPS_LX"},
    55: {"primary_name": "SWVSS", "rp_num": None, "pin_class": "SWVSS"},
    56: {"primary_name": "VDDCORE", "rp_num": None, "pin_class": "VDDCORE"},
    57: {"primary_name": "VSS", "rp_num": None, "pin_class": "GROUND"},
    58: {"primary_name": "VDD", "rp_num": None, "pin_class": "POWER"},
    64: {"primary_name": "MCLR", "rp_num": None, "pin_class": "MCLR"},
}


# =============================================================================
# Provenance & Cross-Verification Functions
# =============================================================================


def _sha256_file(path: pathlib.Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def verify_dfp_provenance(dfp_dir: pathlib.Path = DEFAULT_DFP_DIR) -> Dict[str, Any]:
    """Verify installed Microchip dsPIC33AK-MP_DFP files against pinned SHA-256 hashes."""
    root = pathlib.Path(dfp_dir)
    if not root.is_dir():
        return {
            "dfp_installed": False,
            "dfp_dir": str(root),
            "dfp_version": DFP_VERSION,
            "verified": False,
            "mismatches": ["DFP directory not installed on host"],
            "file_hashes": {},
        }

    mismatches: List[str] = []
    file_hashes: Dict[str, Dict[str, Any]] = {}
    for rel, expected_sha in DFP_PROVENANCE_SHA256.items():
        fp = root / rel
        if not fp.is_file():
            mismatches.append(f"Missing DFP file: {rel}")
            file_hashes[rel] = {"expected_sha256": expected_sha, "actual_sha256": None, "match": False}
            continue
        actual = _sha256_file(fp)
        match = actual == expected_sha
        if not match:
            mismatches.append(f"SHA-256 mismatch for {rel}: expected {expected_sha}, got {actual}")
        file_hashes[rel] = {"expected_sha256": expected_sha, "actual_sha256": actual, "match": match}

    return {
        "dfp_installed": True,
        "dfp_dir": str(root),
        "dfp_version": DFP_VERSION,
        "dfp_release_date": DFP_RELEASE_DATE,
        "verified": len(mismatches) == 0,
        "mismatches": mismatches,
        "file_hashes": file_hashes,
    }


def verify_pin_table_against_independent_expected() -> Dict[str, Any]:
    """Verify all 64 pins of DEVICE_PIN_TABLE against INDEPENDENT_DS70005591C_TABLE5_64PIN."""
    errors: List[str] = []
    if len(DEVICE_PIN_TABLE) != PACKAGE_PIN_COUNT:
        errors.append(f"Expected {PACKAGE_PIN_COUNT} pins, got {len(DEVICE_PIN_TABLE)}")
    if set(PIN_BY_NUMBER.keys()) != set(range(1, PACKAGE_PIN_COUNT + 1)):
        errors.append("Pin numbers do not cover exact 1..64 range")

    for pnum in range(1, PACKAGE_PIN_COUNT + 1):
        pin = PIN_BY_NUMBER[pnum]
        exp_name, exp_rp, exp_funcs = INDEPENDENT_DS70005591C_TABLE5_64PIN[pnum]
        if pin.primary_name != exp_name:
            errors.append(f"Pin {pnum}: primary_name {pin.primary_name!r} != expected {exp_name!r}")
        if pin.rp_num != exp_rp:
            errors.append(f"Pin {pnum}: rp_num {pin.rp_num!r} != expected {exp_rp!r}")
        if exp_rp is None and pin.pps_capable:
            errors.append(f"Pin {pnum} ({pin.primary_name}): non-RP pin marked pps_capable=True")
        if exp_rp is not None and not pin.pps_capable:
            errors.append(f"Pin {pnum} ({pin.primary_name}): RP{exp_rp} pin marked pps_capable=False")
        for fn in exp_funcs:
            if fn not in pin.alt_functions:
                errors.append(f"Pin {pnum} ({pin.primary_name}): missing expected function {fn!r}")

    for pnum, checks in DS70005591C_KEY_CHECKPOINTS.items():
        pin = PIN_BY_NUMBER[pnum]
        for attr, exp_val in checks.items():
            actual = getattr(pin, attr)
            if actual != exp_val:
                errors.append(f"Checkpoint pin {pnum}.{attr}: {actual!r} != expected {exp_val!r}")

    return {
        "passed": len(errors) == 0,
        "checked_pin_count": len(INDEPENDENT_DS70005591C_TABLE5_64PIN),
        "checkpoint_count": len(DS70005591C_KEY_CHECKPOINTS),
        "errors": errors,
    }


def verify_against_live_dfp(dfp_dir: pathlib.Path = DEFAULT_DFP_DIR) -> Dict[str, Any]:
    """Cross-verify static 64-pin table, RPOR, RPINR, and _RPOUT_* directly against installed DFP XML/H."""
    prov = verify_dfp_provenance(dfp_dir)
    if not prov["dfp_installed"]:
        return {"dfp_installed": False, "passed": False, "provenance": prov, "errors": ["DFP not installed"]}

    root = pathlib.Path(dfp_dir)
    errors: List[str] = list(prov["mismatches"])

    # 1. Verify ATDF QFN64 pinout + RPOR + RPINR
    atdf = ET.parse(root / "atdf" / "dsPIC33AK512MPS506.atdf").getroot()
    qfn64 = atdf.find(".//pinout[@name='QFN64']")
    if qfn64 is None:
        errors.append("ATDF missing QFN64 pinout")
    else:
        atdf_pads = {int(el.attrib["position"]): el.attrib["pad"] for el in qfn64.findall("pin")}
        for pnum in range(1, 65):
            if atdf_pads.get(pnum) != PIN_BY_NUMBER[pnum].pad_name:
                errors.append(
                    f"ATDF pin {pnum} mismatch: table={PIN_BY_NUMBER[pnum].pad_name!r}, atdf={atdf_pads.get(pnum)!r}"
                )

    atdf_rpor: Dict[int, Tuple[str, str, int, int]] = {}
    atdf_rpinr: Dict[str, Tuple[str, int, int]] = {}
    for reg in atdf.findall(".//register"):
        rname = reg.attrib.get("name", "")
        if rname.startswith("RPOR"):
            for bf in reg.findall("bitfield"):
                m = re.fullmatch(r"RP(\d+)R", bf.attrib["name"])
                if m:
                    mask = int(bf.attrib["mask"], 16)
                    shift = (mask & -mask).bit_length() - 1
                    atdf_rpor[int(m.group(1))] = (rname, bf.attrib["name"], shift, mask)
        elif rname.startswith("RPINR"):
            for bf in reg.findall("bitfield"):
                mask = int(bf.attrib["mask"], 16)
                shift = (mask & -mask).bit_length() - 1
                atdf_rpinr[bf.attrib["name"]] = (rname, shift, mask)

    for rp, info in RPOR_MAP_BY_RP.items():
        exp = atdf_rpor.get(rp)
        got = (info["reg"], info["bitfield"], info["shift"], info["mask"])
        if exp != got:
            errors.append(f"RPOR mismatch for RP{rp}: table={got} vs atdf={exp}")

    for bname, info in RPINR_INPUT_REGISTERS.items():
        exp = atdf_rpinr.get(bname)
        got = (info["reg"], info["shift"], info["mask"])
        if exp != got:
            errors.append(f"RPINR mismatch for {bname}: table={got} vs atdf={exp}")

    # 2. Verify EDC PIC PinList functions
    pic = ET.parse(root / "edc" / "DSPIC33AK512MPS506.PIC").getroot()
    edc_ns = "{http://crownking/edc}"
    pinlist = pic.find(f".//{edc_ns}PinList")
    if pinlist is None:
        errors.append("EDC PIC missing PinList")
    else:
        for idx, pin_el in enumerate(pinlist.findall(f"{edc_ns}Pin"), start=1):
            vnames = tuple(vp.attrib.get(f"{edc_ns}name", "") for vp in pin_el.findall(f"{edc_ns}VirtualPin"))
            if vnames != PIN_BY_NUMBER[idx].alt_functions:
                errors.append(f"EDC PIC pin {idx} functions mismatch: table={PIN_BY_NUMBER[idx].alt_functions} vs pic={vnames}")

    # 3. Verify p33AK512MPS506.h _RPOUT_* macros
    h_txt = (root / "xc16" / "support" / "dsPIC33A" / "h" / "p33AK512MPS506.h").read_text(
        encoding="utf-8", errors="replace"
    )
    h_rpout = {
        m.group(1): int(m.group(2))
        for m in re.finditer(r"#define\s+_RPOUT_(\w+)\s+(\d+)", h_txt)
    }
    for fname, fcode in RPOUT_FUNCTION_CODES.items():
        if h_rpout.get(fname) != fcode:
            errors.append(f"_RPOUT_{fname} mismatch: table={fcode} vs header={h_rpout.get(fname)}")

    return {
        "dfp_installed": True,
        "passed": len(errors) == 0,
        "provenance": prov,
        "verified_pin_count": 64,
        "verified_rpor_count": len(RPOR_MAP_BY_RP),
        "verified_rpinr_count": len(RPINR_INPUT_REGISTERS),
        "verified_rpout_code_count": len(RPOUT_FUNCTION_CODES),
        "errors": errors,
    }


# =============================================================================
# Explicit Diff Ledger vs Read-Only Upstream N36 (NEVER mutates upstream N36)
# =============================================================================


def build_n36_diff_ledger(n36_pins: Sequence[Any]) -> Dict[str, Any]:
    """Build explicit diff ledger comparing upstream N36 pin table against authoritative 64-pin model."""
    n36_by_pin = {int(p.pkg_pin): p for p in n36_pins}
    pin_diffs: List[Dict[str, Any]] = []
    critical_power_collisions: List[Dict[str, Any]] = []
    missing_from_n36: List[int] = []

    for pnum in range(1, PACKAGE_PIN_COUNT + 1):
        real_pin = PIN_BY_NUMBER[pnum]
        n36_pin = n36_by_pin.get(pnum)
        if n36_pin is None:
            missing_from_n36.append(pnum)
            if real_pin.pin_class in FORBIDDEN_PPS_PIN_CLASSES or real_pin.osc_func is not None:
                pin_diffs.append(
                    {
                        "pkg_pin": pnum,
                        "n36_entry": None,
                        "authoritative": {
                            "primary_name": real_pin.primary_name,
                            "pad_name": real_pin.pad_name,
                            "rp_num": real_pin.rp_num,
                            "pin_class": real_pin.pin_class,
                            "osc_func": real_pin.osc_func,
                            "debug_func": real_pin.debug_func,
                        },
                        "severity": "CRITICAL" if real_pin.pin_class in FORBIDDEN_PPS_PIN_CLASSES else "HIGH",
                        "issue": f"Missing from upstream N36 table (only defines pins 1..29); real pin is {real_pin.primary_name} ({real_pin.pin_class})",
                    }
                )
            continue

        n36_cat = str(n36_pin.category)
        n36_name = str(n36_pin.name)
        n36_rp = n36_pin.rp_num
        issues: List[str] = []

        if n36_cat == "PPS" and not real_pin.pps_capable:
            issues.append(
                f"CRITICAL_POWER_OR_FIXED_COLLISION: N36 marks pin {pnum} as PPS ({n36_name}/RP{n36_rp}) "
                f"but real dsPIC33AK512MPS506 pin {pnum} is {real_pin.primary_name} ({real_pin.pin_class})"
            )
            critical_power_collisions.append(
                {
                    "pkg_pin": pnum,
                    "n36_name": n36_name,
                    "n36_rp_num": n36_rp,
                    "real_primary_name": real_pin.primary_name,
                    "real_pin_class": real_pin.pin_class,
                }
            )
        if real_pin.primary_name not in n36_name and (real_pin.port is None or real_pin.port not in n36_name):
            issues.append(f"Pin identity mismatch: N36={n36_name!r} vs real={real_pin.primary_name!r}")
        if n36_rp != real_pin.rp_num:
            issues.append(f"RP number mismatch: N36=RP{n36_rp} vs real=RP{real_pin.rp_num}")
        if bool(n36_pin.five_v_tolerant) != real_pin.five_v_tolerant:
            issues.append(
                f"5V-tolerance mismatch: N36={bool(n36_pin.five_v_tolerant)} vs real={real_pin.five_v_tolerant} ({real_pin.five_v_tolerance_condition})"
            )

        if issues:
            pin_diffs.append(
                {
                    "pkg_pin": pnum,
                    "n36_entry": {
                        "name": n36_name,
                        "category": n36_cat,
                        "rp_num": n36_rp,
                        "five_v_tolerant": bool(n36_pin.five_v_tolerant),
                    },
                    "authoritative": {
                        "primary_name": real_pin.primary_name,
                        "pad_name": real_pin.pad_name,
                        "port": real_pin.port,
                        "rp_num": real_pin.rp_num,
                        "pin_class": real_pin.pin_class,
                        "five_v_tolerant": real_pin.five_v_tolerant,
                        "debug_func": real_pin.debug_func,
                        "osc_func": real_pin.osc_func,
                    },
                    "severity": "CRITICAL" if any("CRITICAL" in x for x in issues) else "HIGH",
                    "issues": issues,
                }
            )

    return {
        "model_revision": MODEL_REVISION,
        "upstream_reference": "pcb-wave3-ref/contrib/gemini/issue33/n50/cluster_cpsat_opt/n36_pin_pps_reassign.py",
        "upstream_mutated": False,
        "authoritative_pin_count": PACKAGE_PIN_COUNT,
        "n36_pin_count": len(n36_pins),
        "missing_from_n36_count": len(missing_from_n36),
        "missing_from_n36_pins": missing_from_n36,
        "critical_power_collisions_count": len(critical_power_collisions),
        "critical_power_collisions": critical_power_collisions,
        "total_discrepancy_records": len(pin_diffs),
        "discrepancies": pin_diffs,
        "register_and_code_notes": [
            "N36 indexed RPORx by signal instead of by assigned RP pin ((rp_num - 1) // 4) and used 6-bit mask 0x3F with wrong (rp_num % 4)*8 shift; real dsPIC33AK512MPS506 uses 7-bit RPOR{k}bits.RP{n}R at ((n-1)%4)*8.",
            "N36 used synthetic RPOUT codes (e.g. SPI1_SCK=6, UART1_TX=1, CAN1_TX=14); real DFP v1.6.273 codes are _RPOUT_SCK1=26, _RPOUT_SDO1=25, _RPOUT_U1TX=19, _RPOUT_CAN1TX=17, _RPOUT_PEVTA=61.",
            "N36 used synthetic RPINR indices (e.g. QEI1=RPINR14, SPI1_SDI=RPINR20, UART1_RX=RPINR18, CAN1_RX=RPINR26); real DFP v1.6.273 uses RPINR9 (QEIA1R/QEIB1R), RPINR8 (PCI8R), RPINR14 (SDI1R), RPINR13 (U1RXR), RPINR17 (CAN1RXR).",
        ],
    }


# =============================================================================
# Strict PPS Assignment Validator (Rejects Power/GND/VDDCORE/MCLR/Fixed Pins)
# =============================================================================


def validate_pps_assignment(
    *,
    pkg_pin: int,
    sig_id: str,
    direction: str,
    needs_5v_tol: bool = False,
    rpout_func: Optional[str] = None,
    rpinr_field: Optional[str] = None,
    locked_board_pins: Optional[Set[int]] = None,
    raise_on_error: bool = True,
) -> Tuple[bool, List[str]]:
    """Strictly validate a single PPS assignment against the authoritative 64-pin model.

    Rejects ANY PPS assignment to power/GND/AVDD/AVSS/SWVDD/SWVSS/VDDCORE/Lx/MCLR
    or board-locked fixed-function pins (e.g. OSCI/OSCO, active debug PGC/PGD,
    dedicated analog sense pins), invalid 5V tolerance, or invalid DFP PPS codes.
    """
    errors: List[str] = []
    if pkg_pin not in PIN_BY_NUMBER:
        errors.append(f"{sig_id}: package pin {pkg_pin} is out of valid 1..64 QFN64 range")
    else:
        pin = PIN_BY_NUMBER[pkg_pin]
        if pin.pin_class in FORBIDDEN_PPS_PIN_CLASSES:
            errors.append(
                f"{sig_id}: FORBIDDEN PPS assignment to {pin.pin_class} pin {pkg_pin} ({pin.primary_name}/{pin.pad_name})"
            )
        if not pin.pps_capable or pin.rp_num is None:
            errors.append(
                f"{sig_id}: pin {pkg_pin} ({pin.primary_name}) is NOT PPS-capable (rp_num={pin.rp_num})"
            )
        if locked_board_pins and pkg_pin in locked_board_pins:
            errors.append(
                f"{sig_id}: pin {pkg_pin} ({pin.primary_name}) is reserved/locked for a fixed board function"
            )
        if needs_5v_tol and not pin.five_v_tolerant:
            errors.append(
                f"{sig_id}: requires 5V tolerance, but pin {pkg_pin} ({pin.primary_name}) is not 5V-tolerant ({pin.five_v_tolerance_condition})"
            )
        if pin.rp_num is not None and pin.rp_num not in RPOR_MAP_BY_RP:
            errors.append(f"{sig_id}: RP{pin.rp_num} not found in DFP RPOR register map")

    dir_u = str(direction).upper()
    if dir_u == "OUT":
        if rpout_func is not None and rpout_func not in RPOUT_FUNCTION_CODES:
            errors.append(f"{sig_id}: unknown DFP _RPOUT_ function {rpout_func!r}")
    elif dir_u == "IN":
        if rpinr_field is not None and rpinr_field not in RPINR_INPUT_REGISTERS:
            errors.append(f"{sig_id}: unknown DFP RPINR bitfield {rpinr_field!r}")
    else:
        errors.append(f"{sig_id}: invalid PPS direction {direction!r} (must be 'IN' or 'OUT')")

    if errors and raise_on_error:
        raise ValueError("; ".join(errors))
    return (len(errors) == 0), errors


def validate_pps_solution(
    assignments: Sequence[Dict[str, Any]],
    *,
    locked_board_pins: Optional[Set[int]] = None,
    raise_on_error: bool = True,
) -> Tuple[bool, List[str]]:
    """Validate an entire PPS assignment solution against the authoritative 64-pin model."""
    errors: List[str] = []
    seen_pins: Set[int] = set()
    seen_sigs: Set[str] = set()
    seen_rpinr: Set[str] = set()

    for a in assignments:
        sig_id = str(a.get("sig_id") or "")
        if not sig_id:
            errors.append(f"Assignment missing sig_id: {a}")
            continue
        if sig_id in seen_sigs:
            errors.append(f"Duplicate PPS signal assignment: {sig_id}")
        seen_sigs.add(sig_id)

        try:
            pn = int(a["pkg_pin"])
        except (KeyError, TypeError, ValueError):
            errors.append(f"{sig_id}: invalid pkg_pin {a.get('pkg_pin')!r}")
            continue

        if pn in seen_pins:
            errors.append(f"{sig_id}: duplicate assignment to physical pin {pn}")
        seen_pins.add(pn)

        ok, item_errs = validate_pps_assignment(
            pkg_pin=pn,
            sig_id=sig_id,
            direction=str(a.get("direction") or ""),
            needs_5v_tol=bool(a.get("needs_5v_tol", False)),
            rpout_func=a.get("rpout_func"),
            rpinr_field=a.get("rpinr_field"),
            locked_board_pins=locked_board_pins,
            raise_on_error=False,
        )
        errors.extend(item_errs)

        if ok and pn in PIN_BY_NUMBER:
            pin = PIN_BY_NUMBER[pn]
            if a.get("rp_num") is not None and int(a["rp_num"]) != pin.rp_num:
                errors.append(f"{sig_id}: rp_num {a['rp_num']} != authoritative RP{pin.rp_num} for pin {pn}")
            if str(a.get("direction", "")).upper() == "OUT":
                if a.get("rpor_reg") and a["rpor_reg"] != pin.rpor_reg:
                    errors.append(f"{sig_id}: rpor_reg {a['rpor_reg']} != authoritative {pin.rpor_reg} for RP{pin.rp_num}")
                if a.get("rpor_bitfield") and a["rpor_bitfield"] != pin.rpor_bitfield:
                    errors.append(f"{sig_id}: rpor_bitfield {a['rpor_bitfield']} != authoritative {pin.rpor_bitfield}")
                if a.get("rpout_func") and a.get("pps_func_code") is not None:
                    exp_code = RPOUT_FUNCTION_CODES.get(str(a["rpout_func"]))
                    if int(a["pps_func_code"]) != exp_code:
                        errors.append(
                            f"{sig_id}: pps_func_code {a['pps_func_code']} != DFP _RPOUT_{a['rpout_func']}={exp_code}"
                        )
            elif str(a.get("direction", "")).upper() == "IN" and a.get("rpinr_field"):
                rf = str(a["rpinr_field"])
                if rf in seen_rpinr:
                    errors.append(f"{sig_id}: duplicate RPINR input bitfield {rf}")
                seen_rpinr.add(rf)
                if rf in RPINR_INPUT_REGISTERS and a.get("rpinr_reg"):
                    if a["rpinr_reg"] != RPINR_INPUT_REGISTERS[rf]["reg"]:
                        errors.append(
                            f"{sig_id}: rpinr_reg {a['rpinr_reg']} != DFP {RPINR_INPUT_REGISTERS[rf]['reg']} for {rf}"
                        )

    if errors and raise_on_error:
        raise ValueError("Invalid PPS solution:\n  - " + "\n  - ".join(errors))
    return (len(errors) == 0), errors


def get_device_provenance() -> Dict[str, Any]:
    """Return structured provenance record for the authoritative 64-pin dsPIC33AK512MPS506 model."""
    return {
        "part_number": PART_NUMBER,
        "package": PACKAGE_NAME,
        "pin_count": PACKAGE_PIN_COUNT,
        "model_revision": MODEL_REVISION,
        "prior_synthetic_fixture_revision": PRIOR_SYNTHETIC_FIXTURE_REVISION,
        "datasheet_reference": dict(DATASHEET_REFERENCE),
        "dfp_version": DFP_VERSION,
        "dfp_release_date": DFP_RELEASE_DATE,
        "dfp_sha256": dict(DFP_PROVENANCE_SHA256),
    }


def export_p11_locked_mcu_table() -> Dict[str, Any]:
    """Export Phase 11-compatible authoritative 64-pin locked MCU pin table."""
    pins_out: List[Dict[str, Any]] = []
    for p in DEVICE_PIN_TABLE:
        if p.pin_class in ("POWER", "GROUND", "AVDD", "AVSS", "SWVDD", "SWVSS"):
            cat = "POWER"
        elif p.pin_class in ("VDDCORE", "SMPS_LX"):
            cat = p.pin_class
        elif p.pin_class == "MCLR":
            cat = "RESERVED_DBG"
        elif p.osc_func is not None:
            cat = "OSC"
        else:
            cat = "PPS"
        pins_out.append(
            {
                "pkg_pin": str(p.pkg_pin),
                "name": p.primary_name if p.port is None else f"{p.port}_RP{p.rp_num}",
                "pad_name": p.pad_name,
                "port": p.port,
                "rp_num": p.rp_num,
                "pin_class": p.pin_class,
                "power_domain": p.power_domain,
                "category": cat,
                "pps_capable": p.pps_capable,
                "has_analog": p.has_analog,
                "ansel_bit": p.ansel_bit,
                "debug_func": p.debug_func,
                "osc_func": p.osc_func,
                "five_v_tolerant": p.five_v_tolerant,
                "five_v_tolerance_condition": p.five_v_tolerance_condition,
                "alt_functions": list(p.alt_functions),
            }
        )

    return {
        "part_number": PART_NUMBER,
        "package": PACKAGE_NAME,
        "pin_count": PACKAGE_PIN_COUNT,
        "model_revision": MODEL_REVISION,
        "dfp_version": DFP_VERSION,
        "datasheet_reference": DATASHEET_REFERENCE["document"] + " " + DATASHEET_REFERENCE["table"],
        "source": f"pcb/engine/p12_device_dspic33ak512mps506.py (DFP {DFP_VERSION}, {DATASHEET_REFERENCE['document']})",
        "source_sha256": DFP_PROVENANCE_SHA256["atdf/dsPIC33AK512MPS506.atdf"],
        "dfp_sha256": dict(DFP_PROVENANCE_SHA256),
        "vdd_nominal_v": 3.3,
        "pins": pins_out,
    }


def export_full_pin_table_dict() -> List[Dict[str, Any]]:
    """Serialize all 64 authoritative DevicePin records to JSON-ready dicts."""
    return [dataclasses.asdict(p) for p in DEVICE_PIN_TABLE]


# Self-check at import time: fail fast if static table ever drifts from independent expected table
_SELF_CHECK = verify_pin_table_against_independent_expected()
if not _SELF_CHECK["passed"]:
    raise RuntimeError(
        f"dsPIC33AK512MPS506 device model self-check failed: {_SELF_CHECK['errors']}"
    )
