#!/usr/bin/env python3
"""Phase 12: Authoritative 64-pin dsPIC33AK512MPS506 Co-Design A-E Ablation Engine.

Model revision: `dspic33ak512mps506_dfp_1_6_273_r2` (Microchip DFP v1.6.273 +
DS70005591C Table 5, 64-pin QFN64/TQFP64 MPS506/206).

Note on prior r1 results:
  - Prior Phase 12 r1 A-E results (`runs/phase9_15/p12_ablation.json`) were
    generated on an incorrect synthetic pin map and are preserved strictly as
    `synthetic_geometry_fixture_r1` (NOT real-device adoption).
  - All new r2 runs use the authoritative 64-pin `p12_device_dspic33ak512mps506`
    device model, real DFP v1.6.273 RPORx/RPINRx registers & `_RPOUT_*` codes,
    strict rejection of PPS assignments to power/GND/VDDCORE/MCLR/fixed pins,
    SCH <-> PCB <-> C <-> mapping JSON consistency checks, and real
    `xc-dsc-gcc` + `dsPIC33AK-MP_DFP` compile/link producing C + mapping JSON
    + ELF + map artifacts.
"""
from __future__ import annotations

import os

# Pin BLAS/OpenMP threads before importing numpy/scipy for reproducible runs.
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import argparse
import copy
import datetime
import hashlib
import importlib
import importlib.util
import json
import math
import pathlib
import platform
import re
import resource
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
import types
import uuid
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

from ortools.sat.python import cp_model

ENGINE_DIR = pathlib.Path(__file__).resolve().parent
LAB_ROOT = ENGINE_DIR.parent.parent
WORKSPACE_ROOT = LAB_ROOT.parent
PHASE7_REF_DIR = (WORKSPACE_ROOT / "pcb-phase7-ref").resolve()
WAVE3_REF_DIR = (WORKSPACE_ROOT / "pcb-wave3-ref").resolve()
KICAD_HAPPY_REF_DIR = (WORKSPACE_ROOT / "kicad-happy-ref").resolve()

G75_DIR = PHASE7_REF_DIR / "contrib" / "gemini" / "issue33" / "G75"
P5_DIR = G75_DIR / "p5_circuit_mechanics"
N36_SCRIPT_PATH = (
    WAVE3_REF_DIR
    / "contrib"
    / "gemini"
    / "issue33"
    / "n50"
    / "cluster_cpsat_opt"
    / "n36_pin_pps_reassign.py"
)

for _p in (str(ENGINE_DIR), str(P5_DIR), str(G75_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import p10_router  # noqa: E402
import p12_device_dspic33ak512mps506 as dspic_dev  # noqa: E402
from p10_router import (  # noqa: E402
    P10Config,
    load_kicad_board,
    route_board_p10,
    run_independent_drc_p10,
    sha256_file,
)
from drc_individual_diff import canonical_board_id  # noqa: E402

# Read-only G75 spatial field primitives (models.py & fields.py)
import models as g75_models  # noqa: E402
import fields as g75_fields  # noqa: E402

MODEL_REVISION: str = dspic_dev.MODEL_REVISION
PRIOR_SYNTHETIC_FIXTURE_REVISION: str = dspic_dev.PRIOR_SYNTHETIC_FIXTURE_REVISION

DEFAULT_SEEDS: Tuple[int, ...] = (7, 42, 73)
DEFAULT_WALL_BUDGET_S: float = 120.0
DEFAULT_OUT_JSON: pathlib.Path = LAB_ROOT / "runs" / "phase9_15" / "p12_ablation_r2.json"
LEGACY_R1_OUT_JSON: pathlib.Path = LAB_ROOT / "runs" / "phase9_15" / "p12_ablation.json"
DEFAULT_BOARDS_DIR: pathlib.Path = LAB_ROOT / "runs" / "phase9_15" / "p12_boards_r2"

DEFAULT_XC_DSC_GCC_CANDIDATES: Tuple[str, ...] = (
    os.environ.get("XC_DSC_GCC", "/opt/microchip/xc-dsc/bin/xc-dsc-gcc"),
)
DEFAULT_DFP_XC16_CANDIDATES: Tuple[str, ...] = (
    os.environ.get("DSPIC33AK_DFP_XC16", "/opt/microchip/dfp/dsPIC33AK-MP_DFP/xc16"),
)


# Authoritative real-component BOM catalog for dsPIC33AK512MPS506 QFN-64 M7 carrier
# Grounded in Microchip DS70005591D Sections 2.4–2.7 & Table 2-1 (buck 10uH DCR<1ohm Isat>300mA,
# VDDCORE 10uF+0.1uF, SWVDD 10uF(4.7uF min)+0.1uF, MCLR 10k, 8MHz XTAL + 18pF C0G).
CARRIER_BOM_CATALOG: Dict[str, Dict[str, Any]] = {
    "U1": {
        "mpn": "DSPIC33AK512MPS506-I/M7",
        "manufacturer": "Microchip Technology",
        "description": "32-bit DSC 200MHz 512KB Flash QFN-64 9x9mm 0.5mm pitch",
        "ds_ref": "DS70005591D Table 5 / C04-2483-M7 Rev F",
        "temp_range_c": "-40..+85",
    },
    "L_CORE": {
        "mpn": "74479777310A",
        "manufacturer": "Wurth Elektronik",
        "description": "10uH +/-20% Shielded Multilayer Power Inductor 0805",
        "inductance_uh": 10.0,
        "isat_ma": 900.0,
        "dcr_max_ohm": 0.375,
        "dcr_typ_ohm": 0.300,
        "ds_ref": "DS70005591D Section 2.4.2 Table 2-1 (10uH, DCR<1ohm, Isat>300mA)",
        "temp_range_c": "-40..+125",
    },
    "C_VCORE": {
        "mpn": "GRM21BR71C106KE15L",
        "manufacturer": "Murata Electronics",
        "description": "10uF +/-10% 16V X7R MLCC 0805 (VDDCORE buck output bulk)",
        "capacitance_uf": 10.0,
        "voltage_rating_v": 16.0,
        "dielectric": "X7R",
        "dc_bias_eff_uf": 7.8,
        "dc_bias_v": 1.1,
        "ds_ref": "DS70005591D Section 2.4 Fig 2-2 C1 (10uF, 4.7uF min)",
        "temp_range_c": "-55..+125",
    },
    "C_VCORE_HF": {
        "mpn": "CL10B104KB8NNNC",
        "manufacturer": "Samsung Electro-Mechanics",
        "description": "100nF +/-10% 50V X7R MLCC 0603 (VDDCORE HF bypass)",
        "capacitance_uf": 0.1,
        "voltage_rating_v": 50.0,
        "dielectric": "X7R",
        "dc_bias_eff_uf": 0.098,
        "dc_bias_v": 1.1,
        "ds_ref": "DS70005591D Section 2.4 Fig 2-2 C2 (0.1uF close to VDDCORE pin 56)",
        "temp_range_c": "-55..+125",
    },
    "C_SWVDD_BULK": {
        "mpn": "GRM21BR71C106KE15L",
        "manufacturer": "Murata Electronics",
        "description": "10uF +/-10% 16V X7R MLCC 0805 (SWVDD buck input bulk)",
        "capacitance_uf": 10.0,
        "voltage_rating_v": 16.0,
        "dielectric": "X7R",
        "dc_bias_eff_uf": 5.8,
        "dc_bias_v": 3.3,
        "ds_ref": "DS70005591D Section 2.4 Fig 2-2 C3 (10uF, 4.7uF min close to SWVDD pin 53)",
        "temp_range_c": "-55..+125",
    },
    "C_SWVDD_HF": {
        "mpn": "CL10B104KB8NNNC",
        "manufacturer": "Samsung Electro-Mechanics",
        "description": "100nF +/-10% 50V X7R MLCC 0603 (SWVDD HF bypass)",
        "capacitance_uf": 0.1,
        "voltage_rating_v": 50.0,
        "dielectric": "X7R",
        "dc_bias_eff_uf": 0.095,
        "dc_bias_v": 3.3,
        "ds_ref": "DS70005591D Section 2.4 Fig 2-2 C4 (0.1uF close to SWVDD pin 53)",
        "temp_range_c": "-55..+125",
    },
    "C_AVDD": {
        "mpn": "CL10B104KB8NNNC",
        "manufacturer": "Samsung Electro-Mechanics",
        "description": "100nF +/-10% 50V X7R MLCC 0603 (AVDD/AVSS analog bypass)",
        "capacitance_uf": 0.1,
        "voltage_rating_v": 50.0,
        "dielectric": "X7R",
        "dc_bias_eff_uf": 0.095,
        "dc_bias_v": 3.3,
        "ds_ref": "DS70005591D Section 2.2/2.3 AVDD/AVSS decoupling (pins 11/10)",
        "temp_range_c": "-55..+125",
    },
    "C1": {
        "mpn": "CL10B104KB8NNNC",
        "manufacturer": "Samsung Electro-Mechanics",
        "description": "100nF +/-10% 50V X7R MLCC 0603 (VDD_6/VSS_6 bypass)",
        "capacitance_uf": 0.1,
        "voltage_rating_v": 50.0,
        "dielectric": "X7R",
        "dc_bias_eff_uf": 0.095,
        "dc_bias_v": 3.3,
        "ds_ref": "DS70005591D Section 2.2 VDD/VSS decoupling (pins 5/4)",
        "temp_range_c": "-55..+125",
    },
    "C2": {
        "mpn": "CL10B104KB8NNNC",
        "manufacturer": "Samsung Electro-Mechanics",
        "description": "100nF +/-10% 50V X7R MLCC 0603 (VDD_2/VSS_2 bypass)",
        "capacitance_uf": 0.1,
        "voltage_rating_v": 50.0,
        "dielectric": "X7R",
        "dc_bias_eff_uf": 0.095,
        "dc_bias_v": 3.3,
        "ds_ref": "DS70005591D Section 2.2 VDD/VSS decoupling (pins 19/18)",
        "temp_range_c": "-55..+125",
    },
    "C3": {
        "mpn": "CL10B104KB8NNNC",
        "manufacturer": "Samsung Electro-Mechanics",
        "description": "100nF +/-10% 50V X7R MLCC 0603 (VDD_1/VSS_1 bypass)",
        "capacitance_uf": 0.1,
        "voltage_rating_v": 50.0,
        "dielectric": "X7R",
        "dc_bias_eff_uf": 0.095,
        "dc_bias_v": 3.3,
        "ds_ref": "DS70005591D Section 2.2 VDD/VSS decoupling (pins 38/37)",
        "temp_range_c": "-55..+125",
    },
    "C4": {
        "mpn": "CL10B104KB8NNNC",
        "manufacturer": "Samsung Electro-Mechanics",
        "description": "100nF +/-10% 50V X7R MLCC 0603 (VDD_3/VSS_3 bypass)",
        "capacitance_uf": 0.1,
        "voltage_rating_v": 50.0,
        "dielectric": "X7R",
        "dc_bias_eff_uf": 0.095,
        "dc_bias_v": 3.3,
        "ds_ref": "DS70005591D Section 2.2 VDD/VSS decoupling (pins 58/57)",
        "temp_range_c": "-55..+125",
    },
    "R1": {
        "mpn": "RC0603FR-0710KL",
        "manufacturer": "Yageo",
        "description": "10k +/-1% 0.1W Thick Film Resistor 0603 (MCLR pull-up)",
        "ds_ref": "DS70005591D Section 2.5 Fig 2-4 (R<=10k, 10k recommended)",
        "temp_range_c": "-55..+155",
    },
    "Y1": {
        "mpn": "ABM8G-8.000MHZ-18-D2Y-T",
        "manufacturer": "Abracon",
        "description": "8.000MHz +/-20ppm 18pF SMD Crystal 3.2x2.5mm",
        "ds_ref": "DS70005591D Section 2.7 POSC <=12mm from pins 39/40",
        "temp_range_c": "-40..+85",
    },
    "C5": {
        "mpn": "CL10C180JB8NNNC",
        "manufacturer": "Samsung Electro-Mechanics",
        "description": "18pF +/-5% 50V C0G/NP0 MLCC 0603 (OSCO load cap)",
        "ds_ref": "DS70005591D Section 2.7 crystal load cap",
        "temp_range_c": "-55..+125",
    },
    "C6": {
        "mpn": "CL10C180JB8NNNC",
        "manufacturer": "Samsung Electro-Mechanics",
        "description": "18pF +/-5% 50V C0G/NP0 MLCC 0603 (OSCI load cap)",
        "ds_ref": "DS70005591D Section 2.7 crystal load cap",
        "temp_range_c": "-55..+125",
    },
    "J_DBG": {
        "mpn": "61300511121",
        "manufacturer": "Wurth Elektronik",
        "description": "2.54mm 1x05 Vertical Pin Header (ICSP PGx2)",
        "ds_ref": "DS70005591D Section 2.6 ICSP",
        "temp_range_c": "-40..+125",
    },
    "J1_MOTOR": {
        "mpn": "61301011121",
        "manufacturer": "Wurth Elektronik",
        "description": "2.54mm 1x10 Vertical Pin Header (Motor PWM/Fault/Sense)",
        "ds_ref": "Carrier motor interface",
        "temp_range_c": "-40..+125",
    },
    "J2_COMMS": {
        "mpn": "61300811121",
        "manufacturer": "Wurth Elektronik",
        "description": "2.54mm 1x08 Vertical Pin Header (SPI/UART/CAN/I2C)",
        "ds_ref": "Carrier comms interface",
        "temp_range_c": "-40..+125",
    },
    "J3_AUX": {
        "mpn": "61300411121",
        "manufacturer": "Wurth Elektronik",
        "description": "2.54mm 1x04 Vertical Pin Header (Aux GPIO/Power)",
        "ds_ref": "Carrier aux interface",
        "temp_range_c": "-40..+125",
    },
}

# Board outline (54 mm x 44 mm, 2-layer carrier for authoritative 64-pin QFN64)
BOARD_X_MIN = 100.0
BOARD_Y_MIN = 100.0
BOARD_X_MAX = 154.0
BOARD_Y_MAX = 144.0
BOARD_RECT: Tuple[float, float, float, float] = (
    BOARD_X_MIN,
    BOARD_Y_MIN,
    BOARD_X_MAX,
    BOARD_Y_MAX,
)

# Authoritative locked non-PPS MCU pins on 64-pin dsPIC33AK512MPS506
# (DS70005591C Table 5 + Microchip DFP v1.6.273)
# Maps 1-based package pin -> (pin_name, net_name, category)
LOCKED_MCU_PINS: Dict[int, Tuple[str, str, str]] = {
    # Active ICSP debug port (PGx2 adjacent to MCLR pin 64)
    1: ("RA0_PGD2", "PGD2", "RESERVED_DBG"),
    3: ("RA1_PGC2", "PGC2", "RESERVED_DBG"),
    # Hardware-fixed digital power/ground rails (ALL 6 VDD/VSS pairs)
    4: ("VSS_6", "GND", "POWER"),
    5: ("VDD_6", "+3V3", "POWER"),
    10: ("AVSS", "GND", "POWER"),
    11: ("AVDD", "+3V3", "POWER"),
    # Dedicated ADC1 analog sense inputs
    12: ("RA2_AD1AN0", "AN0_ISENSE", "ANALOG_ONLY"),
    14: ("RA4_AD1AN1", "AN1_VSENSE", "ANALOG_ONLY"),
    # Hardware-fixed power/ground pins (Side 2: pins 18/19 and 25/26 — NEVER PPS!)
    18: ("VSS_2", "GND", "POWER"),
    19: ("VDD_2", "+3V3", "POWER"),
    25: ("VSS_5", "GND", "POWER"),
    26: ("VDD_5", "+3V3", "POWER"),
    # Hardware-fixed power/ground & crystal oscillator pins (Side 3)
    37: ("VSS_1", "GND", "POWER"),
    38: ("VDD_1", "+3V3", "POWER"),
    39: ("RC0_OSCO", "OSCO", "OSC"),
    40: ("RC1_OSCI", "OSCI", "OSC"),
    47: ("VSS_4", "GND", "POWER"),
    48: ("VDD_4", "+3V3", "POWER"),
    # Hardware-fixed SMPS / core regulator / VDD / VSS / MCLR pins (Side 4)
    53: ("SWVDD", "+3V3", "POWER"),
    54: ("Lx", "VDDCORE_LX", "SMPS_LX"),
    55: ("SWVSS", "GND", "POWER"),
    56: ("VDDCORE", "VDDCORE", "VDDCORE"),
    57: ("VSS_3", "GND", "POWER"),
    58: ("VDD_3", "+3V3", "POWER"),
    64: ("MCLR", "MCLR_N", "RESERVED_DBG"),
}

LOCKED_MCU_PIN_SET: Set[int] = set(LOCKED_MCU_PINS.keys())

# Sanity check LOCKED_MCU_PINS against authoritative 64-pin device model at import time
for _lpin, (_lname, _lnet, _lcat) in LOCKED_MCU_PINS.items():
    _dp = dspic_dev.PIN_BY_NUMBER[_lpin]
    if _lcat == "POWER":
        assert _dp.pin_class in ("POWER", "GROUND", "AVDD", "AVSS", "SWVDD", "SWVSS"), (
            f"Locked power pin {_lpin} mismatch with DFP pin_class={_dp.pin_class}"
        )
    elif _lcat == "VDDCORE":
        assert _dp.pin_class == "VDDCORE"
    elif _lcat == "SMPS_LX":
        assert _dp.pin_class == "SMPS_LX"
    elif _lcat == "OSC":
        assert _dp.osc_func is not None
    elif _lcat == "ANALOG_ONLY":
        assert _dp.has_analog
    elif _lcat == "RESERVED_DBG":
        assert _dp.debug_func is not None

ARM_SPECS: Tuple[Dict[str, Any], ...] = (
    {
        "arm_id": "arm_a",
        "label": "Arm A",
        "group": "fixed_placement",
        "placement_mode": "fixed_nominal",
        "pps_mode": "fixed_nominal",
        "routing_mode": "none",
        "electrical_feedback": False,
        "description": "Fixed nominal placement + Fixed nominal pinout (disp=0) + P10 None",
    },
    {
        "arm_id": "arm_b",
        "label": "Arm B",
        "group": "fixed_placement",
        "placement_mode": "fixed_nominal",
        "pps_mode": "fixed_nominal",
        "routing_mode": "adaptive_photon_none",
        "electrical_feedback": False,
        "description": "Fixed nominal placement + Fixed nominal pinout (disp=0) + P10 PHOTON->None",
    },
    {
        "arm_id": "arm_c",
        "label": "Arm C",
        "group": "codesign",
        "placement_mode": "g75_bounded",
        "pps_mode": "fixed_nominal",
        "routing_mode": "adaptive_photon_none",
        "electrical_feedback": False,
        "description": "G75 bounded placement opt + Fixed nominal pinout (disp=0) + P10 PHOTON->None",
    },
    {
        "arm_id": "arm_d",
        "label": "Arm D",
        "group": "codesign",
        "placement_mode": "fixed_nominal",
        "pps_mode": "authoritative_crossing_aware",
        "routing_mode": "adaptive_photon_none",
        "electrical_feedback": False,
        "description": "Fixed nominal placement + Authoritative 64-pin crossing-aware legal PPS + P10 PHOTON->None",
    },
    {
        "arm_id": "arm_e",
        "label": "Arm E",
        "group": "codesign",
        "placement_mode": "g75_bounded_outer_loop",
        "pps_mode": "authoritative_crossing_aware_elec",
        "routing_mode": "adaptive_photon_none",
        "electrical_feedback": True,
        "description": (
            "Joint authoritative 64-pin crossing-aware legal PPS + G75 bounded placement opt + "
            "Electrical constraint feedback (1 outer loop) + P10 PHOTON->None"
        ),
    },
)


# =============================================================================
# Authoritative 64-pin PPS Pin & Signal Definitions (DFP v1.6.273)
# =============================================================================


@dataclass(frozen=True)
class AuthoritativePpsPin:
    pkg_pin: int
    name: str
    port: Optional[str]
    connector: str
    rp_num: Optional[int]
    category: str  # "PPS", "POWER", "VDDCORE", "SMPS_LX", "RESERVED_DBG", "OSC", "ANALOG_ONLY"
    five_v_tolerant: bool
    five_v_tolerance_condition: str
    rpor_reg: Optional[str]
    rpor_bitfield: Optional[str]


@dataclass(frozen=True)
class AuthoritativePpsSignal:
    sig_id: str
    direction: str          # "OUT" or "IN"
    connector: str          # "J1_MOTOR", "J2_COMMS", "J3_AUX"
    nominal_pkg_pin: int    # Real authoritative 64-pin package pin
    needs_5v_tol: bool
    rpout_func: Optional[str] = None    # e.g. "SCK1", "SDO1", "U1TX", "CAN1TX", "PEVTA"
    rpinr_field: Optional[str] = None   # e.g. "QEIA1R", "QEIB1R", "PCI8R", "SDI1R", "U1RXR", "CAN1RXR"

    @property
    def pps_func_code(self) -> Optional[int]:
        if self.direction == "OUT" and self.rpout_func is not None:
            return dspic_dev.RPOUT_FUNCTION_CODES[self.rpout_func]
        return None

    @property
    def rpinr_reg(self) -> Optional[str]:
        if self.direction == "IN" and self.rpinr_field is not None:
            return dspic_dev.RPINR_INPUT_REGISTERS[self.rpinr_field]["reg"]
        return None


# Connector-facing PPS banks on the real 64-pin QFN64 package (every pin verified PPS-capable & unlocked)
CONNECTOR_PPS_BANKS: Dict[str, Tuple[int, ...]] = {
    # Side 1 (Left edge, facing J1_MOTOR): 7 real RA RPn pins (3.3V analog-capable)
    "J1_MOTOR": (6, 7, 8, 9, 13, 15, 16),
    # Side 2 bottom-right (31, 32 = 3.3V RB) + Side 3 bottom (33, 34, 35, 36 = 4x 5V-tolerant digital RC)
    "J2_COMMS": (31, 32, 33, 34, 35, 36),
    # Side 4 top-right (49, 50, 51, 52 = 4x 5V-tolerant digital RD)
    "J3_AUX": (49, 50, 51, 52),
}


def build_authoritative_pps_pin_table() -> List[AuthoritativePpsPin]:
    """Build complete 64-pin table mapping real dsPIC33AK512MPS506 pins to board connectors."""
    pin_to_conn: Dict[int, str] = {}
    for conn, pin_nums in CONNECTOR_PPS_BANKS.items():
        for pn in pin_nums:
            assert pn not in LOCKED_MCU_PINS, f"Bank pin {pn} collides with LOCKED_MCU_PINS"
            dp = dspic_dev.PIN_BY_NUMBER[pn]
            assert dp.pps_capable and dp.rp_num is not None, f"Bank pin {pn} is not PPS-capable"
            pin_to_conn[pn] = conn

    out: List[AuthoritativePpsPin] = []
    for dp in dspic_dev.DEVICE_PIN_TABLE:
        if dp.pkg_pin in LOCKED_MCU_PINS:
            lname, _lnet, lcat = LOCKED_MCU_PINS[dp.pkg_pin]
            conn = "J1_MOTOR" if lcat == "ANALOG_ONLY" else ("J_DBG" if lcat == "RESERVED_DBG" else "SYS")
            out.append(
                AuthoritativePpsPin(
                    pkg_pin=dp.pkg_pin,
                    name=lname,
                    port=dp.port,
                    connector=conn,
                    rp_num=None,  # Locked pins are NEVER assignable to PPS
                    category=lcat,
                    five_v_tolerant=dp.five_v_tolerant,
                    five_v_tolerance_condition=dp.five_v_tolerance_condition,
                    rpor_reg=None,
                    rpor_bitfield=None,
                )
            )
        elif dp.pkg_pin in pin_to_conn:
            out.append(
                AuthoritativePpsPin(
                    pkg_pin=dp.pkg_pin,
                    name=f"{dp.port}_RP{dp.rp_num}",
                    port=dp.port,
                    connector=pin_to_conn[dp.pkg_pin],
                    rp_num=dp.rp_num,
                    category="PPS",
                    five_v_tolerant=dp.five_v_tolerant,
                    five_v_tolerance_condition=dp.five_v_tolerance_condition,
                    rpor_reg=dp.rpor_reg,
                    rpor_bitfield=dp.rpor_bitfield,
                )
            )
        else:
            # Spare unassigned GPIO/PPS pins (not routed to carrier connectors)
            out.append(
                AuthoritativePpsPin(
                    pkg_pin=dp.pkg_pin,
                    name=f"{dp.port}_RP{dp.rp_num}" if dp.port else dp.primary_name,
                    port=dp.port,
                    connector="SPARE",
                    rp_num=dp.rp_num if dp.pps_capable else None,
                    category="SPARE_GPIO" if dp.pps_capable else dp.pin_class,
                    five_v_tolerant=dp.five_v_tolerant,
                    five_v_tolerance_condition=dp.five_v_tolerance_condition,
                    rpor_reg=dp.rpor_reg,
                    rpor_bitfield=dp.rpor_bitfield,
                )
            )
    return out


def build_authoritative_pps_signals() -> List[AuthoritativePpsSignal]:
    """Build the 11 carrier PPS signals with REAL DFP v1.6.273 registers & _RPOUT_* codes.

    Nominal pin assignments are legal 64-pin dsPIC33AK512MPS506 pins whose order
    is intentionally crossed relative to fixed board-edge connector headers to
    create genuine nominal routing congestion on J1_MOTOR, J2_COMMS, and J3_AUX.
    """
    sigs = [
        # J1_MOTOR (Side 1 left edge, 3.3V motor feedback/control)
        AuthoritativePpsSignal("QEI1_A", "IN", "J1_MOTOR", 16, False, rpinr_field="QEIA1R"),
        AuthoritativePpsSignal("QEI1_B", "IN", "J1_MOTOR", 15, False, rpinr_field="QEIB1R"),
        AuthoritativePpsSignal("PWM_SYNCO", "OUT", "J1_MOTOR", 8, False, rpout_func="PEVTA"),
        AuthoritativePpsSignal("PWM_FLT1", "IN", "J1_MOTOR", 6, False, rpinr_field="PCI8R"),
        # J2_COMMS (Bottom-right corner: 2x 3.3V RB + 4x 5V-tolerant RC)
        AuthoritativePpsSignal("UART1_RX", "IN", "J2_COMMS", 32, False, rpinr_field="U1RXR"),
        AuthoritativePpsSignal("UART1_TX", "OUT", "J2_COMMS", 31, False, rpout_func="U1TX"),
        AuthoritativePpsSignal("SPI1_SDI", "IN", "J2_COMMS", 36, True, rpinr_field="SDI1R"),
        AuthoritativePpsSignal("SPI1_SDO", "OUT", "J2_COMMS", 35, True, rpout_func="SDO1"),
        AuthoritativePpsSignal("SPI1_SCK", "OUT", "J2_COMMS", 33, True, rpout_func="SCK1"),
        # J3_AUX (Top-right edge: 4x 5V-tolerant RD)
        AuthoritativePpsSignal("CAN1_TX", "OUT", "J3_AUX", 49, True, rpout_func="CAN1TX"),
        AuthoritativePpsSignal("CAN1_RX", "IN", "J3_AUX", 51, True, rpinr_field="CAN1RXR"),
    ]
    # Validate every nominal signal against authoritative 64-pin model immediately
    for s in sigs:
        dspic_dev.validate_pps_assignment(
            pkg_pin=s.nominal_pkg_pin,
            sig_id=s.sig_id,
            direction=s.direction,
            needs_5v_tol=s.needs_5v_tol,
            rpout_func=s.rpout_func,
            rpinr_field=s.rpinr_field,
            locked_board_pins=LOCKED_MCU_PIN_SET,
            raise_on_error=True,
        )
    return sigs


# =============================================================================
# Frozen Upstream Loaders (Read-Only N36 for Diff Ledger + kicad-happy)
# =============================================================================

_N36_MODULE_CACHE: Optional[Any] = None
_KH_CROSS_CACHE: Optional[Dict[str, Any]] = None


def git_blob_sha1(path: pathlib.Path) -> str:
    """Compute Git blob SHA-1 identical to `git hash-object`."""
    data = path.read_bytes()
    header = f"blob {len(data)}\0".encode("ascii")
    return hashlib.sha1(header + data).hexdigest()


def load_n36_module() -> Any:
    """Load frozen upstream `n36_pin_pps_reassign.py` read-only for provenance/diff ledger only."""
    global _N36_MODULE_CACHE
    if _N36_MODULE_CACHE is not None:
        return _N36_MODULE_CACHE

    if not N36_SCRIPT_PATH.is_file():
        raise FileNotFoundError(f"Frozen N36 script not found: {N36_SCRIPT_PATH}")

    inserted_shim = False
    if "n50_elf_gate" not in sys.modules:
        shim = types.ModuleType("n50_elf_gate")

        def _shim_build_target_elf(*_args: Any, **_kwargs: Any) -> Dict[str, Any]:
            raise RuntimeError("Direct build_target_elf should be invoked via p12_codesign.compile_pps_c99")

        shim.build_target_elf = _shim_build_target_elf  # type: ignore[attr-defined]
        sys.modules["n50_elf_gate"] = shim
        inserted_shim = True

    try:
        spec = importlib.util.spec_from_file_location("_frozen_n36_pin_pps_reassign", str(N36_SCRIPT_PATH))
        if spec is None or spec.loader is None:
            raise ImportError(f"Could not create module spec for {N36_SCRIPT_PATH}")
        mod = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = mod
        spec.loader.exec_module(mod)
    finally:
        if inserted_shim and "n50_elf_gate" in sys.modules:
            sys.modules.pop("n50_elf_gate", None)

    _N36_MODULE_CACHE = mod
    return mod


def get_n36_diff_ledger() -> Dict[str, Any]:
    """Return explicit diff ledger between upstream read-only N36 and authoritative 64-pin model."""
    n36 = load_n36_module()
    return dspic_dev.build_n36_diff_ledger(n36.build_dspic33ak_pin_table())


def _load_kicad_happy_verifiers() -> Dict[str, Any]:
    """Load read-only `kicad-happy-ref` schematic/PCB/cross_verify modules without `pcb` collision."""
    global _KH_CROSS_CACHE
    if _KH_CROSS_CACHE is not None:
        return _KH_CROSS_CACHE

    scripts_dir = str((KICAD_HAPPY_REF_DIR / "skills" / "kicad" / "scripts").resolve())
    saved_pcb = {
        k: v for k, v in list(sys.modules.items())
        if k == "pcb" or k.startswith("pcb.")
    }
    for k in saved_pcb:
        sys.modules.pop(k, None)

    path_added = scripts_dir not in sys.path
    if path_added:
        sys.path.insert(0, scripts_dir)
    try:
        sch_pipe = importlib.import_module("schematic.pipeline")
        pcb_pipe = importlib.import_module("pcb.pipeline")
        cross_mod = importlib.import_module("cross_verify")
        bundle = {
            "analyze_schematic": sch_pipe.analyze_schematic,
            "analyze_pcb": pcb_pipe.analyze_pcb,
            "cross_verify": cross_mod.cross_verify,
            "check_component_matching": cross_mod.check_component_matching,
        }
        _KH_CROSS_CACHE = bundle
        return bundle
    finally:
        for k in [k for k in list(sys.modules.keys()) if k == "pcb" or k.startswith("pcb.")]:
            sys.modules.pop(k, None)
        sys.modules.update(saved_pcb)
        if path_added and scripts_dir in sys.path:
            sys.path.remove(scripts_dir)


def _det_uuid(tag: str) -> str:
    return str(uuid.uuid5(uuid.NAMESPACE_DNS, f"peripheralcore-lab.p12r2.{tag}"))


def _atomic_write_text(path: pathlib.Path, content: str) -> None:
    """Atomically write UTF-8 text via same-directory temp file + os.replace."""
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(content)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp_name, path)
    except Exception:
        if os.path.exists(tmp_name):
            os.unlink(tmp_name)
        raise


def _atomic_write_json(path: pathlib.Path, data: Dict[str, Any]) -> None:
    _atomic_write_text(path, json.dumps(data, indent=2) + "\n")


# =============================================================================
# Carrier Board Data Model (Authoritative 64-pin dsPIC33AK512MPS506 QFN64)
# =============================================================================


@dataclass(frozen=True)
class PadSpec:
    num: str
    name: str
    ptype: str  # "smd" or "thru_hole"
    shape: str  # "rect", "roundrect", "circle", "oval"
    dx: float
    dy: float
    w: float
    h: float
    drill: Optional[float] = None
    layers: Tuple[str, ...] = ("F.Cu", "F.Paste", "F.Mask")
    sch_pin_type: str = "passive"


@dataclass
class ComponentPlacement:
    ref: str
    value: str
    lib_id: str
    footprint: str
    x: float
    y: float
    rotation: int  # 0, 90, 180, 270
    fixed: bool
    role: str  # "mcu", "connector", "decoupling", "crystal", "crystal_cap", "pullup", "vcore_cap", "vcore_ind"
    crtyd_half_x: float
    crtyd_half_y: float
    pads: List[PadSpec]
    pin_nets: Dict[str, str]  # pad_num -> net_name ("" for NC)
    target_mcu_pins: Tuple[int, ...] = ()

    def effective_crtyd_half(self, rotation: Optional[int] = None) -> Tuple[float, float]:
        rot = (self.rotation if rotation is None else rotation) % 360
        if rot in (90, 270):
            return (self.crtyd_half_y, self.crtyd_half_x)
        return (self.crtyd_half_x, self.crtyd_half_y)

    def crtyd_bbox(
        self,
        x: Optional[float] = None,
        y: Optional[float] = None,
        rotation: Optional[int] = None,
    ) -> Tuple[float, float, float, float]:
        cx = self.x if x is None else x
        cy = self.y if y is None else y
        hx, hy = self.effective_crtyd_half(rotation)
        return (cx - hx, cy - hy, cx + hx, cy + hy)

    def pad_world_pos(
        self,
        pad: PadSpec,
        x: Optional[float] = None,
        y: Optional[float] = None,
        rotation: Optional[int] = None,
    ) -> Tuple[float, float]:
        """KiCad footprint rotation convention (matches real_board_eval.py lines 402-403)."""
        cx = self.x if x is None else x
        cy = self.y if y is None else y
        rot = (self.rotation if rotation is None else rotation) % 360
        rad = math.radians(rot)
        wx = cx + pad.dx * math.cos(rad) + pad.dy * math.sin(rad)
        wy = cy - pad.dx * math.sin(rad) + pad.dy * math.cos(rad)
        return (round(wx, 4), round(wy, 4))

    def pad_by_num(self, num: str) -> PadSpec:
        for p in self.pads:
            if p.num == num:
                return p
        raise KeyError(f"{self.ref}: pad {num} not found")


@dataclass
class CarrierDesignState:
    arm_id: str
    components: Dict[str, ComponentPlacement]
    pps_solution: Dict[str, Any]
    board_rect: Tuple[float, float, float, float] = BOARD_RECT
    placement_meta: Dict[str, Any] = field(default_factory=dict)
    model_revision: str = MODEL_REVISION

    def pad_world_xy(self, ref: str, pin_num: str) -> Tuple[float, float]:
        comp = self.components[ref]
        return comp.pad_world_pos(comp.pad_by_num(pin_num))


# Official Microchip 64-Lead VQFN 9x9x1.0 mm (M7) package outline & recommended land pattern
# Verified directly from DS70005591D pp. 2057-2059:
#   - Package Outline: Microchip Technology Drawing C04-483-M7 Rev F (D=E=9.00 BSC, D2=E2=5.40 NOM)
#   - Recommended Land Pattern: Microchip Technology Drawing C04-2483-M7 Rev F
#     (C1=C2=8.90, Y1=0.85, X1=0.30, X2=Y2=5.50, G2=0.20, G1=1.28 [exact 1.275])
QFN64_M7_SPEC = {
    "package_code": "M7 / 64-Lead VQFN 9x9x1.0 mm",
    "package_outline_drawing": "Microchip C04-483-M7 Rev F",
    "land_pattern_drawing": "Microchip C04-2483-M7 Rev F",
    "drawing_ref": "Microchip C04-483-M7 Rev F / C04-2483-M7 Rev F (DS70005591D pp. 2057-2059)",
    "body_mm": 9.00,
    "pitch_mm": 0.50,
    "opposing_pad_center_span_mm": 8.90,  # C1 = C2 = 8.90 mm -> ring = +/-4.45 mm
    "pad_length_mm": 0.85,                # Y1 = 0.85 mm
    "pad_width_mm": 0.30,                 # X1 = 0.30 mm
    "ep_body_mm": 5.40,                   # Package outline exposed pad D2 = E2 = 5.40 mm (5.30-5.50)
    "ep_size_mm": 5.50,                   # Recommended center land pad X2 = Y2 = 5.50 mm (C04-2483-M7 Rev F)
    "pad_to_pad_gap_mm": 0.20,            # G2 = 0.50 - 0.30 = 0.20 mm
    "pad_to_ep_gap_min_mm": 1.27,         # G1 = 4.45 - 0.425 - 2.75 = 1.275 mm (DS70005591D: 1.28 mm)
}

DSPIC33AK_POWER_SPEC = {
    "datasheet_ref": "Microchip DS70005591D Section 2.4.2 & ICSP Programming Spec Table 2-1",
    "vdd_range_v": [3.0, 3.6],
    "c_vcore_value": "10uF",
    "c_vcore_notes": "10uF X5R/X7R 10V-16V 0805 ceramic (DC bias derating margin for 1.2V core)",
    "l_core_value": "10uH",
    "l_core_notes": "10uH shielded buck inductor (DCR <= 0.5 ohm, Isat >= 500 mA, 0805)",
}


def verify_qfn64_m7_geometry(pads: Sequence[PadSpec]) -> Dict[str, Any]:
    """Independently verify ALL 64 peripheral pads + EP (65) against Microchip C04-2483-M7 Rev F."""
    tol = 1e-3
    pitch = 0.50
    span_half = 7.5 * pitch  # 3.75 mm
    ring = 4.45              # C1/2 = C2/2 = 4.45 mm
    exp_len = 0.85           # Y1
    exp_w = 0.30             # X1
    exp_ep = 5.50            # X2 = Y2 = 5.50 mm (C04-2483-M7 Rev F)

    violations: List[str] = []
    nums = [str(p.num) for p in pads]
    expected_nums = {str(i) for i in range(1, 65)} | {"65"}
    dup_nums = sorted({n for n in nums if nums.count(n) > 1})
    missing_nums = sorted(expected_nums - set(nums))
    extra_nums = sorted(set(nums) - expected_nums)
    if dup_nums:
        violations.append(f"duplicate_pad_numbers:{dup_nums}")
    if missing_nums:
        violations.append(f"missing_pad_numbers:{missing_nums}")
    if extra_nums:
        violations.append(f"unexpected_pad_numbers:{extra_nums}")

    by_num: Dict[str, PadSpec] = {}
    for p in pads:
        if str(p.num) not in by_num:
            by_num[str(p.num)] = p

    all_64_exact = (not dup_nums) and (not missing_nums) and (not extra_nums)
    min_pad_to_pad_gap = float("inf")
    min_pad_to_ep_gap = float("inf")

    ep_pad = by_num.get("65")
    ep_centered = False
    ep_size_ok = False
    ep_smd_ok = False
    if ep_pad is not None:
        ep_centered = abs(ep_pad.dx) < tol and abs(ep_pad.dy) < tol
        ep_size_ok = abs(ep_pad.w - exp_ep) < tol and abs(ep_pad.h - exp_ep) < tol
        ep_smd_ok = ep_pad.ptype == "smd"
        if not ep_centered:
            violations.append(f"ep_not_centered:dx={ep_pad.dx},dy={ep_pad.dy}")
        if not ep_size_ok:
            violations.append(f"ep_size_mismatch:w={ep_pad.w},h={ep_pad.h},expected={exp_ep}")
        if not ep_smd_ok:
            violations.append(f"ep_not_smd:ptype={ep_pad.ptype}")
    else:
        violations.append("ep_pad_65_missing")

    for pin_num in range(1, 65):
        p = by_num.get(str(pin_num))
        if p is None:
            all_64_exact = False
            continue
        if 1 <= pin_num <= 16:
            i = pin_num - 1
            ex_x, ex_y, ex_w, ex_h = -ring, -span_half + i * pitch, exp_len, exp_w
        elif 17 <= pin_num <= 32:
            i = pin_num - 17
            ex_x, ex_y, ex_w, ex_h = -span_half + i * pitch, ring, exp_w, exp_len
        elif 33 <= pin_num <= 48:
            i = pin_num - 33
            ex_x, ex_y, ex_w, ex_h = ring, span_half - i * pitch, exp_len, exp_w
        else:
            i = pin_num - 49
            ex_x, ex_y, ex_w, ex_h = span_half - i * pitch, -ring, exp_w, exp_len

        if (
            abs(p.dx - ex_x) >= tol
            or abs(p.dy - ex_y) >= tol
            or abs(p.w - ex_w) >= tol
            or abs(p.h - ex_h) >= tol
            or p.ptype != "smd"
        ):
            all_64_exact = False
            violations.append(
                f"pad_{pin_num}_mismatch:got=({p.dx},{p.dy},{p.w},{p.h},{p.ptype}),"
                f"expected=({ex_x:.4f},{ex_y:.4f},{ex_w},{ex_h},smd)"
            )

        # Compute actual edge-to-edge clearance to EP (using actual EP position and size)
        if ep_pad is not None:
            dx_gap = max(0.0, abs(p.dx - ep_pad.dx) - 0.5 * (p.w + ep_pad.w))
            dy_gap = max(0.0, abs(p.dy - ep_pad.dy) - 0.5 * (p.h + ep_pad.h))
            pad_ep_dist = math.hypot(dx_gap, dy_gap)
            if pad_ep_dist < min_pad_to_ep_gap:
                min_pad_to_ep_gap = pad_ep_dist

    # Check actual adjacent pad-to-pad gaps along all 4 sides
    for side_start in (1, 17, 33, 49):
        for k in range(side_start, side_start + 15):
            pa = by_num.get(str(k))
            pb = by_num.get(str(k + 1))
            if pa is None or pb is None:
                continue
            if side_start in (1, 33):
                gap = abs(pb.dy - pa.dy) - 0.5 * (pa.h + pb.h)
            else:
                gap = abs(pb.dx - pa.dx) - 0.5 * (pa.w + pb.w)
            if gap < min_pad_to_pad_gap:
                min_pad_to_pad_gap = gap

    periph = [p for p in pads if str(p.num) != "65"]
    xs = [p.dx for p in periph] if periph else [0.0]
    ys = [p.dy for p in periph] if periph else [0.0]
    x_span = round(max(xs) - min(xs), 4)
    y_span = round(max(ys) - min(ys), 4)
    ep_w = round(ep_pad.w, 4) if ep_pad is not None else 0.0
    ep_h = round(ep_pad.h, 4) if ep_pad is not None else 0.0
    min_p2p = round(min_pad_to_pad_gap, 4) if math.isfinite(min_pad_to_pad_gap) else 0.0
    min_p2ep = round(min_pad_to_ep_gap, 4) if math.isfinite(min_pad_to_ep_gap) else 0.0

    checks = {
        "exact_65_unique_pads_1_to_64_and_ep": (len(pads) == 65 and not dup_nums and not missing_nums and not extra_nums),
        "all_64_peripheral_pads_exact_jedec_ccw": all_64_exact,
        "ep_centered_at_origin": ep_centered,
        "ep_size_5_50mm_c04_2483_m7": ep_size_ok,
        "ep_smd_type": ep_smd_ok,
        "x_span_8_90mm": abs(x_span - 8.90) < tol,
        "y_span_8_90mm": abs(y_span - 8.90) < tol,
        "min_pad_to_pad_gap_ge_0_20mm": min_p2p >= 0.20 - tol,
        "min_pad_to_ep_gap_ge_1_27mm": min_p2ep >= 1.27 - tol,
    }
    return {
        "passed": all(checks.values()) and not violations,
        "checks": checks,
        "violations": violations,
        "measured": {
            "x_span_mm": x_span,
            "y_span_mm": y_span,
            "pitch_mm": pitch,
            "pad_len_mm": exp_len,
            "pad_w_mm": exp_w,
            "ep_w_mm": ep_w,
            "ep_h_mm": ep_h,
            "min_pad_to_pad_gap_mm": min_p2p,
            "min_pad_to_ep_gap_mm": min_p2ep,
        },
        "spec": QFN64_M7_SPEC,
    }


def _build_qfn64_pads() -> List[PadSpec]:
    """Build authoritative 64-pin QFN64 (M7, 9x9 mm, 0.50 mm pitch) pad geometry from DFP v1.6.273 + Microchip C04-483-M7 Rev F / C04-2483-M7 Rev F.

    Pin numbering (standard JEDEC CCW from top-left):
      - Pins  1..16: Left edge,   x = -4.45, y = -3.75 + i*0.50 (top -> bottom)
      - Pins 17..32: Bottom edge, y = +4.45, x = -3.75 + i*0.50 (left -> right)
      - Pins 33..48: Right edge,  x = +4.45, y = +3.75 - i*0.50 (bottom -> top)
      - Pins 49..64: Top edge,    y = -4.45, x = +3.75 - i*0.50 (right -> left)
      - Pad 65 (EP): Center exposed thermal/ground pad (0, 0), 4.70 x 4.70 mm -> GND
    """
    pads: List[PadSpec] = []
    pitch = 0.50
    span_half = 7.5 * pitch  # 3.75 mm
    ring = 4.45              # Opposing pad center span = 8.90 mm (Microchip M7 C1=C2=8.90)
    pad_len = 0.85           # Y1 = 0.85 mm
    pad_w = 0.30             # X1 = 0.30 mm

    for pin_num in range(1, 65):
        if 1 <= pin_num <= 16:
            i = pin_num - 1
            dx, dy, w, h = -ring, -span_half + i * pitch, pad_len, pad_w
        elif 17 <= pin_num <= 32:
            i = pin_num - 17
            dx, dy, w, h = -span_half + i * pitch, ring, pad_w, pad_len
        elif 33 <= pin_num <= 48:
            i = pin_num - 33
            dx, dy, w, h = ring, span_half - i * pitch, pad_len, pad_w
        else:
            i = pin_num - 49
            dx, dy, w, h = span_half - i * pitch, -ring, pad_w, pad_len

        dp = dspic_dev.PIN_BY_NUMBER[pin_num]
        if pin_num in LOCKED_MCU_PINS:
            pname, _net, cat = LOCKED_MCU_PINS[pin_num]
            if cat == "POWER":
                ptype_sch = "power_in"
            elif cat == "VDDCORE":
                ptype_sch = "power_out"
            elif cat in ("SMPS_LX",):
                ptype_sch = "passive"
            elif cat in ("ANALOG_ONLY", "OSC"):
                ptype_sch = "input"
            else:
                ptype_sch = "bidirectional"
        elif dp.port is not None:
            pname = f"{dp.port}_RP{dp.rp_num}"
            ptype_sch = "bidirectional"
        else:
            pname = dp.primary_name
            ptype_sch = "power_in"

        pads.append(
            PadSpec(
                num=str(pin_num),
                name=pname,
                ptype="smd",
                shape="rect",
                dx=round(dx, 4),
                dy=round(dy, 4),
                w=w,
                h=h,
                drill=None,
                layers=("F.Cu", "F.Paste", "F.Mask"),
                sch_pin_type=ptype_sch,
            )
        )
    # Pad 65: Exposed Thermal/Ground Pad (4.70 x 4.70 mm, Microchip M7 / C04-260A)
    pads.append(
        PadSpec(
            num="65",
            name="EP_VSS",
            ptype="smd",
            shape="rect",
            dx=0.0,
            dy=0.0,
            w=5.50,
            h=5.50,
            drill=None,
            layers=("F.Cu", "F.Paste", "F.Mask"),
            sch_pin_type="power_in",
        )
    )
    return pads


def _build_header_pads(
    pin_defs: Sequence[Tuple[str, str]],
    *,
    vertical: bool,
    pitch: float = 2.54,
) -> List[PadSpec]:
    """Build 1xN 2.54 mm PTH pin-header pads (1.70 mm pad, 1.00 mm drill -> 0.35 mm annular ring)."""
    n = len(pin_defs)
    half_span = 0.5 * (n - 1) * pitch
    pads: List[PadSpec] = []
    for idx, (pnum, pname) in enumerate(pin_defs):
        off = -half_span + idx * pitch
        dx, dy = (0.0, off) if vertical else (off, 0.0)
        pads.append(
            PadSpec(
                num=pnum,
                name=pname,
                ptype="thru_hole",
                shape="rect" if idx == 0 else "circle",
                dx=round(dx, 4),
                dy=round(dy, 4),
                w=1.70,
                h=1.70,
                drill=1.00,
                layers=("*.Cu", "*.Mask"),
                sch_pin_type="passive",
            )
        )
    return pads


def _build_0603_pads(name1: str = "1", name2: str = "2") -> List[PadSpec]:
    """Standard IPC-7351 0603 SMD passive footprint (1.60 mm center spacing)."""
    return [
        PadSpec("1", name1, "smd", "rect", -0.80, 0.0, 0.80, 0.90, None, ("F.Cu", "F.Paste", "F.Mask"), "passive"),
        PadSpec("2", name2, "smd", "rect", 0.80, 0.0, 0.80, 0.90, None, ("F.Cu", "F.Paste", "F.Mask"), "passive"),
    ]


def _build_0805_pads(name1: str = "1", name2: str = "2") -> List[PadSpec]:
    """Standard IPC-7351 / KiCad 0805_2012Metric SMD passive footprint (1.90 mm center spacing, 1.00x1.45 mm pads)."""
    return [
        PadSpec("1", name1, "smd", "rect", -0.95, 0.0, 1.00, 1.45, None, ("F.Cu", "F.Paste", "F.Mask"), "passive"),
        PadSpec("2", name2, "smd", "rect", 0.95, 0.0, 1.00, 1.45, None, ("F.Cu", "F.Paste", "F.Mask"), "passive"),
    ]


def _build_xtal_3225_pads() -> List[PadSpec]:
    """Standard 3.2x2.5 mm 2-pin SMD crystal footprint."""
    return [
        PadSpec("1", "OSCO", "smd", "rect", -1.10, 0.0, 1.00, 1.60, None, ("F.Cu", "F.Paste", "F.Mask"), "passive"),
        PadSpec("2", "OSCI", "smd", "rect", 1.10, 0.0, 1.00, 1.60, None, ("F.Cu", "F.Paste", "F.Mask"), "passive"),
    ]


def _make_assignment_record(sig: AuthoritativePpsSignal, pin: AuthoritativePpsPin) -> Dict[str, Any]:
    dp = dspic_dev.PIN_BY_NUMBER[pin.pkg_pin]
    rec: Dict[str, Any] = {
        "sig_id": sig.sig_id,
        "direction": sig.direction,
        "connector": sig.connector,
        "pkg_pin": int(pin.pkg_pin),
        "pin_name": str(pin.name),
        "port": dp.port,
        "rp_num": int(dp.rp_num) if dp.rp_num is not None else None,
        "needs_5v_tol": bool(sig.needs_5v_tol),
        "five_v_tolerant": bool(dp.five_v_tolerant),
        "five_v_tolerance_condition": dp.five_v_tolerance_condition,
    }
    if sig.direction == "OUT":
        assert sig.rpout_func is not None
        rec["rpor_reg"] = dp.rpor_reg
        rec["rpor_bitfield"] = dp.rpor_bitfield
        rec["rpor_shift"] = dp.rpor_shift
        rec["rpout_func"] = sig.rpout_func
        rec["rpout_macro"] = f"_RPOUT_{sig.rpout_func}"
        rec["pps_func_code"] = dspic_dev.RPOUT_FUNCTION_CODES[sig.rpout_func]
    else:
        assert sig.rpinr_field is not None
        rinfo = dspic_dev.RPINR_INPUT_REGISTERS[sig.rpinr_field]
        rec["rpinr_reg"] = rinfo["reg"]
        rec["rpinr_field"] = sig.rpinr_field
        rec["rpinr_shift"] = rinfo["shift"]
    return rec


def build_nominal_pps_solution() -> Dict[str, Any]:
    """Exact authoritative nominal PPS assignment (disp=0) on 64-pin dsPIC33AK512MPS506."""
    pins = build_authoritative_pps_pin_table()
    pin_by_num = {p.pkg_pin: p for p in pins}
    signals = build_authoritative_pps_signals()

    assignments = [_make_assignment_record(sig, pin_by_num[sig.nominal_pkg_pin]) for sig in signals]
    dspic_dev.validate_pps_solution(assignments, locked_board_pins=LOCKED_MCU_PIN_SET, raise_on_error=True)

    excluded = [p.name for p in pins if p.category != "PPS"]
    return {
        "model_revision": MODEL_REVISION,
        "status": "OPTIMAL",
        "feasible": True,
        "total_displacement": 0,
        "excluded_non_pps_pins": excluded,
        "assignments": assignments,
    }


def build_nominal_carrier_state(arm_id: str = "nominal") -> CarrierDesignState:
    """Construct the authoritative 64-pin dsPIC33AK512MPS506 2-layer carrier board.

    Uses real DS70005591C Table 5 / DFP v1.6.273 pin positions:
      - All 6 VDD/VSS pairs, AVDD/AVSS, SWVDD/SWVSS, Lx, VDDCORE, MCLR locked.
      - PGx2 debug (pins 1, 3) + MCLR (pin 64) routed to J_DBG at top-left.
      - Crystal Y1 + C5/C6 routed to pins 39 (RC0/OSCO) and 40 (RC1/OSCI) on right.
      - SMPS core inductor L_CORE (pin 54 Lx -> pin 56 VDDCORE) + C_VCORE (VDDCORE -> GND).
      - Analog sense AN0_ISENSE (pin 12 RA2/AD1AN0) and AN1_VSENSE (pin 14 RA4/AD1AN1).
      - 11 PPS signals assigned to real RPn pins facing J1_MOTOR, J2_COMMS, J3_AUX.
    """
    nominal_pps = build_nominal_pps_solution()

    u1_pin_nets: Dict[str, str] = {str(i): "" for i in range(1, 65)}
    for pin_num, (_pname, net_name, _cat) in LOCKED_MCU_PINS.items():
        u1_pin_nets[str(pin_num)] = net_name
    for a in nominal_pps["assignments"]:
        u1_pin_nets[str(a["pkg_pin"])] = str(a["sig_id"])
    u1_pin_nets["65"] = "GND"  # Exposed pad (EP) tied to GND

    comps: Dict[str, ComponentPlacement] = {}

    # Main MCU: dsPIC33AK512MPS506 (64-pin QFN64 M7, 9x9mm, P0.5mm, 8.90mm span, EP 5.50x5.50mm land / 5.40mm body)
    comps["U1"] = ComponentPlacement(
        ref="U1",
        value="dsPIC33AK512MPS506",
        lib_id="MCU_Microchip_dsPIC33AK:dsPIC33AK512MPS506",
        footprint="Package_DFN_QFN:QFN-64-1EP_9x9mm_P0.5mm_EP5.5x5.5mm",
        x=126.5,
        y=121.0,
        rotation=0,
        fixed=False,
        role="mcu",
        crtyd_half_x=5.15,
        crtyd_half_y=5.15,
        pads=_build_qfn64_pads(),
        pin_nets=u1_pin_nets,
    )

    # Fixed board-edge connectors (NEVER moved in any arm)
    # J_DBG (Top-Left, facing pin 64 MCLR, pin 1 PGD2, pin 3 PGC2, pin 4 VSS, pin 5 VDD)
    j_dbg_defs = [("1", "MCLR_N"), ("2", "+3V3"), ("3", "GND"), ("4", "PGD2"), ("5", "PGC2")]
    comps["J_DBG"] = ComponentPlacement(
        ref="J_DBG",
        value="Conn_ICSP_1x05",
        lib_id="Connector_Generic:Conn_01x05",
        footprint="Connector_PinHeader_2.54mm:PinHeader_1x05_P2.54mm_Vertical",
        x=112.0,
        y=103.5,
        rotation=0,
        fixed=True,
        role="connector",
        crtyd_half_x=6.60,
        crtyd_half_y=1.55,
        pads=_build_header_pads(j_dbg_defs, vertical=False),
        pin_nets={p: n for p, n in j_dbg_defs},
    )

    # J1_MOTOR (Left edge, vertical top->bottom):
    # Crossed nominal PPS order relative to U1 Side 1 (QEI1_A=16, QEI1_B=15, PWM_SYNCO=8, PWM_FLT1=6)
    j1_defs = [
        ("1", "+3V3"),
        ("2", "GND"),
        ("3", "QEI1_A"),
        ("4", "QEI1_B"),
        ("5", "AN0_ISENSE"),
        ("6", "AN1_VSENSE"),
        ("7", "PWM_SYNCO"),
        ("8", "PWM_FLT1"),
    ]
    comps["J1_MOTOR"] = ComponentPlacement(
        ref="J1_MOTOR",
        value="Conn_Motor_1x08",
        lib_id="Connector_Generic:Conn_01x08",
        footprint="Connector_PinHeader_2.54mm:PinHeader_1x08_P2.54mm_Vertical",
        x=103.5,
        y=124.0,
        rotation=0,
        fixed=True,
        role="connector",
        crtyd_half_x=1.55,
        crtyd_half_y=10.45,
        pads=_build_header_pads(j1_defs, vertical=True),
        pin_nets={p: n for p, n in j1_defs},
    )

    # J2_COMMS (Bottom-right edge, horizontal left->right):
    # Crossed nominal PPS order relative to U1 pins 31..36 [32, 31, 36, 35, 33]
    j2_defs = [
        ("1", "GND"),
        ("2", "UART1_RX"),
        ("3", "UART1_TX"),
        ("4", "SPI1_SDI"),
        ("5", "SPI1_SDO"),
        ("6", "SPI1_SCK"),
        ("7", "+3V3"),
    ]
    comps["J2_COMMS"] = ComponentPlacement(
        ref="J2_COMMS",
        value="Conn_Comms_1x07",
        lib_id="Connector_Generic:Conn_01x07",
        footprint="Connector_PinHeader_2.54mm:PinHeader_1x07_P2.54mm_Vertical",
        x=135.0,
        y=140.5,
        rotation=0,
        fixed=True,
        role="connector",
        crtyd_half_x=9.15,
        crtyd_half_y=1.55,
        pads=_build_header_pads(j2_defs, vertical=False),
        pin_nets={p: n for p, n in j2_defs},
    )

    # J3_AUX (Top-right edge, vertical top->bottom):
    # Crossed CAN pair relative to U1 Side 4 pins 49 (rightmost) & 51 (left)
    j3_defs = [
        ("1", "+3V3"),
        ("2", "CAN1_TX"),
        ("3", "CAN1_RX"),
        ("4", "GND"),
    ]
    comps["J3_AUX"] = ComponentPlacement(
        ref="J3_AUX",
        value="Conn_Aux_1x04",
        lib_id="Connector_Generic:Conn_01x04",
        footprint="Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical",
        x=150.5,
        y=109.5,
        rotation=0,
        fixed=True,
        role="connector",
        crtyd_half_x=1.55,
        crtyd_half_y=5.35,
        pads=_build_header_pads(j3_defs, vertical=True),
        pin_nets={p: n for p, n in j3_defs},
    )

    # Support passives (suboptimal initial layout; movable in Arms C & E)
    # Decoupling caps targeted at real VDD/VSS pairs: (5,4), (19,18), (38,37), (58,57)
    comps["C1"] = ComponentPlacement(
        ref="C1",
        value="100nF",
        lib_id="Device:C",
        footprint="Capacitor_SMD:C_0603_1608Metric",
        x=112.0,
        y=111.5,
        rotation=0,
        fixed=False,
        role="decoupling",
        crtyd_half_x=1.45,
        crtyd_half_y=0.75,
        pads=_build_0603_pads(),
        pin_nets={"1": "+3V3", "2": "GND"},
        target_mcu_pins=(5, 4),
    )
    comps["C2"] = ComponentPlacement(
        ref="C2",
        value="100nF",
        lib_id="Device:C",
        footprint="Capacitor_SMD:C_0603_1608Metric",
        x=115.0,
        y=137.0,
        rotation=0,
        fixed=False,
        role="decoupling",
        crtyd_half_x=1.45,
        crtyd_half_y=0.75,
        pads=_build_0603_pads(),
        pin_nets={"1": "+3V3", "2": "GND"},
        target_mcu_pins=(19, 18),
    )
    comps["C3"] = ComponentPlacement(
        ref="C3",
        value="100nF",
        lib_id="Device:C",
        footprint="Capacitor_SMD:C_0603_1608Metric",
        x=148.5,
        y=133.0,
        rotation=0,
        fixed=False,
        role="decoupling",
        crtyd_half_x=1.45,
        crtyd_half_y=0.75,
        pads=_build_0603_pads(),
        pin_nets={"1": "+3V3", "2": "GND"},
        target_mcu_pins=(38, 37),
    )
    comps["C4"] = ComponentPlacement(
        ref="C4",
        value="100nF",
        lib_id="Device:C",
        footprint="Capacitor_SMD:C_0603_1608Metric",
        x=124.5,
        y=103.5,
        rotation=0,
        fixed=False,
        role="decoupling",
        crtyd_half_x=1.45,
        crtyd_half_y=0.75,
        pads=_build_0603_pads(),
        pin_nets={"1": "+3V3", "2": "GND"},
        target_mcu_pins=(58, 57),
    )
    # SMPS core regulator inductor (pin 54 Lx -> pin 56 VDDCORE) + core cap (pin 56 VDDCORE -> GND)
    # DS70005591D Section 2.4.2 & ICSP Table 2-1: L_CORE = 10uH (DCR<=0.5ohm, Isat>=500mA), C_VCORE = 10uF X5R/X7R
    comps["L_CORE"] = ComponentPlacement(
        ref="L_CORE",
        value="10uH",
        lib_id="Device:L",
        footprint="Inductor_SMD:L_0805_2012Metric",
        x=134.0,
        y=103.5,
        rotation=0,
        fixed=False,
        role="vcore_ind",
        crtyd_half_x=1.70,
        crtyd_half_y=1.00,
        pads=_build_0805_pads(),
        pin_nets={"1": "VDDCORE_LX", "2": "VDDCORE"},
        target_mcu_pins=(54, 56),
    )
    comps["C_VCORE"] = ComponentPlacement(
        ref="C_VCORE",
        value="10uF",
        lib_id="Device:C",
        footprint="Capacitor_SMD:C_0805_2012Metric",
        x=129.0,
        y=103.5,
        rotation=0,
        fixed=False,
        role="vcore_cap",
        crtyd_half_x=1.70,
        crtyd_half_y=1.00,
        pads=_build_0805_pads(),
        pin_nets={"1": "VDDCORE", "2": "GND"},
        target_mcu_pins=(56, 55),
    )
    # DS70005591D Section 2.4 Fig 2-2 C2: 0.1uF (100nF) HF bypass right on VDDCORE pin 56
    comps["C_VCORE_HF"] = ComponentPlacement(
        ref="C_VCORE_HF",
        value="100nF",
        lib_id="Device:C",
        footprint="Capacitor_SMD:C_0603_1608Metric",
        x=129.0,
        y=106.5,
        rotation=0,
        fixed=False,
        role="vcore_cap_hf",
        crtyd_half_x=1.45,
        crtyd_half_y=0.75,
        pads=_build_0603_pads(),
        pin_nets={"1": "VDDCORE", "2": "GND"},
        target_mcu_pins=(56, 55),
    )
    # DS70005591D Section 2.4 Fig 2-2 C3/C4: 10uF (4.7uF min) + 0.1uF close to SWVDD pin 53
    comps["C_SWVDD_BULK"] = ComponentPlacement(
        ref="C_SWVDD_BULK",
        value="10uF",
        lib_id="Device:C",
        footprint="Capacitor_SMD:C_0805_2012Metric",
        x=139.5,
        y=103.5,
        rotation=0,
        fixed=False,
        role="swvdd_cap_bulk",
        crtyd_half_x=1.70,
        crtyd_half_y=1.00,
        pads=_build_0805_pads(),
        pin_nets={"1": "+3V3", "2": "GND"},
        target_mcu_pins=(53, 55),
    )
    comps["C_SWVDD_HF"] = ComponentPlacement(
        ref="C_SWVDD_HF",
        value="100nF",
        lib_id="Device:C",
        footprint="Capacitor_SMD:C_0603_1608Metric",
        x=139.5,
        y=106.5,
        rotation=0,
        fixed=False,
        role="swvdd_cap_hf",
        crtyd_half_x=1.45,
        crtyd_half_y=0.75,
        pads=_build_0603_pads(),
        pin_nets={"1": "+3V3", "2": "GND"},
        target_mcu_pins=(53, 55),
    )
    # DS70005591D Section 2.2/2.3: AVDD/AVSS analog supply bypass (pins 11/10)
    comps["C_AVDD"] = ComponentPlacement(
        ref="C_AVDD",
        value="100nF",
        lib_id="Device:C",
        footprint="Capacitor_SMD:C_0603_1608Metric",
        x=112.0,
        y=124.0,
        rotation=0,
        fixed=False,
        role="avdd_cap",
        crtyd_half_x=1.45,
        crtyd_half_y=0.75,
        pads=_build_0603_pads(),
        pin_nets={"1": "+3V3", "2": "GND"},
        target_mcu_pins=(11, 10),
    )
    # MCLR pull-up resistor (pin 64 MCLR)
    comps["R1"] = ComponentPlacement(
        ref="R1",
        value="10k",
        lib_id="Device:R",
        footprint="Resistor_SMD:R_0603_1608Metric",
        x=120.5,
        y=108.0,
        rotation=0,
        fixed=False,
        role="pullup",
        crtyd_half_x=1.45,
        crtyd_half_y=0.75,
        pads=_build_0603_pads(),
        pin_nets={"1": "+3V3", "2": "MCLR_N"},
        target_mcu_pins=(64,),
    )
    # 8 MHz crystal + load caps (pins 39 RC0/OSCO & 40 RC1/OSCI on Side 3 right)
    comps["Y1"] = ComponentPlacement(
        ref="Y1",
        value="8MHz",
        lib_id="Device:Crystal",
        footprint="Crystal:Crystal_SMD_3225-2Pin_3.2x2.5mm",
        x=148.5,
        y=121.0,
        rotation=90,
        fixed=False,
        role="crystal",
        crtyd_half_x=1.95,
        crtyd_half_y=1.45,
        pads=_build_xtal_3225_pads(),
        pin_nets={"1": "OSCO", "2": "OSCI"},
        target_mcu_pins=(39, 40),
    )
    comps["C5"] = ComponentPlacement(
        ref="C5",
        value="18pF",
        lib_id="Device:C",
        footprint="Capacitor_SMD:C_0603_1608Metric",
        x=148.5,
        y=126.5,
        rotation=0,
        fixed=False,
        role="crystal_cap",
        crtyd_half_x=1.45,
        crtyd_half_y=0.75,
        pads=_build_0603_pads(),
        pin_nets={"1": "OSCO", "2": "GND"},
        target_mcu_pins=(39,),
    )
    comps["C6"] = ComponentPlacement(
        ref="C6",
        value="18pF",
        lib_id="Device:C",
        footprint="Capacitor_SMD:C_0603_1608Metric",
        x=148.5,
        y=117.0,
        rotation=0,
        fixed=False,
        role="crystal_cap",
        crtyd_half_x=1.45,
        crtyd_half_y=0.75,
        pads=_build_0603_pads(),
        pin_nets={"1": "OSCI", "2": "GND"},
        target_mcu_pins=(40,),
    )

    state = CarrierDesignState(
        arm_id=arm_id,
        components=comps,
        pps_solution=nominal_pps,
        board_rect=BOARD_RECT,
        placement_meta={"mode": "fixed_nominal"},
        model_revision=MODEL_REVISION,
    )
    legal, errs = check_placement_legality(state)
    assert legal, f"Nominal placement must be strictly legal; errors: {errs}"
    return state


def apply_pps_solution_to_state(state: CarrierDesignState, pps_sol: Dict[str, Any]) -> None:
    """Update U1 pin_nets atomically from a strictly validated authoritative 64-pin PPS solution."""
    if not pps_sol.get("feasible"):
        raise ValueError(f"Cannot apply infeasible PPS solution: {pps_sol}")

    # Strict validation against authoritative 64-pin dsPIC33AK512MPS506 model
    dspic_dev.validate_pps_solution(
        pps_sol["assignments"],
        locked_board_pins=LOCKED_MCU_PIN_SET,
        raise_on_error=True,
    )

    u1 = state.components["U1"]
    valid_pps_nums = {
        p.pkg_pin
        for p in build_authoritative_pps_pin_table()
        if p.category == "PPS" and p.rp_num is not None
    }
    # Verify locked pins are untouched
    for pin_num, (_pname, net_name, _cat) in LOCKED_MCU_PINS.items():
        if u1.pin_nets.get(str(pin_num)) != net_name:
            raise ValueError(f"Locked pin U1.{pin_num} corrupted: expected {net_name}")
    # Clear old PPS pin nets on valid PPS pins only
    for pn in valid_pps_nums:
        u1.pin_nets[str(pn)] = ""
    seen: Set[int] = set()
    for a in pps_sol["assignments"]:
        pn = int(a["pkg_pin"])
        if pn in LOCKED_MCU_PINS or pn not in valid_pps_nums:
            raise ValueError(f"Illegal PPS assignment to pin {pn}: {a}")
        if pn in seen:
            raise ValueError(f"Duplicate PPS assignment to pin {pn}")
        seen.add(pn)
        u1.pin_nets[str(pn)] = str(a["sig_id"])
    state.pps_solution = copy.deepcopy(pps_sol)


# =============================================================================
# Geometry, Courtyard Legality & Crossing / Electrical Metrics
# =============================================================================


def _orient2d(ax: float, ay: float, bx: float, by: float, cx: float, cy: float) -> float:
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def segments_strictly_cross(
    p1: Tuple[float, float],
    p2: Tuple[float, float],
    q1: Tuple[float, float],
    q2: Tuple[float, float],
    eps: float = 1e-6,
) -> bool:
    """Return True iff open 2D segments (p1, p2) and (q1, q2) strictly cross."""
    for a in (p1, p2):
        for b in (q1, q2):
            if math.hypot(a[0] - b[0], a[1] - b[1]) <= eps:
                return False
    o1 = _orient2d(p1[0], p1[1], p2[0], p2[1], q1[0], q1[1])
    o2 = _orient2d(p1[0], p1[1], p2[0], p2[1], q2[0], q2[1])
    o3 = _orient2d(q1[0], q1[1], q2[0], q2[1], p1[0], p1[1])
    o4 = _orient2d(q1[0], q1[1], q2[0], q2[1], p2[0], p2[1])
    return (o1 * o2 < -eps) and (o3 * o4 < -eps)


def check_placement_legality(
    state: CarrierDesignState,
    *,
    crtyd_margin_mm: float = 0.25,
    edge_margin_mm: float = 0.50,
) -> Tuple[bool, List[str]]:
    """Verify board-outline containment and pairwise courtyard non-overlap."""
    x_min, y_min, x_max, y_max = state.board_rect
    errs: List[str] = []
    refs = sorted(state.components.keys())
    bboxes: Dict[str, Tuple[float, float, float, float]] = {}
    for ref in refs:
        c = state.components[ref]
        bx0, by0, bx1, by1 = c.crtyd_bbox()
        bboxes[ref] = (bx0, by0, bx1, by1)
        if (
            bx0 < x_min + edge_margin_mm - 1e-6
            or bx1 > x_max - edge_margin_mm + 1e-6
            or by0 < y_min + edge_margin_mm - 1e-6
            or by1 > y_max - edge_margin_mm + 1e-6
        ):
            errs.append(f"{ref} courtyard {bboxes[ref]} violates board edge margin {edge_margin_mm}")
    for i in range(len(refs)):
        r1 = refs[i]
        a0, b0, a1, b1 = bboxes[r1]
        for j in range(i + 1, len(refs)):
            r2 = refs[j]
            c0, d0, c1, d1 = bboxes[r2]
            if (
                a0 - crtyd_margin_mm < c1 - 1e-6
                and a1 + crtyd_margin_mm > c0 + 1e-6
                and b0 - crtyd_margin_mm < d1 - 1e-6
                and b1 + crtyd_margin_mm > d0 + 1e-6
            ):
                errs.append(f"Courtyard overlap/margin violation between {r1} and {r2}")
    return (len(errs) == 0), errs


def _connector_signal_targets(state: CarrierDesignState) -> Dict[str, Tuple[str, str, Tuple[float, float]]]:
    """Map each signal net name -> (connector_ref, connector_pin_num, (x, y)) for 2-pin connector nets."""
    out: Dict[str, Tuple[str, str, Tuple[float, float]]] = {}
    for cref in ("J1_MOTOR", "J2_COMMS", "J3_AUX", "J_DBG"):
        comp = state.components[cref]
        for pnum, net in comp.pin_nets.items():
            if net and net not in ("+3V3", "GND"):
                out[net] = (cref, pnum, comp.pad_world_pos(comp.pad_by_num(pnum)))
    return out


def compute_pps_ratline_metrics(state: CarrierDesignState) -> Dict[str, Any]:
    """Compute exact 2D ratline crossings & Euclidean length for the 11 PPS nets."""
    targets = _connector_signal_targets(state)
    u1 = state.components["U1"]
    pps_segs: List[Tuple[str, str, Tuple[float, float], Tuple[float, float]]] = []
    for a in state.pps_solution["assignments"]:
        sig = str(a["sig_id"])
        pn = str(a["pkg_pin"])
        u_xy = u1.pad_world_pos(u1.pad_by_num(pn))
        cref, _cpin, c_xy = targets[sig]
        pps_segs.append((sig, cref, u_xy, c_xy))

    locked_segs: List[Tuple[str, Tuple[float, float], Tuple[float, float]]] = []
    for pnum, (_pname, net, cat) in LOCKED_MCU_PINS.items():
        if cat in ("ANALOG_ONLY", "RESERVED_DBG") and net in targets:
            u_xy = u1.pad_world_pos(u1.pad_by_num(str(pnum)))
            _, _, c_xy = targets[net]
            locked_segs.append((net, u_xy, c_xy))

    pps_pps_cross = 0
    by_conn: Dict[str, int] = {"J1_MOTOR": 0, "J2_COMMS": 0, "J3_AUX": 0}
    for i in range(len(pps_segs)):
        s1, c1, p1, p2 = pps_segs[i]
        for j in range(i + 1, len(pps_segs)):
            s2, c2, q1, q2 = pps_segs[j]
            if segments_strictly_cross(p1, p2, q1, q2):
                pps_pps_cross += 1
                if c1 == c2 and c1 in by_conn:
                    by_conn[c1] += 1

    pps_locked_cross = 0
    for _s, _c, p1, p2 in pps_segs:
        for _ln, q1, q2 in locked_segs:
            if segments_strictly_cross(p1, p2, q1, q2):
                pps_locked_cross += 1

    pps_euclid_mm = sum(math.hypot(p2[0] - p1[0], p2[1] - p1[1]) for _, _, p1, p2 in pps_segs)
    return {
        "pps_pps_crossings": pps_pps_cross,
        "pps_locked_crossings": pps_locked_cross,
        "total_pps_crossings": pps_pps_cross + pps_locked_cross,
        "crossings_by_connector": by_conn,
        "pps_euclidean_mm": round(pps_euclid_mm, 3),
    }


def compute_electrical_layout_metrics(state: CarrierDesignState) -> Dict[str, Any]:
    """Compute deterministic electrical layout proxy metrics (decoupling, crystal, MCLR, SPI clock)."""
    u1 = state.components["U1"]
    decoup_dists: Dict[str, float] = {}
    for ref in ("C1", "C2", "C3", "C4", "C_AVDD", "C_SWVDD_HF", "C_SWVDD_BULK", "C_VCORE_HF", "C_VCORE"):
        c = state.components[ref]
        target_pin = str(c.target_mcu_pins[0])
        ux, uy = u1.pad_world_pos(u1.pad_by_num(target_pin))
        cx, cy = c.pad_world_pos(c.pad_by_num("1"))
        decoup_dists[ref] = round(math.hypot(ux - cx, uy - cy), 3)

    # Crystal loop proxy: U1.39 (RC0/OSCO) -> Y1.1 + U1.40 (RC1/OSCI) -> Y1.2 + Y1.1 -> C5.1 + Y1.2 -> C6.1
    u_osco = u1.pad_world_pos(u1.pad_by_num("39"))
    u_osci = u1.pad_world_pos(u1.pad_by_num("40"))
    y1_1 = state.pad_world_xy("Y1", "1")
    y1_2 = state.pad_world_xy("Y1", "2")
    c5_1 = state.pad_world_xy("C5", "1")
    c6_1 = state.pad_world_xy("C6", "1")
    xtal_loop_mm = (
        math.hypot(u_osco[0] - y1_1[0], u_osco[1] - y1_1[1])
        + math.hypot(u_osci[0] - y1_2[0], u_osci[1] - y1_2[1])
        + math.hypot(y1_1[0] - c5_1[0], y1_1[1] - c5_1[1])
        + math.hypot(y1_2[0] - c6_1[0], y1_2[1] - c6_1[1])
    )

    # MCLR pull-up distance (pin 64)
    u_mclr = u1.pad_world_pos(u1.pad_by_num("64"))
    r1_2 = state.pad_world_xy("R1", "2")
    mclr_r1_mm = math.hypot(u_mclr[0] - r1_2[0], u_mclr[1] - r1_2[1])

    # SPI1_SCK ratline length
    targets = _connector_signal_targets(state)
    spi_sck_pin = next(
        str(a["pkg_pin"]) for a in state.pps_solution["assignments"] if a["sig_id"] == "SPI1_SCK"
    )
    u_sck = u1.pad_world_pos(u1.pad_by_num(spi_sck_pin))
    j_sck = targets["SPI1_SCK"][2]
    spi_sck_mm = math.hypot(u_sck[0] - j_sck[0], u_sck[1] - j_sck[1])

    return {
        "decoupling_pad_dists_mm": decoup_dists,
        "decoupling_max_mm": round(max(decoup_dists.values()), 3),
        "decoupling_mean_mm": round(statistics.mean(decoup_dists.values()), 3),
        "crystal_loop_proxy_mm": round(xtal_loop_mm, 3),
        "mclr_pullup_dist_mm": round(mclr_r1_mm, 3),
        "spi_sck_ratline_mm": round(spi_sck_mm, 3),
    }


def evaluate_g75_field_metrics(state: CarrierDesignState) -> Dict[str, float]:
    """Evaluate read-only frozen G75 `models.py`/`fields.py` HPWL and RUDY congestion."""
    x0, y0, x1, y1 = state.board_rect
    w_board = x1 - x0
    h_board = y1 - y0
    g_comps: List[g75_models.Component] = []
    net_endpoints: Dict[str, List[Tuple[str, str]]] = {}

    for ref, comp in sorted(state.components.items()):
        hx, hy = comp.crtyd_half_x, comp.crtyd_half_y
        g_pins: List[g75_models.Pin] = []
        for p in comp.pads:
            net = comp.pin_nets.get(p.num, "")
            if not net:
                continue
            g_pins.append(
                g75_models.Pin(
                    name=p.num,
                    dx=p.dx,
                    dy=p.dy,
                    net_name=net,
                    pad_w=p.w,
                    pad_h=p.h,
                )
            )
            net_endpoints.setdefault(net, []).append((ref, p.num))
        g_comps.append(
            g75_models.Component(
                ref=ref,
                footprint=comp.footprint,
                width=2.0 * hx,
                height=2.0 * hy,
                pins=g_pins,
                x=comp.x - x0,
                y=comp.y - y0,
                rotation=comp.rotation,
                fixed=comp.fixed,
                courtyard_margin=0.25,
                role=comp.role,
            )
        )

    g_nets: List[g75_models.Net] = []
    for nname, eps in sorted(net_endpoints.items()):
        if len(eps) < 2:
            continue
        if nname in ("+3V3", "VDDCORE", "VDDCORE_LX"):
            nc = g75_models.NetClass.POWER
        elif nname == "GND":
            nc = g75_models.NetClass.GND
        elif nname in ("SPI1_SCK", "OSCI", "OSCO"):
            nc = g75_models.NetClass.CLOCK
        elif nname in ("AN0_ISENSE", "AN1_VSENSE"):
            nc = g75_models.NetClass.ANALOG_SENSITIVE
        else:
            nc = g75_models.NetClass.SIGNAL
        g_nets.append(
            g75_models.Net(
                name=nname,
                pins=eps,
                net_class=nc,
                direction=g75_models.SignalDirection.BIDIR,
            )
        )

    stackup = g75_models.LayerStackup(
        signal_layers=("F.Cu", "B.Cu"),
        has_gnd_plane=True,
        default_trace_width_mm=0.15,
        default_clearance_mm=0.127,
        via_diameter_mm=0.55,
        via_drill_mm=0.30,
    )
    board_design = g75_models.BoardDesign(
        name=f"dspic33ak_carrier_{state.arm_id}",
        width_mm=w_board,
        height_mm=h_board,
        stackup=stackup,
        components=g_comps,
        nets=g_nets,
    )
    field_state = g75_fields.evaluate_pre_route_fields(
        board_design, g75_fields.ObjectiveWeights(), grid_res_mm=2.0
    )
    return {
        "g75_raw_wl_mm": round(float(field_state.raw_wl_mm), 3),
        "g75_raw_cong": round(float(field_state.raw_cong), 4),
        "g75_raw_ret": round(float(field_state.raw_ret), 4),
        "g75_raw_dens": round(float(field_state.raw_dens), 4),
        "g75_composite_j": round(float(field_state.composite_j), 4),
    }


# =============================================================================
# Authoritative 64-pin Crossing-Aware Legal PPS CP-SAT Solver + UNSAT Case
# =============================================================================


def solve_crossing_aware_pps(
    state: CarrierDesignState,
    *,
    pins: Optional[Sequence[AuthoritativePpsPin]] = None,
    signals: Optional[Sequence[AuthoritativePpsSignal]] = None,
    electrical_feedback: bool = False,
) -> Dict[str, Any]:
    """Solve authoritative 64-pin connector-preserving, 5V-tolerant, crossing-aware PPS assignment.

    Strictly enforces all dsPIC33AK512MPS506 DFP v1.6.273 legality rules:
      - Only `category == "PPS"`, `rp_num is not None`, `dspic_dev.PIN_BY_NUMBER[p].pps_capable`,
        and NOT in `LOCKED_MCU_PINS` (excludes POWER, GROUND, AVDD/AVSS, SWVDD/SWVSS,
        SMPS_LX, VDDCORE, MCLR, active debug PGx2, OSC, ANALOG_ONLY).
      - Preserves connector membership (`p.connector == sig.connector`).
      - Respects 5V-tolerance (`not sig.needs_5v_tol or p.five_v_tolerant`).
      - 1-to-1 pin exclusivity (`sum_s x[s, i] <= 1`).
    """
    pins_list = list(build_authoritative_pps_pin_table()) if pins is None else list(pins)
    sigs_list = list(build_authoritative_pps_signals()) if signals is None else list(signals)

    valid_pins = [
        p
        for p in pins_list
        if p.category == "PPS"
        and p.rp_num is not None
        and p.pkg_pin not in LOCKED_MCU_PIN_SET
        and dspic_dev.PIN_BY_NUMBER[p.pkg_pin].pps_capable
    ]
    u1 = state.components["U1"]
    targets = _connector_signal_targets(state)

    pin_xy: Dict[int, Tuple[float, float]] = {
        i: u1.pad_world_pos(u1.pad_by_num(str(p.pkg_pin)))
        for i, p in enumerate(valid_pins)
    }

    locked_segs: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []
    for pnum, (_pname, net, cat) in LOCKED_MCU_PINS.items():
        if cat in ("ANALOG_ONLY", "RESERVED_DBG") and net in targets:
            locked_segs.append(
                (u1.pad_world_pos(u1.pad_by_num(str(pnum))), targets[net][2])
            )

    model = cp_model.CpModel()
    allowed_by_sig: List[List[int]] = []
    x_vars: Dict[Tuple[int, int], cp_model.IntVar] = {}
    excluded = [p.name for p in pins_list if p.category != "PPS"]

    for s_idx, sig in enumerate(sigs_list):
        allowed = [
            i
            for i, p in enumerate(valid_pins)
            if p.connector == sig.connector and (not sig.needs_5v_tol or p.five_v_tolerant)
        ]
        if not allowed:
            return {
                "model_revision": MODEL_REVISION,
                "status": "INFEASIBLE",
                "feasible": False,
                "assignments": [],
                "excluded_non_pps_pins": excluded,
            }
        allowed_by_sig.append(allowed)
        row_vars = []
        for i in allowed:
            v = model.NewBoolVar(f"x_{s_idx}_{i}")
            x_vars[(s_idx, i)] = v
            row_vars.append(v)
        model.AddExactlyOne(row_vars)

    # 1-to-1 pin exclusivity
    for i in range(len(valid_pins)):
        col_vars = [x_vars[(s_idx, i)] for s_idx in range(len(sigs_list)) if (s_idx, i) in x_vars]
        if len(col_vars) > 1:
            model.AddAtMostOne(col_vars)

    obj_terms = []
    cross_pair_vars: List[cp_model.IntVar] = []
    locked_cross_terms = []

    priority_sigs = {"SPI1_SCK", "SPI1_SDO", "SPI1_SDI", "CAN1_TX", "CAN1_RX"}
    W_CROSS = 200_000
    W_LOCKED_CROSS = 250_000
    W_ELEC_BONUS = 60_000

    for s_idx, sig in enumerate(sigs_list):
        c_xy = targets.get(sig.sig_id, ("", "", (u1.x, u1.y)))[2]
        len_mult = (
            3
            if (electrical_feedback and sig.sig_id == "SPI1_SCK")
            else (2 if (electrical_feedback and sig.sig_id in priority_sigs) else 1)
        )
        for i in allowed_by_sig[s_idx]:
            v = x_vars[(s_idx, i)]
            u_xy = pin_xy[i]
            dist_um = int(round(1000.0 * math.hypot(u_xy[0] - c_xy[0], u_xy[1] - c_xy[1])))
            disp = abs(int(valid_pins[i].pkg_pin) - int(sig.nominal_pkg_pin))
            l_cross = sum(1 for q1, q2 in locked_segs if segments_strictly_cross(u_xy, c_xy, q1, q2))
            if l_cross > 0:
                locked_cross_terms.append(l_cross * v)
            obj_terms.append((len_mult * dist_um + 10 * disp + l_cross * W_LOCKED_CROSS) * v)

    for s1 in range(len(sigs_list)):
        sig1 = sigs_list[s1]
        c1_xy = targets.get(sig1.sig_id, ("", "", (u1.x, u1.y)))[2]
        for s2 in range(s1 + 1, len(sigs_list)):
            sig2 = sigs_list[s2]
            c2_xy = targets.get(sig2.sig_id, ("", "", (u1.x, u1.y)))[2]
            pair_w = W_CROSS
            if electrical_feedback and (sig1.sig_id in priority_sigs or sig2.sig_id in priority_sigs):
                pair_w += W_ELEC_BONUS
            for i1 in allowed_by_sig[s1]:
                u1_xy = pin_xy[i1]
                for i2 in allowed_by_sig[s2]:
                    if i1 == i2:
                        continue
                    u2_xy = pin_xy[i2]
                    if segments_strictly_cross(u1_xy, c1_xy, u2_xy, c2_xy):
                        cr = model.NewBoolVar(f"cr_{s1}_{i1}_{s2}_{i2}")
                        model.Add(cr >= x_vars[(s1, i1)] + x_vars[(s2, i2)] - 1)
                        cross_pair_vars.append(cr)
                        obj_terms.append(pair_w * cr)

    model.Minimize(sum(obj_terms))

    solver = cp_model.CpSolver()
    solver.parameters.max_time_in_seconds = 5.0
    solver.parameters.num_search_workers = 1
    status = solver.Solve(model)
    status_name = solver.StatusName(status)

    if status not in (cp_model.OPTIMAL, cp_model.FEASIBLE):
        return {
            "model_revision": MODEL_REVISION,
            "status": status_name,
            "feasible": False,
            "assignments": [],
            "excluded_non_pps_pins": excluded,
        }

    assignments: List[Dict[str, Any]] = []
    total_disp = 0
    for s_idx, sig in enumerate(sigs_list):
        chosen_i = next(i for i in allowed_by_sig[s_idx] if solver.Value(x_vars[(s_idx, i)]) == 1)
        p = valid_pins[chosen_i]
        total_disp += abs(int(p.pkg_pin) - int(sig.nominal_pkg_pin))
        assignments.append(_make_assignment_record(sig, p))

    # Mandatory authoritative validation before returning any feasible solution
    dspic_dev.validate_pps_solution(assignments, locked_board_pins=LOCKED_MCU_PIN_SET, raise_on_error=True)

    pps_cross_cnt = sum(int(solver.Value(cr)) for cr in cross_pair_vars)
    locked_cross_cnt = int(solver.Value(sum(locked_cross_terms))) if locked_cross_terms else 0
    return {
        "model_revision": MODEL_REVISION,
        "status": status_name,
        "feasible": True,
        "total_displacement": total_disp,
        "pps_pps_crossings": pps_cross_cnt,
        "pps_locked_crossings": locked_cross_cnt,
        "total_crossings": pps_cross_cnt + locked_cross_cnt,
        "electrical_feedback": electrical_feedback,
        "excluded_non_pps_pins": excluded,
        "assignments": assignments,
    }


def run_unsat_negative_cases(state: CarrierDesignState) -> Dict[str, Any]:
    """Run UNSAT negative tests on authoritative 64-pin solver (5V-tol overflow + power pin rejection)."""
    pins = build_authoritative_pps_pin_table()
    signals = build_authoritative_pps_signals()
    unsat_signals = list(signals) + [
        AuthoritativePpsSignal("EXTRA_5V_BUS_A", "OUT", "J2_COMMS", 33, True, rpout_func="U2TX"),
        AuthoritativePpsSignal("EXTRA_5V_BUS_B", "OUT", "J2_COMMS", 34, True, rpout_func="SDO2"),
    ]
    crossing_res = solve_crossing_aware_pps(state, pins=pins, signals=unsat_signals, electrical_feedback=True)

    # Also verify strict validator rejects power/GND/VDDCORE/MCLR/OSC pins
    power_rejections: Dict[str, bool] = {}
    for bad_pin, label in (
        (4, "pin4_VSS"),
        (5, "pin5_VDD"),
        (10, "pin10_AVSS"),
        (11, "pin11_AVDD"),
        (18, "pin18_VSS"),
        (19, "pin19_VDD"),
        (25, "pin25_VSS"),
        (26, "pin26_VDD"),
        (39, "pin39_OSCO_locked"),
        (54, "pin54_Lx"),
        (56, "pin56_VDDCORE"),
        (64, "pin64_MCLR"),
    ):
        ok_bad, _errs = dspic_dev.validate_pps_assignment(
            pkg_pin=bad_pin,
            sig_id="ILLEGAL_PROBE",
            direction="OUT",
            rpout_func="U1TX",
            locked_board_pins=LOCKED_MCU_PIN_SET,
            raise_on_error=False,
        )
        power_rejections[label] = (not ok_bad)

    ok = (
        (not crossing_res["feasible"])
        and crossing_res["status"] == "INFEASIBLE"
        and all(power_rejections.values())
    )
    return {
        "passed": ok,
        "model_revision": MODEL_REVISION,
        "reason": "5x 5V-tolerant PPS signals requested on J2_COMMS (only 4 digital-only 5V-tol RC pins 33..36 available) + power/VDDCORE/MCLR/OSC rejection",
        "crossing_aware_status": crossing_res["status"],
        "crossing_aware_feasible": crossing_res["feasible"],
        "power_and_fixed_pin_rejections": power_rejections,
    }


# =============================================================================
# Bounded G75 + Electrical Constraint Placement Optimizer (Arms C & E)
# =============================================================================


def _bbox_clear_of_all(
    state: CarrierDesignState,
    ref: str,
    x: float,
    y: float,
    rot: int,
    *,
    crtyd_margin_mm: float = 0.30,
    edge_margin_mm: float = 0.60,
) -> bool:
    x_min, y_min, x_max, y_max = state.board_rect
    comp = state.components[ref]
    bx0, by0, bx1, by1 = comp.crtyd_bbox(x=x, y=y, rotation=rot)
    if (
        bx0 < x_min + edge_margin_mm
        or bx1 > x_max - edge_margin_mm
        or by0 < y_min + edge_margin_mm
        or by1 > y_max - edge_margin_mm
    ):
        return False
    for oref, other in state.components.items():
        if oref == ref:
            continue
        ox0, oy0, ox1, oy1 = other.crtyd_bbox()
        if (
            bx0 - crtyd_margin_mm < ox1
            and bx1 + crtyd_margin_mm > ox0
            and by0 - crtyd_margin_mm < oy1
            and by1 + crtyd_margin_mm > oy0
        ):
            return False
    return True


def _place_passives_near_targets(
    state: CarrierDesignState,
    *,
    electrical_feedback: bool = False,
    step_mm: float = 0.5,
) -> None:
    """Deterministically place movable support passives tight to their real 64-pin U1 targets."""
    u1 = state.components["U1"]
    j_dbg = state.components["J_DBG"]
    dbg_mclr = j_dbg.pad_world_pos(j_dbg.pad_by_num("1"))

    passive_order = ("Y1", "C5", "C6", "C_SWVDD_HF", "L_CORE", "C_VCORE_HF", "C_SWVDD_BULK", "C_VCORE", "C_AVDD", "C1", "C2", "C3", "C4", "R1")
    saved_pos = {
        r: (state.components[r].x, state.components[r].y, state.components[r].rotation)
        for r in passive_order
    }
    for r in passive_order:
        state.components[r].x = -999.0
        state.components[r].y = -999.0

    for ref in passive_order:
        comp = state.components[ref]
        if ref == "Y1":
            p39 = u1.pad_world_pos(u1.pad_by_num("39"))
            p40 = u1.pad_world_pos(u1.pad_by_num("40"))
            anchor = (0.5 * (p39[0] + p40[0]) + 2.8, 0.5 * (p39[1] + p40[1]))
            rots = (90, 270, 0, 180)
        elif ref == "C5":
            p39 = u1.pad_world_pos(u1.pad_by_num("39"))
            y1_1 = state.pad_world_xy("Y1", "1")
            anchor = (0.5 * (p39[0] + y1_1[0]) + 1.5, max(p39[1], y1_1[1]) + 2.2)
            rots = (0, 180, 90, 270)
        elif ref == "C6":
            p40 = u1.pad_world_pos(u1.pad_by_num("40"))
            y1_2 = state.pad_world_xy("Y1", "2")
            anchor = (0.5 * (p40[0] + y1_2[0]) + 1.5, min(p40[1], y1_2[1]) - 2.2)
            rots = (0, 180, 90, 270)
        elif ref == "C_SWVDD_HF":
            p53 = u1.pad_world_pos(u1.pad_by_num("53"))
            anchor = (p53[0] + 1.2, p53[1] - 2.5)
            rots = (0, 180, 90, 270)
        elif ref == "L_CORE":
            p54 = u1.pad_world_pos(u1.pad_by_num("54"))
            anchor = (p54[0] - 1.2, p54[1] - 2.5)
            rots = (180, 0, 90, 270)
        elif ref == "C_VCORE_HF":
            p56 = u1.pad_world_pos(u1.pad_by_num("56"))
            anchor = (p56[0] - 0.5, p56[1] - 4.6)
            rots = (0, 180, 90, 270)
        elif ref == "C_SWVDD_BULK":
            p53 = u1.pad_world_pos(u1.pad_by_num("53"))
            anchor = (p53[0] + 1.8, p53[1] - 4.6)
            rots = (0, 180, 90, 270)
        elif ref == "C_VCORE":
            p56 = u1.pad_world_pos(u1.pad_by_num("56"))
            anchor = (p56[0] - 3.5, p56[1] - 4.6)
            rots = (0, 180, 90, 270)
        elif ref == "C_AVDD":
            p11 = u1.pad_world_pos(u1.pad_by_num("11"))
            anchor = (p11[0] - 2.4, p11[1])
            rots = (90, 270, 0, 180)
        elif ref == "C1":
            p5 = u1.pad_world_pos(u1.pad_by_num("5"))
            anchor = (p5[0] - 2.4, p5[1])
            rots = (90, 270, 0, 180)
        elif ref == "C2":
            p19 = u1.pad_world_pos(u1.pad_by_num("19"))
            anchor = (p19[0], p19[1] + 2.2)
            rots = (0, 180, 90, 270)
        elif ref == "C3":
            p38 = u1.pad_world_pos(u1.pad_by_num("38"))
            anchor = (p38[0] + 2.4, p38[1] + 1.0)
            rots = (90, 270, 0, 180)
        elif ref == "C4":
            p58 = u1.pad_world_pos(u1.pad_by_num("58"))
            anchor = (p58[0] - 1.0, p58[1] - 2.2)
            rots = (0, 180, 90, 270)
        else:  # R1 (MCLR pull-up on pin 64)
            p64 = u1.pad_world_pos(u1.pad_by_num("64"))
            anchor = (0.5 * (p64[0] + dbg_mclr[0]), 0.5 * (p64[1] + dbg_mclr[1]))
            rots = (0, 180, 90, 270)

        best_score = 1e18
        best_pose: Optional[Tuple[float, float, int]] = None

        ax = round(anchor[0] / step_mm) * step_mm
        ay = round(anchor[1] / step_mm) * step_mm
        rad_n = int(round(7.0 / step_mm))
        for dy_i in range(-rad_n, rad_n + 1):
            cy = ay + step_mm * dy_i
            for dx_i in range(-rad_n, rad_n + 1):
                cx = ax + step_mm * dx_i
                for rot in rots:
                    if not _bbox_clear_of_all(state, ref, cx, cy, rot, crtyd_margin_mm=0.35, edge_margin_mm=0.80):
                        continue
                    if ref == "Y1":
                        p39 = u1.pad_world_pos(u1.pad_by_num("39"))
                        p40 = u1.pad_world_pos(u1.pad_by_num("40"))
                        q1 = comp.pad_world_pos(comp.pad_by_num("1"), x=cx, y=cy, rotation=rot)
                        q2 = comp.pad_world_pos(comp.pad_by_num("2"), x=cx, y=cy, rotation=rot)
                        sc = math.hypot(p39[0] - q1[0], p39[1] - q1[1]) + math.hypot(p40[0] - q2[0], p40[1] - q2[1])
                        if segments_strictly_cross(p39, q1, p40, q2):
                            sc += 10.0
                    elif ref == "C5":
                        p39 = u1.pad_world_pos(u1.pad_by_num("39"))
                        y1_1 = state.pad_world_xy("Y1", "1")
                        q1 = comp.pad_world_pos(comp.pad_by_num("1"), x=cx, y=cy, rotation=rot)
                        sc = math.hypot(p39[0] - q1[0], p39[1] - q1[1]) + 1.2 * math.hypot(y1_1[0] - q1[0], y1_1[1] - q1[1])
                    elif ref == "C6":
                        p40 = u1.pad_world_pos(u1.pad_by_num("40"))
                        y1_2 = state.pad_world_xy("Y1", "2")
                        q1 = comp.pad_world_pos(comp.pad_by_num("1"), x=cx, y=cy, rotation=rot)
                        sc = math.hypot(p40[0] - q1[0], p40[1] - q1[1]) + 1.2 * math.hypot(y1_2[0] - q1[0], y1_2[1] - q1[1])
                    elif ref in ("C1", "C2", "C3", "C4", "C_AVDD", "C_SWVDD_HF", "C_SWVDD_BULK", "C_VCORE_HF", "C_VCORE", "L_CORE"):
                        pv = u1.pad_world_pos(u1.pad_by_num(str(comp.target_mcu_pins[0])))
                        pg = u1.pad_world_pos(u1.pad_by_num(str(comp.target_mcu_pins[1])))
                        q1 = comp.pad_world_pos(comp.pad_by_num("1"), x=cx, y=cy, rotation=rot)
                        q2 = comp.pad_world_pos(comp.pad_by_num("2"), x=cx, y=cy, rotation=rot)
                        sc = 1.5 * math.hypot(pv[0] - q1[0], pv[1] - q1[1]) + math.hypot(pg[0] - q2[0], pg[1] - q2[1])
                        if segments_strictly_cross(pv, q1, pg, q2):
                            sc += 5.0
                        if electrical_feedback and math.hypot(pv[0] - q1[0], pv[1] - q1[1]) > 3.5:
                            sc += 6.0 * (math.hypot(pv[0] - q1[0], pv[1] - q1[1]) - 3.5)
                    else:  # R1
                        p64 = u1.pad_world_pos(u1.pad_by_num("64"))
                        p5 = u1.pad_world_pos(u1.pad_by_num("5"))
                        q1 = comp.pad_world_pos(comp.pad_by_num("1"), x=cx, y=cy, rotation=rot)
                        q2 = comp.pad_world_pos(comp.pad_by_num("2"), x=cx, y=cy, rotation=rot)
                        sc = (
                            math.hypot(p64[0] - q2[0], p64[1] - q2[1])
                            + 0.5 * math.hypot(dbg_mclr[0] - q2[0], dbg_mclr[1] - q2[1])
                            + 0.6 * math.hypot(p5[0] - q1[0], p5[1] - q1[1])
                        )
                    if sc < best_score - 1e-6:
                        best_score = sc
                        best_pose = (round(cx, 3), round(cy, 3), rot)

        if best_pose is not None:
            comp.x, comp.y, comp.rotation = best_pose
        else:
            comp.x, comp.y, comp.rotation = saved_pos[ref]


def _u1_clear_of_fixed(state: CarrierDesignState, ux: float, uy: float) -> bool:
    """Ensure U1 stays strictly inside board and leaves routing channels to all connectors."""
    x_min, y_min, x_max, y_max = state.board_rect
    u1 = state.components["U1"]
    bx0, by0, bx1, by1 = u1.crtyd_bbox(x=ux, y=uy, rotation=u1.rotation)
    if bx0 < x_min + 2.0 or bx1 > x_max - 2.0 or by0 < y_min + 2.0 or by1 > y_max - 2.0:
        return False
    for ref, comp in state.components.items():
        if not comp.fixed:
            continue
        ox0, oy0, ox1, oy1 = comp.crtyd_bbox()
        margin = 2.2
        if bx0 - margin < ox1 and bx1 + margin > ox0 and by0 - margin < oy1 and by1 + margin > oy0:
            return False
    return True


def optimize_bounded_placement(
    state: CarrierDesignState,
    *,
    electrical_feedback: bool = False,
) -> CarrierDesignState:
    """Bounded G75 + SOFT electrical constraint placement optimizer (Arms C & E)."""
    best_state = copy.deepcopy(state)
    best_obj = 1e18
    u1_nom_x = state.components["U1"].x
    u1_nom_y = state.components["U1"].y

    def _score_candidate(cand: CarrierDesignState) -> Tuple[float, Dict[str, Any]]:
        g75_m = evaluate_g75_field_metrics(cand)
        pps_m = compute_pps_ratline_metrics(cand)
        elec_m = compute_electrical_layout_metrics(cand)

        decoup_pen = sum(max(0.0, d - 3.5) for d in elec_m["decoupling_pad_dists_mm"].values())
        xtal_pen = elec_m["crystal_loop_proxy_mm"]
        mclr_pen = elec_m["mclr_pullup_dist_mm"]
        spi_pen = elec_m["spi_sck_ratline_mm"]

        if electrical_feedback:
            obj = (
                1.0 * g75_m["g75_raw_wl_mm"]
                + 28.0 * g75_m["g75_raw_cong"]
                + 6.0 * pps_m["total_pps_crossings"]
                + 8.0 * decoup_pen
                + 1.8 * elec_m["decoupling_mean_mm"]
                + 2.5 * xtal_pen
                + 0.8 * mclr_pen
                + 2.5 * spi_pen
            )
        else:
            obj = (
                1.0 * g75_m["g75_raw_wl_mm"]
                + 20.0 * g75_m["g75_raw_cong"]
                + 3.0 * pps_m["total_pps_crossings"]
                + 4.0 * decoup_pen
                + 1.0 * elec_m["decoupling_mean_mm"]
                + 1.5 * xtal_pen
                + 0.5 * mclr_pen
            )
        return obj, {"g75": g75_m, "pps": pps_m, "elec": elec_m, "obj": round(obj, 4)}

    coarse_best_xy = (u1_nom_x, u1_nom_y)
    for dy in (-3.0, -1.5, 0.0, 1.5, 3.0, 4.5):
        for dx in (-4.5, -3.0, -1.5, 0.0, 1.5, 3.0, 4.5):
            ux = round(u1_nom_x + dx, 3)
            uy = round(u1_nom_y + dy, 3)
            cand = copy.deepcopy(state)
            cand.components["U1"].x = ux
            cand.components["U1"].y = uy
            if not _u1_clear_of_fixed(cand, ux, uy):
                continue
            _place_passives_near_targets(cand, electrical_feedback=electrical_feedback, step_mm=1.0)
            legal, _errs = check_placement_legality(cand)
            if not legal:
                continue
            obj, diag = _score_candidate(cand)
            if obj < best_obj - 1e-6:
                best_obj = obj
                best_state = cand
                best_state.placement_meta = {
                    "mode": "g75_bounded_elec" if electrical_feedback else "g75_bounded",
                    "u1_delta_mm": [round(ux - u1_nom_x, 3), round(uy - u1_nom_y, 3)],
                    "objective": diag["obj"],
                    "g75_metrics": diag["g75"],
                }
                coarse_best_xy = (ux, uy)

    cx0, cy0 = coarse_best_xy
    for dy in (-1.0, -0.5, 0.0, 0.5, 1.0):
        for dx in (-1.0, -0.5, 0.0, 0.5, 1.0):
            ux = round(cx0 + dx, 3)
            uy = round(cy0 + dy, 3)
            if abs(ux - u1_nom_x) > 6.5 or abs(uy - u1_nom_y) > 6.5:
                continue
            cand = copy.deepcopy(state)
            cand.components["U1"].x = ux
            cand.components["U1"].y = uy
            if not _u1_clear_of_fixed(cand, ux, uy):
                continue
            _place_passives_near_targets(cand, electrical_feedback=electrical_feedback, step_mm=0.5)
            legal, _errs = check_placement_legality(cand)
            if not legal:
                continue
            obj, diag = _score_candidate(cand)
            if obj < best_obj - 1e-6:
                best_obj = obj
                best_state = cand
                best_state.placement_meta = {
                    "mode": "g75_bounded_elec" if electrical_feedback else "g75_bounded",
                    "u1_delta_mm": [round(ux - u1_nom_x, 3), round(uy - u1_nom_y, 3)],
                    "objective": diag["obj"],
                    "g75_metrics": diag["g75"],
                }

    legal, errs = check_placement_legality(best_state)
    assert legal, f"Optimized placement legality failure: {errs}"
    return best_state


def synthesize_arm_design(arm_spec: Dict[str, Any]) -> CarrierDesignState:
    """Build the complete pre-route CarrierDesignState for one ablation arm (A-E)."""
    arm_id = arm_spec["arm_id"]
    state = build_nominal_carrier_state(arm_id=arm_id)
    pmode = arm_spec["placement_mode"]
    pps_mode = arm_spec["pps_mode"]
    elec_fb = bool(arm_spec["electrical_feedback"])

    if pmode == "fixed_nominal" and pps_mode == "fixed_nominal":
        state.placement_meta = {"mode": "fixed_nominal", "outer_loops": 0}
        return state

    if pmode == "g75_bounded" and pps_mode == "fixed_nominal":
        opt_state = optimize_bounded_placement(state, electrical_feedback=False)
        opt_state.arm_id = arm_id
        opt_state.placement_meta["outer_loops"] = 0
        return opt_state

    if pmode == "fixed_nominal" and pps_mode in ("authoritative_crossing_aware", "n36_crossing_aware"):
        pps_sol = solve_crossing_aware_pps(state, electrical_feedback=False)
        assert pps_sol["feasible"], f"Arm D PPS solve failed: {pps_sol}"
        apply_pps_solution_to_state(state, pps_sol)
        state.placement_meta = {"mode": "fixed_nominal", "outer_loops": 0}
        return state

    if pmode == "g75_bounded_outer_loop" and pps_mode in ("authoritative_crossing_aware_elec", "n36_crossing_aware_elec"):
        pps1 = solve_crossing_aware_pps(state, electrical_feedback=True)
        assert pps1["feasible"], f"Arm E initial PPS solve failed: {pps1}"
        apply_pps_solution_to_state(state, pps1)

        opt1 = optimize_bounded_placement(state, electrical_feedback=True)

        pps2 = solve_crossing_aware_pps(opt1, electrical_feedback=True)
        assert pps2["feasible"], f"Arm E outer-loop PPS solve failed: {pps2}"
        pinout_changed = (
            [(a["sig_id"], a["pkg_pin"]) for a in pps1["assignments"]]
            != [(a["sig_id"], a["pkg_pin"]) for a in pps2["assignments"]]
        )
        apply_pps_solution_to_state(opt1, pps2)
        if pinout_changed:
            opt1 = optimize_bounded_placement(opt1, electrical_feedback=True)
        opt1.arm_id = arm_id
        opt1.placement_meta["outer_loops"] = 1
        opt1.placement_meta["outer_loop_pinout_changed"] = pinout_changed
        opt1.placement_meta["electrical_feedback"] = elec_fb
        return opt1

    raise ValueError(f"Unsupported arm spec: {arm_spec}")


# =============================================================================
# Atomic KiCad 9/10 (.kicad_pro, .kicad_pcb, .kicad_sch) + Real DFP C99 + Mapping JSON
# =============================================================================


def build_carrier_kicad_pro(filename: str) -> str:
    """Build deterministic KiCad 9/10 `.kicad_pro` with exact 0.5 mm QFN64 rules."""
    pro = {
        "board": {
            "design_settings": {
                "defaults": {
                    "board_outline_line_width": 0.1,
                    "copper_line_width": 0.15,
                    "courtyard_line_width": 0.05,
                    "zones": {"min_clearance": 0.20},
                },
                "drc_exclusions": [],
                "meta": {"version": 2},
                "rule_severities": {
                    "annular_width": "error",
                    "clearance": "error",
                    "copper_edge_clearance": "error",
                    "courtyards_overlap": "error",
                    "disallow": "error",
                    "extra_footprint": "ignore",
                    "footprint": "ignore",
                    "hole_clearance": "error",
                    "hole_to_hole": "error",
                    "lib_footprint_issues": "ignore",
                    "lib_footprint_mismatch": "ignore",
                    "missing_footprint": "ignore",
                    "silk_edge_clearance": "ignore",
                    "silk_over_copper": "ignore",
                    "solder_mask_bridge": "error",
                    "starved_thermal": "error",
                    "tracks_crossing": "error",
                    "unconnected_items": "error",
                },
                "rules": {
                    "max_error": 0.005,
                    "min_clearance": 0.127,
                    "min_connection": 0.0,
                    "min_copper_edge_clearance": 0.30,
                    "min_hole_clearance": 0.25,
                    "min_hole_to_hole": 0.25,
                    "min_microvia_diameter": 0.20,
                    "min_microvia_drill": 0.10,
                    "min_resolved_spokes": 2,
                    "min_silk_clearance": 0.0,
                    "min_text_height": 0.8,
                    "min_text_thickness": 0.08,
                    "min_through_hole_diameter": 0.30,
                    "min_track_width": 0.15,
                    "min_via_annular_width": 0.10,
                    "min_via_diameter": 0.50,
                    "solder_mask_clearance": 0.0,
                    "solder_mask_min_width": 0.08,
                    "solder_mask_to_copper_clearance": 0.0,
                    "use_height_for_length_calcs": True,
                },
            },
            "layer_presets": [],
        },
        "meta": {"filename": filename, "version": 1},
        "net_settings": {
            "classes": [
                {
                    "bus_width": 12,
                    "clearance": 0.127,
                    "diff_pair_gap": 0.15,
                    "diff_pair_via_gap": 0.25,
                    "diff_pair_width": 0.15,
                    "line_style": 0,
                    "microvia_diameter": 0.30,
                    "microvia_drill": 0.15,
                    "name": "Default",
                    "priority": 2147483647,
                    "track_width": 0.15,
                    "via_diameter": 0.55,
                    "via_drill": 0.30,
                    "wire_width": 6,
                }
            ],
            "meta": {"version": 4},
            "net_colors": None,
            "netclass_assignments": None,
            "netclass_patterns": [],
        },
    }
    return json.dumps(pro, indent=2) + "\n"


def _collect_sorted_nets(state: CarrierDesignState) -> Tuple[List[Tuple[int, str]], Dict[str, int]]:
    net_set: Set[str] = set()
    for comp in state.components.values():
        for n in comp.pin_nets.values():
            if n:
                net_set.add(n)
    ordered = ["GND", "+3V3"] + sorted(n for n in net_set if n not in ("GND", "+3V3"))
    nets = [(idx + 1, name) for idx, name in enumerate(ordered)]
    return nets, {name: nid for nid, name in nets}


def build_carrier_kicad_sch_and_uuids(state: CarrierDesignState) -> Tuple[str, Dict[str, str]]:
    """Build deterministic KiCad 9/10 `.kicad_sch` matching `state` 100% pin-for-pin."""
    tag = f"carrier.{state.arm_id}"
    lib_symbols: Dict[str, str] = {}
    symbols_txt: List[str] = []
    wires_txt: List[str] = []
    labels_txt: List[str] = []
    sch_uuids: Dict[str, str] = {}

    def _fmt_lib_sym(
        lib_id: str,
        pins: Sequence[Tuple[str, str, str, float, float, float]],
        *,
        ref_prefix: str = "U",
        is_power: bool = False,
    ) -> str:
        short_name = lib_id.split(":", 1)[-1]
        power_tag = "\t\t\t(power)\n" if is_power else ""
        pin_lines = []
        for pnum, pname, ptype, px, py, pang in pins:
            pin_lines.append(
                f"\t\t\t\t(pin {ptype} line (at {px:.2f} {py:.2f} {pang:g}) (length 2.54)\n"
                f'\t\t\t\t\t(name "{pname}" (effects (font (size 1.27 1.27))))\n'
                f'\t\t\t\t\t(number "{pnum}" (effects (font (size 1.27 1.27))))\n'
                f"\t\t\t\t)"
            )
        return (
            f'\t\t(symbol "{lib_id}"\n'
            f"{power_tag}"
            f"\t\t\t(in_bom {'no' if is_power else 'yes'})\n"
            f"\t\t\t(on_board {'no' if is_power else 'yes'})\n"
            f'\t\t\t(property "Reference" "{ref_prefix}" (at 0 2.54 0) (effects (font (size 1.27 1.27))))\n'
            f'\t\t\t(property "Value" "{short_name}" (at 0 -2.54 0) (effects (font (size 1.27 1.27))))\n'
            f'\t\t\t(property "Footprint" "" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))\n'
            f'\t\t\t(property "Datasheet" "~" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))\n'
            f'\t\t\t(symbol "{short_name}_1_1"\n'
            + "\n".join(pin_lines)
            + "\n\t\t\t)\n\t\t)"
        )

    def _fmt_sym_inst(
        sym_tag: str,
        lib_id: str,
        ref: str,
        val: str,
        fp: str,
        sx: float,
        sy: float,
        pin_nums: Sequence[str],
        *,
        is_power: bool = False,
    ) -> Tuple[str, str]:
        suuid = _det_uuid(sym_tag)
        mpn_props = ""
        if ref in CARRIER_BOM_CATALOG:
            _cat = CARRIER_BOM_CATALOG[ref]
            mpn_props = (
                f'\t\t(property "MPN" "{_cat["mpn"]}" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.27 1.27)) (hide yes)))\n'
                f'\t\t(property "Manufacturer" "{_cat["manufacturer"]}" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.27 1.27)) (hide yes)))\n'
            )
        pu = "\n".join(f'\t\t(pin "{pn}" (uuid "{_det_uuid(sym_tag + ".p" + pn)}"))' for pn in pin_nums)
        txt = (
            f"\t(symbol\n"
            f'\t\t(lib_id "{lib_id}")\n'
            f"\t\t(at {sx:.2f} {sy:.2f} 0)\n"
            f"\t\t(unit 1)\n"
            f"\t\t(in_bom {'no' if is_power else 'yes'})\n"
            f"\t\t(on_board {'no' if is_power else 'yes'})\n"
            f'\t\t(uuid "{suuid}")\n'
            f'\t\t(property "Reference" "{ref}" (at {sx:.2f} {sy - 2.54:.2f} 0) (effects (font (size 1.27 1.27))))\n'
            f'\t\t(property "Value" "{val}" (at {sx:.2f} {sy + 2.54:.2f} 0) (effects (font (size 1.27 1.27))))\n'
            f'\t\t(property "Footprint" "{fp}" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.27 1.27)) (hide yes)))\n'
            f'\t\t(property "Datasheet" "~" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.27 1.27)) (hide yes)))\n'
            f"{mpn_props}"
            f"{pu}\n"
            f"\t)"
        )
        return txt, suuid

    def _wire(wtag: str, x1: float, y1: float, x2: float, y2: float) -> str:
        return (
            f"\t(wire (pts (xy {x1:.2f} {y1:.2f}) (xy {x2:.2f} {y2:.2f}))\n"
            f"\t\t(stroke (width 0) (type default))\n"
            f'\t\t(uuid "{_det_uuid(wtag)}")\n'
            f"\t)"
        )

    def _label(ltag: str, text: str, lx: float, ly: float) -> str:
        return (
            f'\t(label "{text}" (at {lx:.2f} {ly:.2f} 0)\n'
            f"\t\t(effects (font (size 1.27 1.27)))\n"
            f'\t\t(uuid "{_det_uuid(ltag)}")\n'
            f"\t)"
        )

    lib_symbols["power:+3V3"] = _fmt_lib_sym("power:+3V3", [("1", "+3V3", "power_in", 0.0, 0.0, 90)], ref_prefix="#PWR", is_power=True)
    lib_symbols["power:GND"] = _fmt_lib_sym("power:GND", [("1", "GND", "power_in", 0.0, 0.0, 90)], ref_prefix="#PWR", is_power=True)
    lib_symbols["power:PWR_FLAG"] = _fmt_lib_sym("power:PWR_FLAG", [("1", "pwr", "power_out", 0.0, 0.0, 90)], ref_prefix="#FLG", is_power=True)

    for idx, (rail, lib_id, sy) in enumerate((("+3V3", "power:+3V3", 20.32), ("GND", "power:GND", 27.94)), start=1):
        ps, _ = _fmt_sym_inst(f"{tag}.pwr{idx}", lib_id, f"#PWR0{idx}", rail, "", 25.40, sy, ["1"], is_power=True)
        fs, _ = _fmt_sym_inst(f"{tag}.flg{idx}", "power:PWR_FLAG", f"#FLG0{idx}", "PWR_FLAG", "", 20.32, sy, ["1"], is_power=True)
        symbols_txt.extend([ps, fs])
        wires_txt.append(_wire(f"{tag}.pw{idx}a", 20.32, sy, 25.40, sy))
        wires_txt.append(_wire(f"{tag}.pw{idx}b", 25.40, sy, 30.48, sy))
        labels_txt.append(_label(f"{tag}.pl{idx}", rail, 30.48, sy))

    comp_order = sorted(state.components.keys())
    col_x = {
        "U1": 88.90,
        "J_DBG": 165.10,
        "J1_MOTOR": 165.10,
        "J2_COMMS": 165.10,
        "J3_AUX": 165.10,
        "C1": 215.90,
        "C2": 215.90,
        "C3": 215.90,
        "C4": 215.90,
        "C_VCORE": 215.90,
        "C_VCORE_HF": 254.00,
        "C_SWVDD_BULK": 254.00,
        "C_SWVDD_HF": 254.00,
        "C_AVDD": 254.00,
        "L_CORE": 215.90,
        "R1": 215.90,
        "Y1": 215.90,
        "C5": 215.90,
        "C6": 215.90,
    }
    row_y = {
        "U1": 114.30,
        "J_DBG": 30.48,
        "J1_MOTOR": 63.50,
        "J2_COMMS": 106.68,
        "J3_AUX": 144.78,
        "C1": 25.40,
        "C2": 43.18,
        "C3": 60.96,
        "C4": 78.74,
        "C_VCORE": 96.52,
        "C_VCORE_HF": 96.52,
        "C_SWVDD_BULK": 114.30,
        "C_SWVDD_HF": 132.08,
        "C_AVDD": 149.86,
        "L_CORE": 114.30,
        "R1": 132.08,
        "Y1": 149.86,
        "C5": 167.64,
        "C6": 185.42,
    }

    for ref in comp_order:
        comp = state.components[ref]
        sx = col_x[ref]
        sy = row_y[ref]

        if comp.ref == "U1":
            lib_pins: List[Tuple[str, str, str, float, float, float]] = []
            for p in comp.pads:
                pnum_i = int(p.num)
                if pnum_i <= 32:
                    px = -15.24
                    py = round((16 - pnum_i) * 2.54, 2)
                    pang = 0.0
                else:
                    px = 15.24
                    py = round((48 - pnum_i) * 2.54, 2)
                    pang = 180.0
                lib_pins.append((p.num, p.name, p.sch_pin_type, px, py, pang))
        else:
            lib_pins = []
            n = len(comp.pads)
            for idx, p in enumerate(comp.pads):
                px = -7.62
                py = round((0.5 * (n - 1) - idx) * 2.54, 2)
                lib_pins.append((p.num, p.name, p.sch_pin_type, px, py, 0.0))

        if comp.lib_id not in lib_symbols:
            prefix = "".join(ch for ch in comp.ref if ch.isalpha()) or "U"
            lib_symbols[comp.lib_id] = _fmt_lib_sym(comp.lib_id, lib_pins, ref_prefix=prefix)

        sym_txt, suuid = _fmt_sym_inst(
            f"{tag}.sym.{ref}",
            comp.lib_id,
            comp.ref,
            comp.value,
            comp.footprint,
            sx,
            sy,
            [p.num for p in comp.pads],
        )
        symbols_txt.append(sym_txt)
        sch_uuids[ref] = suuid

        for pnum, _pname, _ptype, px, py, pang in lib_pins:
            ep_x = round(sx + px, 2)
            ep_y = round(sy - py, 2)
            net = comp.pin_nets.get(pnum, "")
            if not net:
                labels_txt.append(
                    f'\t(no_connect (at {ep_x:.2f} {ep_y:.2f}) (uuid "{_det_uuid(tag + ".nc." + ref + "." + pnum)}"))'
                )
                continue
            stub_dx = -5.08 if pang == 0.0 else 5.08
            end_x = round(ep_x + stub_dx, 2)
            wires_txt.append(_wire(f"{tag}.w.{ref}.{pnum}", ep_x, ep_y, end_x, ep_y))
            labels_txt.append(_label(f"{tag}.l.{ref}.{pnum}", net, end_x, ep_y))

    # Add matching 3-point global optical fiducials (0-pin Mechanical:Fiducial) so SCH<->PCB parity is 100%
    fid_lib_id = "Mechanical:Fiducial"
    if fid_lib_id not in lib_symbols:
        lib_symbols[fid_lib_id] = _fmt_lib_sym(fid_lib_id, [], ref_prefix="FID")
    for idx_f, fref in enumerate(("FID1", "FID2", "FID3")):
        fsym_txt, fsuuid = _fmt_sym_inst(
            f"{tag}.sym.{fref}",
            fid_lib_id,
            fref,
            "Fiducial_1mm",
            "Fiducial:Fiducial_1mm_Mask2mm",
            292.10,
            25.40 + idx_f * 17.78,
            [],
        )
        symbols_txt.append(fsym_txt)
        sch_uuids[fref] = fsuuid

    sch_txt = (
        "(kicad_sch\n"
        "\t(version 20250114)\n"
        '\t(generator "eeschema")\n'
        '\t(generator_version "9.0")\n'
        f'\t(uuid "{_det_uuid(tag + ".sch")}")\n'
        '\t(paper "A3")\n'
        "\t(lib_symbols\n"
        + "\n".join(lib_symbols[k] for k in sorted(lib_symbols.keys()))
        + "\n\t)\n"
        + "\n".join(symbols_txt)
        + "\n"
        + "\n".join(wires_txt)
        + "\n"
        + "\n".join(labels_txt)
        + "\n)\n"
    )
    return sch_txt, sch_uuids


def build_carrier_kicad_pcb(state: CarrierDesignState, sch_uuids: Dict[str, str]) -> str:
    """Build deterministic KiCad 9/10 2-layer `.kicad_pcb` matching `state` & `sch_uuids`."""
    tag = f"carrier.{state.arm_id}"
    nets, net_to_id = _collect_sorted_nets(state)
    x1, y1, x2, y2 = state.board_rect

    fp_blocks: List[str] = []
    for ref in sorted(state.components.keys()):
        comp = state.components[ref]
        hx, hy = comp.crtyd_half_x, comp.crtyd_half_y
        pad_lines: List[str] = []
        for p in comp.pads:
            net = comp.pin_nets.get(p.num, "")
            nid = net_to_id.get(net, 0)
            lstr = " ".join(f'"{lyr}"' for lyr in p.layers)
            extra = []
            if p.drill is not None:
                extra.append(f"\t\t\t(drill {p.drill:.4f})")
            if ref == "U1" and str(p.num) == "65":
                # IPC-7525 / Microchip QFN64 EP paste coverage ~64% to prevent package floating
                extra.append("\t\t\t(solder_paste_margin_ratio -0.2000)")
            extra_blk = ("\n" + "\n".join(extra)) if extra else ""
            rot_part = f" {comp.rotation}" if comp.rotation % 360 != 0 else ""
            net_line = f'\t\t\t(net {nid} "{net}")\n' if nid > 0 else ""
            pad_lines.append(
                f'\t\t(pad "{p.num}" {p.ptype} {p.shape}\n'
                f"\t\t\t(at {p.dx:.4f} {p.dy:.4f}{rot_part})\n"
                f"\t\t\t(size {p.w:.4f} {p.h:.4f}){extra_blk}\n"
                f"\t\t\t(layers {lstr})\n"
                f"{net_line}"
                f'\t\t\t(uuid "{_det_uuid(tag + ".pad." + ref + "." + p.num)}")\n'
                f"\t\t)"
            )
        fp_rot = f" {comp.rotation}" if comp.rotation % 360 != 0 else ""
        suuid = sch_uuids[ref]
        fp_blocks.append(
            f'\t(footprint "{comp.footprint}"\n'
            f'\t\t(layer "F.Cu")\n'
            f'\t\t(uuid "{_det_uuid(tag + ".fp." + ref)}")\n'
            f"\t\t(at {comp.x:.4f} {comp.y:.4f}{fp_rot})\n"
            f'\t\t(path "/{suuid}")\n'
            f'\t\t(property "Reference" "{comp.ref}"\n'
            f"\t\t\t(at 0 {-hy - 0.8:.4f} 0)\n"
            f'\t\t\t(layer "F.SilkS")\n'
            f'\t\t\t(uuid "{_det_uuid(tag + ".ref." + ref)}")\n'
            f"\t\t\t(effects (font (size 0.8 0.8) (thickness 0.12)))\n"
            f"\t\t)\n"
            f'\t\t(property "Value" "{comp.value}"\n'
            f"\t\t\t(at 0 {hy + 0.8:.4f} 0)\n"
            f'\t\t\t(layer "F.Fab")\n'
            f'\t\t\t(uuid "{_det_uuid(tag + ".val." + ref)}")\n'
            f"\t\t\t(effects (font (size 0.8 0.8) (thickness 0.12)))\n"
            f"\t\t)\n"
            f"\t\t(fp_rect\n"
            f"\t\t\t(start {-hx:.4f} {-hy:.4f})\n"
            f"\t\t\t(end {hx:.4f} {hy:.4f})\n"
            f"\t\t\t(stroke (width 0.05) (type solid))\n"
            f"\t\t\t(fill none)\n"
            f'\t\t\t(layer "F.CrtYd")\n'
            f'\t\t\t(uuid "{_det_uuid(tag + ".crtyd." + ref)}")\n'
            f"\t\t)\n"
            + "\n".join(pad_lines)
            + "\n\t)"
        )

    # Standard IPC-7351 asymmetric 3-point global optical fiducials on F.Cu
    # (1.0 mm copper target, 2.0 mm soldermask opening; required for 0.5 mm QFN-64 assembly / FD-001)
    fiducial_coords = (
        ("FID1", x1 + 3.0, y1 + 3.0),
        ("FID2", x2 - 9.0, y1 + 3.0),
        ("FID3", x1 + 3.0, y2 - 3.0),
    )
    for fref, fx, fy in fiducial_coords:
        fp_blocks.append(
            f'\t(footprint "Fiducial:Fiducial_1mm_Mask2mm"\n'
            f'\t\t(layer "F.Cu")\n'
            f'\t\t(uuid "{_det_uuid(tag + ".fp." + fref)}")\n'
            f'\t\t(at {fx:.4f} {fy:.4f})\n'
            + (f'\t\t(path "/{sch_uuids[fref]}")\n' if fref in sch_uuids else "")
            + f'\t\t(attr exclude_from_pos_files exclude_from_bom)\n'
            f'\t\t(property "Reference" "{fref}"\n'
            f'\t\t\t(at 0 -1.5000 0)\n'
            f'\t\t\t(layer "F.SilkS")\n'
            f'\t\t\t(hide yes)\n'
            f'\t\t\t(uuid "{_det_uuid(tag + ".ref." + fref)}")\n'
            f'\t\t\t(effects (font (size 0.8 0.8) (thickness 0.12)))\n'
            f'\t\t)\n'
            f'\t\t(property "Value" "Fiducial_1mm"\n'
            f'\t\t\t(at 0 1.5000 0)\n'
            f'\t\t\t(layer "F.Fab")\n'
            f'\t\t\t(hide yes)\n'
            f'\t\t\t(uuid "{_det_uuid(tag + ".val." + fref)}")\n'
            f'\t\t\t(effects (font (size 0.8 0.8) (thickness 0.12)))\n'
            f'\t\t)\n'
            f'\t\t(pad "" smd circle\n'
            f'\t\t\t(at 0.0000 0.0000)\n'
            f'\t\t\t(size 1.0000 1.0000)\n'
            f'\t\t\t(layers "F.Cu" "F.Mask")\n'
            f'\t\t\t(solder_mask_margin 0.5000)\n'
            f'\t\t\t(property pad_prop_fiducial_glob)\n'
            f'\t\t\t(uuid "{_det_uuid(tag + ".pad." + fref + ".1")}")\n'
            f'\t\t)\n'
            f'\t)'
        )

    zi = 0.40
    gnd_id = net_to_id["GND"]
    z_pts = (
        f"(xy {x1 + zi:.4f} {y1 + zi:.4f}) (xy {x2 - zi:.4f} {y1 + zi:.4f}) "
        f"(xy {x2 - zi:.4f} {y2 - zi:.4f}) (xy {x1 + zi:.4f} {y2 - zi:.4f})"
    )
    gnd_zone = (
        f"\t(zone\n"
        f"\t\t(net {gnd_id})\n"
        f'\t\t(net_name "GND")\n'
        f'\t\t(layer "B.Cu")\n'
        f'\t\t(uuid "{_det_uuid(tag + ".zone.gnd")}")\n'
        f"\t\t(hatch edge 0.5)\n"
        f"\t\t(connect_pads\n"
        f"\t\t\t(clearance 0.2000)\n"
        f"\t\t)\n"
        f"\t\t(min_thickness 0.1800)\n"
        f"\t\t(filled_areas_thickness no)\n"
        f"\t\t(fill yes\n"
        f"\t\t\t(thermal_gap 0.2000)\n"
        f"\t\t\t(thermal_bridge_width 0.2000)\n"
        f"\t\t)\n"
        f"\t\t(polygon\n"
        f"\t\t\t(pts {z_pts})\n"
        f"\t\t)\n"
        f"\t)"
    )

    # Standard QFN-64 thermal/return GND via array inside U1 exposed pad (EP = 5.5x5.5mm)
    # plus short F.Cu GND bridge from U1 SMPS pin 55 to EP and local GND return via for C4.
    gnd_via_blocks: List[str] = []
    u1_comp = state.components.get("U1")
    if u1_comp is not None:
        ep_offsets = ((-1.25, -1.25), (1.25, -1.25), (-1.25, 1.25), (1.25, 1.25))
        for idx_v, (ox, oy) in enumerate(ep_offsets, start=1):
            vx, vy = u1_comp.x + ox, u1_comp.y + oy
            gnd_via_blocks.append(
                f'\t(via\n'
                f'\t\t(at {vx:.4f} {vy:.4f})\n'
                f'\t\t(size 0.6000)\n'
                f'\t\t(drill 0.3000)\n'
                f'\t\t(layers "F.Cu" "B.Cu")\n'
                f'\t\t(net {gnd_id})\n'
                f'\t\t(uuid "{_det_uuid(tag + f".via.u1_ep.{idx_v}")}")\n'
                f'\t)'
            )
        # Direct F.Cu GND bridge from U1 pin 55 (SMPS return) straight into U1 exposed pad
        p55_xy = u1_comp.pad_world_pos(u1_comp.pad_by_num("55"))
        ep_top_xy = (p55_xy[0], u1_comp.y - 1.25)
        gnd_via_blocks.append(
            f'\t(segment\n'
            f'\t\t(start {p55_xy[0]:.4f} {p55_xy[1]:.4f})\n'
            f'\t\t(end {ep_top_xy[0]:.4f} {ep_top_xy[1]:.4f})\n'
            f'\t\t(width 0.2500)\n'
            f'\t\t(layer "F.Cu")\n'
            f'\t\t(net {gnd_id})\n'
            f'\t\t(uuid "{_det_uuid(tag + ".seg.u1_p55_ep")}")\n'
            f'\t)'
        )
        gnd_via_blocks.append(
            f'\t(segment\n'
            f'\t\t(start {ep_top_xy[0]:.4f} {ep_top_xy[1]:.4f})\n'
            f'\t\t(end {u1_comp.x + 1.25:.4f} {u1_comp.y - 1.25:.4f})\n'
            f'\t\t(width 0.2500)\n'
            f'\t\t(layer "F.Cu")\n'
            f'\t\t(net {gnd_id})\n'
            f'\t\t(uuid "{_det_uuid(tag + ".seg.u1_ep_tie")}")\n'
            f'\t)'
        )
    c4_comp = state.components.get("C4")
    if c4_comp is not None:
        c4_p1 = c4_comp.pad_world_pos(c4_comp.pad_by_num("1"))
        c4_p2 = c4_comp.pad_world_pos(c4_comp.pad_by_num("2"))
        dx_c4, dy_c4 = c4_p2[0] - c4_p1[0], c4_p2[1] - c4_p1[1]
        norm_c4 = math.hypot(dx_c4, dy_c4) or 1.0
        c4_vx = c4_p2[0] + (dx_c4 / norm_c4) * 1.15
        c4_vy = c4_p2[1] + (dy_c4 / norm_c4) * 1.15
        if (x1 + 1.0 <= c4_vx <= x2 - 1.0) and (y1 + 1.0 <= c4_vy <= y2 - 1.0):
            clear_c4 = True
            for oref, ocomp in state.components.items():
                if oref == "C4":
                    continue
                for op in ocomp.pads:
                    ox, oy = ocomp.pad_world_pos(op)
                    min_clr = max(op.w, op.h) * 0.5 + 0.30 + 0.25
                    if math.hypot(c4_vx - ox, c4_vy - oy) < min_clr:
                        clear_c4 = False
                        break
                if not clear_c4:
                    break
            if clear_c4:
                gnd_via_blocks.append(
                    f'\t(via\n'
                    f'\t\t(at {c4_vx:.4f} {c4_vy:.4f})\n'
                    f'\t\t(size 0.6000)\n'
                    f'\t\t(drill 0.3000)\n'
                    f'\t\t(layers "F.Cu" "B.Cu")\n'
                    f'\t\t(net {gnd_id})\n'
                    f'\t\t(uuid "{_det_uuid(tag + ".via.c4_gnd")}")\n'
                    f'\t)'
                )
                gnd_via_blocks.append(
                    f'\t(segment\n'
                    f'\t\t(start {c4_p2[0]:.4f} {c4_p2[1]:.4f})\n'
                    f'\t\t(end {c4_vx:.4f} {c4_vy:.4f})\n'
                    f'\t\t(width 0.2500)\n'
                    f'\t\t(layer "F.Cu")\n'
                    f'\t\t(net {gnd_id})\n'
                    f'\t\t(uuid "{_det_uuid(tag + ".seg.c4_gnd")}")\n'
                    f'\t)'
                )

    net_lines = ['\t(net 0 "")'] + [f'\t(net {nid} "{name}")' for nid, name in nets]
    outline = (
        f"\t(gr_rect\n"
        f"\t\t(start {x1:.4f} {y1:.4f})\n"
        f"\t\t(end {x2:.4f} {y2:.4f})\n"
        f"\t\t(stroke (width 0.1) (type solid))\n"
        f"\t\t(fill none)\n"
        f'\t\t(layer "Edge.Cuts")\n'
        f'\t\t(uuid "{_det_uuid(tag + ".edge")}")\n'
        f"\t)"
    )

    sections = [
        "(kicad_pcb",
        "\t(version 20241229)",
        '\t(generator "pcbnew")',
        '\t(generator_version "9.0")',
        "\t(general",
        "\t\t(thickness 1.6)",
        "\t\t(legacy_teardrops no)",
        "\t)",
        '\t(paper "A4")',
        "\t(layers",
        '\t\t(0 "F.Cu" signal)',
        '\t\t(2 "B.Cu" signal)',
        '\t\t(13 "F.Paste" user)',
        '\t\t(15 "B.Paste" user)',
        '\t\t(5 "F.SilkS" user "F.Silkscreen")',
        '\t\t(7 "B.SilkS" user "B.Silkscreen")',
        '\t\t(1 "F.Mask" user)',
        '\t\t(3 "B.Mask" user)',
        '\t\t(25 "Edge.Cuts" user)',
        '\t\t(31 "F.CrtYd" user "F.Courtyard")',
        '\t\t(29 "B.CrtYd" user "B.Courtyard")',
        '\t\t(35 "F.Fab" user "F.Outlines")',
        '\t\t(33 "B.Fab" user "B.Outlines")',
        "\t)",
        "\t(setup",
        "\t\t(stackup",
        '\t\t\t(layer "F.SilkS" (type "Top Silk Screen"))',
        '\t\t\t(layer "F.Paste" (type "Top Solder Paste"))',
        '\t\t\t(layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))',
        '\t\t\t(layer "F.Cu" (type "copper") (thickness 0.035))',
        '\t\t\t(layer "dielectric 1" (type "core") (thickness 1.51) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))',
        '\t\t\t(layer "B.Cu" (type "copper") (thickness 0.035))',
        '\t\t\t(layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))',
        '\t\t\t(layer "B.Paste" (type "Bottom Solder Paste"))',
        '\t\t\t(layer "B.SilkS" (type "Bottom Silk Screen"))',
        '\t\t\t(copper_finish "HAL lead-free")',
        "\t\t\t(dielectric_constraints no)",
        "\t\t)",
        "\t\t(pad_to_mask_clearance 0)",
        "\t\t(allow_soldermask_bridges_in_footprints no)",
        "\t)",
        *net_lines,
        outline,
        *fp_blocks,
        *gnd_via_blocks,
        gnd_zone,
        ")",
    ]
    return "\n".join(sections) + "\n"


def render_authoritative_pps_c99(pps_sol: Dict[str, Any]) -> str:
    """Render C99 PPS initialization using real Microchip DFP v1.6.273 registers & _RPOUT_* codes."""
    dspic_dev.validate_pps_solution(
        pps_sol["assignments"], locked_board_pins=LOCKED_MCU_PIN_SET, raise_on_error=True
    )

    rpor_writes: List[str] = []
    rpinr_writes: List[str] = []
    ansela_clear_bits: List[str] = []
    anselb_clear_bits: List[str] = []
    trisa_out_clear: List[str] = []
    trisb_out_clear: List[str] = []
    trisc_out_clear: List[str] = []
    trisd_out_clear: List[str] = []

    for a in sorted(pps_sol["assignments"], key=lambda x: (x["direction"], x["sig_id"])):
        pn = int(a["pkg_pin"])
        dp = dspic_dev.PIN_BY_NUMBER[pn]
        assert dp.port is not None and dp.rp_num is not None
        bit_idx = int(dp.port[2:])
        if dp.port_group == "A":
            ansela_clear_bits.append(f"(1u << {bit_idx}u)")
        elif dp.port_group == "B":
            anselb_clear_bits.append(f"(1u << {bit_idx}u)")

        if a["direction"] == "OUT":
            rpor_reg = dp.rpor_reg
            rpor_bf = dp.rpor_bitfield
            rpout_macro = f"_RPOUT_{a['rpout_func']}"
            fcode = dspic_dev.RPOUT_FUNCTION_CODES[a["rpout_func"]]
            rpor_writes.append(
                f"    {rpor_reg}bits.{rpor_bf} = {rpout_macro}; "
                f"/* {a['sig_id']} -> pin {pn} ({dp.port}/RP{dp.rp_num}), code={fcode} */"
            )
            if dp.port_group == "A":
                trisa_out_clear.append(f"(1u << {bit_idx}u)")
            elif dp.port_group == "B":
                trisb_out_clear.append(f"(1u << {bit_idx}u)")
            elif dp.port_group == "C":
                trisc_out_clear.append(f"(1u << {bit_idx}u)")
            elif dp.port_group == "D":
                trisd_out_clear.append(f"(1u << {bit_idx}u)")
        else:
            rpinr_field = str(a["rpinr_field"])
            rpinr_reg = dspic_dev.RPINR_INPUT_REGISTERS[rpinr_field]["reg"]
            rpinr_writes.append(
                f"    {rpinr_reg}bits.{rpinr_field} = {dp.rp_num}u; "
                f"/* {a['sig_id']} <- pin {pn} ({dp.port}/RP{dp.rp_num}) */"
            )

    ansel_lines: List[str] = []
    if ansela_clear_bits:
        ansel_lines.append(f"    ANSELA &= ~({' | '.join(sorted(set(ansela_clear_bits)))});")
    if anselb_clear_bits:
        ansel_lines.append(f"    ANSELB &= ~({' | '.join(sorted(set(anselb_clear_bits)))});")

    tris_lines: List[str] = [
        "    TRISA = 0x0FFFu;",
        "    TRISB = 0x0FFFu;",
        "    TRISC = 0x0FFFu;",
        "    TRISD = 0x01FFu;",
    ]
    if trisa_out_clear:
        tris_lines.append(f"    TRISA &= ~({' | '.join(sorted(set(trisa_out_clear)))});")
    if trisb_out_clear:
        tris_lines.append(f"    TRISB &= ~({' | '.join(sorted(set(trisb_out_clear)))});")
    if trisc_out_clear:
        tris_lines.append(f"    TRISC &= ~({' | '.join(sorted(set(trisc_out_clear)))});")
    if trisd_out_clear:
        tris_lines.append(f"    TRISD &= ~({' | '.join(sorted(set(trisd_out_clear)))});")

    return (
        f"/* Auto-generated authoritative PPS configuration for dsPIC33AK512MPS506 (64-pin QFN64)\n"
        f" * Model revision : {MODEL_REVISION}\n"
        f" * DFP version    : dsPIC33AK-MP_DFP {dspic_dev.DFP_VERSION}\n"
        f" * Datasheet ref  : {dspic_dev.DATASHEET_REFERENCE['document']} {dspic_dev.DATASHEET_REFERENCE['table']}\n"
        f" */\n"
        "#include <xc.h>\n"
        "#include <stdint.h>\n\n"
        "void p12_apply_pps_config(void) {\n"
        "    /* Configure assigned analog-capable PPS pins as digital I/O */\n"
        + "\n".join(ansel_lines)
        + "\n\n"
        "    /* Output PPS mappings (real DFP RPORx bits + _RPOUT_* codes) */\n"
        + "\n".join(rpor_writes)
        + "\n\n"
        "    /* Input PPS mappings (real DFP RPINRx bits) */\n"
        + "\n".join(rpinr_writes)
        + "\n}\n\n"
        "int main(void) {\n"
        + "\n".join(tris_lines)
        + "\n"
        "    p12_apply_pps_config();\n"
        "    return 0;\n"
        "}\n"
    )


def build_pps_mapping_json(state: CarrierDesignState) -> Dict[str, Any]:
    """Build structured PPS mapping JSON tying physical pins, SCH/PCB nets, and DFP registers."""
    return {
        "schema_version": 2,
        "model_revision": MODEL_REVISION,
        "arm_id": state.arm_id,
        "device": dspic_dev.get_device_provenance(),
        "locked_non_pps_pins": {
            str(k): {
                "pin_name": v[0],
                "net": v[1],
                "category": v[2],
                "dfp_pad_name": dspic_dev.PIN_BY_NUMBER[k].pad_name,
                "dfp_primary_name": dspic_dev.PIN_BY_NUMBER[k].primary_name,
                "dfp_pin_class": dspic_dev.PIN_BY_NUMBER[k].pin_class,
            }
            for k, v in sorted(LOCKED_MCU_PINS.items())
        },
        "pps_assignments": list(state.pps_solution["assignments"]),
    }



def build_carrier_bom(state: CarrierDesignState) -> Dict[str, Any]:
    """Build deterministic BOM with real MPNs and DS70005591D electrical ratings."""
    items: List[Dict[str, Any]] = []
    for ref in sorted(state.components.keys()):
        comp = state.components[ref]
        cat = CARRIER_BOM_CATALOG.get(ref, {})
        entry: Dict[str, Any] = {
            "ref": ref,
            "value": comp.value,
            "footprint": comp.footprint,
            "mpn": cat.get("mpn", "UNSPECIFIED"),
            "manufacturer": cat.get("manufacturer", "UNSPECIFIED"),
            "description": cat.get("description", ""),
            "ds_ref": cat.get("ds_ref", ""),
            "temp_range_c": cat.get("temp_range_c", ""),
        }
        for k in ("inductance_uh", "isat_ma", "dcr_max_ohm", "dcr_typ_ohm", "capacitance_uf", "voltage_rating_v", "dielectric", "dc_bias_eff_uf", "dc_bias_v"):
            if k in cat:
                entry[k] = cat[k]
        items.append(entry)
    return {
        "schema_version": "carrier_bom.v1",
        "arm_id": state.arm_id,
        "device": "DSPIC33AK512MPS506-I/M7",
        "datasheet": "DS70005591D",
        "component_count": len(items),
        "items": items,
    }


def emit_design_artifacts_atomic(
    state: CarrierDesignState,
    out_dir: pathlib.Path,
) -> Dict[str, pathlib.Path]:
    """Atomically emit matching `.kicad_sch`, `.kicad_pcb`, `.kicad_pro`, C99 PPS file, and mapping JSON."""
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = f"dspic33ak_carrier_{state.arm_id}_unrouted"
    sch_path = out_dir / f"{stem}.kicad_sch"
    pcb_path = out_dir / f"{stem}.kicad_pcb"
    pro_path = out_dir / f"{stem}.kicad_pro"
    c_path = out_dir / f"pps_config_{state.arm_id}.c"
    mapping_path = out_dir / f"pps_mapping_{state.arm_id}.json"
    bom_json_path = out_dir / f"bom_{state.arm_id}.json"
    bom_csv_path = out_dir / f"bom_{state.arm_id}.csv"

    sch_txt, sch_uuids = build_carrier_kicad_sch_and_uuids(state)
    pcb_txt = build_carrier_kicad_pcb(state, sch_uuids)
    pro_txt = build_carrier_kicad_pro(pro_path.name)
    c_txt = render_authoritative_pps_c99(state.pps_solution)
    mapping_doc = build_pps_mapping_json(state)
    bom_doc = build_carrier_bom(state)

    csv_lines = ["Ref,Value,Footprint,MPN,Manufacturer,TempRangeC,DSRef,Description"]
    for it in bom_doc["items"]:
        desc = str(it.get("description", "")).replace('"', '""')
        ds_r = str(it.get("ds_ref", "")).replace('"', '""')
        csv_lines.append(
            f'{it["ref"]},{it["value"]},{it["footprint"]},{it["mpn"]},{it["manufacturer"]},{it["temp_range_c"]},"{ds_r}","{desc}"'
        )
    bom_csv_txt = "\n".join(csv_lines) + "\n"

    _atomic_write_text(sch_path, sch_txt)
    _atomic_write_text(pcb_path, pcb_txt)
    _atomic_write_text(pro_path, pro_txt)
    _atomic_write_text(c_path, c_txt)
    _atomic_write_json(mapping_path, mapping_doc)
    _atomic_write_json(bom_json_path, bom_doc)
    _atomic_write_text(bom_csv_path, bom_csv_txt)

    return {
        "sch": sch_path,
        "pcb": pcb_path,
        "pro": pro_path,
        "c": c_path,
        "mapping_json": mapping_path,
        "bom_json": bom_json_path,
        "bom_csv": bom_csv_path,
    }


# =============================================================================
# 100% SCH <-> PCB <-> Generated C <-> Mapping JSON Parity & XC-DSC Compile/Link
# =============================================================================


def verify_sch_pcb_parity(
    sch_path: pathlib.Path,
    pcb_path: pathlib.Path,
    pro_path: pathlib.Path,
    pps_solution: Dict[str, Any],
    *,
    c_path: Optional[pathlib.Path] = None,
    mapping_json_path: Optional[pathlib.Path] = None,
) -> Dict[str, Any]:
    """Verify 100% SCH <-> PCB <-> generated C <-> mapping JSON parity & authoritative pin legality."""
    # 0. Authoritative 64-pin PPS legality check
    legality_ok, legality_errors = dspic_dev.validate_pps_solution(
        pps_solution.get("assignments", []),
        locked_board_pins=LOCKED_MCU_PIN_SET,
        raise_on_error=False,
    )

    kh = _load_kicad_happy_verifiers()
    sch_data = kh["analyze_schematic"](str(sch_path))
    pcb_data = kh["analyze_pcb"](str(pcb_path))
    cv_report = kh["cross_verify"](sch_data, pcb_data)

    comp_match = cv_report.get("component_matching", {})
    orphans = comp_match.get("orphans", [])
    missing = comp_match.get("missing", [])
    val_mismatches = comp_match.get("value_mismatches", [])
    ref_mismatches = comp_match.get("reference_mismatches", [])

    sch_pin_net: Dict[Tuple[str, str], str] = {}
    for net_name, net_info in sch_data.get("nets", {}).items():
        pins_in_net = [
            pe
            for pe in net_info.get("pins", [])
            if str(pe.get("component", "")) and not str(pe.get("component", "")).startswith("#")
        ]
        if str(net_name).startswith("__unnamed_") and len(pins_in_net) <= 1:
            continue
        for pin_entry in pins_in_net:
            ref = str(pin_entry.get("component", ""))
            pnum = str(pin_entry.get("pin_number", ""))
            sch_pin_net[(ref, pnum)] = str(net_name)

    board = load_kicad_board(pcb_path.stem, str(pcb_path), str(pro_path))
    pcb_pin_net: Dict[Tuple[str, str], str] = {}
    for pad in board.pads:
        if pad.net_name:
            pcb_pin_net[(str(pad.ref), str(pad.pad_num))] = str(pad.net_name)

    all_keys = sorted(set(sch_pin_net.keys()) | set(pcb_pin_net.keys()))
    mismatches: List[Dict[str, Any]] = []
    for k in all_keys:
        s_net = sch_pin_net.get(k, "")
        p_net = pcb_pin_net.get(k, "")
        if s_net != p_net:
            mismatches.append({"ref": k[0], "pin": k[1], "sch_net": s_net, "pcb_net": p_net})

    locked_mismatches: List[Dict[str, Any]] = []
    for pnum, (_pname, expected_net, _cat) in LOCKED_MCU_PINS.items():
        s_net = sch_pin_net.get(("U1", str(pnum)), "")
        p_net = pcb_pin_net.get(("U1", str(pnum)), "")
        if s_net != expected_net or p_net != expected_net:
            locked_mismatches.append(
                {
                    "pin": pnum,
                    "expected": expected_net,
                    "sch_net": s_net,
                    "pcb_net": p_net,
                }
            )

    pps_mismatches: List[Dict[str, Any]] = []
    for a in pps_solution.get("assignments", []):
        pnum_s = str(a["pkg_pin"])
        sig_id = str(a["sig_id"])
        s_net = sch_pin_net.get(("U1", pnum_s), "")
        p_net = pcb_pin_net.get(("U1", pnum_s), "")
        if s_net != sig_id or p_net != sig_id:
            pps_mismatches.append(
                {
                    "sig_id": sig_id,
                    "pkg_pin": pnum_s,
                    "sch_net": s_net,
                    "pcb_net": p_net,
                }
            )

    # Check generated C register/pin consistency if c_path provided
    c_mismatches: List[str] = []
    if c_path is not None:
        c_src = pathlib.Path(c_path).read_text(encoding="utf-8")
        for a in pps_solution.get("assignments", []):
            dp = dspic_dev.PIN_BY_NUMBER[int(a["pkg_pin"])]
            if a["direction"] == "OUT":
                expected_stmt = f"{dp.rpor_reg}bits.{dp.rpor_bitfield} = _RPOUT_{a['rpout_func']};"
                if expected_stmt not in c_src:
                    c_mismatches.append(f"Missing expected C OUT write for {a['sig_id']}: {expected_stmt}")
            else:
                rreg = dspic_dev.RPINR_INPUT_REGISTERS[a["rpinr_field"]]["reg"]
                expected_stmt = f"{rreg}bits.{a['rpinr_field']} = {dp.rp_num}u;"
                if expected_stmt not in c_src:
                    c_mismatches.append(f"Missing expected C IN write for {a['sig_id']}: {expected_stmt}")

    # Check mapping JSON consistency if provided
    mapping_mismatches: List[str] = []
    if mapping_json_path is not None:
        mdoc = json.loads(pathlib.Path(mapping_json_path).read_text(encoding="utf-8"))
        if mdoc.get("model_revision") != MODEL_REVISION:
            mapping_mismatches.append(
                f"mapping_json model_revision={mdoc.get('model_revision')!r} != {MODEL_REVISION!r}"
            )
        m_assign = {(x["sig_id"], int(x["pkg_pin"]), int(x["rp_num"])) for x in mdoc.get("pps_assignments", [])}
        s_assign = {(x["sig_id"], int(x["pkg_pin"]), int(x["rp_num"])) for x in pps_solution.get("assignments", [])}
        if m_assign != s_assign:
            mapping_mismatches.append(f"mapping_json assignments differ from pps_solution: {m_assign ^ s_assign}")

    matched_pins = len(all_keys) - len(mismatches)
    parity_pct = round(100.0 * matched_pins / max(1, len(all_keys)), 3)
    passed = (
        legality_ok
        and len(orphans) == 0
        and len(missing) == 0
        and len(val_mismatches) == 0
        and len(ref_mismatches) == 0
        and len(mismatches) == 0
        and len(locked_mismatches) == 0
        and len(pps_mismatches) == 0
        and len(c_mismatches) == 0
        and len(mapping_mismatches) == 0
    )
    return {
        "passed": passed,
        "model_revision": MODEL_REVISION,
        "authoritative_legality_ok": legality_ok,
        "authoritative_legality_errors": legality_errors,
        "parity_pct": parity_pct,
        "total_connected_pins": len(all_keys),
        "matched_pins": matched_pins,
        "pin_mismatches": mismatches,
        "locked_pin_mismatches": locked_mismatches,
        "pps_pin_mismatches": pps_mismatches,
        "c_consistency_mismatches": c_mismatches,
        "mapping_json_mismatches": mapping_mismatches,
        "cross_verify_component_matching": {
            "orphans": len(orphans),
            "missing": len(missing),
            "value_mismatches": len(val_mismatches),
            "reference_mismatches": len(ref_mismatches),
        },
        "sch_sha256": sha256_file(sch_path),
        "pcb_sha256": sha256_file(pcb_path),
        "c_sha256": sha256_file(c_path) if c_path is not None and c_path.is_file() else None,
        "mapping_json_sha256": (
            sha256_file(mapping_json_path) if mapping_json_path is not None and mapping_json_path.is_file() else None
        ),
    }


def _find_xc_dsc_toolchain(
    xc_dsc_gcc_override: Optional[str] = None,
    dfp_xc16_override: Optional[str] = None,
) -> Tuple[Optional[pathlib.Path], Optional[pathlib.Path]]:
    """Locate `xc-dsc-gcc` binary and `dsPIC33AK-MP_DFP/xc16` directory if installed."""
    gcc_path: Optional[pathlib.Path] = None
    if xc_dsc_gcc_override is not None:
        cand = pathlib.Path(xc_dsc_gcc_override)
        if cand.is_file():
            gcc_path = cand
    else:
        which_res = shutil.which("xc-dsc-gcc")
        if which_res:
            gcc_path = pathlib.Path(which_res)
        else:
            for cstr in DEFAULT_XC_DSC_GCC_CANDIDATES:
                if pathlib.Path(cstr).is_file():
                    gcc_path = pathlib.Path(cstr)
                    break

    dfp_path: Optional[pathlib.Path] = None
    if dfp_xc16_override is not None:
        cand_d = pathlib.Path(dfp_xc16_override)
        if cand_d.is_dir():
            dfp_path = cand_d
    else:
        for dstr in DEFAULT_DFP_XC16_CANDIDATES:
            if pathlib.Path(dstr).is_dir():
                dfp_path = pathlib.Path(dstr)
                break
    return gcc_path, dfp_path


def _check_host_c99_syntax(c_path: pathlib.Path) -> Dict[str, Any]:
    """Run host `gcc -std=c99 -fsyntax-only` against a DFP-matching SFR bitfield stub."""
    host_gcc = shutil.which("gcc") or shutil.which("clang")
    if not host_gcc:
        return {"status": "SKIPPED_NO_HOST_CC", "passed": True, "stderr": ""}
    with tempfile.TemporaryDirectory(prefix="p12_c99_stub_") as td:
        stub_xc = pathlib.Path(td) / "xc.h"
        lines: List[str] = ["#include <stdint.h>"]
        # Emit real RPORx bitfield structs for all 45 64-pin RP pins
        rpor_grouped: Dict[str, List[str]] = {}
        for rp, info in sorted(dspic_dev.RPOR_MAP_BY_RP.items()):
            rpor_grouped.setdefault(info["reg"], []).append(info["bitfield"])
        for reg, bfs in sorted(rpor_grouped.items()):
            fields = " ".join(f"uint32_t {bf}:7;" for bf in bfs)
            lines.append(f"extern volatile struct {{ {fields} }} {reg}bits;")
        # Emit real RPINRx bitfield structs
        rpinr_grouped: Dict[str, List[str]] = {}
        for bf, info in sorted(dspic_dev.RPINR_INPUT_REGISTERS.items()):
            rpinr_grouped.setdefault(info["reg"], []).append(bf)
        for reg, bfs in sorted(rpinr_grouped.items()):
            fields = " ".join(f"uint32_t {bf}:8;" for bf in bfs)
            lines.append(f"extern volatile struct {{ {fields} }} {reg}bits;")
        # Emit real _RPOUT_* macros
        for fname, fcode in sorted(dspic_dev.RPOUT_FUNCTION_CODES.items()):
            lines.append(f"#define _RPOUT_{fname} {fcode}u")
        lines.extend(
            [
                "extern volatile uint32_t ANSELA;",
                "extern volatile uint32_t ANSELB;",
                "extern volatile uint32_t TRISA;",
                "extern volatile uint32_t TRISB;",
                "extern volatile uint32_t TRISC;",
                "extern volatile uint32_t TRISD;",
            ]
        )
        stub_xc.write_text("\n".join(lines) + "\n", encoding="utf-8")
        proc = subprocess.run(
            [host_gcc, "-std=c99", "-Wall", "-Wextra", "-fsyntax-only", f"-I{td}", str(c_path)],
            capture_output=True,
            text=True,
            check=False,
        )
        return {
            "status": "PASS" if proc.returncode == 0 else "FAIL",
            "passed": proc.returncode == 0,
            "compiler": host_gcc,
            "returncode": proc.returncode,
            "stderr": proc.stderr.strip(),
        }


def compile_pps_c99(
    c_path: pathlib.Path,
    *,
    out_dir: Optional[pathlib.Path] = None,
    xc_dsc_gcc_override: Optional[str] = None,
    dfp_xc16_override: Optional[str] = None,
) -> Dict[str, Any]:
    """Verify C99 syntax and compile/link with `xc-dsc-gcc` + `dsPIC33AK-MP_DFP`.

    Persists real `.elf` and `.map` outputs alongside the C file (or in `out_dir`)
    and records full provenance, command, stdout/stderr, and SHA-256 digests.
    Reports `BLOCKED_NO_TOOLCHAIN` honestly whenever `xc-dsc-gcc` or DFP is absent.
    """
    c_p = pathlib.Path(c_path).resolve()
    c_sha = sha256_file(c_p)
    c_src = c_p.read_text(encoding="utf-8")
    has_rpor = "RPOR" in c_src
    has_rpinr = "RPINR" in c_src
    host_c99 = _check_host_c99_syntax(c_p)

    gcc_path, dfp_path = _find_xc_dsc_toolchain(
        xc_dsc_gcc_override=xc_dsc_gcc_override,
        dfp_xc16_override=dfp_xc16_override,
    )
    gld_path = (
        dfp_path / "support" / "dsPIC33A" / "gld" / "p33AK512MPS506.gld"
        if dfp_path is not None
        else None
    )

    if gcc_path is None or dfp_path is None or gld_path is None or not gld_path.is_file():
        return {
            "status": "BLOCKED_NO_TOOLCHAIN",
            "model_revision": MODEL_REVISION,
            "target": "dsPIC33AK512MPS506",
            "c_source": str(c_p.name),
            "c_sha256": c_sha,
            "has_rpor_writes": has_rpor,
            "has_rpinr_writes": has_rpinr,
            "c99_syntax_check": host_c99,
            "compiler": str(gcc_path) if gcc_path else None,
            "dfp": str(dfp_path) if dfp_path else None,
            "dfp_version": dspic_dev.DFP_VERSION,
            "returncode": None,
            "unresolved_symbols": None,
            "elf_path": None,
            "elf_sha256": None,
            "elf_bytes": 0,
            "map_path": None,
            "map_sha256": None,
            "map_bytes": 0,
            "reason": "xc-dsc-gcc or dsPIC33AK-MP_DFP not installed on host",
        }

    dest_dir = pathlib.Path(out_dir).resolve() if out_dir is not None else c_p.parent
    dest_dir.mkdir(parents=True, exist_ok=True)
    elf_path = dest_dir / (c_p.stem + ".elf")
    map_path = dest_dir / (c_p.stem + ".map")

    cmd = [
        str(gcc_path),
        "-mcpu=33AK512MPS506",
        f"-mdfp={dfp_path}",
        "-std=c99",
        "-O2",
        "-Wall",
        "-Wextra",
        f"-Wl,--script={gld_path}",
        f"-Wl,--Map={map_path}",
        str(c_p),
        "-o",
        str(elf_path),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    elf_exists = elf_path.is_file() and elf_path.stat().st_size > 0
    map_exists = map_path.is_file() and map_path.stat().st_size > 0
    unresolved = 0 if (proc.returncode == 0 and elf_exists) else -1

    ver_proc = subprocess.run([str(gcc_path), "--version"], capture_output=True, text=True, check=False)
    compiler_ver = ver_proc.stdout.splitlines()[0].strip() if ver_proc.stdout else ""

    return {
        "status": "PASS" if (proc.returncode == 0 and elf_exists and map_exists) else "FAIL",
        "model_revision": MODEL_REVISION,
        "target": "dsPIC33AK512MPS506",
        "c_source": str(c_p.name),
        "c_sha256": c_sha,
        "has_rpor_writes": has_rpor,
        "has_rpinr_writes": has_rpinr,
        "c99_syntax_check": host_c99,
        "compiler": str(gcc_path),
        "compiler_version": compiler_ver,
        "dfp": "dsPIC33AK-MP_DFP",
        "dfp_version": dspic_dev.DFP_VERSION,
        "command": cmd,
        "returncode": proc.returncode,
        "unresolved_symbols": unresolved,
        "elf_path": str(elf_path) if elf_exists else None,
        "elf_sha256": sha256_file(elf_path) if elf_exists else None,
        "elf_bytes": elf_path.stat().st_size if elf_exists else 0,
        "map_path": str(map_path) if map_exists else None,
        "map_sha256": sha256_file(map_path) if map_exists else None,
        "map_bytes": map_path.stat().st_size if map_exists else 0,
        "stdout": proc.stdout.strip(),
        "stderr": proc.stderr.strip(),
    }


# =============================================================================
# Post-Route Net Electrical Audit (SPI1_SCK, Decoupling, Crystal)
# =============================================================================


def compute_routed_net_metrics(
    segs: Sequence[Any],
    vias: Sequence[Any],
) -> Dict[str, Any]:
    """Compute post-route wirelength & via counts for electrically sensitive nets."""
    def _net_stats(net_name: str) -> Dict[str, Any]:
        wl = sum(
            math.hypot(s.x1 - s.x0, s.y1 - s.y0)
            for s in segs
            if s.net_name == net_name
        )
        vc = sum(1 for v in vias if v.net_name == net_name)
        layers = sorted({s.layer for s in segs if s.net_name == net_name})
        return {"wirelength_mm": round(wl, 3), "via_count": vc, "layers": layers}

    pps_nets = (
        "QEI1_A", "QEI1_B", "PWM_FLT1", "PWM_SYNCO",
        "SPI1_SCK", "SPI1_SDO", "SPI1_SDI", "UART1_TX", "UART1_RX",
        "CAN1_TX", "CAN1_RX",
    )
    pps_wl = sum(
        math.hypot(s.x1 - s.x0, s.y1 - s.y0)
        for s in segs
        if s.net_name in pps_nets
    )
    pps_vias = sum(1 for v in vias if v.net_name in pps_nets)
    return {
        "pps_total_wirelength_mm": round(pps_wl, 3),
        "pps_total_vias": pps_vias,
        "SPI1_SCK": _net_stats("SPI1_SCK"),
        "OSCI": _net_stats("OSCI"),
        "OSCO": _net_stats("OSCO"),
        "AN0_ISENSE": _net_stats("AN0_ISENSE"),
        "AN1_VSENSE": _net_stats("AN1_VSENSE"),
        "VDDCORE": _net_stats("VDDCORE"),
    }


# =============================================================================
# Full A-E Co-Design Ablation Runner (Authoritative r2 Revision)
# =============================================================================


def _write_routed_kicad_pcb_atomic(
    board: Any,
    segments: Sequence[Any],
    vias: Sequence[Any],
    out_path: pathlib.Path,
    tag_prefix: str,
) -> pathlib.Path:
    """Atomically write routed segments/vias with deterministic UUIDs (KiCad 9/10 S-expr)."""
    idx = board.raw_text.rfind(")")
    assert idx > 0
    prefix = board.raw_text[:idx].rstrip()
    additions: List[str] = []
    for i, seg in enumerate(segments):
        if math.hypot(seg.x1 - seg.x0, seg.y1 - seg.y0) < 1e-5:
            continue
        uid = _det_uuid(f"{tag_prefix}.seg.{i}")
        if board.named_nets_format:
            net_tok = f'(net "{seg.net_name}")'
        else:
            nid = board.net_name_to_id.get(seg.net_name, 0)
            net_tok = f"(net {nid})"
        additions.append(
            f'\t(segment (start {seg.x0:.4f} {seg.y0:.4f}) (end {seg.x1:.4f} {seg.y1:.4f}) '
            f'(width {seg.width:.4f}) (layer "{seg.layer}") {net_tok} (uuid "{uid}"))'
        )
    for i, via in enumerate(vias):
        uid = _det_uuid(f"{tag_prefix}.via.{i}")
        if board.named_nets_format:
            net_tok = f'(net "{via.net_name}")'
        else:
            nid = board.net_name_to_id.get(via.net_name, 0)
            net_tok = f"(net {nid})"
        additions.append(
            f'\t(via (at {via.x:.4f} {via.y:.4f}) (size {via.size:.4f}) (drill {via.drill:.4f}) '
            f'(layers "{via.layers[0]}" "{via.layers[1]}") {net_tok} (uuid "{uid}"))'
        )
    content = prefix + "\n" + "\n".join(additions) + "\n)\n"
    _atomic_write_text(out_path, content)
    return out_path


def run_single_arm_seed(
    state: CarrierDesignState,
    arm_spec: Dict[str, Any],
    artifacts: Dict[str, pathlib.Path],
    seed: int,
    *,
    wall_budget_s: float = DEFAULT_WALL_BUDGET_S,
    cpsat_time_limit_s: float = 10.0,
) -> Dict[str, Any]:
    """Route one (arm, seed) with Phase 10 router and record raw evidence."""
    arm_id = arm_spec["arm_id"]
    routing_mode = arm_spec["routing_mode"]
    unrouted_pcb = artifacts["pcb"]
    unrouted_pro = artifacts["pro"]
    arm_dir = unrouted_pcb.parent

    board_id = f"dspic33ak_carrier_{arm_id}"
    routed_pcb = arm_dir / f"routed_{board_id}_s{seed}.kicad_pcb"
    routed_pro = routed_pcb.with_suffix(".kicad_pro")

    base_cid = canonical_board_id(unrouted_pcb.name)
    out_cid = canonical_board_id(routed_pcb.name)
    if base_cid != out_cid:
        raise ValueError(
            f"canonical_board_id mismatch: unrouted={base_cid!r} vs routed={out_cid!r}"
        )

    input_pcb_sha = sha256_file(unrouted_pcb)
    board = load_kicad_board(board_id, str(unrouted_pcb), str(unrouted_pro))
    p10_cfg = P10Config(
        enable_thermal_guard=True,
        enable_pad_raster_cache=True,
        enable_spatial_index=True,
        enable_astar_noalloc=True,
        enable_cpsat_prune=True,
    )

    t0 = time.perf_counter()
    segs, vias, meta = route_board_p10(
        board,
        mode=routing_mode,
        seed=seed,
        config=p10_cfg,
        accel_mode="fast",
        enable_ripup_reroute=True,
        wall_budget_s=wall_budget_s,
        cpsat_time_limit_s=cpsat_time_limit_s,
    )
    route_s = time.perf_counter() - t0

    _write_routed_kicad_pcb_atomic(
        board, segs, vias, routed_pcb, tag_prefix=f"{board_id}.s{seed}"
    )
    _atomic_write_text(routed_pro, unrouted_pro.read_text(encoding="utf-8"))

    t_drc0 = time.perf_counter()
    drc_res = run_independent_drc_p10(
        str(routed_pcb), str(routed_pro), board_id, check_thermal=True
    )
    drc_s = time.perf_counter() - t_drc0
    total_s = route_s + drc_s

    assert sha256_file(unrouted_pcb) == input_pcb_sha, "Unrouted PCB mutated during routing"

    net_metrics = compute_routed_net_metrics(segs, vias)
    routed_conn = int(drc_res["routed_connections"])
    total_conn = int(drc_res["total_connections"])
    comp_pct = round(100.0 * routed_conn / max(1, total_conn), 2)
    py_drc = int(drc_res["independent_python_drc_violations"])
    py_th = int(drc_res["py_starved_thermal"])

    def _rel_or_str(p: pathlib.Path) -> str:
        try:
            return str(p.resolve().relative_to(LAB_ROOT.resolve()))
        except ValueError:
            return str(p.resolve())

    return {
        "model_revision": MODEL_REVISION,
        "arm_id": arm_id,
        "label": arm_spec["label"],
        "group": arm_spec["group"],
        "seed": seed,
        "routing_mode": routing_mode,
        "board_id": board_id,
        "canonical_board_id": out_cid,
        "unrouted_pcb": _rel_or_str(unrouted_pcb),
        "routed_pcb": _rel_or_str(routed_pcb),
        "routed_pro": _rel_or_str(routed_pro),
        "input_pcb_sha256": input_pcb_sha,
        "routed_pcb_sha256": sha256_file(routed_pcb),
        "routed_connections": routed_conn,
        "total_connections": total_conn,
        "completion_pct": comp_pct,
        "unrouted_nets": list(drc_res.get("unrouted_nets", [])),
        "py_drc_violations": py_drc,
        "py_starved_thermal": py_th,
        "vm_internal_clean": (routed_conn == total_conn and py_drc == 0 and py_th == 0),
        "wirelength_mm": round(float(drc_res["total_wirelength_mm"]), 3),
        "via_count": int(drc_res["via_count"]),
        "segment_count": len(segs),
        "route_s": round(route_s, 4),
        "py_drc_s": round(drc_s, 4),
        "total_s": round(total_s, 4),
        "within_wall_budget": total_s <= wall_budget_s,
        "selected_attempt": meta.get("selected_attempt", routing_mode),
        "fallback_triggered": bool(meta.get("fallback_triggered", False)),
        "fallback_cost_s": float(meta.get("fallback_cost_s", 0.0)),
        "attempts": meta.get("attempts", []),
        "timing_ms": dict(meta.get("timing_ms", {})),
        "routed_net_metrics": net_metrics,
        "official_kicad10_drc": "PENDING_OFFICIAL_KICAD10_DRC",
    }


def _aggregate_arm_runs(runs: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    wls = [float(r["wirelength_mm"]) for r in runs]
    vias = [int(r["via_count"]) for r in runs]
    pps_wls = [float(r["routed_net_metrics"]["pps_total_wirelength_mm"]) for r in runs]
    pps_vias = [int(r["routed_net_metrics"]["pps_total_vias"]) for r in runs]
    sck_wls = [float(r["routed_net_metrics"]["SPI1_SCK"]["wirelength_mm"]) for r in runs]
    sck_vias = [int(r["routed_net_metrics"]["SPI1_SCK"]["via_count"]) for r in runs]
    times = [float(r["total_s"]) for r in runs]
    comps = [float(r["completion_pct"]) for r in runs]
    clean_cnt = sum(1 for r in runs if r["vm_internal_clean"])
    return {
        "n_seeds": len(runs),
        "vm_internal_clean_count": clean_cnt,
        "median_completion_pct": round(statistics.median(comps), 2),
        "min_completion_pct": round(min(comps), 2),
        "median_wirelength_mm": round(statistics.median(wls), 3),
        "mean_wirelength_mm": round(statistics.mean(wls), 3),
        "median_via_count": round(statistics.median(vias), 2),
        "mean_via_count": round(statistics.mean(vias), 2),
        "median_pps_wirelength_mm": round(statistics.median(pps_wls), 3),
        "median_pps_vias": round(statistics.median(pps_vias), 2),
        "median_spi_sck_wl_mm": round(statistics.median(sck_wls), 3),
        "median_spi_sck_vias": round(statistics.median(sck_vias), 2),
        "median_total_s": round(statistics.median(times), 4),
        "max_total_s": round(max(times), 4),
        "total_py_drc_violations": sum(int(r["py_drc_violations"]) for r in runs),
        "total_py_starved_thermal": sum(int(r["py_starved_thermal"]) for r in runs),
        "fallback_triggers": sum(1 for r in runs if r["fallback_triggered"]),
    }


def _pct_reduction(baseline: float, value: float) -> float:
    if baseline <= 1e-9:
        return 0.0
    return round(100.0 * (baseline - value) / baseline, 2)


def run_p12_ablation(
    *,
    seeds: Sequence[int] = DEFAULT_SEEDS,
    out_json: pathlib.Path = DEFAULT_OUT_JSON,
    boards_dir: pathlib.Path = DEFAULT_BOARDS_DIR,
    arms: Optional[Sequence[str]] = None,
    wall_budget_s: float = DEFAULT_WALL_BUDGET_S,
    cpsat_time_limit_s: float = 10.0,
) -> Dict[str, Any]:
    """Execute the full Phase 12 A-E Co-Design ablation on authoritative 64-pin r2 model."""
    t_all0 = time.perf_counter()
    selected_specs = [sp for sp in ARM_SPECS if (arms is None or sp["arm_id"] in arms)]
    if not selected_specs:
        raise ValueError(f"No matching arms selected from {arms}")

    boards_dir.mkdir(parents=True, exist_ok=True)

    nom_state = build_nominal_carrier_state("unsat_probe")
    unsat_check = run_unsat_negative_cases(nom_state)
    n36_diff_ledger = get_n36_diff_ledger()
    dfp_check = dspic_dev.verify_against_live_dfp()
    ind_check = dspic_dev.verify_pin_table_against_independent_expected()

    arm_reports: Dict[str, Dict[str, Any]] = {}
    all_runs: List[Dict[str, Any]] = []

    for sp in selected_specs:
        arm_id = sp["arm_id"]
        t_syn0 = time.perf_counter()
        state = synthesize_arm_design(sp)
        syn_s = time.perf_counter() - t_syn0

        legal, legal_errs = check_placement_legality(state)
        assert legal, f"{arm_id} placement legality failed: {legal_errs}"

        arm_dir = boards_dir / arm_id
        artifacts = emit_design_artifacts_atomic(state, arm_dir)
        parity = verify_sch_pcb_parity(
            artifacts["sch"],
            artifacts["pcb"],
            artifacts["pro"],
            state.pps_solution,
            c_path=artifacts["c"],
            mapping_json_path=artifacts["mapping_json"],
        )
        assert parity["passed"], f"{arm_id} schematic<->PCB<->C parity failed: {parity}"

        c99_check = compile_pps_c99(artifacts["c"], out_dir=arm_dir)
        pps_ratlines = compute_pps_ratline_metrics(state)
        elec_layout = compute_electrical_layout_metrics(state)
        g75_metrics = evaluate_g75_field_metrics(state)

        seed_runs: List[Dict[str, Any]] = []
        for s in seeds:
            rec = run_single_arm_seed(
                state,
                sp,
                artifacts,
                int(s),
                wall_budget_s=wall_budget_s,
                cpsat_time_limit_s=cpsat_time_limit_s,
            )
            seed_runs.append(rec)
            all_runs.append(rec)

        def _rel(p: pathlib.Path) -> str:
            try:
                return str(p.resolve().relative_to(LAB_ROOT.resolve()))
            except ValueError:
                return str(p.resolve())

        arts_out = {k: _rel(v) for k, v in artifacts.items()}
        if c99_check.get("elf_path"):
            arts_out["elf"] = _rel(pathlib.Path(c99_check["elf_path"]))
        if c99_check.get("map_path"):
            arts_out["map"] = _rel(pathlib.Path(c99_check["map_path"]))

        arm_reports[arm_id] = {
            "model_revision": MODEL_REVISION,
            "arm_id": arm_id,
            "label": sp["label"],
            "group": sp["group"],
            "description": sp["description"],
            "placement_mode": sp["placement_mode"],
            "pps_mode": sp["pps_mode"],
            "routing_mode": sp["routing_mode"],
            "electrical_feedback": sp["electrical_feedback"],
            "synthesis_s": round(syn_s, 4),
            "placement_legality": {"passed": legal, "errors": legal_errs},
            "placement_meta": state.placement_meta,
            "u1_center_mm": [state.components["U1"].x, state.components["U1"].y],
            "pps_solution": state.pps_solution,
            "pre_route_metrics": {
                "pps_ratlines": pps_ratlines,
                "electrical_layout": elec_layout,
                "g75_fields": g75_metrics,
            },
            "artifacts": arts_out,
            "schematic_pcb_parity": parity,
            "c99_compile": c99_check,
            "aggregate": _aggregate_arm_runs(seed_runs),
            "runs": seed_runs,
        }

    fixed_placement_section = {k: arm_reports[k] for k in ("arm_a", "arm_b") if k in arm_reports}
    codesign_section = {k: arm_reports[k] for k in ("arm_c", "arm_d", "arm_e") if k in arm_reports}

    comparisons_vs_arm_b: Dict[str, Any] = {}
    if "arm_b" in arm_reports:
        b_agg = arm_reports["arm_b"]["aggregate"]
        b_pre = arm_reports["arm_b"]["pre_route_metrics"]
        for aid in ("arm_a", "arm_c", "arm_d", "arm_e"):
            if aid not in arm_reports:
                continue
            a_agg = arm_reports[aid]["aggregate"]
            a_pre = arm_reports[aid]["pre_route_metrics"]
            wl_red = _pct_reduction(b_agg["median_wirelength_mm"], a_agg["median_wirelength_mm"])
            via_red = _pct_reduction(b_agg["median_via_count"], a_agg["median_via_count"])
            pps_wl_red = _pct_reduction(b_agg["median_pps_wirelength_mm"], a_agg["median_pps_wirelength_mm"])
            pps_via_red = _pct_reduction(b_agg["median_pps_vias"], a_agg["median_pps_vias"])
            comp_delta = round(a_agg["median_completion_pct"] - b_agg["median_completion_pct"], 2)
            vm_gate_met = (
                a_agg["vm_internal_clean_count"] == a_agg["n_seeds"]
                and (comp_delta > 0.0 or via_red >= 15.0 or wl_red >= 15.0)
            )
            comparisons_vs_arm_b[aid] = {
                "model_revision": MODEL_REVISION,
                "group": arm_reports[aid]["group"],
                "completion_delta_pct": comp_delta,
                "wirelength_reduction_pct": wl_red,
                "via_reduction_pct": via_red,
                "pps_wirelength_reduction_pct": pps_wl_red,
                "pps_via_reduction_pct": pps_via_red,
                "ratline_crossings_before": b_pre["pps_ratlines"]["total_pps_crossings"],
                "ratline_crossings_after": a_pre["pps_ratlines"]["total_pps_crossings"],
                "decoupling_max_mm_before": b_pre["electrical_layout"]["decoupling_max_mm"],
                "decoupling_max_mm_after": a_pre["electrical_layout"]["decoupling_max_mm"],
                "crystal_loop_mm_before": b_pre["electrical_layout"]["crystal_loop_proxy_mm"],
                "crystal_loop_mm_after": a_pre["electrical_layout"]["crystal_loop_proxy_mm"],
                "vm_gate_threshold_met": vm_gate_met,
                "official_drc_status": "PENDING_OFFICIAL_KICAD10_DRC",
            }

    all_parity_pass = all(r["schematic_pcb_parity"]["passed"] for r in arm_reports.values())
    all_vm_clean = all(
        r["aggregate"]["vm_internal_clean_count"] == r["aggregate"]["n_seeds"]
        for r in arm_reports.values()
    )
    compile_statuses = {k: r["c99_compile"]["status"] for k, r in arm_reports.items()}

    peak_rss_mb = round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0, 2)
    report: Dict[str, Any] = {
        "schema_version": 2,
        "phase": "phase12_codesign_ablation",
        "model_revision": MODEL_REVISION,
        "prior_r1_fixture_notice": {
            "prior_revision": PRIOR_SYNTHETIC_FIXTURE_REVISION,
            "legacy_artifact": str(LEGACY_R1_OUT_JSON.relative_to(LAB_ROOT)),
            "status": "PRESERVED_AS_SYNTHETIC_GEOMETRY_FIXTURE_ONLY_NOT_REAL_DEVICE",
        },
        "timestamp_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "cwd": str(LAB_ROOT),
        "board_name": "dspic33ak_carrier",
        "target_mcu": dspic_dev.PART_NUMBER,
        "package": "QFN-64_9x9mm_P0.5mm",
        "board_dimensions_mm": [BOARD_X_MAX - BOARD_X_MIN, BOARD_Y_MAX - BOARD_Y_MIN],
        "layers": ["F.Cu", "B.Cu"],
        "seeds": [int(s) for s in seeds],
        "wall_budget_s": wall_budget_s,
        "device_provenance": dspic_dev.get_device_provenance(),
        "device_verification": {
            "independent_ds70005591c_table5_check": ind_check,
            "live_dfp_xml_header_check": dfp_check,
        },
        "n36_diff_ledger": n36_diff_ledger,
        "upstream_provenance": {
            "n36_script": str(N36_SCRIPT_PATH.relative_to(WORKSPACE_ROOT)),
            "n36_git_blob_sha1": git_blob_sha1(N36_SCRIPT_PATH),
            "n36_sha256": sha256_file(N36_SCRIPT_PATH),
            "lab_git_commit": p10_router.git_head_or_none(LAB_ROOT),
            "phase7_ref_commit": p10_router.git_head_or_none(PHASE7_REF_DIR),
            "wave3_ref_commit": p10_router.git_head_or_none(WAVE3_REF_DIR),
            "kicad_happy_ref_commit": p10_router.git_head_or_none(KICAD_HAPPY_REF_DIR),
        },
        "system": {
            "platform": platform.platform(),
            "python": platform.python_version(),
            "cpu": p10_router.cpu_info(),
            "peak_rss_mb": peak_rss_mb,
            "total_ablation_wall_s": round(time.perf_counter() - t_all0, 3),
        },
        "locked_non_pps_pins": {
            str(k): {"name": v[0], "net": v[1], "category": v[2]}
            for k, v in sorted(LOCKED_MCU_PINS.items())
        },
        "unsat_negative_case": unsat_check,
        "fixed_placement_arms": fixed_placement_section,
        "codesign_arms": codesign_section,
        "comparisons_vs_arm_b": comparisons_vs_arm_b,
        "gate_summary": {
            "model_revision": MODEL_REVISION,
            "all_64_pins_verified_against_dfp_and_ds70005591c": bool(ind_check["passed"] and dfp_check["passed"]),
            "all_schematic_pcb_c_parity_100pct": all_parity_pass,
            "unsat_negative_case_passed": unsat_check["passed"],
            "c99_compile_statuses": compile_statuses,
            "all_vm_internal_drc_and_thermal_clean": all_vm_clean,
            "official_kicad10_drc_status": "PENDING_OFFICIAL_KICAD10_DRC",
            "note": (
                "Fixed-placement arms (A, B) are reported strictly separate from co-design "
                "arms (C, D, E). Prior r1 results are preserved separately as synthetic_geometry_fixture_r1."
            ),
        },
    }

    _atomic_write_json(out_json, report)
    return report


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Phase 12 Authoritative 64-pin dsPIC33AK512MPS506 Co-Design A-E Ablation"
    )
    parser.add_argument(
        "--seeds",
        nargs="+",
        type=int,
        default=list(DEFAULT_SEEDS),
        help="Paired random seeds (default: 7 42 73)",
    )
    parser.add_argument(
        "--arms",
        nargs="+",
        choices=[sp["arm_id"] for sp in ARM_SPECS],
        default=None,
        help="Subset of arms to run (default: all arm_a..arm_e)",
    )
    parser.add_argument(
        "--out-json",
        type=pathlib.Path,
        default=DEFAULT_OUT_JSON,
        help="Path to write r2 ablation summary JSON",
    )
    parser.add_argument(
        "--boards-dir",
        type=pathlib.Path,
        default=DEFAULT_BOARDS_DIR,
        help="Directory to write unrouted + routed boards for official KiCad 10 DRC",
    )
    parser.add_argument(
        "--wall-budget-s",
        type=float,
        default=DEFAULT_WALL_BUDGET_S,
        help="Per-run E2E wall budget in seconds (default: 120.0)",
    )
    args = parser.parse_args(argv)

    rep = run_p12_ablation(
        seeds=args.seeds,
        out_json=args.out_json,
        boards_dir=args.boards_dir,
        arms=args.arms,
        wall_budget_s=args.wall_budget_s,
    )
    summary = {
        "model_revision": rep["model_revision"],
        "out_json": str(args.out_json),
        "total_ablation_wall_s": rep["system"]["total_ablation_wall_s"],
        "gate_summary": rep["gate_summary"],
        "comparisons_vs_arm_b": rep["comparisons_vs_arm_b"],
    }
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
