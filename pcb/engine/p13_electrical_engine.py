#!/usr/bin/env python3
"""Phase 13 Electrical Analysis Engine (`MODEL`-Scoped SI / PI / SPICE).

Implements deterministic lumped/analytical electrical analysis over a
post-`--refill-zones` KiCad `.kicad_pcb` (with optional Phase 11
`constraints.json`), reusing frozen read-only `../kicad-happy-ref` parsers
and formulas without mutating upstream trees.

Strict epistemic & governance invariants (MODEL_LUMPED_PROXY fail-closed):
  - Every report and finding MUST carry `"verification_tier": "MODEL_LUMPED_PROXY"`.
  - Never claims physical SI/PI/EMC compliance, full-wave EM accuracy, or
    production/fabrication DRC sign-off (`physical_compliance_claim = False`,
    `fab_signoff_claim = False`).
  - Fail-closed schema guard (`validate_report_schema`) rejects missing or
    invalid `MODEL_LUMPED_PROXY` tags and forbidden compliance claims.
  - Missing explicit stackup, missing zone fills, or missing PDN transient
    current authority (`I_trans`) fail closed to `UNKNOWN` rather than
    silently guessing and declaring `PASS`.

Implemented analytical models:
  1. `RP-MODEL`: 0.25 mm sub-segment return-path continuity against actual
     refilled `ZoneFills` polygons + true via layer-span antipad credit +
     stitching/return via <= 1.5 mm check at signal layer transitions +
     slot-detour inductance delta `delta_L_ret` (nH).
  2. `LOOP-L-MODEL`: 3D routed loop inductance
     `L_loop = L_Wheeler_trace + L_Goldfarb_via + L_plane_detour` (nH) for
     switcher hot loops, IC decoupling loops, and clock loops.
  3. `SI-SKEW-MODEL`: Stackup-aware differential-pair propagation delay and
     intra-pair length/time skew check (ps) + common-mode voltage proxy.
  4. `PDN-MODEL`: Distributed lumped PDN impedance
     `Z_IC(f) = Z_local || (Z_reg + R_trace + j*w*L_loop)` across
     1 kHz - 1 GHz (50 pts/dec) using package ESR/ESL and explicit stackup
     `C_plane`, flagging anti-resonance / target exceedances > `Z_target` and
     synthesizing E12 SRF-matched MLCC fixes (or `UNKNOWN` if stackup or
     `I_trans` authority is missing).
  5. `SPICE-MODEL`: Deterministic parasitic-annotated `ngspice` `.cir` deck
     generator for PDN AC sweeps (1 kHz - 500 MHz) with isolated filenames
     (`os.path.basename`), executing `ngspice` if installed or emitting
     `SKIPPED_NO_SIMULATOR` cleanly, plus `compare_pdn_analytical_vs_spice()`
     verifying `< 5%` max relative error.
"""
from __future__ import annotations

import argparse
import cmath
import hashlib
import heapq
import importlib
import json
import math
import os
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile
from typing import Any, Dict, Iterable, List, Optional, Sequence, Set, Tuple

ENGINE_DIR = pathlib.Path(__file__).resolve().parent
LAB_ROOT = ENGINE_DIR.parent.parent
if str(ENGINE_DIR) not in sys.path:
    sys.path.insert(0, str(ENGINE_DIR))

import p9_kicad_happy_adapter as p9_adapter  # noqa: E402

ENGINE_VERSION = "0.13.1"
SCHEMA_VERSION = 1
VERIFICATION_TIER = "MODEL_LUMPED_PROXY"
MODEL_DISCLAIMER = (
    "Lumped/analytical electromagnetic proxy only (MODEL_LUMPED_PROXY); "
    "NOT physical SI/PI/EMC compliance, full-wave EM simulation, or "
    "fabrication/production DRC sign-off."
)

DEFAULT_KICAD_HAPPY_DIR = p9_adapter.DEFAULT_KICAD_HAPPY_DIR

# Model physical/geometric constants
RP_SAMPLE_INTERVAL_MM = 0.25
STITCHING_VIA_MAX_MM = 1.5
RP_MIN_GAP_REPORT_MM = 0.50
RP_DETOUR_SEARCH_STEP_MM = 0.25
RP_DETOUR_SEARCH_MAX_MM = 30.0
DEFAULT_ANTIPAD_CLEARANCE_MM = 0.20

# Loop inductance proxy thresholds (nH)
HOT_LOOP_WARN_NH = 15.0
HOT_LOOP_ERR_NH = 22.0
DECOUP_LOOP_WARN_NH = 18.0
DECOUP_LOOP_ERR_NH = 25.0
DECOUP_LOCAL_MAX_EUCLID_MM = 8.0

# PDN & SPICE sweep defaults
PDN_FREQ_START_HZ = 1e3
PDN_FREQ_STOP_HZ = 1e9
PDN_POINTS_PER_DECADE = 50
SPICE_FREQ_START_HZ = 1e3
SPICE_FREQ_STOP_HZ = 500e6
SPICE_POINTS_PER_DECADE = 50
SPICE_MAX_REL_ERROR_LIMIT = 0.05  # < 5%
PLANE_CAP_DEFAULT_ESR_OHM = 1e-3
PLANE_CAP_DEFAULT_ESL_H = 0.05e-9
SPICE_DC_BIAS_OHM = 1e9

# Forbidden compliance phrases rejected by schema guard
_FORBIDDEN_CLAIM_TOKENS: Tuple[str, ...] = (
    "EMC_COMPLIANT",
    "FCC_PASS",
    "CISPR_PASS",
    "FAB_READY",
    "FAB_SIGN_OFF",
    "PRODUCTION_APPROVED",
    "PHYSICAL_COMPLIANCE",
)

_PACKAGE_RE = re.compile(r"(?:^|[^0-9])(0201|0402|0603|0805|1206|1210|1812|2220)(?:[^0-9]|$)")
_CLOCK_NET_RE = re.compile(
    r"(?:^|[_/\-\.])(CLK|CLOCK|SCK|SCLK|MCLK|BCLK|LRCLK|PCLK|HCLK|SYSCLK|"
    r"XTAL|OSC|OSCI|OSCO|HSE|LSE|REFCLK|TXC|RXC)(?:$|[_/\-\.\d])",
    re.IGNORECASE,
)
_SW_NET_RE = re.compile(r"(?:^|[_/\-\.])(SW|SW\d+|LX|LX\d+|PHASE|PH|BST|BOOT)(?:$|[_/\-\.])", re.IGNORECASE)
_DIFF_PAIR_PATTERNS: Tuple[Tuple[re.Pattern[str], str, str], ...] = (
    (re.compile(r"^(.+?)_DP$", re.IGNORECASE), "_DM", "USB"),
    (re.compile(r"^(.+?)_D\+$", re.IGNORECASE), "_D-", "USB"),
    (re.compile(r"^(.+?)D\+$", re.IGNORECASE), "D-", "USB"),
    (re.compile(r"^(.+?)_P$", re.IGNORECASE), "_N", "GENERIC"),
    (re.compile(r"^(.+?)_POS$", re.IGNORECASE), "_NEG", "GENERIC"),
    (re.compile(r"^(.+?)\+$", re.IGNORECASE), "-", "GENERIC"),
    (re.compile(r"^(.+?)_H$", re.IGNORECASE), "_L", "CAN"),
)


# ---------------------------------------------------------------------------
# Fail-closed schema guard
# ---------------------------------------------------------------------------


def validate_report_schema(report: Dict[str, Any]) -> None:
    """Fail-closed schema guard enforcing `verification_tier == 'MODEL_LUMPED_PROXY'`.

    Raises ValueError on any missing/invalid MODEL tag, missing required section,
    or forbidden physical EMC/fabrication compliance claim.
    """
    if not isinstance(report, dict):
        raise ValueError("Phase 13 report must be a dict.")

    if report.get("schema_version") != SCHEMA_VERSION:
        raise ValueError(
            f"Invalid schema_version: expected {SCHEMA_VERSION!r}, got {report.get('schema_version')!r}"
        )

    tier = report.get("verification_tier")
    if tier != VERIFICATION_TIER:
        raise ValueError(
            f"Schema guard rejected report: verification_tier must be {VERIFICATION_TIER!r}, got {tier!r}"
        )

    if report.get("zero_llm") is not True:
        raise ValueError("Schema guard rejected report: zero_llm must be True.")

    if report.get("physical_compliance_claim") is not False:
        raise ValueError(
            "Schema guard rejected report: physical_compliance_claim must be explicitly False."
        )

    if report.get("fab_signoff_claim") is not False:
        raise ValueError(
            "Schema guard rejected report: fab_signoff_claim must be explicitly False."
        )

    disclaimer = str(report.get("model_disclaimer") or "")
    if VERIFICATION_TIER not in disclaimer:
        raise ValueError("Schema guard rejected report: model_disclaimer must name MODEL_LUMPED_PROXY.")

    required_sections = (
        "inputs",
        "stackup",
        "rp_model",
        "loop_l_model",
        "si_skew_model",
        "pdn_model",
        "spice_model",
        "findings",
        "unknowns",
        "summary",
    )
    for sec in required_sections:
        if sec not in report:
            raise ValueError(f"Schema guard rejected report: missing required section {sec!r}.")

    for sec in ("rp_model", "loop_l_model", "si_skew_model", "pdn_model", "spice_model"):
        sec_obj = report[sec]
        if not isinstance(sec_obj, dict) or sec_obj.get("verification_tier") != VERIFICATION_TIER:
            raise ValueError(
                f"Schema guard rejected section {sec!r}: verification_tier must be {VERIFICATION_TIER!r}."
            )

    findings = report.get("findings")
    if not isinstance(findings, list):
        raise ValueError("Schema guard rejected report: findings must be a list.")

    for idx, f in enumerate(findings):
        if not isinstance(f, dict):
            raise ValueError(f"Schema guard rejected finding[{idx}]: must be a dict.")
        if f.get("verification_tier") != VERIFICATION_TIER:
            raise ValueError(
                f"Schema guard rejected finding[{idx}] ({f.get('rule_id')}): "
                f"verification_tier must be {VERIFICATION_TIER!r}, got {f.get('verification_tier')!r}"
            )
        for req_k in ("rule_id", "model_id", "severity", "summary"):
            if not f.get(req_k):
                raise ValueError(f"Schema guard rejected finding[{idx}]: missing {req_k!r}.")

    # Guard against forbidden physical/fab compliance claims in tier/status fields
    for field_name in ("verification_tier", "overall_status"):
        val = str(report.get(field_name) or "").upper()
        for tok in _FORBIDDEN_CLAIM_TOKENS:
            if tok in val:
                raise ValueError(f"Schema guard rejected forbidden compliance claim {tok!r} in {field_name}.")
    sum_status = str((report.get("summary") or {}).get("overall_status") or "").upper()
    for tok in _FORBIDDEN_CLAIM_TOKENS:
        if tok in sum_status:
            raise ValueError(f"Schema guard rejected forbidden compliance claim {tok!r} in summary.overall_status.")


# ---------------------------------------------------------------------------
# Read-only `kicad-happy-ref` module loader (isolated from repo `pcb` pkg)
# ---------------------------------------------------------------------------

_P13_KH_CACHE: Dict[str, Dict[str, Any]] = {}


def _load_kh_p13_modules(kh_dir: pathlib.Path = DEFAULT_KICAD_HAPPY_DIR) -> Dict[str, Any]:
    """Import read-only `kicad-happy-ref` PCB/core/EMC helpers without polluting `sys.modules`."""
    kh_resolved = pathlib.Path(kh_dir).resolve()
    key = str(kh_resolved)
    cached = _P13_KH_CACHE.get(key)
    if cached is not None:
        return cached

    kicad_scripts = str((kh_resolved / "skills" / "kicad" / "scripts").resolve())
    emc_scripts = str((kh_resolved / "skills" / "emc" / "scripts").resolve())

    saved_pcb = {
        k: v
        for k, v in list(sys.modules.items())
        if k == "pcb" or k.startswith("pcb.")
    }
    for k in saved_pcb:
        sys.modules.pop(k, None)

    added: List[str] = []
    for d in (kicad_scripts, emc_scripts):
        if d not in sys.path:
            sys.path.insert(0, d)
            added.append(d)

    try:
        pipe_mod = importlib.import_module("pcb.pipeline")
        rt_mod = importlib.import_module("pcb.routing")
        geom_mod = importlib.import_module("pcb.geometry")
        nn_mod = importlib.import_module("kicad_core.netnames")
        pdn_mod = importlib.import_module("kicad_core.pdn")
        parts_mod = importlib.import_module("kicad_core.parts")
        vals_mod = importlib.import_module("kicad_core.values")
        emc_f_mod = importlib.import_module("emc_formulas")

        bundle = {
            "read_board": pipe_mod.read_board,
            "_board_stackup": pipe_mod._board_stackup,
            "_build_reference_layer_map": rt_mod._build_reference_layer_map,
            "_copper_order_from_stackup": rt_mod._copper_order_from_stackup,
            "_via_spans_layer": rt_mod._via_spans_layer,
            "ZoneFills": geom_mod.ZoneFills,
            "CopperPresence": geom_mod.CopperPresence,
            "is_ground_name": nn_mod.is_ground_name,
            "is_power_net_name": nn_mod.is_power_net_name,
            "parse_voltage_from_net_name": nn_mod.parse_voltage_from_net_name,
            "cap_branch_z": pdn_mod.cap_branch_z,
            "parallel_impedance": pdn_mod.parallel_impedance,
            "MLCC_ESL": dict(parts_mod.MLCC_ESL),
            "MLCC_ESR": dict(parts_mod.MLCC_ESR),
            "lookup_switching_freq": parts_mod.lookup_switching_freq,
            "match_known_switching": parts_mod.match_known_switching,
            "parse_value": vals_mod.parse_value,
            "snap_to_e_series": vals_mod.snap_to_e_series,
            "trace_inductance_nh_per_mm": emc_f_mod.trace_inductance_nh_per_mm,
            "via_inductance_nh": emc_f_mod.via_inductance_nh,
            "trace_resistance_ohm": emc_f_mod.trace_resistance_ohm,
            "interplane_capacitance_pf_per_cm2": emc_f_mod.interplane_capacitance_pf_per_cm2,
            "cap_self_resonant_freq": emc_f_mod.cap_self_resonant_freq,
            "cap_value_for_srf": emc_f_mod.cap_value_for_srf,
            "pdn_target_impedance": emc_f_mod.pdn_target_impedance,
            "propagation_delay_ps_per_mm": emc_f_mod.propagation_delay_ps_per_mm,
            "diff_pair_skew_ps": emc_f_mod.diff_pair_skew_ps,
            "diff_pair_cm_voltage": emc_f_mod.diff_pair_cm_voltage,
            "DIFF_PAIR_PROTOCOLS": dict(emc_f_mod.DIFF_PAIR_PROTOCOLS),
        }
        _P13_KH_CACHE[key] = bundle
        return bundle
    finally:
        for k in [k for k in list(sys.modules.keys()) if k == "pcb" or k.startswith("pcb.")]:
            sys.modules.pop(k, None)
        sys.modules.update(saved_pcb)
        for d in added:
            if d in sys.path:
                sys.path.remove(d)


# ---------------------------------------------------------------------------
# Stackup & geometry helpers
# ---------------------------------------------------------------------------


def _extract_stackup_summary(
    board: Any,
    constraints: Optional[Dict[str, Any]],
    kh: Dict[str, Any],
) -> Dict[str, Any]:
    """Extract explicit stackup geometry; never silently promote inferred stackup."""
    setup = board.setup or {}
    raw_stackup = setup.get("stackup") or []
    pcb_explicit = bool(raw_stackup) and setup.get("stackup_source") != "inferred"

    c_stack = (constraints or {}).get("stackup") if isinstance(constraints, dict) else None
    c_auth = bool(isinstance(c_stack, dict) and c_stack.get("authoritative"))

    authoritative = pcb_explicit or c_auth
    source = (
        "pcb_explicit_stackup"
        if pcb_explicit
        else (str(c_stack.get("source") or "constraints_stackup") if c_auth else "missing")
    )

    stackup_layers: List[Dict[str, Any]] = list(raw_stackup) if pcb_explicit else []
    if not stackup_layers and c_auth and isinstance(c_stack, dict):
        # Construct deterministic synthetic stackup from authoritative constraints.json
        er = float(c_stack.get("dielectric_er") or 4.5)
        diel_mm = float(c_stack.get("dielectric_thickness_mm") or 1.51)
        cu_mm = float(c_stack.get("outer_copper_oz") or 1.0) * 0.035
        n_cu = int(c_stack.get("copper_layer_count") or 2)
        cu_names = (
            ["F.Cu", "B.Cu"]
            if n_cu <= 2
            else ["F.Cu"] + [f"In{i}.Cu" for i in range(1, n_cu - 1)] + ["B.Cu"]
        )
        for idx, cname in enumerate(cu_names):
            stackup_layers.append({"name": cname, "type": "copper", "thickness": cu_mm})
            if idx < len(cu_names) - 1:
                stackup_layers.append(
                    {
                        "name": f"dielectric {idx + 1}",
                        "type": "core" if idx % 2 == 0 else "prepreg",
                        "thickness": diel_mm,
                        "epsilon_r": er,
                        "material": "FR4",
                    }
                )

    copper_order = kh["_copper_order_from_stackup"](stackup_layers)
    if not copper_order:
        copper_order = [
            l["name"]
            for l in (board.layers or [])
            if str(l.get("name", "")).endswith(".Cu")
        ] or ["F.Cu", "B.Cu"]

    # Build copper layer z-positions and thicknesses from explicit stackup
    cu_thickness_by_layer: Dict[str, float] = {}
    cu_z_mm: Dict[str, float] = {}
    diel_er_values: List[float] = []
    z_cursor = 0.0
    for entry in stackup_layers:
        ltype = str(entry.get("type") or "").lower()
        t_val = entry.get("thickness")
        try:
            t_mm = float(t_val) if t_val is not None else 0.0
        except (ValueError, TypeError):
            t_mm = 0.0
        if ltype == "copper":
            name = str(entry.get("name") or "")
            eff_t = t_mm if t_mm > 0 else 0.035
            if name:
                cu_thickness_by_layer[name] = eff_t
                cu_z_mm[name] = z_cursor + eff_t / 2.0
            z_cursor += eff_t
        elif ltype in ("core", "prepreg"):
            if t_mm > 0:
                z_cursor += t_mm
            er_val = entry.get("epsilon_r")
            if er_val is not None:
                try:
                    erf = float(er_val)
                    if erf > 1.0:
                        diel_er_values.append(erf)
                except (ValueError, TypeError):
                    pass

    board_thickness_mm = round(z_cursor, 4) if z_cursor > 0 else None
    dielectric_er = (
        round(sum(diel_er_values) / len(diel_er_values), 4)
        if diel_er_values
        else (float(c_stack["dielectric_er"]) if c_auth and c_stack and c_stack.get("dielectric_er") else None)
    )

    def _diel_between(la: str, lb: str) -> Optional[float]:
        if not stackup_layers or la not in cu_z_mm or lb not in cu_z_mm or la == lb:
            return None
        # Sum dielectric layer thicknesses strictly between la and lb
        idx_a = idx_b = None
        for i, ent in enumerate(stackup_layers):
            if ent.get("type") == "copper":
                if ent.get("name") == la:
                    idx_a = i
                elif ent.get("name") == lb:
                    idx_b = i
        if idx_a is None or idx_b is None:
            return None
        lo, hi = min(idx_a, idx_b), max(idx_a, idx_b)
        d_mm = 0.0
        for k in range(lo + 1, hi):
            if str(stackup_layers[k].get("type") or "").lower() in ("core", "prepreg"):
                try:
                    d_mm += float(stackup_layers[k].get("thickness") or 0.0)
                except (ValueError, TypeError):
                    pass
        return round(d_mm, 5) if d_mm > 0 else None

    def _span_height(la: str, lb: str) -> Optional[float]:
        if la in cu_z_mm and lb in cu_z_mm:
            return round(abs(cu_z_mm[la] - cu_z_mm[lb]), 5)
        return board_thickness_mm

    pair_dielectric_mm: Dict[str, float] = {}
    for i in range(len(copper_order)):
        for j in range(i + 1, len(copper_order)):
            la, lb = copper_order[i], copper_order[j]
            d_mm = _diel_between(la, lb)
            if d_mm is not None:
                pair_dielectric_mm[f"{la}<->{lb}"] = d_mm

    return {
        "authoritative": authoritative,
        "source": source,
        "copper_order": copper_order,
        "copper_layer_count": len(copper_order),
        "board_thickness_mm": board_thickness_mm,
        "dielectric_er": dielectric_er,
        "copper_thickness_mm": cu_thickness_by_layer,
        "copper_z_mm": cu_z_mm,
        "pair_dielectric_mm": pair_dielectric_mm,
        "raw_stackup": stackup_layers,
        "_diel_between": _diel_between,
        "_span_height": _span_height,
    }


def _extract_package_code(fp: Dict[str, Any]) -> str:
    """Extract standard SMD passive package code (0402, 0603, 0805, 1210, ...) from footprint."""
    candidates = [
        str(fp.get("library") or ""),
        str(fp.get("footprint") or ""),
        str(fp.get("lib_id") or ""),
        str(fp.get("value") or ""),
    ]
    for text in candidates:
        m = _PACKAGE_RE.search(text)
        if m:
            return m.group(1)
    return "0603"


def _dist2d(x1: float, y1: float, x2: float, y2: float) -> float:
    return math.hypot(x2 - x1, y2 - y1)


def _point_to_seg_proj(
    px: float, py: float, x1: float, y1: float, x2: float, y2: float
) -> Tuple[float, float, float, float]:
    """Return (dist, t, proj_x, proj_y) from (px, py) to segment (x1,y1)-(x2,y2)."""
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 <= 1e-18:
        return math.hypot(px - x1, py - y1), 0.0, x1, y1
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    qx = x1 + t * dx
    qy = y1 + t * dy
    return math.hypot(px - qx, py - qy), t, qx, qy


def _format_cap_label(farads: float) -> str:
    """Format capacitance in compact human-readable engineering units."""
    if farads >= 1e-6:
        v = farads * 1e6
        return f"{v:g}uF"
    if farads >= 1e-9:
        v = farads * 1e9
        return f"{v:g}nF"
    v = farads * 1e12
    return f"{v:g}pF"


def _extract_constraints_hints(constraints: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    """Pull optional clock, diff-pair, switching, and PDN hints from Phase 11 constraints.json."""
    hints: Dict[str, Any] = {
        "clock_nets": set(),
        "switching_nets": set(),
        "diff_pairs": [],  # list of (pos, neg, max_skew_ps, proto)
        "rail_i_trans_a": {},  # rail -> i_trans_a
        "rail_v_nom": {},  # rail -> voltage
    }
    if not isinstance(constraints, dict):
        return hints

    by_class = (constraints.get("classification") or {}).get("by_class") or {}
    for n in (by_class.get("clock_high_speed") or {}).get("nets") or []:
        hints["clock_nets"].add(str(n))
    for n in (by_class.get("switching_power") or {}).get("nets") or []:
        hints["switching_nets"].add(str(n))

    c_tiers = constraints.get("constraints") or {}
    for tier_name in ("hard", "soft"):
        for item in c_tiers.get(tier_name) or []:
            if not isinstance(item, dict):
                continue
            ctype = str(item.get("constraint_type") or "").lower()
            nets = [str(n) for n in (item.get("nets") or []) if n]
            params = item.get("parameters") or {}
            if "diff_pair" in ctype and len(nets) >= 2:
                max_skew = params.get("max_skew_ps")
                proto = str(params.get("protocol") or params.get("speed_grade") or "DIFF")
                if max_skew is not None:
                    hints["diff_pairs"].append((nets[0], nets[1], float(max_skew), proto))
            if ctype in ("pdn_transient_current", "power_current_budget", "power_rail_current") and nets:
                i_val = params.get("i_trans_a", params.get("i_transient_a", params.get("max_current_a")))
                v_val = params.get("v_rail", params.get("voltage_v"))
                for rn in nets:
                    if i_val is not None:
                        try:
                            hints["rail_i_trans_a"][rn] = float(i_val)
                        except (ValueError, TypeError):
                            pass
                    if v_val is not None:
                        try:
                            hints["rail_v_nom"][rn] = float(v_val)
                        except (ValueError, TypeError):
                            pass

    return hints


# ---------------------------------------------------------------------------
# (1) RP-MODEL: 0.25 mm Return-Path Continuity + Via Antipad + Stitching + dL
# ---------------------------------------------------------------------------


def compute_slot_detour_inductance_nh(
    gap_length_mm: float,
    detour_depth_mm: float,
    trace_width_mm: float,
    ref_height_mm: float,
) -> float:
    """Estimate slot-detour return inductance `delta_L_ret` (nH) for a plane split crossing.

    Uses a Grover/Paul rectangular detour loop proxy (mu_0 / 2pi = 0.2 nH/mm):
      delta_L_ret = 0.2 * [2*d * ln(2*g / w_eff + 1) + g * ln(2*d / h + 1)]
    where `g` is the unreferenced slot crossing length (mm), `d` is the shortest
    perpendicular detour distance to the nearest solid copper bridge around the
    slot (mm), `w_eff` is trace width (mm), and `h` is dielectric height (mm).
    """
    g = max(0.0, float(gap_length_mm))
    d = max(0.0, float(detour_depth_mm))
    if g <= 0.0 or d <= 0.0:
        return 0.0
    w_eff = max(0.05, float(trace_width_mm or 0.20))
    h_eff = max(0.05, float(ref_height_mm or 0.20))
    term_detour = 2.0 * d * math.log((2.0 * g) / w_eff + 1.0)
    term_gap = g * math.log((2.0 * d) / h_eff + 1.0)
    return round(0.2 * (term_detour + term_gap), 4)


def run_rp_model(
    board: Any,
    stackup_info: Dict[str, Any],
    kh: Dict[str, Any],
    *,
    constraints_hints: Optional[Dict[str, Any]] = None,
    sample_interval_mm: float = RP_SAMPLE_INTERVAL_MM,
    stitching_max_mm: float = STITCHING_VIA_MAX_MM,
) -> Tuple[Dict[str, Any], List[Dict[str, Any]], List[Dict[str, Any]]]:
    """Run RP-MODEL (0.25 mm refilled ZoneFills continuity, antipad span, stitching, delta_L_ret)."""
    hints = constraints_hints or {"clock_nets": set(), "switching_nets": set()}
    zone_fills = board.zone_fills
    zones = board.zones or []
    segments = (board.tracks or {}).get("segments", [])
    vias = (board.vias or {}).get("vias", [])
    net_names: Dict[int, str] = board.net_names or {}
    is_ground_name = kh["is_ground_name"]
    is_power_net_name = kh["is_power_net_name"]
    _via_spans_layer = kh["_via_spans_layer"]
    _build_ref_map = kh["_build_reference_layer_map"]
    copper_order: List[str] = stackup_info["copper_order"]

    findings: List[Dict[str, Any]] = []
    unknowns: List[Dict[str, Any]] = []

    if not zone_fills or not zone_fills.has_data:
        unk = {
            "domain": "rp_model",
            "rule_id": "P13-RP-UNK-ZONES",
            "missing_authority": ["refilled_copper_zone_polygons"],
            "impact": "ADVISORY",
            "reason": (
                "No filled zone polygons found in .kicad_pcb; run KiCad --refill-zones "
                "before evaluating RP-MODEL return-path continuity."
            ),
        }
        unknowns.append(unk)
        return (
            {
                "verification_tier": VERIFICATION_TIER,
                "model_id": "RP-MODEL",
                "status": "UNKNOWN",
                "sample_interval_mm": sample_interval_mm,
                "stitching_via_max_mm": stitching_max_mm,
                "reference_layer_map": {},
                "nets_analyzed": 0,
                "total_samples": 0,
                "antipad_credited_samples": 0,
                "slot_gaps": [],
                "layer_transitions": [],
                "delta_l_ret_by_net_nh": {},
            },
            findings,
            unknowns,
        )

    # Identify reference-plane zones (GND or decoupled power rails)
    ref_zone_idxs: Set[int] = set()
    ref_zone_nets_by_layer: Dict[str, Set[str]] = {}
    for idx, z in enumerate(zones):
        if z.get("is_keepout"):
            continue
        znet = str(z.get("net_name") or net_names.get(int(z.get("net") or 0), ""))
        if znet and (is_ground_name(znet) or is_power_net_name(znet)):
            ref_zone_idxs.add(idx)
            for lyr in (z.get("filled_layers") or {}).keys():
                ref_zone_nets_by_layer.setdefault(lyr, set()).add(znet)

    ref_layers = zone_fills.fill_layers(ref_zone_idxs)
    ref_layer_map = _build_ref_map(stackup_info["raw_stackup"], ref_layers if ref_layers else None)

    # Antipad spatial grid: credit via antipad ONLY across via's true physical layer span
    zone_clearances = [
        float(z["clearance"])
        for z in zones
        if z.get("clearance") is not None and not z.get("is_keepout")
    ]
    antipad_clr = max([DEFAULT_ANTIPAD_CLEARANCE_MM] + zone_clearances)
    grid_step = 2.0
    via_grid: Dict[Tuple[int, int], List[Dict[str, Any]]] = {}
    return_vias: List[Dict[str, Any]] = []
    for v in vias:
        vx, vy = float(v["x"]), float(v["y"])
        vr = float(v.get("size") or 0.0) / 2.0
        vlayers = list(v.get("layers") or [])
        vnet_id = int(v.get("net") or 0)
        vnet_name = net_names.get(vnet_id, str(v.get("_net_name") or ""))
        vrec = {
            "x": vx,
            "y": vy,
            "r": vr,
            "layers": vlayers,
            "net_id": vnet_id,
            "net_name": vnet_name,
            "drill": float(v.get("drill") or 0.3),
        }
        if vr > 0.0:
            gx, gy = int(math.floor(vx / grid_step)), int(math.floor(vy / grid_step))
            via_grid.setdefault((gx, gy), []).append(vrec)
        if vnet_name and (is_ground_name(vnet_name) or is_power_net_name(vnet_name)):
            return_vias.append(vrec)

    # Also collect decoupling capacitor return vias/pads for stitching checks
    def _has_ref_copper_at(px: float, py: float, ref_layer: str) -> Optional[str]:
        """Exact point-in-polygon check against refilled ZoneFills on `ref_layer`."""
        hits = zone_fills.zones_at_point(px, py, ref_layer, zones)
        for z in hits:
            znet = str(z.get("net_name") or net_names.get(int(z.get("net") or 0), ""))
            if znet and (is_ground_name(znet) or is_power_net_name(znet)):
                return znet
        return None

    tht_pad_grid: Dict[Tuple[int, int], List[Dict[str, Any]]] = {}
    for fp in board.footprints or []:
        fx = float(fp.get("x") or 0.0)
        fy = float(fp.get("y") or 0.0)
        frot = float(fp.get("rotation") or 0.0)
        fref = str(fp.get("reference") or "")
        rad = math.radians(-frot)
        cos_r, sin_r = math.cos(rad), math.sin(rad)
        for pad in fp.get("pads") or []:
            ptype = str(pad.get("type") or "").lower()
            # Only plated thru_hole pads can be electrical signal terminals (NEVER np_thru_hole)
            if ptype != "thru_hole":
                continue
            players = list(pad.get("layers") or [])
            if not any(l in ("*.Cu", ref_l) for l in players for ref_l in copper_order):
                continue
            if pad.get("abs_x") is not None and pad.get("abs_y") is not None:
                px_abs = float(pad["abs_x"])
                py_abs = float(pad["abs_y"])
            else:
                lx, ly = float(pad.get("x") or 0.0), float(pad.get("y") or 0.0)
                px_abs = fx + lx * cos_r - ly * sin_r
                py_abs = fy + lx * sin_r + ly * cos_r
            pw = float(pad.get("width") or 0.0)
            ph = float(pad.get("height") or 0.0)
            pr = max(pw, ph) / 2.0
            pnet_id = int(pad.get("net_number") or 0)
            pnet_name = net_names.get(pnet_id, str(pad.get("net_name") or ""))
            pad_rot = float(pad.get("rotation") if pad.get("rotation") is not None else frot)
            pshape = str(pad.get("shape") or "circle").lower()
            if pr > 0.0 and pnet_id > 0 and pnet_name:
                gx, gy = int(math.floor(px_abs / grid_step)), int(math.floor(py_abs / grid_step))
                tht_pad_grid.setdefault((gx, gy), []).append(
                    {
                        "x": px_abs,
                        "y": py_abs,
                        "w": pw if pw > 0.0 else 2.0 * pr,
                        "h": ph if ph > 0.0 else 2.0 * pr,
                        "r": pr,
                        "shape": pshape,
                        "rotation": pad_rot,
                        "layers": players,
                        "net_id": pnet_id,
                        "net_name": pnet_name,
                        "fp_ref": fref,
                        "pad_num": str(pad.get("number") or ""),
                    }
                )

    def _point_in_pad_shape(px: float, py: float, tp: Dict[str, Any], margin_mm: float) -> bool:
        """Exact rotated pad shape membership test with outward margin_mm."""
        dx_w = px - tp["x"]
        dy_w = py - tp["y"]
        rot_rad = math.radians(tp["rotation"])
        cos_a, sin_a = math.cos(rot_rad), math.sin(rot_rad)
        lx = dx_w * cos_a - dy_w * sin_a
        ly = dx_w * sin_a + dy_w * cos_a
        hw = tp["w"] * 0.5
        hh = tp["h"] * 0.5
        shape = tp["shape"]
        if shape == "circle":
            rad_eff = max(hw, hh) + margin_mm
            return (lx * lx + ly * ly) <= rad_eff * rad_eff
        if shape == "oval":
            if hw >= hh:
                r_end = hh + margin_mm
                span = max(0.0, hw - hh)
                cx = max(-span, min(span, lx))
                return ((lx - cx) ** 2 + ly * ly) <= r_end * r_end
            else:
                r_end = hw + margin_mm
                span = max(0.0, hh - hw)
                cy = max(-span, min(span, ly))
                return (lx * lx + (ly - cy) ** 2) <= r_end * r_end
        qx = max(0.0, abs(lx) - hw)
        qy = max(0.0, abs(ly) - hh)
        return (qx * qx + qy * qy) <= margin_mm * margin_mm

    def _is_local_terminal_antipad(tp: Dict[str, Any], ref_layer: str) -> bool:
        """Verify surrounding reference copper exists around the pad antipad (not an independent plane slot)."""
        probe_margin = antipad_clr + 0.30
        rot_rad = math.radians(-tp["rotation"])
        cos_a, sin_a = math.cos(rot_rad), math.sin(rot_rad)
        rx = tp["w"] * 0.5 + probe_margin
        ry = tp["h"] * 0.5 + probe_margin
        hits = 0
        for idx_ang in range(8):
            ang = idx_ang * (math.pi / 4.0)
            lx = rx * math.cos(ang)
            ly = ry * math.sin(ang)
            wx = tp["x"] + lx * cos_a - ly * sin_a
            wy = tp["y"] + lx * sin_a + ly * cos_a
            if _has_ref_copper_at(wx, wy, ref_layer) is not None:
                hits += 1
        return hits >= 4

    def _connected_terminal_tht_pads(
        x1: float, y1: float, x2: float, y2: float, seg_layer: str, ref_layer: str, seg_net_name: str
    ) -> List[Dict[str, Any]]:
        """Return plated THT pads on seg_net_name where an endpoint of this segment physically terminates."""
        ref_nets_on_layer = ref_zone_nets_by_layer.get(ref_layer, set())
        seen_keys: Set[Tuple[str, str]] = set()
        connected: List[Dict[str, Any]] = []
        for ex, ey in ((x1, y1), (x2, y2)):
            gx, gy = int(math.floor(ex / grid_step)), int(math.floor(ey / grid_step))
            for dgx in (-1, 0, 1):
                for dgy in (-1, 0, 1):
                    for tp in tht_pad_grid.get((gx + dgx, gy + dgy), ()):
                        key = (tp["fp_ref"], tp["pad_num"])
                        if key in seen_keys:
                            continue
                        if tp["net_name"] != seg_net_name:
                            continue
                        if tp["net_name"] in ref_nets_on_layer:
                            continue
                        if not ("*.Cu" in tp["layers"] or seg_layer in tp["layers"]):
                            continue
                        if not ("*.Cu" in tp["layers"] or ref_layer in tp["layers"]):
                            continue
                        if _point_in_pad_shape(ex, ey, tp, 0.05):
                            if _is_local_terminal_antipad(tp, ref_layer):
                                seen_keys.add(key)
                                connected.append(tp)
        return connected

    def _in_true_via_antipad(
        px: float,
        py: float,
        ref_layer: str,
        seg_terminal_pads: Optional[Sequence[Dict[str, Any]]] = None,
    ) -> bool:
        """Credit a missing-copper sample ONLY if a foreign via or a connected THT terminal pad spans `ref_layer`."""
        ref_nets_on_layer = ref_zone_nets_by_layer.get(ref_layer, set())
        gx, gy = int(math.floor(px / grid_step)), int(math.floor(py / grid_step))
        for dgx in (-1, 0, 1):
            for dgy in (-1, 0, 1):
                for v in via_grid.get((gx + dgx, gy + dgy), ()):
                    if v["net_name"] and v["net_name"] in ref_nets_on_layer:
                        continue
                    if not _via_spans_layer(v["layers"], ref_layer, copper_order):
                        continue
                    r_ap = v["r"] + antipad_clr
                    if (px - v["x"]) ** 2 + (py - v["y"]) ** 2 <= r_ap * r_ap:
                        return True
        if seg_terminal_pads:
            for tp in seg_terminal_pads:
                if _point_in_pad_shape(px, py, tp, antipad_clr):
                    return True
        return False

    def _estimate_slot_detour_depth(
        mx: float, my: float, ux: float, uy: float, ref_layer: str
    ) -> float:
        """Cast rays perpendicular to trace unit vector (ux, uy) to find shortest bridge around slot."""
        nx, ny = -uy, ux
        found_dists: List[float] = []
        steps = int(RP_DETOUR_SEARCH_MAX_MM / RP_DETOUR_SEARCH_STEP_MM)
        for sign in (1.0, -1.0):
            for st in range(1, steps + 1):
                d = st * RP_DETOUR_SEARCH_STEP_MM
                qx = mx + sign * nx * d
                qy = my + sign * ny * d
                if _has_ref_copper_at(qx, qy, ref_layer) is not None:
                    found_dists.append(d)
                    break
        if found_dists:
            return min(found_dists)
        return 0.0

    # Group signal segments and signal vias by net
    signal_segs_by_net: Dict[int, List[Dict[str, Any]]] = {}
    for seg in segments:
        nid = int(seg.get("net") or 0)
        if nid <= 0:
            continue
        nname = net_names.get(nid, "")
        if not nname or is_ground_name(nname) or is_power_net_name(nname):
            continue
        signal_segs_by_net.setdefault(nid, []).append(seg)

    signal_vias_by_net: Dict[int, List[Dict[str, Any]]] = {}
    for v in vias:
        nid = int(v.get("net") or 0)
        if nid <= 0:
            continue
        nname = net_names.get(nid, "")
        if not nname or is_ground_name(nname) or is_power_net_name(nname):
            continue
        signal_vias_by_net.setdefault(nid, []).append(v)

    total_samples = 0
    antipad_credited_samples = 0
    slot_gaps: List[Dict[str, Any]] = []
    layer_transitions: List[Dict[str, Any]] = []
    delta_l_ret_by_net_nh: Dict[str, float] = {}
    per_net_summary: List[Dict[str, Any]] = []

    for nid in sorted(signal_segs_by_net.keys()):
        net_name = net_names.get(nid, f"net_{nid}")
        segs = signal_segs_by_net[nid]
        is_hs = bool(
            net_name in hints["clock_nets"]
            or _CLOCK_NET_RE.search(net_name)
            or any(pat.match(net_name) for pat, _, _ in _DIFF_PAIR_PATTERNS)
        )

        net_total_samples = 0
        net_gap_samples = 0
        net_antipad_samples = 0
        net_delta_l_nh = 0.0
        net_total_len_mm = 0.0

        for seg in segs:
            layer = str(seg.get("layer") or "F.Cu")
            ref_layer = ref_layer_map.get(layer, "B.Cu" if layer == "F.Cu" else "F.Cu")
            x1, y1 = float(seg["x1"]), float(seg["y1"])
            x2, y2 = float(seg["x2"]), float(seg["y2"])
            seg_w = float(seg.get("width") or 0.20)
            seg_len = math.hypot(x2 - x1, y2 - y1)
            if seg_len < 1e-4:
                continue
            net_total_len_mm += seg_len
            ux, uy = (x2 - x1) / seg_len, (y2 - y1) / seg_len

            n_steps = max(2, int(math.ceil(seg_len / sample_interval_mm)) + 1)
            step_mm = seg_len / (n_steps - 1)
            miss_flags: List[bool] = []
            sample_pts: List[Tuple[float, float, float]] = []

            seg_terminal_pads = _connected_terminal_tht_pads(
                x1, y1, x2, y2, layer, ref_layer, net_name
            )
            for k in range(n_steps):
                dist_along = k * step_mm
                px = x1 + ux * dist_along
                py = y1 + uy * dist_along
                total_samples += 1
                net_total_samples += 1

                hit = _has_ref_copper_at(px, py, ref_layer) is not None
                if not hit and _in_true_via_antipad(
                    px, py, ref_layer, seg_terminal_pads=seg_terminal_pads
                ):
                    hit = True
                    antipad_credited_samples += 1
                    net_antipad_samples += 1
                if not hit:
                    net_gap_samples += 1
                miss_flags.append(not hit)
                sample_pts.append((px, py, dist_along))

            # Extract contiguous gap runs along this segment
            i = 0
            while i < n_steps:
                if not miss_flags[i]:
                    i += 1
                    continue
                j = i
                while j + 1 < n_steps and miss_flags[j + 1]:
                    j += 1
                # Gap length spans between adjacent hit boundaries (or segment ends)
                d_start = sample_pts[i - 1][2] + 0.5 * step_mm if i > 0 else sample_pts[0][2]
                d_end = sample_pts[j + 1][2] - 0.5 * step_mm if j + 1 < n_steps else sample_pts[-1][2]
                gap_len = max(step_mm, d_end - d_start)
                if gap_len >= RP_MIN_GAP_REPORT_MM:
                    mid_idx = (i + j) // 2
                    mx, my, _ = sample_pts[mid_idx]
                    detour_depth = _estimate_slot_detour_depth(mx, my, ux, uy, ref_layer)
                    if detour_depth <= 0.0:
                        # Open-ended void (no bridge found within search radius); use conservative half-gap floor
                        detour_depth = max(gap_len, 1.0)
                    h_ref = stackup_info["_diel_between"](layer, ref_layer)
                    if h_ref is None:
                        h_ref = stackup_info.get("board_thickness_mm") or 1.51
                    d_l_ret = compute_slot_detour_inductance_nh(gap_len, detour_depth, seg_w, h_ref)
                    net_delta_l_nh += d_l_ret
                    gap_rec = {
                        "net": net_name,
                        "layer": layer,
                        "reference_layer": ref_layer,
                        "gap_start_xy": [round(sample_pts[i][0], 3), round(sample_pts[i][1], 3)],
                        "gap_end_xy": [round(sample_pts[j][0], 3), round(sample_pts[j][1], 3)],
                        "gap_midpoint_xy": [round(mx, 3), round(my, 3)],
                        "gap_length_mm": round(gap_len, 3),
                        "detour_depth_mm": round(detour_depth, 3),
                        "delta_l_ret_nh": round(d_l_ret, 4),
                        "stackup_authoritative": stackup_info["authoritative"],
                    }
                    slot_gaps.append(gap_rec)
                    findings.append(
                        {
                            "rule_id": "RP-SLOT-001",
                            "legacy_rule_alias": "GP-001",
                            "model_id": "RP-MODEL",
                            "verification_tier": VERIFICATION_TIER,
                            "category": "return_path",
                            "severity": "error" if is_hs else "warning",
                            "summary": (
                                f"Return-path slot crossing on {net_name} ({layer} over {ref_layer}): "
                                f"gap={gap_len:.2f}mm, detour_depth={detour_depth:.2f}mm, "
                                f"delta_L_ret={d_l_ret:.2f}nH"
                            ),
                            "nets": [net_name],
                            "components": [],
                            "layer": layer,
                            "metrics": gap_rec,
                        }
                    )
                i = j + 1

        # Check signal layer-transition vias for return stitching via within <= 1.5 mm
        for v in signal_vias_by_net.get(nid, []):
            vx, vy = float(v["x"]), float(v["y"])
            vr = float(v.get("size") or 0.6) / 2.0
            touched_layers: Set[str] = set()
            for seg in segs:
                d_seg, _, _, _ = _point_to_seg_proj(
                    vx, vy, float(seg["x1"]), float(seg["y1"]), float(seg["x2"]), float(seg["y2"])
                )
                if d_seg <= vr + float(seg.get("width") or 0.2) / 2.0 + 0.05:
                    touched_layers.add(str(seg.get("layer") or "F.Cu"))
            if len(touched_layers) < 2:
                # Fall back to via's explicit layer pair if segments only attach on one side
                vlayers = [str(l) for l in (v.get("layers") or []) if str(l).endswith(".Cu")]
                if len(vlayers) >= 2:
                    touched_layers = set(vlayers[:2])
                else:
                    continue

            sorted_layers = sorted(touched_layers)
            ref_layers_touched = sorted({ref_layer_map.get(l, l) for l in sorted_layers})
            # Nearest return via spanning all touched reference layers
            nearest_mm: Optional[float] = None
            nearest_net: Optional[str] = None
            for rv in return_vias:
                if all(_via_spans_layer(rv["layers"], rl, copper_order) for rl in ref_layers_touched):
                    d_rv = math.hypot(rv["x"] - vx, rv["y"] - vy)
                    if nearest_mm is None or d_rv < nearest_mm:
                        nearest_mm = d_rv
                        nearest_net = rv["net_name"]

            stitch_ok = nearest_mm is not None and nearest_mm <= stitching_max_mm + 1e-6
            trans_rec = {
                "net": net_name,
                "via_xy": [round(vx, 3), round(vy, 3)],
                "signal_layers": sorted_layers,
                "reference_layers": ref_layers_touched,
                "nearest_stitching_via_mm": round(nearest_mm, 3) if nearest_mm is not None else None,
                "nearest_stitching_via_net": nearest_net,
                "max_allowed_mm": stitching_max_mm,
                "stitching_ok": stitch_ok,
            }
            layer_transitions.append(trans_rec)
            if not stitch_ok:
                findings.append(
                    {
                        "rule_id": "RP-STITCH-001",
                        "model_id": "RP-MODEL",
                        "verification_tier": VERIFICATION_TIER,
                        "category": "return_path",
                        "severity": "error" if is_hs else "warning",
                        "summary": (
                            f"Signal layer transition on {net_name} at ({vx:.2f}, {vy:.2f}) lacks "
                            f"return stitching via within {stitching_max_mm:.2f}mm "
                            f"(nearest={f'{nearest_mm:.2f}mm' if nearest_mm is not None else 'none'})"
                        ),
                        "nets": [net_name],
                        "components": [],
                        "layer": ",".join(sorted_layers),
                        "metrics": trans_rec,
                    }
                )

        cov_pct = (
            round(100.0 * (1.0 - net_gap_samples / net_total_samples), 2)
            if net_total_samples > 0
            else 100.0
        )
        delta_l_ret_by_net_nh[net_name] = round(net_delta_l_nh, 4)
        per_net_summary.append(
            {
                "net": net_name,
                "total_length_mm": round(net_total_len_mm, 3),
                "samples_checked": net_total_samples,
                "gap_samples": net_gap_samples,
                "antipad_credited_samples": net_antipad_samples,
                "coverage_pct": cov_pct,
                "delta_l_ret_nh": round(net_delta_l_nh, 4),
            }
        )

    rp_status = (
        "FAIL"
        if any(f["severity"] == "error" for f in findings)
        else ("WARN" if findings else "PASS")
    )
    rp_result = {
        "verification_tier": VERIFICATION_TIER,
        "model_id": "RP-MODEL",
        "status": rp_status,
        "sample_interval_mm": sample_interval_mm,
        "stitching_via_max_mm": stitching_max_mm,
        "reference_layer_map": dict(sorted(ref_layer_map.items())),
        "nets_analyzed": len(per_net_summary),
        "total_samples": total_samples,
        "antipad_credited_samples": antipad_credited_samples,
        "slot_gaps": slot_gaps,
        "layer_transitions": layer_transitions,
        "delta_l_ret_by_net_nh": dict(sorted(delta_l_ret_by_net_nh.items())),
        "per_net": per_net_summary,
    }
    return rp_result, findings, unknowns


# ---------------------------------------------------------------------------
# Per-net copper graph & shortest routed 3D path (for LOOP-L-MODEL & PDN)
# ---------------------------------------------------------------------------


def _build_net_copper_graph(
    net_id: int,
    segments: Sequence[Dict[str, Any]],
    vias: Sequence[Dict[str, Any]],
    pads: Sequence[Dict[str, Any]],
    stackup_info: Dict[str, Any],
    ref_layer_map: Dict[str, str],
    kh: Dict[str, Any],
) -> Dict[str, Any]:
    """Build a T-junction-aware routed copper graph for one net with exact L and R per edge."""
    trace_l_per_mm = kh["trace_inductance_nh_per_mm"]
    via_l_nh = kh["via_inductance_nh"]
    trace_r_ohm = kh["trace_resistance_ohm"]
    _via_spans_layer = kh["_via_spans_layer"]
    copper_order = stackup_info["copper_order"]
    cu_thick_map = stackup_info["copper_thickness_mm"]

    net_segs = [s for s in segments if int(s.get("net") or 0) == net_id]
    net_vias = [v for v in vias if int(v.get("net") or 0) == net_id]
    net_pads = [p for p in pads if int(p.get("net_number") or 0) == net_id]

    # Collect candidate split points per layer (endpoints, vias, pads) so T-junctions connect!
    split_pts_by_layer: Dict[str, List[Tuple[float, float]]] = {}
    for s in net_segs:
        lyr = str(s.get("layer") or "F.Cu")
        split_pts_by_layer.setdefault(lyr, []).append((float(s["x1"]), float(s["y1"])))
        split_pts_by_layer[lyr].append((float(s["x2"]), float(s["y2"])))
    for v in net_vias:
        vx, vy = float(v["x"]), float(v["y"])
        vlayers = list(v.get("layers") or [])
        for lyr in copper_order:
            if _via_spans_layer(vlayers, lyr, copper_order):
                split_pts_by_layer.setdefault(lyr, []).append((vx, vy))
    for p in net_pads:
        px, py = float(p["abs_x"]), float(p["abs_y"])
        for lyr in copper_order:
            if p9_adapter._pad_on_copper_layer(p, lyr):
                split_pts_by_layer.setdefault(lyr, []).append((px, py))

    # Quantized node registry: (layer, round(x, 3), round(y, 3)) -> node_id
    node_id_map: Dict[Tuple[str, float, float], int] = {}
    node_coords: List[Tuple[str, float, float]] = []
    adj: Dict[int, List[Tuple[int, Dict[str, Any]]]] = {}

    def _get_node(layer: str, x: float, y: float) -> int:
        key = (layer, round(x, 3), round(y, 3))
        nid = node_id_map.get(key)
        if nid is None:
            nid = len(node_coords)
            node_id_map[key] = nid
            node_coords.append(key)
            adj[nid] = []
        return nid

    def _add_edge(u: int, v: int, meta: Dict[str, Any]) -> None:
        if u == v:
            return
        adj[u].append((v, meta))
        adj[v].append((u, meta))

    # Split each segment at all interior T-junction points
    for s in net_segs:
        lyr = str(s.get("layer") or "F.Cu")
        x1, y1 = float(s["x1"]), float(s["y1"])
        x2, y2 = float(s["x2"]), float(s["y2"])
        w_mm = float(s.get("width") or 0.25)
        seg_len = math.hypot(x2 - x1, y2 - y1)
        if seg_len <= 1e-6:
            continue
        tol = w_mm * 0.5 + 0.08
        ts: List[Tuple[float, float, float]] = [(0.0, x1, y1), (1.0, x2, y2)]
        for px, py in split_pts_by_layer.get(lyr, ()):
            d, t, qx, qy = _point_to_seg_proj(px, py, x1, y1, x2, y2)
            if d <= tol and 1e-4 < t < 1.0 - 1e-4:
                ts.append((t, qx, qy))
        ts.sort(key=lambda item: item[0])
        # Deduplicate very close t values
        uniq_ts = [ts[0]]
        for item in ts[1:]:
            if math.hypot(item[1] - uniq_ts[-1][1], item[2] - uniq_ts[-1][2]) > 0.005:
                uniq_ts.append(item)
        ref_lyr = ref_layer_map.get(lyr, "B.Cu" if lyr == "F.Cu" else "F.Cu")
        h_mm = stackup_info["_diel_between"](lyr, ref_lyr)
        if h_mm is None:
            h_mm = stackup_info.get("board_thickness_mm") or 1.51
        t_cu = cu_thick_map.get(lyr, 0.035)
        l_per_mm = trace_l_per_mm(w_mm, h_mm)
        for a, b in zip(uniq_ts, uniq_ts[1:]):
            sub_len = math.hypot(b[1] - a[1], b[2] - a[2])
            if sub_len <= 1e-6:
                continue
            u = _get_node(lyr, a[1], a[2])
            v = _get_node(lyr, b[1], b[2])
            _add_edge(
                u,
                v,
                {
                    "kind": "trace",
                    "layer": lyr,
                    "length_mm": sub_len,
                    "width_mm": w_mm,
                    "l_wheeler_nh": l_per_mm * sub_len,
                    "l_goldfarb_nh": 0.0,
                    "r_ohm": trace_r_ohm(sub_len, w_mm, t_cu),
                },
            )

    # Connect vias across their spanned copper layers + snap to nearby same-layer nodes
    via_nodes: List[Tuple[int, Dict[str, Any]]] = []
    for v in net_vias:
        vx, vy = float(v["x"]), float(v["y"])
        vr = float(v.get("size") or 0.6) / 2.0
        drill = float(v.get("drill") or 0.3)
        vlayers = list(v.get("layers") or [])
        spanned = [l for l in copper_order if _via_spans_layer(vlayers, l, copper_order)]
        if not spanned:
            spanned = list(copper_order)
        layer_nids: List[Tuple[str, int]] = []
        for lyr in spanned:
            vn = _get_node(lyr, vx, vy)
            layer_nids.append((lyr, vn))
            # Snap to nearby segment nodes on same layer within via radius
            for other_nid, (olyr, ox, oy) in enumerate(node_coords):
                if other_nid != vn and olyr == lyr and math.hypot(ox - vx, oy - vy) <= vr + 0.10:
                    _add_edge(
                        vn,
                        other_nid,
                        {
                            "kind": "snap",
                            "layer": lyr,
                            "length_mm": 0.0,
                            "width_mm": 0.0,
                            "l_wheeler_nh": 0.0,
                            "l_goldfarb_nh": 0.0,
                            "r_ohm": 0.0,
                        },
                    )
        # Add inter-layer via edges with Goldfarb inductance
        for i in range(len(layer_nids)):
            la, na = layer_nids[i]
            for j in range(i + 1, len(layer_nids)):
                lb, nb = layer_nids[j]
                h_via = stackup_info["_span_height"](la, lb)
                if h_via is None or h_via <= 0.0:
                    h_via = stackup_info.get("board_thickness_mm") or 1.51
                lv = via_l_nh(h_via, drill)
                _add_edge(
                    na,
                    nb,
                    {
                        "kind": "via",
                        "layers": [la, lb],
                        "length_mm": h_via,
                        "drill_mm": drill,
                        "l_wheeler_nh": 0.0,
                        "l_goldfarb_nh": lv,
                        "r_ohm": 0.001,
                    },
                )
        via_nodes.append((layer_nids[0][1], {**v, "spanned_layers": spanned, "layer_nids": dict(layer_nids)}))

    # Snap pads to touching nodes on their copper layers
    pad_nodes: Dict[Tuple[str, str], int] = {}
    for p in net_pads:
        px, py = float(p["abs_x"]), float(p["abs_y"])
        pw = float(p.get("width") or 0.6)
        ph = float(p.get("height") or 0.6)
        snap_r = max(pw, ph) / 2.0 + 0.15
        p_layers = [l for l in copper_order if p9_adapter._pad_on_copper_layer(p, l)]
        if not p_layers:
            p_layers = ["F.Cu"]
        pn = _get_node(p_layers[0], px, py)
        pad_nodes[(str(p.get("ref") or ""), str(p.get("number") or ""))] = pn
        # If multi-layer (PTH) pad, connect across layers
        for lyr in p_layers[1:]:
            pn2 = _get_node(lyr, px, py)
            _add_edge(
                pn,
                pn2,
                {
                    "kind": "pth_pad",
                    "layer": lyr,
                    "length_mm": 0.0,
                    "width_mm": 0.0,
                    "l_wheeler_nh": 0.0,
                    "l_goldfarb_nh": 0.0,
                    "r_ohm": 0.0,
                },
            )
        for lyr in p_layers:
            target_pn = _get_node(lyr, px, py)
            for other_nid, (olyr, ox, oy) in enumerate(node_coords):
                if other_nid != target_pn and olyr == lyr and math.hypot(ox - px, oy - py) <= snap_r:
                    _add_edge(
                        target_pn,
                        other_nid,
                        {
                            "kind": "snap",
                            "layer": lyr,
                            "length_mm": 0.0,
                            "width_mm": 0.0,
                            "l_wheeler_nh": 0.0,
                            "l_goldfarb_nh": 0.0,
                            "r_ohm": 0.0,
                        },
                    )

    return {
        "net_id": net_id,
        "node_coords": node_coords,
        "adj": adj,
        "pad_nodes": pad_nodes,
        "via_nodes": via_nodes,
    }


def _shortest_routed_path(
    graph: Dict[str, Any], src_node: int, dst_nodes: Set[int]
) -> Optional[Dict[str, Any]]:
    """Dijkstra shortest copper path (by physical length_mm) from `src_node` to any node in `dst_nodes`."""
    if not dst_nodes:
        return None
    if src_node in dst_nodes:
        return {
            "found": True,
            "target_node": src_node,
            "length_mm": 0.0,
            "l_wheeler_nh": 0.0,
            "l_goldfarb_nh": 0.0,
            "r_ohm": 0.0,
            "via_count": 0,
        }
    adj = graph["adj"]
    dist: Dict[int, float] = {src_node: 0.0}
    prev: Dict[int, Tuple[int, Dict[str, Any]]] = {}
    pq: List[Tuple[float, int]] = [(0.0, src_node)]

    hit: Optional[int] = None
    while pq:
        d, u = heapq.heappop(pq)
        if d > dist.get(u, float("inf")) + 1e-12:
            continue
        if u in dst_nodes:
            hit = u
            break
        for v, meta in adj.get(u, ()):
            w = float(meta.get("length_mm", 0.0)) + (0.001 if meta.get("kind") == "via" else 0.0)
            nd = d + w
            if nd < dist.get(v, float("inf")):
                dist[v] = nd
                prev[v] = (u, meta)
                heapq.heappush(pq, (nd, v))

    if hit is None:
        return None

    tot_len = 0.0
    tot_lw = 0.0
    tot_lg = 0.0
    tot_r = 0.0
    via_cnt = 0
    cur = hit
    while cur != src_node:
        pnode, meta = prev[cur]
        tot_len += float(meta.get("length_mm", 0.0))
        tot_lw += float(meta.get("l_wheeler_nh", 0.0))
        tot_lg += float(meta.get("l_goldfarb_nh", 0.0))
        tot_r += float(meta.get("r_ohm", 0.0))
        if meta.get("kind") == "via":
            via_cnt += 1
        cur = pnode

    return {
        "found": True,
        "target_node": hit,
        "length_mm": tot_len,
        "l_wheeler_nh": tot_lw,
        "l_goldfarb_nh": tot_lg,
        "r_ohm": tot_r,
        "via_count": via_cnt,
    }


def _pad_to_plane_return_leg(
    pad: Dict[str, Any],
    gnd_graph: Dict[str, Any],
    plane_layers: Set[str],
) -> Dict[str, Any]:
    """Trace copper stub + return via from a GND pad down to the nearest GND plane layer."""
    key = (str(pad.get("ref") or ""), str(pad.get("number") or ""))
    pnode = gnd_graph["pad_nodes"].get(key)
    px, py = float(pad["abs_x"]), float(pad["abs_y"])
    if pnode is None:
        return {
            "found": False,
            "length_mm": 0.0,
            "l_wheeler_nh": 0.0,
            "l_goldfarb_nh": 0.0,
            "r_ohm": 0.0,
            "via_count": 0,
            "plane_entry_xy": (px, py),
        }
    # If pad itself is already on a GND plane layer, direct connection
    for pl in plane_layers:
        if p9_adapter._pad_on_copper_layer(pad, pl):
            return {
                "found": True,
                "length_mm": 0.0,
                "l_wheeler_nh": 0.0,
                "l_goldfarb_nh": 0.0,
                "r_ohm": 0.0,
                "via_count": 0,
                "plane_entry_xy": (px, py),
            }
    # Target nodes: any node in gnd_graph residing on `plane_layers`
    dst_nodes = {
        nid
        for nid, (lyr, _x, _y) in enumerate(gnd_graph["node_coords"])
        if lyr in plane_layers
    }
    res = _shortest_routed_path(gnd_graph, pnode, dst_nodes)
    if res is None:
        return {
            "found": False,
            "length_mm": 0.0,
            "l_wheeler_nh": 0.0,
            "l_goldfarb_nh": 0.0,
            "r_ohm": 0.0,
            "via_count": 0,
            "plane_entry_xy": (px, py),
        }
    _, ex, ey = gnd_graph["node_coords"][res["target_node"]]
    return {
        **res,
        "plane_entry_xy": (ex, ey),
    }


def _plane_spreading_inductance_nh(
    p1_xy: Tuple[float, float],
    p2_xy: Tuple[float, float],
    h_mm: float,
    via_radius_mm: float = 0.15,
) -> float:
    """Return-plane spreading/closure inductance between two plane return taps (nH).

    Uses parallel-plane via-pair spreading model:
      L_spread = (mu_0 * h / (2 * pi)) * ln(d / r_via)  (when d > r_via)
    with mu_0 / (2*pi) = 0.2 nH/mm.
    """
    d = math.hypot(p2_xy[0] - p1_xy[0], p2_xy[1] - p1_xy[1])
    r = max(0.05, float(via_radius_mm))
    if d <= r:
        return 0.0
    h = max(0.05, float(h_mm))
    return round(0.2 * h * math.log(d / r), 4)


# ---------------------------------------------------------------------------
# (2) LOOP-L-MODEL: 3D Routed Loop Inductance (Hot Loops, Decoupling, Clocks)
# ---------------------------------------------------------------------------


def run_loop_l_model(
    board: Any,
    stackup_info: Dict[str, Any],
    rp_result: Dict[str, Any],
    kh: Dict[str, Any],
    *,
    constraints_hints: Optional[Dict[str, Any]] = None,
) -> Tuple[Dict[str, Any], List[Dict[str, Any]], Dict[str, Dict[str, Any]]]:
    """Run LOOP-L-MODEL computing L_loop = L_Wheeler_trace + L_Goldfarb_via + L_plane_detour (nH).

    Returns (loop_l_report, findings, rail_feed_parasitics_map) where
    `rail_feed_parasitics_map` supplies measured (R_trace, L_loop) to PDN-MODEL.
    """
    hints = constraints_hints or {"clock_nets": set(), "switching_nets": set()}
    is_ground_name = kh["is_ground_name"]
    is_power_net_name = kh["is_power_net_name"]
    match_known_switching = kh["match_known_switching"]
    trace_l_per_mm = kh["trace_inductance_nh_per_mm"]
    via_l_nh = kh["via_inductance_nh"]
    net_names: Dict[int, str] = board.net_names or {}
    segments = (board.tracks or {}).get("segments", [])
    vias = (board.vias or {}).get("vias", [])
    zones = board.zones or []
    ref_layer_map: Dict[str, str] = rp_result.get("reference_layer_map") or {"F.Cu": "B.Cu", "B.Cu": "F.Cu"}
    delta_l_by_net: Dict[str, float] = rp_result.get("delta_l_ret_by_net_nh") or {}

    all_pads: List[Dict[str, Any]] = []
    fp_by_ref: Dict[str, Dict[str, Any]] = {}
    pads_by_fp: Dict[str, List[Dict[str, Any]]] = {}
    for fp in board.footprints or []:
        ref = str(fp.get("reference") or "")
        fp_by_ref[ref] = fp
        fp_pads: List[Dict[str, Any]] = []
        for p in fp.get("pads") or []:
            pc = dict(p)
            pc["ref"] = ref
            nid = int(pc.get("net_number") or 0)
            pc["net_name"] = net_names.get(nid, str(pc.get("net_name") or ""))
            all_pads.append(pc)
            fp_pads.append(pc)
        pads_by_fp[ref] = fp_pads

    # Cache per-net copper graphs lazily
    graph_cache: Dict[int, Dict[str, Any]] = {}

    def _net_graph(nid: int) -> Dict[str, Any]:
        g = graph_cache.get(nid)
        if g is None:
            g = _build_net_copper_graph(nid, segments, vias, all_pads, stackup_info, ref_layer_map, kh)
            graph_cache[nid] = g
        return g

    # Identify GND net(s) and their filled plane layers
    gnd_net_ids = [nid for nid, name in net_names.items() if nid > 0 and is_ground_name(name)]
    gnd_plane_layers: Set[str] = set()
    for z in zones:
        if z.get("is_keepout"):
            continue
        zn = str(z.get("net_name") or net_names.get(int(z.get("net") or 0), ""))
        if zn and is_ground_name(zn):
            gnd_plane_layers.update((z.get("filled_layers") or {}).keys())
            if not z.get("filled_layers"):
                for lyr in z.get("layers") or []:
                    if str(lyr).endswith(".Cu"):
                        gnd_plane_layers.add(str(lyr))
    if not gnd_plane_layers:
        gnd_plane_layers = {"B.Cu"}

    h_default = stackup_info["_diel_between"]("F.Cu", next(iter(gnd_plane_layers)))
    if h_default is None:
        h_default = stackup_info.get("board_thickness_mm") or 1.51

    # Helper to classify footprints
    caps_by_rail: Dict[str, List[Dict[str, Any]]] = {}
    inductors: List[Dict[str, Any]] = []
    ics: List[Dict[str, Any]] = []
    for ref, fp in sorted(fp_by_ref.items()):
        fp_pads = pads_by_fp.get(ref, [])
        if ref.startswith("C") and len(fp_pads) >= 2:
            gnd_pads = [p for p in fp_pads if is_ground_name(p["net_name"])]
            pwr_pads = [p for p in fp_pads if p["net_name"] and not is_ground_name(p["net_name"])]
            if gnd_pads and pwr_pads:
                rail = pwr_pads[0]["net_name"]
                caps_by_rail.setdefault(rail, []).append(
                    {"ref": ref, "fp": fp, "pwr_pad": pwr_pads[0], "gnd_pad": gnd_pads[0]}
                )
        elif ref.startswith("L") and len(fp_pads) >= 2:
            inductors.append({"ref": ref, "fp": fp, "pads": fp_pads})
        elif ref.startswith("U"):
            ics.append({"ref": ref, "fp": fp, "pads": fp_pads})

    switcher_hot_loops: List[Dict[str, Any]] = []
    decoupling_loops: List[Dict[str, Any]] = []
    clock_loops: List[Dict[str, Any]] = []
    findings: List[Dict[str, Any]] = []
    loop_unknowns: List[Dict[str, Any]] = []
    rail_feed_parasitics: Dict[str, Dict[str, Any]] = {}

    _DEVICE_SWITCHER_PIN_MODELS: Dict[str, Dict[str, Set[str]]] = {
        "DSPIC33AK512MPS506": {
            "sw_pins": {"54"},
            "vin_pins": {"53"},
            "gnd_pins": {"55", "65"},
        },
        "DSPIC33AK": {
            "sw_pins": {"54"},
            "vin_pins": {"53"},
            "gnd_pins": {"55", "65"},
        },
    }
    custom_pin_models = hints.get("switcher_pin_models") or {}

    def _lookup_switcher_pin_model(ic_val: str, ic_ref: str) -> Optional[Dict[str, Set[str]]]:
        if ic_ref in custom_pin_models and isinstance(custom_pin_models[ic_ref], dict):
            cm = custom_pin_models[ic_ref]
            return {
                "sw_pins": {str(x) for x in (cm.get("sw_pins") or [])},
                "vin_pins": {str(x) for x in (cm.get("vin_pins") or [])},
                "gnd_pins": {str(x) for x in (cm.get("gnd_pins") or [])},
            }
        v_up = re.sub(r"[^A-Z0-9]", "", ic_val.upper())
        for key, spec_pins in _DEVICE_SWITCHER_PIN_MODELS.items():
            if key in v_up:
                return spec_pins
        return None

    # ------------------------------------------------------------------
    # 2A. Switcher Hot Loops (C_in -> U_reg -> L_sw -> return plane -> C_in)
    # ------------------------------------------------------------------
    switcher_refs: Set[str] = set()
    for ic in ics:
        ref = ic["ref"]
        fp = ic["fp"]
        fp_pads = ic["pads"]
        val = str(fp.get("value") or "")
        lib = str(fp.get("library") or fp.get("footprint") or "")
        dev_pin_model = _lookup_switcher_pin_model(val, ref)
        if dev_pin_model and dev_pin_model.get("sw_pins"):
            sw_pads = [p for p in fp_pads if str(p.get("number")) in dev_pin_model["sw_pins"]]
        else:
            sw_pads = [
                p for p in fp_pads
                if _SW_NET_RE.search(p["net_name"]) or p["net_name"] in hints["switching_nets"]
            ]
        if not sw_pads and not match_known_switching(val, lib):
            continue
        if not sw_pads:
            continue

        switcher_refs.add(ref)
        sw_pad = sw_pads[0]
        sw_net_id = int(sw_pad["net_number"])
        sw_net_name = sw_pad["net_name"]

        # Find switching inductor L_sw connected to SW net
        l_match = None
        for ind in inductors:
            for p in ind["pads"]:
                if int(p["net_number"]) == sw_net_id:
                    other = [op for op in ind["pads"] if op is not p]
                    l_match = {"ref": ind["ref"], "sw_pad": p, "out_pad": other[0] if other else None}
                    break
            if l_match:
                break

        # Find GND pad & VIN pad on switcher using device model first, fallback nearest only when unambiguous
        gnd_pads = [p for p in fp_pads if is_ground_name(p["net_name"])]
        out_net_name = l_match["out_pad"]["net_name"] if (l_match and l_match["out_pad"]) else ""
        vin_candidates = [
            p for p in fp_pads
            if p["net_name"]
            and not is_ground_name(p["net_name"])
            and p["net_name"] != sw_net_name
            and p["net_name"] != out_net_name
            and is_power_net_name(p["net_name"])
        ]
        if not vin_candidates or not gnd_pads or l_match is None:
            continue

        pin_authority = "fallback_nearest_unverified"
        if dev_pin_model:
            model_vin = [p for p in vin_candidates if str(p.get("number")) in dev_pin_model.get("vin_pins", set())]
            model_gnd = [p for p in gnd_pads if str(p.get("number")) in dev_pin_model.get("gnd_pins", set())]
            if model_vin and model_gnd:
                vin_pad = min(
                    model_vin,
                    key=lambda p: _dist2d(
                        float(p["abs_x"]), float(p["abs_y"]), float(sw_pad["abs_x"]), float(sw_pad["abs_y"])
                    ),
                )
                u_gnd_pad = min(
                    model_gnd,
                    key=lambda p: _dist2d(
                        float(p["abs_x"]), float(p["abs_y"]), float(sw_pad["abs_x"]), float(sw_pad["abs_y"])
                    ),
                )
                pin_authority = "device_model"
            else:
                vin_pad = min(
                    vin_candidates,
                    key=lambda p: _dist2d(
                        float(p["abs_x"]), float(p["abs_y"]), float(sw_pad["abs_x"]), float(sw_pad["abs_y"])
                    ),
                )
                u_gnd_pad = min(
                    gnd_pads,
                    key=lambda p: _dist2d(
                        float(p["abs_x"]), float(p["abs_y"]), float(sw_pad["abs_x"]), float(sw_pad["abs_y"])
                    ),
                )
                pin_authority = "device_model_pin_mismatch"
        elif len(vin_candidates) == 1 and len(gnd_pads) == 1:
            vin_pad = vin_candidates[0]
            u_gnd_pad = gnd_pads[0]
            pin_authority = "unique_ic_pin"
        else:
            vin_pad = min(
                vin_candidates,
                key=lambda p: _dist2d(
                    float(p["abs_x"]), float(p["abs_y"]), float(sw_pad["abs_x"]), float(sw_pad["abs_y"])
                ),
            )
            u_gnd_pad = min(
                gnd_pads,
                key=lambda p: _dist2d(
                    float(p["abs_x"]), float(p["abs_y"]), float(sw_pad["abs_x"]), float(sw_pad["abs_y"])
                ),
            )
            pin_authority = "fallback_nearest_unverified"

        if pin_authority not in ("device_model", "unique_ic_pin"):
            loop_unknowns.append(
                {
                    "domain": "loop_l_model",
                    "rule_id": "P13-LOOP-PIN-UNK",
                    "component": ref,
                    "missing_authority": [f"device_switcher_pin_model:{ref}({val})"],
                    "impact": "SIGN_OFF_BLOCKING",
                    "reason": (
                        f"Switcher IC {ref} ({val}) has multiple VIN/GND pins without an authoritative "
                        f"device pin-role model (pin_authority={pin_authority})."
                    ),
                }
            )

        vin_net_id = int(vin_pad["net_number"])
        vin_net_name = vin_pad["net_name"]

        # Find input cap C_in on VIN net (prefer nearest routed/Euclidean to U_reg)
        cin_cands = caps_by_rail.get(vin_net_name) or []
        if not cin_cands:
            continue
        cin = min(
            cin_cands,
            key=lambda c: _dist2d(
                float(c["pwr_pad"]["abs_x"]),
                float(c["pwr_pad"]["abs_y"]),
                float(vin_pad["abs_x"]),
                float(vin_pad["abs_y"]),
            ),
        )

        # Trace VIN leg: C_in.pwr -> U_reg.vin
        vin_graph = _net_graph(vin_net_id)
        vin_src = vin_graph["pad_nodes"].get((cin["ref"], str(cin["pwr_pad"]["number"])))
        vin_dst = vin_graph["pad_nodes"].get((ref, str(vin_pad["number"])))
        vin_path = (
            _shortest_routed_path(vin_graph, vin_src, {vin_dst})
            if (vin_src is not None and vin_dst is not None)
            else None
        )

        # Trace SW leg: U_reg.sw -> L_sw.sw
        sw_graph = _net_graph(sw_net_id)
        sw_src = sw_graph["pad_nodes"].get((ref, str(sw_pad["number"])))
        sw_dst = sw_graph["pad_nodes"].get((l_match["ref"], str(l_match["sw_pad"]["number"])))
        sw_path = (
            _shortest_routed_path(sw_graph, sw_src, {sw_dst})
            if (sw_src is not None and sw_dst is not None)
            else None
        )

        # Trace GND return legs from U_reg.gnd and C_in.gnd to GND plane
        gnd_nid = int(u_gnd_pad["net_number"])
        gnd_graph = _net_graph(gnd_nid)
        u_ret = _pad_to_plane_return_leg(u_gnd_pad, gnd_graph, gnd_plane_layers)
        c_ret = _pad_to_plane_return_leg(cin["gnd_pad"], gnd_graph, gnd_plane_layers)

        l_wheeler = (
            (vin_path["l_wheeler_nh"] if vin_path else 0.0)
            + (sw_path["l_wheeler_nh"] if sw_path else 0.0)
            + u_ret["l_wheeler_nh"]
            + c_ret["l_wheeler_nh"]
        )
        l_goldfarb = (
            (vin_path["l_goldfarb_nh"] if vin_path else 0.0)
            + (sw_path["l_goldfarb_nh"] if sw_path else 0.0)
            + u_ret["l_goldfarb_nh"]
            + c_ret["l_goldfarb_nh"]
        )
        l_spread = _plane_spreading_inductance_nh(
            u_ret["plane_entry_xy"], c_ret["plane_entry_xy"], h_default
        )
        l_slot = delta_l_by_net.get(sw_net_name, 0.0) + delta_l_by_net.get(vin_net_name, 0.0)
        l_plane_detour = l_spread + l_slot
        l_loop = l_wheeler + l_goldfarb + l_plane_detour

        routed_len_mm = (
            (vin_path["length_mm"] if vin_path else 0.0)
            + (sw_path["length_mm"] if sw_path else 0.0)
            + u_ret["length_mm"]
            + c_ret["length_mm"]
        )
        via_count = (
            (vin_path["via_count"] if vin_path else 0)
            + (sw_path["via_count"] if sw_path else 0)
            + u_ret["via_count"]
            + c_ret["via_count"]
        )

        missing_legs: List[str] = []
        if not vin_path:
            missing_legs.append("vin_path")
        if not sw_path:
            missing_legs.append("sw_path")
        if not u_ret["found"]:
            missing_legs.append("u_gnd_return")
        if not c_ret["found"]:
            missing_legs.append("cin_gnd_return")
        hot_complete = len(missing_legs) == 0

        rec = {
            "loop_class": "switcher_hot_loop",
            "regulator_ref": ref,
            "input_cap_ref": cin["ref"],
            "inductor_ref": l_match["ref"],
            "pin_authority": pin_authority,
            "sw_pin": str(sw_pad.get("number") or ""),
            "vin_pin": str(vin_pad.get("number") or ""),
            "gnd_pin": str(u_gnd_pad.get("number") or ""),
            "nets": sorted({vin_net_name, sw_net_name, u_gnd_pad["net_name"]}),
            "routed_path_complete": hot_complete,
            "missing_legs": missing_legs,
            "routed_length_mm": round(routed_len_mm, 3),
            "plane_return_span_mm": round(
                _dist2d(*u_ret["plane_entry_xy"], *c_ret["plane_entry_xy"]), 3
            ),
            "via_count": via_count,
            "l_wheeler_trace_nh": round(l_wheeler, 4),
            "l_goldfarb_via_nh": round(l_goldfarb, 4),
            "l_plane_detour_nh": round(l_plane_detour, 4),
            "l_loop_nh": round(l_loop, 4),
        }
        switcher_hot_loops.append(rec)

        if not hot_complete:
            loop_unknowns.append(
                {
                    "domain": "loop_l_model",
                    "rule_id": "P13-LOOP-INCOMPLETE",
                    "component": ref,
                    "missing_authority": [f"complete_routed_hot_loop:{ref}:{','.join(missing_legs)}"],
                    "impact": "SIGN_OFF_BLOCKING",
                    "reason": (
                        f"Switcher hot-loop {ref} ({cin['ref']}-{ref}-{l_match['ref']}) has incomplete routed "
                        f"path (missing_legs={missing_legs}); unrouted legs must NOT be treated as 0 nH PASS."
                    ),
                }
            )

        if l_loop > HOT_LOOP_WARN_NH:
            sev = "error" if l_loop > HOT_LOOP_ERR_NH else "warning"
            findings.append(
                {
                    "rule_id": "LOOP-HOT-001",
                    "legacy_rule_alias": "SW-003",
                    "model_id": "LOOP-L-MODEL",
                    "verification_tier": VERIFICATION_TIER,
                    "category": "hot_loop",
                    "severity": sev,
                    "summary": (
                        f"Excessive 3D switcher hot-loop inductance on {ref} ({cin['ref']}-{ref}-{l_match['ref']}): "
                        f"L_loop={l_loop:.2f}nH (trace={l_wheeler:.2f}nH, via={l_goldfarb:.2f}nH, "
                        f"plane={l_plane_detour:.2f}nH)"
                    ),
                    "nets": rec["nets"],
                    "components": sorted({ref, cin["ref"], l_match["ref"]}),
                    "layer": "3D",
                    "metrics": rec,
                }
            )

    # ------------------------------------------------------------------
    # 2B. IC Decoupling Loops (IC power/GND pin <-> nearest decoupling cap)
    # ------------------------------------------------------------------
    for ic in ics:
        ref = ic["ref"]
        if ref in switcher_refs:
            continue
        fp_pads = ic["pads"]
        ic_gnd_pads = [p for p in fp_pads if is_ground_name(p["net_name"])]
        ic_pwr_pads = [
            p for p in fp_pads
            if p["net_name"] and not is_ground_name(p["net_name"]) and is_power_net_name(p["net_name"])
        ]
        if not ic_gnd_pads or not ic_pwr_pads:
            continue
        ic_gnd_pad = ic_gnd_pads[0]
        gnd_graph = _net_graph(int(ic_gnd_pad["net_number"]))
        ic_ret = _pad_to_plane_return_leg(ic_gnd_pad, gnd_graph, gnd_plane_layers)

        seen_rails: Set[str] = set()
        for pwr_pad in ic_pwr_pads:
            rail = pwr_pad["net_name"]
            if rail in seen_rails:
                continue
            seen_rails.add(rail)
            rail_nid = int(pwr_pad["net_number"])
            rail_caps = caps_by_rail.get(rail) or []
            if not rail_caps:
                continue
            rail_graph = _net_graph(rail_nid)
            ic_pnode = rail_graph["pad_nodes"].get((ref, str(pwr_pad["number"])))

            # Evaluate routed loop inductance to each cap on this rail
            cap_evals: List[Dict[str, Any]] = []
            for cap in rail_caps:
                c_pnode = rail_graph["pad_nodes"].get((cap["ref"], str(cap["pwr_pad"]["number"])))
                p_path = (
                    _shortest_routed_path(rail_graph, ic_pnode, {c_pnode})
                    if (ic_pnode is not None and c_pnode is not None)
                    else None
                )
                c_ret = _pad_to_plane_return_leg(cap["gnd_pad"], gnd_graph, gnd_plane_layers)
                euclid_mm = _dist2d(
                    float(pwr_pad["abs_x"]),
                    float(pwr_pad["abs_y"]),
                    float(cap["pwr_pad"]["abs_x"]),
                    float(cap["pwr_pad"]["abs_y"]),
                )
                lw = (p_path["l_wheeler_nh"] if p_path else 0.0) + ic_ret["l_wheeler_nh"] + c_ret["l_wheeler_nh"]
                lg = (p_path["l_goldfarb_nh"] if p_path else 0.0) + ic_ret["l_goldfarb_nh"] + c_ret["l_goldfarb_nh"]
                l_spread = _plane_spreading_inductance_nh(
                    ic_ret["plane_entry_xy"], c_ret["plane_entry_xy"], h_default
                )
                l_detour = l_spread + delta_l_by_net.get(rail, 0.0)
                l_tot = lw + lg + l_detour
                r_tot = (p_path["r_ohm"] if p_path else 0.0) + ic_ret["r_ohm"] + c_ret["r_ohm"]
                cap_evals.append(
                    {
                        "cap_ref": cap["ref"],
                        "euclid_mm": euclid_mm,
                        "routed_length_mm": (p_path["length_mm"] if p_path else 0.0)
                        + ic_ret["length_mm"]
                        + c_ret["length_mm"],
                        "routed_path_complete": bool(p_path and ic_ret["found"] and c_ret["found"]),
                        "via_count": (p_path["via_count"] if p_path else 0)
                        + ic_ret["via_count"]
                        + c_ret["via_count"],
                        "l_wheeler_trace_nh": lw,
                        "l_goldfarb_via_nh": lg,
                        "l_plane_detour_nh": l_detour,
                        "l_loop_nh": l_tot,
                        "r_trace_ohm": r_tot,
                    }
                )

            # Nearest decoupling cap loop determines local high-frequency loop L
            best_cap = min(cap_evals, key=lambda c: (not c["routed_path_complete"], c["l_loop_nh"], c["euclid_mm"]))
            # Remote bulk/regulator cap feed (furthest cap or regulator-side cap) for distributed PDN feed R/L
            remote_cands = [c for c in cap_evals if c["euclid_mm"] > DECOUP_LOCAL_MAX_EUCLID_MM]
            feed_cap = (
                min(remote_cands, key=lambda c: c["euclid_mm"])
                if remote_cands
                else best_cap
            )
            rail_feed_parasitics[rail] = {
                "worst_ic_ref": ref,
                "nearest_cap_ref": best_cap["cap_ref"],
                "feed_cap_ref": feed_cap["cap_ref"],
                "r_trace_ohm": round(feed_cap["r_trace_ohm"], 6),
                "l_loop_nh": round(feed_cap["l_loop_nh"], 4),
                "l_loop_h": feed_cap["l_loop_nh"] * 1e-9,
                "cap_evals": cap_evals,
            }

            rec = {
                "loop_class": "decoupling_loop",
                "ic_ref": ref,
                "cap_ref": best_cap["cap_ref"],
                "rail_net": rail,
                "nets": sorted({rail, ic_gnd_pad["net_name"]}),
                "euclid_mm": round(best_cap["euclid_mm"], 3),
                "routed_path_complete": best_cap["routed_path_complete"],
                "routed_length_mm": round(best_cap["routed_length_mm"], 3),
                "via_count": best_cap["via_count"],
                "l_wheeler_trace_nh": round(best_cap["l_wheeler_trace_nh"], 4),
                "l_goldfarb_via_nh": round(best_cap["l_goldfarb_via_nh"], 4),
                "l_plane_detour_nh": round(best_cap["l_plane_detour_nh"], 4),
                "l_loop_nh": round(best_cap["l_loop_nh"], 4),
                "r_trace_ohm": round(best_cap["r_trace_ohm"], 6),
            }
            decoupling_loops.append(rec)

            if not best_cap["routed_path_complete"]:
                loop_unknowns.append(
                    {
                        "domain": "loop_l_model",
                        "rule_id": "P13-LOOP-INCOMPLETE",
                        "component": ref,
                        "rail": rail,
                        "missing_authority": [f"complete_routed_decoupling_loop:{ref}:{rail}"],
                        "impact": "SIGN_OFF_BLOCKING",
                        "reason": (
                            f"Decoupling loop for {ref} on {rail} (nearest cap {best_cap['cap_ref']}) has "
                            f"incomplete routed path; unrouted legs must NOT be treated as 0 nH PASS."
                        ),
                    }
                )

            if best_cap["l_loop_nh"] > DECOUP_LOOP_WARN_NH:
                sev = "error" if best_cap["l_loop_nh"] > DECOUP_LOOP_ERR_NH else "warning"
                findings.append(
                    {
                        "rule_id": "LOOP-DEC-001",
                        "legacy_rule_alias": "DC-002",
                        "model_id": "LOOP-L-MODEL",
                        "verification_tier": VERIFICATION_TIER,
                        "category": "decoupling_loop",
                        "severity": sev,
                        "summary": (
                            f"Excessive 3D decoupling loop inductance for {ref} on {rail} "
                            f"(nearest cap {best_cap['cap_ref']} at {best_cap['euclid_mm']:.1f}mm): "
                            f"L_loop={best_cap['l_loop_nh']:.2f}nH"
                        ),
                        "nets": rec["nets"],
                        "components": sorted({ref, best_cap["cap_ref"]}),
                        "layer": "3D",
                        "metrics": rec,
                    }
                )

    # ------------------------------------------------------------------
    # 2C. Clock Loops (routed segments + vias + RP-MODEL slot detour)
    # ------------------------------------------------------------------
    for nid, nname in sorted(net_names.items()):
        if nid <= 0 or not nname or is_ground_name(nname) or is_power_net_name(nname):
            continue
        if not (nname in hints["clock_nets"] or _CLOCK_NET_RE.search(nname)):
            continue
        nsegs = [s for s in segments if int(s.get("net") or 0) == nid]
        nvias = [v for v in vias if int(v.get("net") or 0) == nid]
        if not nsegs:
            continue
        lw = 0.0
        tot_len = 0.0
        for s in nsegs:
            lyr = str(s.get("layer") or "F.Cu")
            rl = ref_layer_map.get(lyr, "B.Cu" if lyr == "F.Cu" else "F.Cu")
            h_mm = stackup_info["_diel_between"](lyr, rl) or h_default
            slen = math.hypot(float(s["x2"]) - float(s["x1"]), float(s["y2"]) - float(s["y1"]))
            tot_len += slen
            lw += trace_l_per_mm(float(s.get("width") or 0.20), h_mm) * slen
        lg = 0.0
        for v in nvias:
            vlayers = [str(l) for l in (v.get("layers") or []) if str(l).endswith(".Cu")]
            h_via = (
                stackup_info["_span_height"](vlayers[0], vlayers[-1])
                if len(vlayers) >= 2
                else stackup_info.get("board_thickness_mm")
            ) or h_default
            lg += via_l_nh(h_via, float(v.get("drill") or 0.3))
        l_detour = delta_l_by_net.get(nname, 0.0)
        l_loop = lw + lg + l_detour
        clk_rec = {
            "loop_class": "clock_loop",
            "net": nname,
            "routed_length_mm": round(tot_len, 3),
            "via_count": len(nvias),
            "l_wheeler_trace_nh": round(lw, 4),
            "l_goldfarb_via_nh": round(lg, 4),
            "l_plane_detour_nh": round(l_detour, 4),
            "l_loop_nh": round(l_loop, 4),
        }
        clock_loops.append(clk_rec)
        if l_detour > 0.0:
            findings.append(
                {
                    "rule_id": "LOOP-CLK-001",
                    "model_id": "LOOP-L-MODEL",
                    "verification_tier": VERIFICATION_TIER,
                    "category": "clock_loop",
                    "severity": "error" if l_detour >= 3.0 else "warning",
                    "summary": (
                        f"Clock loop {nname} inductance degraded by plane-slot detour: "
                        f"L_loop={l_loop:.2f}nH (delta_L_detour=+{l_detour:.2f}nH)"
                    ),
                    "nets": [nname],
                    "components": [],
                    "layer": "3D",
                    "metrics": clk_rec,
                }
            )

    if any(f["severity"] == "error" for f in findings):
        status = "FAIL"
    elif loop_unknowns:
        status = "UNKNOWN"
    elif findings:
        status = "WARN"
    else:
        status = "PASS"
    loop_report = {
        "verification_tier": VERIFICATION_TIER,
        "model_id": "LOOP-L-MODEL",
        "status": status,
        "unknowns": loop_unknowns,
        "switcher_hot_loops": switcher_hot_loops,
        "decoupling_loops": decoupling_loops,
        "clock_loops": clock_loops,
        "counts": {
            "switcher_hot_loops": len(switcher_hot_loops),
            "decoupling_loops": len(decoupling_loops),
            "clock_loops": len(clock_loops),
        },
    }
    return loop_report, findings, rail_feed_parasitics


# ---------------------------------------------------------------------------
# (2b) SI-SKEW-MODEL: Stackup-Aware Differential-Pair Length & Time Skew
# ---------------------------------------------------------------------------


def run_si_skew_model(
    board: Any,
    stackup_info: Dict[str, Any],
    kh: Dict[str, Any],
    *,
    constraints_hints: Optional[Dict[str, Any]] = None,
) -> Tuple[Dict[str, Any], List[Dict[str, Any]], List[Dict[str, Any]]]:
    """Evaluate differential-pair routed length & propagation-delay skew (ps)."""
    hints = constraints_hints or {"diff_pairs": []}
    net_names: Dict[int, str] = board.net_names or {}
    segments = (board.tracks or {}).get("segments", [])
    vias = (board.vias or {}).get("vias", [])
    protocols = kh["DIFF_PAIR_PROTOCOLS"]
    prop_delay_ms = kh["propagation_delay_ps_per_mm"]
    diff_cm_v = kh["diff_pair_cm_voltage"]

    name_to_id = {name: nid for nid, name in net_names.items() if nid > 0 and name}

    # Discover differential pairs from constraints hints + net naming patterns
    pairs: Dict[Tuple[str, str], Dict[str, Any]] = {}
    for pnet, nnet, max_skew, proto in hints.get("diff_pairs") or []:
        if pnet in name_to_id and nnet in name_to_id:
            key = tuple(sorted((pnet, nnet)))
            pairs[key] = {
                "positive": pnet,
                "negative": nnet,
                "protocol": proto,
                "max_skew_ps": float(max_skew),
                "source": "constraints",
            }

    for nname in sorted(name_to_id.keys()):
        for pat, neg_suffix, proto_hint in _DIFF_PAIR_PATTERNS:
            m = pat.match(nname)
            if not m:
                continue
            cand_neg = m.group(1) + neg_suffix
            if cand_neg in name_to_id and cand_neg != nname:
                key = tuple(sorted((nname, cand_neg)))
                if key not in pairs:
                    up = nname.upper()
                    if "USB" in up:
                        proto = "USB"
                        proto_explicit = True
                    elif any(tok in up for tok in ("ETH", "MDI", "RGMII", "RMII", "100BASE", "1000BASE")):
                        proto = "Ethernet"
                        proto_explicit = True
                    elif "HDMI" in up or "TMDS" in up:
                        proto = "HDMI"
                        proto_explicit = True
                    elif "LVDS" in up:
                        proto = "LVDS"
                        proto_explicit = True
                    elif "CAN" in up or proto_hint == "CAN":
                        proto = "CAN"
                        proto_explicit = True
                    else:
                        # G4: Do NOT classify generic _P/_N nets as Ethernet without explicit evidence!
                        proto = "UNKNOWN_GENERIC_DIFF_PAIR"
                        proto_explicit = False
                    if proto_explicit:
                        spec = protocols.get(proto, {"max_skew_ps": 50.0})
                        pairs[key] = {
                            "positive": nname,
                            "negative": cand_neg,
                            "protocol": proto,
                            "max_skew_ps": float(spec["max_skew_ps"]),
                            "source": "net_name_pair",
                            "protocol_classified": True,
                        }
                    else:
                        pairs[key] = {
                            "positive": nname,
                            "negative": cand_neg,
                            "protocol": proto,
                            "max_skew_ps": None,
                            "source": "net_name_generic_unclassified",
                            "protocol_classified": False,
                        }
                break

    findings: List[Dict[str, Any]] = []
    unknowns: List[Dict[str, Any]] = []
    pair_results: List[Dict[str, Any]] = []

    if not pairs:
        return (
            {
                "verification_tier": VERIFICATION_TIER,
                "model_id": "SI-SKEW-MODEL",
                "status": "PASS",
                "pairs": [],
            },
            findings,
            unknowns,
        )

    if not stackup_info["authoritative"] or stackup_info.get("dielectric_er") is None:
        unknowns.append(
            {
                "domain": "si_skew_model",
                "rule_id": "P13-SI-UNK-STACKUP",
                "missing_authority": ["explicit_pcb_stackup_er"],
                "impact": "SIGN_OFF_BLOCKING",
                "reason": "Explicit dielectric epsilon_r missing; differential-pair delay/skew cannot be certified.",
            }
        )
        return (
            {
                "verification_tier": VERIFICATION_TIER,
                "model_id": "SI-SKEW-MODEL",
                "status": "UNKNOWN",
                "pairs": [],
            },
            findings,
            unknowns,
        )

    er = float(stackup_info["dielectric_er"])
    delay_outer_ps_mm = prop_delay_ms(er)
    delay_inner_ps_mm = math.sqrt(er) / 0.299792458
    h_board = float(stackup_info.get("board_thickness_mm") or 1.51)

    def _net_len_and_delay(net_name: str) -> Tuple[float, float, int]:
        nid = name_to_id[net_name]
        tot_len = 0.0
        tot_delay_ps = 0.0
        for s in segments:
            if int(s.get("net") or 0) != nid:
                continue
            slen = math.hypot(float(s["x2"]) - float(s["x1"]), float(s["y2"]) - float(s["y1"]))
            lyr = str(s.get("layer") or "F.Cu")
            d_rate = delay_outer_ps_mm if lyr in ("F.Cu", "B.Cu") else delay_inner_ps_mm
            tot_len += slen
            tot_delay_ps += slen * d_rate
        nvias = sum(1 for v in vias if int(v.get("net") or 0) == nid)
        tot_delay_ps += nvias * h_board * delay_inner_ps_mm
        return tot_len, tot_delay_ps, nvias

    for key in sorted(pairs.keys()):
        pinfo = pairs[key]
        pnet, nnet = pinfo["positive"], pinfo["negative"]
        lp, dp_ps, vp = _net_len_and_delay(pnet)
        ln, dn_ps, vn = _net_len_and_delay(nnet)
        delta_mm = abs(lp - ln)
        skew_ps = abs(dp_ps - dn_ps)
        max_skew = pinfo.get("max_skew_ps")
        is_classified = pinfo.get("protocol_classified", True) and (max_skew is not None)

        if not is_classified:
            rec = {
                "positive": pnet,
                "negative": nnet,
                "protocol": pinfo["protocol"],
                "source": pinfo.get("source", "net_name_generic_unclassified"),
                "length_pos_mm": round(lp, 3),
                "length_neg_mm": round(ln, 3),
                "delta_length_mm": round(delta_mm, 3),
                "delay_pos_ps": round(dp_ps, 2),
                "delay_neg_ps": round(dn_ps, 2),
                "skew_ps": round(skew_ps, 2),
                "max_skew_ps": None,
                "epsilon_r": er,
                "v_cm_proxy_v": None,
                "via_count_pos": vp,
                "via_count_neg": vn,
                "exceeds_budget": None,
                "status": "UNKNOWN",
            }
            pair_results.append(rec)
            unknowns.append(
                {
                    "domain": "si_skew_model",
                    "rule_id": "P13-SI-UNK-PROTOCOL",
                    "nets": sorted([pnet, nnet]),
                    "missing_authority": [f"explicit_diff_pair_protocol_and_skew_budget:{pnet}/{nnet}"],
                    "impact": "ADVISORY",
                    "reason": (
                        f"Generic differential pair {pnet}/{nnet} has no explicit protocol evidence "
                        "(refusing to assume Ethernet or fabricate a 50 ps skew limit)."
                    ),
                }
            )
            continue

        proto_spec = protocols.get(pinfo["protocol"], {"v_diff": 0.4, "rise_time_ns": 0.5})
        v_cm = diff_cm_v(
            float(proto_spec.get("v_diff", 0.4)),
            skew_ps,
            float(proto_spec.get("rise_time_ns", 0.5)) * 1000.0,
        )
        exceeds = skew_ps > max_skew
        rec = {
            "positive": pnet,
            "negative": nnet,
            "protocol": pinfo["protocol"],
            "source": pinfo.get("source", "net_name_pair"),
            "length_pos_mm": round(lp, 3),
            "length_neg_mm": round(ln, 3),
            "delta_length_mm": round(delta_mm, 3),
            "delay_pos_ps": round(dp_ps, 2),
            "delay_neg_ps": round(dn_ps, 2),
            "skew_ps": round(skew_ps, 2),
            "max_skew_ps": round(max_skew, 2),
            "epsilon_r": er,
            "v_cm_proxy_v": round(v_cm, 4),
            "via_count_pos": vp,
            "via_count_neg": vn,
            "exceeds_budget": exceeds,
            "status": "FAIL" if exceeds else "PASS",
        }
        pair_results.append(rec)
        if exceeds:
            findings.append(
                {
                    "rule_id": "SI-SKEW-001",
                    "legacy_rule_alias": "DP-001",
                    "model_id": "SI-SKEW-MODEL",
                    "verification_tier": VERIFICATION_TIER,
                    "category": "diff_pair_skew",
                    "severity": "error",
                    "summary": (
                        f"Diff-pair skew violation on {pnet}/{nnet} ({pinfo['protocol']}): "
                        f"delta={delta_mm:.2f}mm -> skew={skew_ps:.1f}ps > {max_skew:.1f}ps"
                    ),
                    "nets": sorted([pnet, nnet]),
                    "components": [],
                    "layer": "F.Cu",
                    "metrics": rec,
                }
            )

    if findings:
        status = "FAIL"
    elif any(pr.get("status") == "UNKNOWN" for pr in pair_results):
        status = "UNKNOWN"
    else:
        status = "PASS"
    return (
        {
            "verification_tier": VERIFICATION_TIER,
            "model_id": "SI-SKEW-MODEL",
            "status": status,
            "pairs": pair_results,
        },
        findings,
        unknowns,
    )


# ---------------------------------------------------------------------------
# (3) PDN-MODEL: Distributed Lumped PDN & E12 SRF-Matched MLCC Synthesis
# ---------------------------------------------------------------------------


ALLOWED_PDN_CAP_KEYS: frozenset[str] = frozenset({
    "farads",
    "esr_ohm",
    "esl_h",
    "ref",
    "package",
    "value",
    "net",
    "ic_ref",
    "distance_mm",
    "srf_hz",
    "role",
    "location",
    "x",
    "y",
})


def validate_pdn_cap_list(caps: Sequence[Dict[str, Any]], *, role: str = "pdn_caps") -> List[Dict[str, Any]]:
    """Fail-closed PDN capacitor schema validator (R4 G4).

    Rejects unknown keys (e.g. 'c_f' instead of 'farads'), missing/non-positive/non-finite
    'farads', negative or non-finite 'esr_ohm'/'esl_h', or boolean values so capacitors
    can never be silently dropped.
    """
    validated: List[Dict[str, Any]] = []
    for idx, cap in enumerate(caps):
        if not isinstance(cap, dict):
            raise ValueError(f"{role}[{idx}] must be a dict, got {type(cap).__name__}")
        unknown = sorted(set(cap.keys()) - ALLOWED_PDN_CAP_KEYS)
        if unknown:
            raise ValueError(
                f"Unknown PDN capacitor schema keys in {role}[{idx}]: {unknown} "
                f"(allowed keys: {sorted(ALLOWED_PDN_CAP_KEYS)}; use 'farads', 'esr_ohm', 'esl_h')"
            )
        if "farads" not in cap:
            raise ValueError(f"Missing required 'farads' key in {role}[{idx}]")
        c_raw = cap["farads"]
        if isinstance(c_raw, bool) or not isinstance(c_raw, (int, float)) or not math.isfinite(float(c_raw)) or float(c_raw) <= 0.0:
            raise ValueError(f"Invalid 'farads' in {role}[{idx}]: {c_raw!r} (must be finite > 0)")
        esr_raw = cap.get("esr_ohm", 0.1)
        if isinstance(esr_raw, bool) or not isinstance(esr_raw, (int, float)) or not math.isfinite(float(esr_raw)) or float(esr_raw) < 0.0:
            raise ValueError(f"Invalid 'esr_ohm' in {role}[{idx}]: {esr_raw!r} (must be finite >= 0)")
        esl_raw = cap.get("esl_h", 1.0e-9)
        if isinstance(esl_raw, bool) or not isinstance(esl_raw, (int, float)) or not math.isfinite(float(esl_raw)) or float(esl_raw) < 0.0:
            raise ValueError(f"Invalid 'esl_h' in {role}[{idx}]: {esl_raw!r} (must be finite >= 0)")
        norm = dict(cap)
        norm["farads"] = float(c_raw)
        norm["esr_ohm"] = float(esr_raw)
        norm["esl_h"] = float(esl_raw)
        validated.append(norm)
    return validated


def _validate_nonneg_finite(val: Any, name: str) -> float:
    if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)) or float(val) < 0.0:
        raise ValueError(f"Invalid {name}: {val!r} (must be finite >= 0)")
    return float(val)


def verify_pdn_spice_deck_parity(
    deck_text: str,
    *,
    reg_caps: Sequence[Dict[str, Any]],
    local_caps: Sequence[Dict[str, Any]],
    plane_cap_f: float = 0.0,
) -> Dict[str, Any]:
    """Verify 1-to-1 capacitor count, ref comments, and C/ESR/ESL value parity between analytical PDN and SPICE deck."""
    v_reg = validate_pdn_cap_list(reg_caps, role="reg_caps")
    v_loc = validate_pdn_cap_list(local_caps, role="local_caps")
    c_pl = _validate_nonneg_finite(plane_cap_f, "plane_cap_f")

    reg_c_matches = re.findall(r"^C_reg_cap_(\d+)\s+\S+\s+0\s+(\S+)", deck_text, flags=re.MULTILINE)
    ic_c_matches = re.findall(r"^C_ic_cap_(\d+)\s+\S+\s+0\s+(\S+)", deck_text, flags=re.MULTILINE)
    plane_matches = re.findall(r"^C_plane\s+\S+\s+0\s+(\S+)", deck_text, flags=re.MULTILINE)

    errs: List[str] = []
    if len(reg_c_matches) != len(v_reg):
        errs.append(f"reg_cap_count_mismatch: analytical={len(v_reg)}, spice={len(reg_c_matches)}")
    else:
        for (idx_s, val_s), cap in zip(reg_c_matches, v_reg):
            sp_c = float(val_s)
            if abs(sp_c - cap["farads"]) / max(cap["farads"], 1e-30) > 1e-4:
                errs.append(f"reg_cap_{idx_s}_value_mismatch: analytical={cap['farads']}, spice={sp_c}")

    if len(ic_c_matches) != len(v_loc):
        errs.append(f"local_cap_count_mismatch: analytical={len(v_loc)}, spice={len(ic_c_matches)}")
    else:
        for (idx_s, val_s), cap in zip(ic_c_matches, v_loc):
            sp_c = float(val_s)
            if abs(sp_c - cap["farads"]) / max(cap["farads"], 1e-30) > 1e-4:
                errs.append(f"local_cap_{idx_s}_value_mismatch: analytical={cap['farads']}, spice={sp_c}")

    if c_pl > 0.0:
        if len(plane_matches) != 1:
            errs.append(f"plane_cap_missing_in_spice: expected=1, got={len(plane_matches)}")
        else:
            sp_pl = float(plane_matches[0])
            if abs(sp_pl - c_pl) / max(c_pl, 1e-30) > 1e-4:
                errs.append(f"plane_cap_value_mismatch: analytical={c_pl}, spice={sp_pl}")
    elif plane_matches:
        errs.append(f"unexpected_plane_cap_in_spice: count={len(plane_matches)}")

    return {
        "parity_ok": len(errs) == 0,
        "errors": errs,
        "reg_cap_count": len(v_reg),
        "local_cap_count": len(v_loc),
        "plane_cap_present": c_pl > 0.0,
    }


def _eval_cap_branch_z(freq_hz: float, cap: Dict[str, Any]) -> complex:
    omega = 2.0 * math.pi * freq_hz
    c_f = float(cap["farads"])
    esr = float(cap.get("esr_ohm", 0.1))
    esl = float(cap.get("esl_h", 1.0e-9))
    return complex(esr, omega * esl - 1.0 / (omega * c_f))


def _eval_parallel_z(branches: Sequence[complex]) -> Optional[complex]:
    if not branches:
        return None
    y_tot = 0j
    for z in branches:
        if z == 0j:
            return 0j
        y_tot += 1.0 / z
    if y_tot == 0j:
        return None
    return 1.0 / y_tot


def evaluate_distributed_pdn_at_freq(
    freq_hz: float,
    *,
    reg_caps: Sequence[Dict[str, Any]],
    local_caps: Sequence[Dict[str, Any]],
    r_trace_ohm: float,
    l_loop_h: float,
    plane_cap_f: float = 0.0,
    plane_esr_ohm: float = PLANE_CAP_DEFAULT_ESR_OHM,
    plane_esl_h: float = PLANE_CAP_DEFAULT_ESL_H,
    vrm_r_ohm: Optional[float] = None,
    vrm_l_h: Optional[float] = None,
) -> Tuple[Optional[complex], Optional[complex]]:
    """Evaluate exact analytical distributed PDN impedance (Z_IC(f), Z_reg(f)) at a single frequency."""
    f = float(freq_hz)
    omega = 2.0 * math.pi * f
    valid_reg = validate_pdn_cap_list(reg_caps, role="reg_caps")
    valid_local = validate_pdn_cap_list(local_caps, role="local_caps")
    r_tr = _validate_nonneg_finite(r_trace_ohm, "r_trace_ohm")
    l_lp = _validate_nonneg_finite(l_loop_h, "l_loop_h")
    c_pl = _validate_nonneg_finite(plane_cap_f, "plane_cap_f")

    reg_branches = [_eval_cap_branch_z(f, c) for c in valid_reg]
    if c_pl > 0.0:
        reg_branches.append(complex(plane_esr_ohm, omega * plane_esl_h - 1.0 / (omega * c_pl)))
    if vrm_r_ohm is not None and vrm_r_ohm > 0.0:
        reg_branches.append(complex(float(vrm_r_ohm), omega * float(vrm_l_h or 0.0)))

    z_reg = _eval_parallel_z(reg_branches)
    z_feed = complex(r_tr, omega * l_lp)
    z_remote = (z_reg + z_feed) if z_reg is not None else None

    local_branches = [_eval_cap_branch_z(f, c) for c in valid_local]
    z_local = _eval_parallel_z(local_branches)

    ic_branches = [z for z in (z_local, z_remote) if z is not None]
    z_ic = _eval_parallel_z(ic_branches)
    return z_ic, z_reg


def compute_distributed_pdn_sweep(
    *,
    reg_caps: Sequence[Dict[str, Any]],
    local_caps: Sequence[Dict[str, Any]],
    r_trace_ohm: float,
    l_loop_h: float,
    plane_cap_f: float = 0.0,
    plane_esr_ohm: float = PLANE_CAP_DEFAULT_ESR_OHM,
    plane_esl_h: float = PLANE_CAP_DEFAULT_ESL_H,
    vrm_r_ohm: Optional[float] = None,
    vrm_l_h: Optional[float] = None,
    freq_start_hz: float = PDN_FREQ_START_HZ,
    freq_stop_hz: float = PDN_FREQ_STOP_HZ,
    points_per_decade: int = PDN_POINTS_PER_DECADE,
    z_target_ohm: Optional[float] = None,
    f_eval_min_hz: float = 1e6,
    f_eval_max_hz: float = 100e6,
) -> Dict[str, Any]:
    """Analytical distributed PDN sweep: Z_IC(f) = Z_local || (Z_reg + R_trace + j*w*L_loop).

    Matches the exact lumped topology emitted by `generate_pdn_spice_deck()`.
    """
    valid_reg = validate_pdn_cap_list(reg_caps, role="reg_caps")
    valid_local = validate_pdn_cap_list(local_caps, role="local_caps")
    r_tr = _validate_nonneg_finite(r_trace_ohm, "r_trace_ohm")
    l_lp = _validate_nonneg_finite(l_loop_h, "l_loop_h")
    c_pl = _validate_nonneg_finite(plane_cap_f, "plane_cap_f")

    def _validate_pos_finite(val: Any, name: str) -> float:
        if isinstance(val, bool) or not isinstance(val, (int, float)):
            raise ValueError(f"{name} must be a finite positive number, got {val!r}")
        fv = float(val)
        if not math.isfinite(fv) or fv <= 0.0:
            raise ValueError(f"{name} must be finite and > 0, got {val!r}")
        return fv

    f_start = _validate_pos_finite(freq_start_hz, "freq_start_hz")
    f_stop = _validate_pos_finite(freq_stop_hz, "freq_stop_hz")
    if f_start >= f_stop:
        raise ValueError(f"Invalid sweep range: freq_start_hz ({f_start}) >= freq_stop_hz ({f_stop})")
    f_emin = _validate_pos_finite(f_eval_min_hz, "f_eval_min_hz")
    f_emax = _validate_pos_finite(f_eval_max_hz, "f_eval_max_hz")
    if f_emin >= f_emax:
        raise ValueError(f"Invalid evaluation band: f_eval_min_hz ({f_emin}) >= f_eval_max_hz ({f_emax})")
    if f_emax < f_start or f_emin > f_stop:
        raise ValueError(
            f"Evaluation band [{f_emin}, {f_emax}] Hz does not overlap sweep range [{f_start}, {f_stop}] Hz"
        )
    if z_target_ohm is not None:
        z_target_ohm = _validate_pos_finite(z_target_ohm, "z_target_ohm")
    if isinstance(points_per_decade, bool) or not isinstance(points_per_decade, int) or points_per_decade < 1:
        raise ValueError(f"points_per_decade must be an integer >= 1, got {points_per_decade!r}")

    freq_start_hz = f_start
    freq_stop_hz = f_stop
    f_eval_min_hz = f_emin
    f_eval_max_hz = f_emax

    decades = math.log10(freq_stop_hz / freq_start_hz)
    n_steps = max(10, int(round(decades * points_per_decade)))

    sweep: List[Dict[str, Any]] = []
    for k in range(n_steps + 1):
        f = freq_start_hz * (10.0 ** (k * decades / n_steps))
        z_ic, z_reg = evaluate_distributed_pdn_at_freq(
            f,
            reg_caps=valid_reg,
            local_caps=valid_local,
            r_trace_ohm=r_tr,
            l_loop_h=l_lp,
            plane_cap_f=c_pl,
            plane_esr_ohm=plane_esr_ohm,
            plane_esl_h=plane_esl_h,
            vrm_r_ohm=vrm_r_ohm,
            vrm_l_h=vrm_l_h,
        )
        if z_ic is None:
            z_mag = float("inf")
            z_re = float("inf")
            z_im = 0.0
            z_ph = 0.0
        else:
            z_mag = abs(z_ic)
            z_re = z_ic.real
            z_im = z_ic.imag
            z_ph = math.degrees(cmath.phase(z_ic))

        sweep.append(
            {
                "freq_hz": f,
                "z_ic_ohm": z_mag,
                "z_ic_real_ohm": z_re,
                "z_ic_imag_ohm": z_im,
                "z_ic_phase_deg": round(z_ph, 4),
                "z_reg_ohm": abs(z_reg) if z_reg is not None else None,
            }
        )

    # Detect local anti-resonance peaks
    anti_resonances: List[Dict[str, Any]] = []
    for i in range(1, len(sweep) - 1):
        zp = sweep[i - 1]["z_ic_ohm"]
        zc = sweep[i]["z_ic_ohm"]
        zn = sweep[i + 1]["z_ic_ohm"]
        if math.isfinite(zc) and zc > zp and zc > zn:
            exceeds = bool(z_target_ohm is not None and zc > z_target_ohm)
            anti_resonances.append(
                {
                    "freq_hz": sweep[i]["freq_hz"],
                    "freq_mhz": round(sweep[i]["freq_hz"] / 1e6, 4),
                    "impedance_ohm": round(zc, 6),
                    "exceeds_target": exceeds,
                    "excess_ratio": round(zc / z_target_ohm, 3) if (z_target_ohm and z_target_ohm > 0) else None,
                }
            )

    # Evaluate peak impedance within HF decoupling band (default 1 MHz .. 100 MHz;
    # below f_eval_min_hz the VRM control loop regulates impedance, while all
    # anti-resonance peaks across the entire 1 kHz - 1 GHz sweep are flagged above).
    in_band_all = [
        pt for pt in sweep
        if f_eval_min_hz <= pt["freq_hz"] <= f_eval_max_hz
    ]
    if not in_band_all:
        raise ValueError(
            f"Empty PDN evaluation band: 0 sweep points within [{f_eval_min_hz}, {f_eval_max_hz}] Hz "
            f"(sweep [{freq_start_hz}, {freq_stop_hz}] Hz, n_points={len(sweep)})"
        )
    in_band_inf = [pt for pt in in_band_all if not math.isfinite(pt["z_ic_ohm"])]
    in_band = [pt for pt in in_band_all if math.isfinite(pt["z_ic_ohm"])]
    band_max_pt = max(in_band, key=lambda p: p["z_ic_ohm"]) if in_band else None
    all_finite = [pt for pt in sweep if math.isfinite(pt["z_ic_ohm"])]
    min_pt = min(all_finite, key=lambda p: p["z_ic_ohm"]) if all_finite else None
    max_pt = max(all_finite, key=lambda p: p["z_ic_ohm"]) if all_finite else None

    exceeding_peaks = [p for p in anti_resonances if p["exceeds_target"]]
    band_exceeds = bool(
        z_target_ohm is not None
        and (
            bool(in_band_inf)
            or (band_max_pt is not None and band_max_pt["z_ic_ohm"] > z_target_ohm)
        )
    )

    return {
        "verification_tier": VERIFICATION_TIER,
        "freq_start_hz": freq_start_hz,
        "freq_stop_hz": freq_stop_hz,
        "points_per_decade": points_per_decade,
        "n_points": len(sweep),
        "r_trace_ohm": r_tr,
        "l_loop_h": l_lp,
        "l_loop_nh": round(l_lp * 1e9, 4),
        "plane_cap_f": c_pl,
        "z_target_ohm": round(z_target_ohm, 6) if z_target_ohm is not None else None,
        "f_eval_min_hz": f_eval_min_hz,
        "f_eval_max_hz": f_eval_max_hz,
        "in_band_point_count": len(in_band_all),
        "min_z_ic_ohm": round(min_pt["z_ic_ohm"], 6) if min_pt else None,
        "freq_at_min_z_hz": min_pt["freq_hz"] if min_pt else None,
        "max_z_ic_ohm": round(max_pt["z_ic_ohm"], 6) if max_pt else None,
        "freq_at_max_z_hz": max_pt["freq_hz"] if max_pt else None,
        "band_max_z_ic_ohm": round(band_max_pt["z_ic_ohm"], 6) if band_max_pt else None,
        "freq_at_band_max_hz": band_max_pt["freq_hz"] if band_max_pt else None,
        "anti_resonances": anti_resonances,
        "exceeding_anti_resonances": exceeding_peaks,
        "target_exceeded": bool(exceeding_peaks or band_exceeds),
        "sweep": sweep,
    }


def synthesize_e12_mlcc_fixes(
    *,
    reg_caps: Sequence[Dict[str, Any]],
    local_caps: Sequence[Dict[str, Any]],
    r_trace_ohm: float,
    l_loop_h: float,
    plane_cap_f: float,
    z_target_ohm: float,
    kh: Dict[str, Any],
    f_eval_min_hz: float = 1e6,
    f_eval_max_hz: float = 100e6,
    max_added_caps: int = 3,
    freq_start_hz: float = PDN_FREQ_START_HZ,
    freq_stop_hz: float = PDN_FREQ_STOP_HZ,
    points_per_decade: int = PDN_POINTS_PER_DECADE,
) -> Dict[str, Any]:
    """Iteratively synthesize E12 SRF-matched local MLCC fixes to suppress peaks > Z_target."""
    snap_to_e_series = kh["snap_to_e_series"]
    cap_value_for_srf = kh["cap_value_for_srf"]
    cap_srf = kh["cap_self_resonant_freq"]
    mlcc_esl = kh["MLCC_ESL"]
    mlcc_esr = kh["MLCC_ESR"]

    cur_local = [dict(c) for c in local_caps]
    fixes: List[Dict[str, Any]] = []

    base_eval = compute_distributed_pdn_sweep(
        reg_caps=reg_caps,
        local_caps=cur_local,
        r_trace_ohm=r_trace_ohm,
        l_loop_h=l_loop_h,
        plane_cap_f=plane_cap_f,
        freq_start_hz=freq_start_hz,
        freq_stop_hz=freq_stop_hz,
        points_per_decade=points_per_decade,
        z_target_ohm=z_target_ohm,
        f_eval_min_hz=f_eval_min_hz,
        f_eval_max_hz=f_eval_max_hz,
    )
    cur_eval = base_eval

    for step_idx in range(max_added_caps):
        # Prioritize worst anti-resonance peak > Z_target, else worst in-band frequency > Z_target
        exc_peaks = cur_eval["exceeding_anti_resonances"]
        if exc_peaks:
            worst = max(exc_peaks, key=lambda p: p["impedance_ohm"])
            f_target = float(worst["freq_hz"])
            z_before = float(worst["impedance_ohm"])
            reason = "anti_resonance_peak"
        else:
            in_band = [
                pt for pt in cur_eval["sweep"]
                if f_eval_min_hz <= pt["freq_hz"] <= f_eval_max_hz
                and math.isfinite(pt["z_ic_ohm"])
                and pt["z_ic_ohm"] > z_target_ohm
            ]
            if not in_band:
                break
            worst_pt = max(in_band, key=lambda p: p["z_ic_ohm"])
            f_target = float(worst_pt["freq_hz"])
            z_before = float(worst_pt["z_ic_ohm"])
            reason = "in_band_impedance_exceedance"

        # Evaluate E12 SRF-matched candidates across standard SMD packages
        best_cand: Optional[Dict[str, Any]] = None
        best_z_after = z_before
        best_eval = None

        pkg_candidates = ("0402", "0603", "0805")
        for pkg in pkg_candidates:
            esl_h = float(mlcc_esl.get(pkg, 0.7e-9))
            esr_ohm = float(mlcc_esr.get(pkg, 0.1))
            c_ideal = cap_value_for_srf(f_target, esl_h)
            if c_ideal <= 0.0:
                continue
            # Clamp to realizable MLCC bounds per package
            c_max = 1e-5 if pkg in ("0402", "0603") else 2.2e-5
            c_clamped = max(10e-12, min(c_max, c_ideal))
            c_e12, _ = snap_to_e_series(c_clamped, "E12")
            cand_cap = {
                "ref": f"C_FIX_{step_idx + 1}",
                "farads": float(c_e12),
                "esr_ohm": esr_ohm,
                "esl_h": esl_h,
                "package": pkg,
                "location": "ic_decoupling",
            }
            trial_eval = compute_distributed_pdn_sweep(
                reg_caps=reg_caps,
                local_caps=cur_local + [cand_cap],
                r_trace_ohm=r_trace_ohm,
                l_loop_h=l_loop_h,
                plane_cap_f=plane_cap_f,
                freq_start_hz=freq_start_hz,
                freq_stop_hz=freq_stop_hz,
                points_per_decade=points_per_decade,
                z_target_ohm=z_target_ohm,
                f_eval_min_hz=f_eval_min_hz,
                f_eval_max_hz=f_eval_max_hz,
            )
            # Measure impedance at target frequency in trial sweep
            nearest_pt = min(trial_eval["sweep"], key=lambda pt: abs(pt["freq_hz"] - f_target))
            z_after_at_f = float(nearest_pt["z_ic_ohm"])
            if z_after_at_f < best_z_after - 1e-6:
                best_z_after = z_after_at_f
                best_cand = cand_cap
                best_eval = trial_eval

        if best_cand is None or best_eval is None:
            break

        cur_local.append(best_cand)
        cur_eval = best_eval
        actual_srf = cap_srf(best_cand["farads"], best_cand["esl_h"])
        red_db = 20.0 * math.log10(z_before / max(best_z_after, 1e-9)) if z_before > 0 else 0.0
        fixes.append(
            {
                "ref": best_cand["ref"],
                "trigger_reason": reason,
                "target_freq_hz": round(f_target, 2),
                "target_freq_mhz": round(f_target / 1e6, 4),
                "e12_value_f": best_cand["farads"],
                "e12_label": _format_cap_label(best_cand["farads"]),
                "package": best_cand["package"],
                "esr_ohm": best_cand["esr_ohm"],
                "esl_h": best_cand["esl_h"],
                "srf_hz": round(actual_srf, 2),
                "srf_mhz": round(actual_srf / 1e6, 4),
                "z_at_target_before_ohm": round(z_before, 6),
                "z_at_target_after_ohm": round(best_z_after, 6),
                "attenuation_db": round(red_db, 2),
            }
        )

    return {
        "fixes": fixes,
        "after_band_max_z_ic_ohm": cur_eval["band_max_z_ic_ohm"],
        "after_exceeding_peaks_count": len(cur_eval["exceeding_anti_resonances"]),
        "resolved_within_target": not cur_eval["target_exceeded"],
    }


def _estimate_rail_plane_cap_f(
    rail_name: str,
    board: Any,
    stackup_info: Dict[str, Any],
    kh: Dict[str, Any],
) -> float:
    """Compute interplane capacitance `C_plane` (F) from explicit stackup & overlapping filled zones."""
    if not stackup_info["authoritative"] or stackup_info.get("dielectric_er") is None:
        return 0.0
    is_ground_name = kh["is_ground_name"]
    c_pf_cm2_fn = kh["interplane_capacitance_pf_per_cm2"]
    er = float(stackup_info["dielectric_er"])
    zones = board.zones or []
    net_names = board.net_names or {}

    rail_zones: List[Tuple[str, Tuple[float, float, float, float]]] = []
    gnd_zones: List[Tuple[str, Tuple[float, float, float, float]]] = []
    for z in zones:
        if z.get("is_keepout") or not z.get("filled_bbox"):
            continue
        zn = str(z.get("net_name") or net_names.get(int(z.get("net") or 0), ""))
        fb = z.get("filled_bbox")
        if not fb or len(fb) != 4:
            continue
        bbox = (float(fb[0]), float(fb[1]), float(fb[2]), float(fb[3]))
        for lyr in (z.get("filled_layers") or {}).keys():
            if zn == rail_name:
                rail_zones.append((lyr, bbox))
            elif is_ground_name(zn):
                gnd_zones.append((lyr, bbox))

    if not rail_zones or not gnd_zones:
        return 0.0

    total_c_f = 0.0
    for rl, rb in rail_zones:
        for gl, gb in gnd_zones:
            if rl == gl:
                continue
            d_mm = stackup_info["_diel_between"](rl, gl)
            if d_mm is None or d_mm <= 0.0:
                continue
            ox = max(0.0, min(rb[2], gb[2]) - max(rb[0], gb[0]))
            oy = max(0.0, min(rb[3], gb[3]) - max(rb[1], gb[1]))
            area_cm2 = (ox * oy) / 100.0
            if area_cm2 > 0.0:
                total_c_f += c_pf_cm2_fn(d_mm, er) * area_cm2 * 1e-12
    return total_c_f


_ALLOWED_PDN_CONFIG_TOP_KEYS: Set[str] = {
    "schema_version",
    "device",
    "source",
    "datasheet_requirements",
    "designer_budget",
    "model_assumptions",
    "rail_specs",
    "notes",
}

_ALLOWED_PDN_RAIL_KEYS: Set[str] = {
    "v_rail",
    "i_trans_a",
    "ripple_pct",
    "f_eval_min_hz",
    "f_eval_max_hz",
    "z_target_ohm",
    "authority",
    "source",
    "datasheet_requirements",
    "designer_budget",
    "model_assumptions",
    "notes",
}


def validate_pdn_config(
    raw_pdn: Any,
    *,
    board_device: Optional[str] = None,
    freq_start_hz: float = PDN_FREQ_START_HZ,
    freq_stop_hz: float = PDN_FREQ_STOP_HZ,
    points_per_decade: int = PDN_POINTS_PER_DECADE,
) -> Dict[str, Any]:
    """Strictly validate a PDN config JSON document (fail-closed on unknown/missing/invalid fields or bands)."""
    if not isinstance(raw_pdn, dict) or not raw_pdn:
        raise ValueError("pdn_config JSON root must be a non-empty object")

    if "rail_specs" in raw_pdn:
        unknown_top = sorted(set(raw_pdn.keys()) - _ALLOWED_PDN_CONFIG_TOP_KEYS)
        if unknown_top:
            raise ValueError(f"Unknown top-level key(s) in pdn_config: {unknown_top}")
        rs_obj = raw_pdn.get("rail_specs")
        cfg_device = raw_pdn.get("device")
        cfg_source = raw_pdn.get("source")
    else:
        if any(k in _ALLOWED_PDN_CONFIG_TOP_KEYS for k in raw_pdn.keys()):
            raise ValueError("pdn_config contains metadata keys but is missing required 'rail_specs' object")
        rs_obj = raw_pdn
        cfg_device = None
        cfg_source = None

    if not isinstance(rs_obj, dict) or not rs_obj:
        raise ValueError("pdn_config must contain a non-empty 'rail_specs' mapping")

    if cfg_device is not None:
        if not isinstance(cfg_device, str) or not cfg_device.strip():
            raise ValueError(f"pdn_config.device must be a non-empty string, got {cfg_device!r}")
        if board_device:
            c_norm = re.sub(r"[^A-Z0-9]", "", cfg_device.upper())
            b_norm = re.sub(r"[^A-Z0-9]", "", str(board_device).upper())
            if c_norm and b_norm and (c_norm not in b_norm and b_norm not in c_norm):
                raise ValueError(
                    f"pdn_config.device ({cfg_device!r}) does not match target board device ({board_device!r})"
                )

    decades = math.log10(freq_stop_hz / freq_start_hz)
    n_steps = max(10, int(round(decades * points_per_decade)))
    sweep_freqs = [freq_start_hz * (10.0 ** (k * decades / n_steps)) for k in range(n_steps + 1)]

    validated_rails: Dict[str, Dict[str, Any]] = {}
    for rail_name, rspec in rs_obj.items():
        if not isinstance(rail_name, str) or not rail_name.strip():
            raise ValueError(f"Invalid rail name in rail_specs: {rail_name!r}")
        if not isinstance(rspec, dict) or not rspec:
            raise ValueError(f"rail_specs[{rail_name!r}] must be a non-empty object")
        unknown_rk = sorted(set(rspec.keys()) - _ALLOWED_PDN_RAIL_KEYS)
        if unknown_rk:
            raise ValueError(f"Unknown key(s) in rail_specs[{rail_name!r}]: {unknown_rk}")

        for req_k, lo, hi in (
            ("v_rail", 0.0, 1000.0),
            ("i_trans_a", 0.0, 1000.0),
            ("ripple_pct", 0.0, 50.0),
        ):
            if req_k not in rspec:
                raise ValueError(f"Missing required key {req_k!r} in rail_specs[{rail_name!r}]")
            val = rspec[req_k]
            if isinstance(val, bool) or not isinstance(val, (int, float)):
                raise ValueError(f"rail_specs[{rail_name!r}].{req_k} must be numeric, got {val!r}")
            fv = float(val)
            if not math.isfinite(fv) or fv <= lo or fv > hi:
                raise ValueError(
                    f"rail_specs[{rail_name!r}].{req_k} must be finite in ({lo}, {hi}], got {val!r}"
                )

        f_min = rspec.get("f_eval_min_hz", 1e6)
        f_max = rspec.get("f_eval_max_hz", 100e6)
        for fk, fval in (("f_eval_min_hz", f_min), ("f_eval_max_hz", f_max)):
            if isinstance(fval, bool) or not isinstance(fval, (int, float)):
                raise ValueError(f"rail_specs[{rail_name!r}].{fk} must be numeric, got {fval!r}")
            ffv = float(fval)
            if not math.isfinite(ffv) or ffv <= 0.0:
                raise ValueError(f"rail_specs[{rail_name!r}].{fk} must be finite and > 0, got {fval!r}")
        f_min_f = float(f_min)
        f_max_f = float(f_max)
        if f_min_f >= f_max_f:
            raise ValueError(
                f"Invalid evaluation band for {rail_name!r}: f_eval_min_hz ({f_min_f}) >= f_eval_max_hz ({f_max_f})"
            )
        if f_max_f < freq_start_hz or f_min_f > freq_stop_hz:
            raise ValueError(
                f"Evaluation band [{f_min_f}, {f_max_f}] Hz for {rail_name!r} is outside sweep "
                f"[{freq_start_hz}, {freq_stop_hz}] Hz"
            )
        n_in_band = sum(1 for f in sweep_freqs if f_min_f <= f <= f_max_f)
        if n_in_band < 1:
            raise ValueError(
                f"Evaluation band [{f_min_f}, {f_max_f}] Hz for {rail_name!r} contains 0 valid sweep points"
            )

        if "z_target_ohm" in rspec and rspec["z_target_ohm"] is not None:
            zt = rspec["z_target_ohm"]
            if isinstance(zt, bool) or not isinstance(zt, (int, float)) or not math.isfinite(float(zt)) or float(zt) <= 0.0:
                raise ValueError(f"rail_specs[{rail_name!r}].z_target_ohm must be finite > 0, got {zt!r}")

        validated_rails[rail_name] = dict(rspec)

    return {
        "device": cfg_device,
        "source": cfg_source,
        "rail_specs": validated_rails,
        "datasheet_requirements": raw_pdn.get("datasheet_requirements"),
        "designer_budget": raw_pdn.get("designer_budget"),
        "model_assumptions": raw_pdn.get("model_assumptions"),
    }


def _extract_schematic_power_rails(schematic_path: Optional[pathlib.Path], kh: Dict[str, Any]) -> Set[str]:
    """Extract non-GND power rail labels from a KiCad schematic file when provided."""
    if schematic_path is None or not schematic_path.is_file():
        return set()
    is_ground_name = kh["is_ground_name"]
    is_power_net_name = kh["is_power_net_name"]
    sch_txt = schematic_path.read_text(encoding="utf-8", errors="ignore")
    rails: Set[str] = set()
    for m in re.finditer(r'\((?:label|global_label|hierarchical_label)\s+"([^"]+)"', sch_txt):
        lbl = m.group(1).strip()
        if not lbl or is_ground_name(lbl):
            continue
        if re.search(r"(?:_LX|_SW|OSCI|OSCO|XTAL|CLK)$", lbl, re.IGNORECASE):
            continue
        if is_power_net_name(lbl) or re.match(
            r"^(?:[+-]?\d+(?:\.\d+)?V\d*|V(?:DD|CC|CORE|IN|OUT|BUS|BAT|REF|AUX|SYS|ANA|DIG|IO)[A-Z0-9_]*|AVDD\w*|DVDD\w*|PVDD\w*|IOVDD\w*)$",
            lbl,
            re.IGNORECASE,
        ):
            rails.add(lbl)
    return rails


def run_pdn_model(
    board: Any,
    stackup_info: Dict[str, Any],
    rail_feed_parasitics: Dict[str, Dict[str, Any]],
    kh: Dict[str, Any],
    *,
    constraints_hints: Optional[Dict[str, Any]] = None,
    rail_specs: Optional[Dict[str, Dict[str, Any]]] = None,
    schematic_path: Optional[pathlib.Path] = None,
    default_i_trans_a: Optional[float] = None,
    default_ripple_pct: float = 5.0,
) -> Tuple[Dict[str, Any], List[Dict[str, Any]], List[Dict[str, Any]]]:
    """Run PDN-MODEL across all non-GND power rails with fail-closed stackup/I_trans gating."""
    hints = constraints_hints or {"rail_i_trans_a": {}, "rail_v_nom": {}}
    is_ground_name = kh["is_ground_name"]
    is_power_net_name = kh["is_power_net_name"]
    parse_v = kh["parse_voltage_from_net_name"]
    parse_val = kh["parse_value"]
    mlcc_esl = kh["MLCC_ESL"]
    mlcc_esr = kh["MLCC_ESR"]
    pdn_z_target = kh["pdn_target_impedance"]
    net_names: Dict[int, str] = board.net_names or {}

    # Collect power rails that have at least one capacitor or IC load
    rail_caps_all: Dict[str, List[Dict[str, Any]]] = {}
    ic_by_rail: Dict[str, List[Dict[str, Any]]] = {}
    for fp in board.footprints or []:
        ref = str(fp.get("reference") or "")
        pads = fp.get("pads") or []
        if ref.startswith("C") and len(pads) >= 2:
            pnets = [net_names.get(int(p.get("net_number") or 0), str(p.get("net_name") or "")) for p in pads]
            if any(is_ground_name(n) for n in pnets):
                non_gnd = [n for n in pnets if n and not is_ground_name(n)]
                if non_gnd:
                    rail = non_gnd[0]
                    explicit_rail = (
                        rail in (rail_specs or {})
                        or rail in hints.get("rail_v_nom", {})
                        or rail in hints.get("rail_i_trans_a", {})
                    )
                    is_pwr_rail = bool(
                        is_power_net_name(rail)
                        or re.match(
                            r"^(?:[+-]?\d+(?:\.\d+)?V\d*|V(?:DD|CC|CORE|IN|OUT|BUS|BAT|REF|AUX|SYS|ANA|DIG|IO)[A-Z0-9_]*|AVDD\w*|DVDD\w*|PVDD\w*|IOVDD\w*)$",
                            rail.strip(),
                            re.IGNORECASE,
                        )
                    )
                    # Never classify switching nodes (*_LX, *_SW) or oscillator/clock pins as DC PDN rails
                    if re.search(r"(?:_LX|_SW|OSCI|OSCO|XTAL|CLK)$", rail.strip(), re.IGNORECASE):
                        is_pwr_rail = False
                    if not (is_pwr_rail or explicit_rail):
                        continue
                    c_f = parse_val(str(fp.get("value") or ""), "capacitor")
                    if c_f and c_f > 0.0:
                        pkg = _extract_package_code(fp)
                        rail_caps_all.setdefault(rail, []).append(
                            {
                                "ref": ref,
                                "farads": float(c_f),
                                "esr_ohm": float(mlcc_esr.get(pkg, 0.1)),
                                "esl_h": float(mlcc_esl.get(pkg, 1.0e-9)),
                                "package": pkg,
                                "x": float(fp.get("x") or 0.0),
                                "y": float(fp.get("y") or 0.0),
                            }
                        )
        elif ref.startswith("U"):
            for p in pads:
                rn = net_names.get(int(p.get("net_number") or 0), str(p.get("net_name") or ""))
                if not rn or is_ground_name(rn):
                    continue
                if re.search(r"(?:_LX|_SW|OSCI|OSCO|XTAL|CLK)$", rn.strip(), re.IGNORECASE):
                    continue
                is_ic_pwr = bool(
                    is_power_net_name(rn)
                    or re.match(
                        r"^(?:[+-]?\d+(?:\.\d+)?V\d*|V(?:DD|CC|CORE|IN|OUT|BUS|BAT|REF|AUX|SYS|ANA|DIG|IO)[A-Z0-9_]*|AVDD\w*|DVDD\w*|PVDD\w*|IOVDD\w*)$",
                        rn.strip(),
                        re.IGNORECASE,
                    )
                )
                if is_ic_pwr:
                    ic_by_rail.setdefault(rn, []).append(
                        {"ref": ref, "x": float(fp.get("x") or 0.0), "y": float(fp.get("y") or 0.0)}
                    )

    plane_rails: Set[str] = set()
    for z in board.zones or []:
        if z.get("is_keepout"):
            continue
        zn = str(z.get("net_name") or net_names.get(int(z.get("net") or 0), "")).strip()
        if not zn or is_ground_name(zn):
            continue
        if re.search(r"(?:_LX|_SW|OSCI|OSCO|XTAL|CLK)$", zn, re.IGNORECASE):
            continue
        if is_power_net_name(zn) or zn in (rail_specs or {}):
            plane_rails.add(zn)

    sch_rails = _extract_schematic_power_rails(schematic_path, kh)
    device_domain_rails: Set[str] = set()
    board_net_set = {str(v).strip() for v in net_names.values() if v}
    for fp in board.footprints or []:
        fval = re.sub(r"[^A-Z0-9]", "", str(fp.get("value") or "").upper())
        if "DSPIC33AK" in fval:
            for dr in ("VDDCORE", "+3V3", "VDD", "AVDD"):
                if dr in board_net_set or dr in sch_rails or dr in (rail_specs or {}):
                    device_domain_rails.add(dr)

    explicit_spec_rails = set((rail_specs or {}).keys())
    rail_discovery_sources: Dict[str, List[str]] = {}
    for src_name, rset in (
        ("schematic_power_pins", sch_rails),
        ("device_power_domain", device_domain_rails),
        ("ic_loads", set(ic_by_rail.keys())),
        ("explicit_rail_specs", explicit_spec_rails),
        ("capacitors", set(rail_caps_all.keys())),
        ("trace_parasitics", set(rail_feed_parasitics.keys())),
        ("power_planes", plane_rails),
    ):
        for rname in rset:
            rail_discovery_sources.setdefault(rname, []).append(src_name)

    rails_to_eval = sorted(rail_discovery_sources.keys())
    findings: List[Dict[str, Any]] = []
    unknowns: List[Dict[str, Any]] = []
    rail_reports: Dict[str, Dict[str, Any]] = {}

    for rail in rails_to_eval:
        spec = (rail_specs or {}).get(rail) or {}
        caps = rail_caps_all.get(rail) or []
        feed = rail_feed_parasitics.get(rail) or {}

        # Partition caps into local IC decoupling vs regulator/bulk output caps
        local_caps: List[Dict[str, Any]] = []
        reg_caps: List[Dict[str, Any]] = []
        cap_evals = {ce["cap_ref"]: ce for ce in (feed.get("cap_evals") or [])}
        for cap in caps:
            ce = cap_evals.get(cap["ref"])
            if ce is not None and ce["euclid_mm"] <= DECOUP_LOCAL_MAX_EUCLID_MM:
                local_caps.append({**cap, "location": "ic_decoupling"})
            else:
                reg_caps.append({**cap, "location": "regulator_output"})

        r_trace = float(feed.get("r_trace_ohm", 0.0))
        l_loop_h = float(feed.get("l_loop_h", 0.0))
        plane_cap_f = _estimate_rail_plane_cap_f(rail, board, stackup_info, kh)

        v_rail_src = "explicit_rail_specs" if "v_rail" in spec else (
            "constraints_hints" if rail in hints["rail_v_nom"] else "net_name_inference"
        )
        v_rail = spec.get("v_rail", hints["rail_v_nom"].get(rail))
        if v_rail is None:
            v_rail = parse_v(rail)
        i_trans_src = "explicit_rail_specs" if "i_trans_a" in spec else (
            "constraints_hints" if rail in hints["rail_i_trans_a"] else (
                "caller_default_i_trans_a" if default_i_trans_a is not None else "missing"
            )
        )
        i_trans = spec.get("i_trans_a", hints["rail_i_trans_a"].get(rail, default_i_trans_a))
        ripple_pct = float(spec.get("ripple_pct", default_ripple_pct))
        f_eval_min = float(spec.get("f_eval_min_hz", 1e6))
        f_eval_max = float(spec.get("f_eval_max_hz", 100e6))
        discovery_sources = sorted(rail_discovery_sources.get(rail) or [])
        authority_breakdown = {
            "rail_discovery_sources": discovery_sources,
            "datasheet_requirements": {
                "v_rail": float(v_rail) if (v_rail is not None and math.isfinite(float(v_rail))) else None,
                "v_rail_source": v_rail_src,
            },
            "designer_budget": {
                "i_trans_a": float(i_trans) if (i_trans is not None and math.isfinite(float(i_trans))) else None,
                "i_trans_source": i_trans_src,
                "ripple_pct": ripple_pct,
                "f_eval_min_hz": f_eval_min,
                "f_eval_max_hz": f_eval_max,
            },
            "model_assumptions": {
                "verification_tier": VERIFICATION_TIER,
                "topology": "distributed_lumped_pi_rlc",
                "mlcc_parasitics_source": "package_code_default_table",
            },
        }

        band_err: Optional[str] = None
        if (
            not math.isfinite(f_eval_min)
            or not math.isfinite(f_eval_max)
            or f_eval_min <= 0.0
            or f_eval_max <= 0.0
            or f_eval_min >= f_eval_max
            or f_eval_max < PDN_FREQ_START_HZ
            or f_eval_min > PDN_FREQ_STOP_HZ
        ):
            band_err = (
                f"Invalid or out-of-range PDN evaluation band [{f_eval_min}, {f_eval_max}] Hz "
                f"for sweep [{PDN_FREQ_START_HZ}, {PDN_FREQ_STOP_HZ}] Hz"
            )
        if band_err is not None:
            unknowns.append(
                {
                    "domain": "pdn_model",
                    "rule_id": "P13-PDN-INVALID-BAND",
                    "rail": rail,
                    "missing_authority": [f"valid_eval_band:{rail}"],
                    "impact": "SIGN_OFF_BLOCKING",
                    "reason": band_err,
                }
            )
            rail_reports[rail] = {
                "rail": rail,
                "status": "BLOCKED",
                "missing_authority": [f"valid_eval_band:{rail}"],
                "authority_breakdown": authority_breakdown,
                "worst_ic_ref": feed.get("worst_ic_ref", ""),
                "reg_caps": reg_caps,
                "local_caps": local_caps,
                "r_trace_ohm": r_trace,
                "l_loop_nh": round(l_loop_h * 1e9, 4),
                "plane_cap_f": plane_cap_f,
                "z_target_ohm": None,
                "band_max_z_ic_ohm": None,
                "anti_resonances": [],
                "synthesized_fixes": [],
                "sweep_summary": {"n_points": 0, "min_z_ic_ohm": None, "max_z_ic_ohm": None},
            }
            continue

        missing_auth: List[str] = []
        if not stackup_info["authoritative"]:
            missing_auth.append("explicit_pcb_stackup")
        if i_trans is None or not math.isfinite(float(i_trans)) or float(i_trans) <= 0.0:
            missing_auth.append(f"i_transient_a:{rail}")
        if v_rail is None or not math.isfinite(float(v_rail)) or float(v_rail) <= 0.0:
            missing_auth.append(f"rail_voltage_v:{rail}")
        if not math.isfinite(ripple_pct) or ripple_pct <= 0.0 or ripple_pct > 50.0:
            missing_auth.append(f"ripple_pct:{rail}")

        has_any_pdn_element = bool(reg_caps or local_caps or plane_cap_f > 0.0)

        if missing_auth:
            if not has_any_pdn_element:
                missing_auth.append(f"decoupling_or_plane_model:{rail}")
            passive_sweep = (
                compute_distributed_pdn_sweep(
                    reg_caps=reg_caps,
                    local_caps=local_caps,
                    r_trace_ohm=r_trace,
                    l_loop_h=l_loop_h,
                    plane_cap_f=plane_cap_f,
                    z_target_ohm=None,
                    f_eval_min_hz=f_eval_min,
                    f_eval_max_hz=f_eval_max,
                )
                if has_any_pdn_element
                else None
            )
            unk = {
                "domain": "pdn_model",
                "rule_id": "P13-PDN-UNK",
                "rail": rail,
                "missing_authority": missing_auth,
                "impact": "SIGN_OFF_BLOCKING",
                "reason": (
                    f"PDN-MODEL for rail {rail} cannot be evaluated against Z_target because "
                    f"required authority is missing: {', '.join(missing_auth)}."
                ),
            }
            unknowns.append(unk)
            rail_reports[rail] = {
                "rail": rail,
                "status": "UNKNOWN",
                "missing_authority": missing_auth,
                "authority_breakdown": authority_breakdown,
                "worst_ic_ref": feed.get("worst_ic_ref", ""),
                "reg_caps": reg_caps,
                "local_caps": local_caps,
                "r_trace_ohm": r_trace,
                "l_loop_nh": round(l_loop_h * 1e9, 4),
                "plane_cap_f": plane_cap_f,
                "z_target_ohm": None,
                "band_max_z_ic_ohm": passive_sweep["band_max_z_ic_ohm"] if passive_sweep else None,
                "anti_resonances": passive_sweep["anti_resonances"] if passive_sweep else [],
                "synthesized_fixes": [],
                "sweep_summary": {
                    "n_points": passive_sweep["n_points"] if passive_sweep else 0,
                    "min_z_ic_ohm": passive_sweep["min_z_ic_ohm"] if passive_sweep else None,
                    "max_z_ic_ohm": passive_sweep["max_z_ic_ohm"] if passive_sweep else None,
                },
            }
            continue

        z_target = pdn_z_target(float(v_rail), ripple_pct, float(i_trans))
        try:
            pdn_res = compute_distributed_pdn_sweep(
                reg_caps=reg_caps,
                local_caps=local_caps,
                r_trace_ohm=r_trace,
                l_loop_h=l_loop_h,
                plane_cap_f=plane_cap_f,
                z_target_ohm=z_target,
                f_eval_min_hz=f_eval_min,
                f_eval_max_hz=f_eval_max,
            )
        except ValueError as exc:
            unknowns.append(
                {
                    "domain": "pdn_model",
                    "rule_id": "P13-PDN-INVALID-BAND",
                    "rail": rail,
                    "missing_authority": [f"valid_eval_band:{rail}"],
                    "impact": "SIGN_OFF_BLOCKING",
                    "reason": str(exc),
                }
            )
            rail_reports[rail] = {
                "rail": rail,
                "status": "BLOCKED",
                "missing_authority": [f"valid_eval_band:{rail}"],
                "authority_breakdown": authority_breakdown,
                "worst_ic_ref": feed.get("worst_ic_ref", ""),
                "reg_caps": reg_caps,
                "local_caps": local_caps,
                "r_trace_ohm": r_trace,
                "l_loop_nh": round(l_loop_h * 1e9, 4),
                "plane_cap_f": plane_cap_f,
                "z_target_ohm": round(z_target, 6),
                "band_max_z_ic_ohm": None,
                "anti_resonances": [],
                "synthesized_fixes": [],
                "sweep_summary": {"n_points": 0, "min_z_ic_ohm": None, "max_z_ic_ohm": None},
            }
            continue

        fix_res: Dict[str, Any] = {"fixes": [], "resolved_within_target": True}
        if pdn_res["target_exceeded"]:
            fix_res = synthesize_e12_mlcc_fixes(
                reg_caps=reg_caps,
                local_caps=local_caps,
                r_trace_ohm=r_trace,
                l_loop_h=l_loop_h,
                plane_cap_f=plane_cap_f,
                z_target_ohm=z_target,
                kh=kh,
                f_eval_min_hz=f_eval_min,
                f_eval_max_hz=f_eval_max,
            )
            comps = sorted(
                {c for c in ([feed.get("worst_ic_ref")] + [c["ref"] for c in caps]) if c}
            )
            findings.append(
                {
                    "rule_id": "PDN-Z-001",
                    "legacy_rule_alias": "PD-001",
                    "model_id": "PDN-MODEL",
                    "verification_tier": VERIFICATION_TIER,
                    "category": "pdn_impedance",
                    "severity": "error",
                    "summary": (
                        f"Distributed PDN impedance on {rail} exceeds Z_target={z_target:.3f}ohm "
                        f"(band_max={('%0.3fohm' % pdn_res['band_max_z_ic_ohm']) if pdn_res['band_max_z_ic_ohm'] is not None else 'inf(no_decoupling)'}, "
                        f"anti_res_exceed={len(pdn_res['exceeding_anti_resonances'])}, "
                        f"suggested_e12_fixes={[fx['e12_label'] + '/' + fx['package'] for fx in fix_res['fixes']]})"
                    ),
                    "nets": [rail],
                    "components": comps,
                    "layer": "3D",
                    "metrics": {
                        "rail": rail,
                        "v_rail": float(v_rail),
                        "i_trans_a": float(i_trans),
                        "ripple_pct": ripple_pct,
                        "z_target_ohm": round(z_target, 6),
                        "band_max_z_ic_ohm": pdn_res["band_max_z_ic_ohm"],
                        "freq_at_band_max_hz": pdn_res["freq_at_band_max_hz"],
                        "exceeding_anti_resonances": pdn_res["exceeding_anti_resonances"],
                        "synthesized_fixes": fix_res["fixes"],
                    },
                }
            )

        rail_reports[rail] = {
            "rail": rail,
            "status": "FAIL" if pdn_res["target_exceeded"] else "PASS",
            "missing_authority": [],
            "authority_breakdown": authority_breakdown,
            "worst_ic_ref": feed.get("worst_ic_ref", ""),
            "v_rail": float(v_rail),
            "i_trans_a": float(i_trans),
            "ripple_pct": ripple_pct,
            "z_target_ohm": round(z_target, 6),
            "reg_caps": reg_caps,
            "local_caps": local_caps,
            "r_trace_ohm": r_trace,
            "l_loop_nh": round(l_loop_h * 1e9, 4),
            "l_loop_h": l_loop_h,
            "plane_cap_f": plane_cap_f,
            "band_max_z_ic_ohm": pdn_res["band_max_z_ic_ohm"],
            "freq_at_band_max_hz": pdn_res["freq_at_band_max_hz"],
            "min_z_ic_ohm": pdn_res["min_z_ic_ohm"],
            "max_z_ic_ohm": pdn_res["max_z_ic_ohm"],
            "anti_resonances": pdn_res["anti_resonances"],
            "exceeding_anti_resonances": pdn_res["exceeding_anti_resonances"],
            "synthesized_fixes": fix_res["fixes"],
            "fixes_resolve_target": fix_res["resolved_within_target"],
            "sweep_summary": {
                "freq_start_hz": pdn_res["freq_start_hz"],
                "freq_stop_hz": pdn_res["freq_stop_hz"],
                "points_per_decade": pdn_res["points_per_decade"],
                "n_points": pdn_res["n_points"],
            },
            "_full_sweep": pdn_res["sweep"],
        }

    if any(r["status"] == "FAIL" for r in rail_reports.values()):
        overall = "FAIL"
        pdn_applicability = "REQUIRED"
    elif any(r["status"] == "BLOCKED" for r in rail_reports.values()):
        overall = "BLOCKED"
        pdn_applicability = "REQUIRED"
    elif any(r["status"] == "UNKNOWN" for r in rail_reports.values()):
        overall = "UNKNOWN"
        pdn_applicability = "REQUIRED"
    elif not rail_reports:
        overall = "NOT_APPLICABLE"
        pdn_applicability = "NOT_APPLICABLE"
    else:
        overall = "PASS"
        pdn_applicability = "REQUIRED"

    return (
        {
            "verification_tier": VERIFICATION_TIER,
            "model_id": "PDN-MODEL",
            "status": overall,
            "applicability": pdn_applicability,
            "applicability_reason": (
                "No required power rails identified from schematic, device domains, IC loads, rail_specs, caps, or planes."
                if pdn_applicability == "NOT_APPLICABLE"
                else f"Evaluated {len(rails_to_eval)} required power rail(s)."
            ),
            "required_rails": rails_to_eval,
            "rail_discovery_sources": rail_discovery_sources,
            "freq_start_hz": PDN_FREQ_START_HZ,
            "freq_stop_hz": PDN_FREQ_STOP_HZ,
            "points_per_decade": PDN_POINTS_PER_DECADE,
            "rails": {
                k: {rk: rv for rk, rv in v.items() if rk != "_full_sweep"}
                for k, v in sorted(rail_reports.items())
            },
            "_rails_internal": rail_reports,
        },
        findings,
        unknowns,
    )


# ---------------------------------------------------------------------------
# (4) SPICE-MODEL: Deterministic ngspice Deck + Execution + Comparison (<5%)
# ---------------------------------------------------------------------------


def _fmt_spice_sci(val: float) -> str:
    """Format float in unambiguous scientific notation for ngspice."""
    return f"{float(val):.6e}"


def generate_pdn_spice_deck(
    *,
    rail_name: str,
    reg_caps: Sequence[Dict[str, Any]],
    local_caps: Sequence[Dict[str, Any]],
    r_trace_ohm: float,
    l_loop_h: float,
    plane_cap_f: float = 0.0,
    plane_esr_ohm: float = PLANE_CAP_DEFAULT_ESR_OHM,
    plane_esl_h: float = PLANE_CAP_DEFAULT_ESL_H,
    vrm_r_ohm: Optional[float] = None,
    vrm_l_h: Optional[float] = None,
    c_coupling_f: float = 0.0,
    freq_start_hz: float = SPICE_FREQ_START_HZ,
    freq_stop_hz: float = SPICE_FREQ_STOP_HZ,
    points_per_decade: int = SPICE_POINTS_PER_DECADE,
    wrdata_filename: str = "pdn_ac_out.txt",
) -> str:
    """Emit a deterministic parasitic-annotated ngspice `.cir` deck for PDN AC sweep.

    Uses `os.path.basename(wrdata_filename)` so deck references are always isolated.
    1A AC current source at `ic_load` yields `vm(ic_load) == |Z_IC(f)|` in Ohms.
    """
    safe_out = os.path.basename(wrdata_filename) or "pdn_ac_out.txt"
    safe_rail = re.sub(r"[^A-Za-z0-9_+\-]", "_", str(rail_name or "RAIL"))
    lines: List[str] = [
        f"* Phase 13 Distributed PDN AC Sweep Deck — Rail {safe_rail}",
        f"* verification_tier={VERIFICATION_TIER} (NOT physical EMC/fab compliance)",
        f"* Sweep: {freq_start_hz:.3e} Hz to {freq_stop_hz:.3e} Hz ({int(points_per_decade)} pts/dec)",
        "",
    ]

    valid_reg = validate_pdn_cap_list(reg_caps, role="reg_caps")
    valid_local = validate_pdn_cap_list(local_caps, role="local_caps")

    lines.append("* Regulator-side decoupling capacitors (series ESR-ESL-C at node 'rail')")
    for idx, cap in enumerate(valid_reg):
        ref = re.sub(r"[^A-Za-z0-9_]", "_", str(cap.get("ref") or f"Creg{idx}"))
        c_f = float(cap["farads"])
        esr = max(1e-9, float(cap.get("esr_ohm", 0.1)))
        esl = max(1e-15, float(cap.get("esl_h", 1.0e-9)))
        n1 = f"n_reg_a_{idx}"
        n2 = f"n_reg_b_{idx}"
        lines.append(f"* {ref}: C={_fmt_spice_sci(c_f)}F ESR={_fmt_spice_sci(esr)}ohm ESL={_fmt_spice_sci(esl)}H")
        lines.append(f"R_reg_esr_{idx} rail {n1} {_fmt_spice_sci(esr)}")
        lines.append(f"L_reg_esl_{idx} {n1} {n2} {_fmt_spice_sci(esl)}")
        lines.append(f"C_reg_cap_{idx} {n2} 0 {_fmt_spice_sci(c_f)}")

    if plane_cap_f > 0.0:
        lines.append("")
        lines.append("* Stackup interplane capacitance (C_plane with low ESR/ESL at node 'rail')")
        lines.append(f"R_plane_esr rail n_plane_a {_fmt_spice_sci(max(1e-9, plane_esr_ohm))}")
        lines.append(f"L_plane_esl n_plane_a n_plane_b {_fmt_spice_sci(max(1e-15, plane_esl_h))}")
        lines.append(f"C_plane n_plane_b 0 {_fmt_spice_sci(plane_cap_f)}")

    if vrm_r_ohm is not None and vrm_r_ohm > 0.0:
        lines.append("")
        lines.append("* VRM output impedance branch")
        if vrm_l_h and vrm_l_h > 0.0:
            lines.append(f"R_vrm rail n_vrm {_fmt_spice_sci(vrm_r_ohm)}")
            lines.append(f"L_vrm n_vrm 0 {_fmt_spice_sci(vrm_l_h)}")
        else:
            lines.append(f"R_vrm rail 0 {_fmt_spice_sci(vrm_r_ohm)}")

    lines.append("")
    lines.append("* Routed PCB feed parasitics (rail -> ic_load: R_trace + L_loop)")
    r_tr = max(0.0, float(r_trace_ohm))
    l_lp = max(0.0, float(l_loop_h))
    if r_tr > 0.0 and l_lp > 0.0:
        lines.append(f"R_trace rail n_feed {_fmt_spice_sci(r_tr)}")
        lines.append(f"L_loop n_feed ic_load {_fmt_spice_sci(l_lp)}")
    elif r_tr > 0.0:
        lines.append(f"R_trace rail ic_load {_fmt_spice_sci(r_tr)}")
    elif l_lp > 0.0:
        lines.append(f"L_loop rail ic_load {_fmt_spice_sci(l_lp)}")
    else:
        lines.append("R_trace_short rail ic_load 1.000000e-09")

    if c_coupling_f > 0.0:
        lines.append("")
        lines.append("* Annotated trace-to-ground parasitic coupling capacitance")
        lines.append(f"C_coupling ic_load 0 {_fmt_spice_sci(c_coupling_f)}")

    lines.append("")
    lines.append("* Local IC decoupling capacitors (series ESR-ESL-C at node 'ic_load')")
    for idx, cap in enumerate(valid_local):
        ref = re.sub(r"[^A-Za-z0-9_]", "_", str(cap.get("ref") or f"Cic{idx}"))
        c_f = float(cap["farads"])
        esr = max(1e-9, float(cap.get("esr_ohm", 0.1)))
        esl = max(1e-15, float(cap.get("esl_h", 1.0e-9)))
        n1 = f"n_ic_a_{idx}"
        n2 = f"n_ic_b_{idx}"
        lines.append(f"* {ref}: C={_fmt_spice_sci(c_f)}F ESR={_fmt_spice_sci(esr)}ohm ESL={_fmt_spice_sci(esl)}H")
        lines.append(f"R_ic_esr_{idx} ic_load {n1} {_fmt_spice_sci(esr)}")
        lines.append(f"L_ic_esl_{idx} {n1} {n2} {_fmt_spice_sci(esl)}")
        lines.append(f"C_ic_cap_{idx} {n2} 0 {_fmt_spice_sci(c_f)}")

    # R3-G5: ngspice-42 `.ac dec 50 1e3 5e8` natively emits 285 unique monotonic points
    # including exact 1 kHz and 500 MHz endpoints. Do NOT append a second `ac lin 1` sweep
    # via `set appendwrite`, which caused a duplicate 500 MHz row in raw output.
    append_stop_lines: List[str] = []

    lines.extend(
        [
            "",
            "* DC convergence bleed resistors (1 Gohm; negligible across 1kHz-1GHz PDN Z)",
            f"R_bias_rail rail 0 {_fmt_spice_sci(SPICE_DC_BIAS_OHM)}",
            f"R_bias_ic ic_load 0 {_fmt_spice_sci(SPICE_DC_BIAS_OHM)}",
            "",
            "* 1A AC current injection into ic_load -> vm(ic_load) = |Z_IC(f)| in Ohms",
            "IAC 0 ic_load DC 0 AC 1",
            "",
            f".ac dec {int(points_per_decade)} {_fmt_spice_sci(freq_start_hz)} {_fmt_spice_sci(freq_stop_hz)}",
            ".control",
            "set wr_vecnames",
            "set wr_singlescale",
            "run",
            f"wrdata {safe_out} vm(ic_load) vp(ic_load) vm(rail)",
            *append_stop_lines,
            "quit 0",
            ".endc",
            ".end",
            "",
        ]
    )
    return "\n".join(lines)


def parse_ngspice_ac_output(
    source: str | pathlib.Path,
    *,
    strict: bool = False,
) -> List[Dict[str, float]]:
    """Parse ngspice `wrdata` or `.print ac` AC sweep text/file into [{freq_hz, impedance_ohm}].

    NEVER silently drops NaN, Inf, or non-positive values; preserves raw floats so
    downstream verification (`compare_pdn_analytical_vs_spice`) fails closed.
    When `strict=True`, raises ValueError on corrupt/unparseable data rows.
    """
    if isinstance(source, pathlib.Path) or (
        isinstance(source, str) and "\n" not in source and pathlib.Path(source).is_file()
    ):
        text = pathlib.Path(source).read_text(encoding="utf-8")
    else:
        text = str(source)

    stripped = text.strip()
    if not stripped:
        if strict:
            raise ValueError("Empty ngspice AC output")
        return []

    if stripped.startswith("[") or stripped.startswith("{"):
        data = json.loads(stripped)
        if isinstance(data, dict) and "sweep" in data:
            data = data["sweep"]
        out_json: List[Dict[str, float]] = []
        for row in data:
            f = float(row["freq_hz"])
            z = float(row.get("impedance_ohm", row.get("z_ic_ohm")))
            out_json.append({"freq_hz": f, "impedance_ohm": z})
        return out_json

    points: List[Dict[str, float]] = []
    for line_no, raw_line in enumerate(text.splitlines(), start=1):
        line = raw_line.strip()
        if not line or line.startswith(("*", "#", "Index", "frequency", "Frequency")) or re.match(r"^-{2,}$", line):
            continue
        parts = line.replace(",", " ").split()
        nums: List[float] = []
        ok = True
        for tok in parts:
            try:
                nums.append(float(tok))
            except ValueError:
                ok = False
                break
        if not ok or len(nums) < 2:
            if strict:
                raise ValueError(f"Corrupt/unparseable AC data row at line {line_no}: {line!r}")
            continue
        # Detect `.print ac` table with integer index column: [idx, freq, vm(ic_load), ...]
        if (
            len(nums) >= 3
            and parts[0].isdigit()
            and math.isfinite(nums[0])
            and abs(nums[0] - round(nums[0])) < 1e-9
            and nums[0] >= 0
            and math.isfinite(nums[1])
            and nums[1] >= 1.0
            and (not points or nums[0] == len(points))
            and nums[1] > nums[0]
        ):
            freq_hz, z_ohm = nums[1], nums[2]
        else:
            freq_hz, z_ohm = nums[0], nums[1]
        points.append({"freq_hz": freq_hz, "impedance_ohm": z_ohm})

    return points


def compare_pdn_analytical_vs_spice(
    analytical_sweep: Optional[Sequence[Dict[str, Any]]],
    spice_sweep: Sequence[Dict[str, Any]],
    *,
    max_rel_error_threshold: float = SPICE_MAX_REL_ERROR_LIMIT,
    freq_min_hz: float = SPICE_FREQ_START_HZ,
    freq_max_hz: float = SPICE_FREQ_STOP_HZ,
    points_per_decade: int = SPICE_POINTS_PER_DECADE,
    min_points: Optional[int] = None,
    max_log10_step_gap: Optional[float] = None,
    endpoint_rel_tol: float = 0.005,
    analytical_eval_fn: Optional[Any] = None,
    pdn_params: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Fail-closed numerical verification of analytical PDN model vs SPICE AC sweep (<5% max rel error).

    Enforces ALL G5 invariants (NEVER silently drops NaN/Inf/non-positive/out-of-band points):
      1. Explicit target band [freq_min_hz, freq_max_hz] (default 1 kHz - 500 MHz),
         checked at BOTH start and stop endpoints within `endpoint_rel_tol` (default 0.5%).
      2. All finite, strictly positive frequencies and impedances.
      3. Strict ascending monotonicity and zero duplicate frequencies (in original order).
      4. Minimum point count & maximum log10 frequency step gap (no truncated grids or mid-band gaps).
      5. Direct analytical evaluation at actual SPICE frequencies when `analytical_eval_fn`
         or `pdn_params` is provided (or full-band log-log interpolation over `analytical_sweep`).
      6. Max relative error strictly < `max_rel_error_threshold` (default 5.0%) across ALL points.
    """
    threshold_pct = round(max_rel_error_threshold * 100.0, 4)
    if freq_min_hz <= 0.0 or freq_max_hz <= freq_min_hz:
        raise ValueError(f"Invalid target frequency band: [{freq_min_hz}, {freq_max_hz}]")

    decades = math.log10(freq_max_hz / freq_min_hz)
    req_min_pts = (
        int(min_points)
        if min_points is not None
        else max(10, int(math.floor(decades * points_per_decade * 0.80)))
    )
    req_max_log_gap = (
        float(max_log10_step_gap)
        if max_log10_step_gap is not None
        else round((1.0 / max(1, int(points_per_decade))) * 2.5, 6)
    )

    def _fail(reasons: List[str], **extra: Any) -> Dict[str, Any]:
        base: Dict[str, Any] = {
            "verification_tier": VERIFICATION_TIER,
            "status": "FAIL",
            "passed": False,
            "reason": "; ".join(reasons),
            "failure_reasons": reasons,
            "target_band_hz": [freq_min_hz, freq_max_hz],
            "required_min_points": req_min_pts,
            "max_log10_step_gap_limit": req_max_log_gap,
            "endpoint_rel_tol": endpoint_rel_tol,
            "n_compared_points": 0,
            "max_rel_error": None,
            "max_rel_error_pct": None,
            "mean_rel_error_pct": None,
            "rms_rel_error_pct": None,
            "threshold_pct": threshold_pct,
        }
        base.update(extra)
        return base

    if not spice_sweep:
        return _fail(["empty_spice_sweep"])

    # 1. Validate EVERY raw SPICE point in original order (NO silent dropping!)
    raw_sp_pts: List[Tuple[float, float]] = []
    integrity_errors: List[str] = []
    for idx, p in enumerate(spice_sweep):
        if not isinstance(p, dict):
            integrity_errors.append(f"spice_point[{idx}]: not a dict")
            continue
        try:
            f_val = float(p["freq_hz"])
            z_raw = p.get("impedance_ohm", p.get("z_ic_ohm"))
            if z_raw is None:
                integrity_errors.append(f"spice_point[{idx}]: missing impedance_ohm")
                continue
            z_val = float(z_raw)
        except (KeyError, TypeError, ValueError) as exc:
            integrity_errors.append(f"spice_point[{idx}]: unparseable numeric value ({exc})")
            continue
        if not math.isfinite(f_val) or not math.isfinite(z_val):
            integrity_errors.append(f"non_finite_value at spice_point[{idx}] (f={f_val}, z={z_val})")
            continue
        if f_val <= 0.0 or z_val <= 0.0:
            integrity_errors.append(f"non_positive_value at spice_point[{idx}] (f={f_val}, z={z_val})")
            continue
        raw_sp_pts.append((f_val, z_val))

    if integrity_errors:
        return _fail(integrity_errors[:10], total_spice_points=len(spice_sweep))

    # 2. Strict monotonicity & duplicate check (in original order!)
    mono_errors: List[str] = []
    max_log_gap_obs = 0.0
    for i in range(1, len(raw_sp_pts)):
        f_prev = raw_sp_pts[i - 1][0]
        f_curr = raw_sp_pts[i][0]
        if f_curr == f_prev:
            mono_errors.append(f"duplicate_frequency at index {i}: {f_curr} Hz")
        elif f_curr < f_prev:
            mono_errors.append(f"non_monotonic_descending_frequency at index {i}: {f_prev} Hz -> {f_curr} Hz")
        else:
            gap = math.log10(f_curr / f_prev)
            if gap > max_log_gap_obs:
                max_log_gap_obs = gap
    if mono_errors:
        return _fail(mono_errors[:10], total_spice_points=len(raw_sp_pts))

    # 3. Full target band coverage, out-of-band rejection, min points, and max log-step gap
    grid_errors: List[str] = []
    f_start = raw_sp_pts[0][0]
    f_stop = raw_sp_pts[-1][0]
    lo_bound = freq_min_hz * (1.0 - endpoint_rel_tol)
    hi_bound = freq_max_hz * (1.0 + endpoint_rel_tol)
    out_of_band = [f for f, _ in raw_sp_pts if f < lo_bound or f > hi_bound]
    if out_of_band:
        grid_errors.append(
            f"out_of_band_points ({len(out_of_band)} points outside [{lo_bound:.2f}, {hi_bound:.2f}] Hz)"
        )
    if f_start > freq_min_hz * (1.0 + endpoint_rel_tol):
        grid_errors.append(
            f"start_endpoint_gap: first SPICE freq {f_start:.3f} Hz > target start {freq_min_hz:.3f} Hz"
        )
    if f_stop < freq_max_hz * (1.0 - endpoint_rel_tol):
        grid_errors.append(
            f"end_endpoint_gap: last SPICE freq {f_stop:.3f} Hz < target stop {freq_max_hz:.3f} Hz"
        )
    if len(raw_sp_pts) < req_min_pts:
        grid_errors.append(
            f"insufficient_points: {len(raw_sp_pts)} < required {req_min_pts} for band [{freq_min_hz:.1f}, {freq_max_hz:.1f}] Hz"
        )
    if max_log_gap_obs > req_max_log_gap + 1e-9:
        grid_errors.append(
            f"mid_band_gap_exceeded: max log10 step {max_log_gap_obs:.5f} > limit {req_max_log_gap:.5f}"
        )

    if grid_errors:
        return _fail(
            grid_errors,
            total_spice_points=len(raw_sp_pts),
            observed_band_hz=[f_start, f_stop],
            max_log10_step_gap_observed=round(max_log_gap_obs, 6),
        )

    # 4. Prepare analytical reference evaluator (prefer direct analytical evaluation at actual SPICE freqs!)
    eval_mode = "direct_analytical"
    direct_fn = analytical_eval_fn
    if direct_fn is None and pdn_params is not None:
        def _direct_from_params(f_hz: float) -> float:
            z_ic, _ = evaluate_distributed_pdn_at_freq(
                f_hz,
                reg_caps=pdn_params.get("reg_caps") or [],
                local_caps=pdn_params.get("local_caps") or [],
                r_trace_ohm=float(pdn_params.get("r_trace_ohm") or 0.0),
                l_loop_h=float(pdn_params.get("l_loop_h") or 0.0),
                plane_cap_f=float(pdn_params.get("plane_cap_f") or 0.0),
                plane_esr_ohm=float(pdn_params.get("plane_esr_ohm", PLANE_CAP_DEFAULT_ESR_OHM)),
                plane_esl_h=float(pdn_params.get("plane_esl_h", PLANE_CAP_DEFAULT_ESL_H)),
                vrm_r_ohm=pdn_params.get("vrm_r_ohm"),
                vrm_l_h=pdn_params.get("vrm_l_h"),
            )
            return abs(z_ic) if z_ic is not None else float("nan")

        direct_fn = _direct_from_params

    ana_log_f: List[float] = []
    ana_z: List[float] = []
    if direct_fn is None:
        eval_mode = "interpolated_sweep"
        if not analytical_sweep or len(analytical_sweep) < 2:
            return _fail(["missing_or_insufficient_analytical_reference"])
        ana_pts: List[Tuple[float, float]] = []
        ana_errs: List[str] = []
        for idx, p in enumerate(analytical_sweep):
            try:
                af = float(p["freq_hz"])
                az = float(p.get("z_ic_ohm", p.get("impedance_ohm")))
            except (KeyError, TypeError, ValueError) as exc:
                ana_errs.append(f"analytical_point[{idx}]: unparseable ({exc})")
                continue
            if not math.isfinite(af) or not math.isfinite(az) or af <= 0.0 or az <= 0.0:
                ana_errs.append(f"analytical_point[{idx}]: non-finite or non-positive (f={af}, z={az})")
                continue
            ana_pts.append((af, az))
        if ana_errs:
            return _fail(ana_errs[:10])
        for i in range(1, len(ana_pts)):
            if ana_pts[i][0] <= ana_pts[i - 1][0]:
                return _fail([f"analytical_sweep_not_strictly_increasing at index {i}"])
        if ana_pts[0][0] > f_start * (1.0 + 1e-4) or ana_pts[-1][0] < f_stop * (1.0 - 1e-4):
            return _fail([
                f"analytical_sweep_does_not_cover_spice_band: analytical=[{ana_pts[0][0]}, {ana_pts[-1][0]}], spice=[{f_start}, {f_stop}]"
            ])
        ana_log_f = [math.log10(f) for f, _ in ana_pts]
        ana_z = [z for _, z in ana_pts]

    def _interp_analytical(f_hz: float) -> float:
        lf = math.log10(f_hz)
        lo, hi = 0, len(ana_log_f) - 1
        while lo < hi:
            mid = (lo + hi) // 2
            if ana_log_f[mid] < lf:
                lo = mid + 1
            else:
                hi = mid
        if abs(ana_log_f[lo] - lf) < 1e-9:
            return ana_z[lo]
        idx1 = max(1, lo)
        idx0 = idx1 - 1
        x0, x1 = ana_log_f[idx0], ana_log_f[idx1]
        z0, z1 = ana_z[idx0], ana_z[idx1]
        t = (lf - x0) / (x1 - x0) if abs(x1 - x0) > 1e-12 else 0.0
        return 10.0 ** (math.log10(z0) + t * (math.log10(z1) - math.log10(z0)))

    # 5. Evaluate error across ALL SPICE points
    rel_errors: List[float] = []
    worst_err = -1.0
    worst_detail: Dict[str, Any] = {}
    for f_sp, z_sp in raw_sp_pts:
        z_an = float(direct_fn(f_sp)) if direct_fn is not None else _interp_analytical(f_sp)
        if not math.isfinite(z_an) or z_an <= 0.0:
            return _fail([f"non_finite_or_non_positive_analytical_value at {f_sp} Hz: {z_an}"])
        denom = max(abs(z_an), 1e-12)
        rel_err = abs(z_sp - z_an) / denom
        rel_errors.append(rel_err)
        if rel_err > worst_err:
            worst_err = rel_err
            worst_detail = {
                "worst_freq_hz": f_sp,
                "worst_analytical_ohm": round(z_an, 6),
                "worst_spice_ohm": round(z_sp, 6),
            }

    n_cmp = len(rel_errors)
    mean_err = sum(rel_errors) / n_cmp
    rms_err = math.sqrt(sum(e * e for e in rel_errors) / n_cmp)
    passed = worst_err < max_rel_error_threshold
    reasons: List[str] = []
    if not passed:
        reasons.append(
            f"max_rel_error_exceeded: {worst_err * 100.0:.4f}% >= {threshold_pct:.4f}% at {worst_detail.get('worst_freq_hz')} Hz"
        )
    return {
        "verification_tier": VERIFICATION_TIER,
        "status": "PASS" if passed else "FAIL",
        "passed": passed,
        "reason": None if passed else "; ".join(reasons),
        "failure_reasons": reasons,
        "evaluation_mode": eval_mode,
        "target_band_hz": [freq_min_hz, freq_max_hz],
        "observed_band_hz": [f_start, f_stop],
        "required_min_points": req_min_pts,
        "max_log10_step_gap_limit": req_max_log_gap,
        "max_log10_step_gap_observed": round(max_log_gap_obs, 6),
        "endpoint_rel_tol": endpoint_rel_tol,
        "n_compared_points": n_cmp,
        "max_rel_error": round(worst_err, 6),
        "max_rel_error_pct": round(worst_err * 100.0, 4),
        "mean_rel_error_pct": round(mean_err * 100.0, 4),
        "rms_rel_error_pct": round(rms_err * 100.0, 4),
        "threshold_pct": threshold_pct,
        **worst_detail,
    }


def run_ngspice_pdn_deck(
    deck_text: str,
    *,
    deck_filename: str = "pdn_verify.cir",
    wrdata_filename: str = "pdn_ac_out.txt",
    analytical_sweep: Optional[Sequence[Dict[str, Any]]] = None,
    analytical_eval_fn: Optional[Any] = None,
    pdn_params: Optional[Dict[str, Any]] = None,
    freq_min_hz: float = SPICE_FREQ_START_HZ,
    freq_max_hz: float = SPICE_FREQ_STOP_HZ,
    points_per_decade: int = SPICE_POINTS_PER_DECADE,
    ngspice_bin: Optional[str] = None,
    timeout_s: float = 30.0,
) -> Dict[str, Any]:
    """Run deterministic ngspice deck with strict separation of execution vs numerical verification.

    G5 fail-closed invariants:
      - Non-zero return code (e.g. rc=7), timeout, missing/empty/corrupt AC output ->
        FAIL/ERROR status (NEVER PASS!).
      - Valid rc=0 + valid parsed AC output WITHOUT analytical comparison input ->
        `SIMULATED_UNVERIFIED` (NEVER PASS!).
      - `PASS` is returned ONLY when rc==0 AND full-band numerical verification passes (<5%).
    """
    safe_deck = os.path.basename(deck_filename) or "pdn_verify.cir"
    safe_out = os.path.basename(wrdata_filename) or "pdn_ac_out.txt"
    deck_sha = hashlib.sha256(deck_text.encode("utf-8")).hexdigest()

    exe = ngspice_bin if ngspice_bin is not None else shutil.which("ngspice")
    if not exe or not pathlib.Path(exe).is_file():
        return {
            "verification_tier": VERIFICATION_TIER,
            "execution_status": "SKIPPED_NO_SIMULATOR",
            "verification_status": "NOT_VERIFIED",
            "status": "SKIPPED_NO_SIMULATOR",
            "simulator": None,
            "reason": "ngspice executable not installed in local environment; run emitted .cir deck on Colab or host with ngspice.",
            "deck_filename": safe_deck,
            "wrdata_filename": safe_out,
            "deck_sha256": deck_sha,
            "returncode": None,
            "spice_point_count": 0,
            "comparison": None,
        }

    with tempfile.TemporaryDirectory(prefix="p13_ngspice_") as td:
        workdir = pathlib.Path(td)
        cir_path = workdir / safe_deck
        out_path = workdir / safe_out
        cir_path.write_text(deck_text, encoding="utf-8", newline="\n")

        cmd = [str(exe), "-b", safe_deck]
        try:
            proc = subprocess.run(
                cmd,
                cwd=str(workdir),
                capture_output=True,
                text=True,
                timeout=timeout_s,
                check=False,
            )
        except subprocess.TimeoutExpired as exc:
            return {
                "verification_tier": VERIFICATION_TIER,
                "execution_status": "TIMEOUT",
                "verification_status": "NOT_VERIFIED",
                "status": "SIMULATION_TIMEOUT",
                "simulator": str(exe),
                "command": cmd,
                "reason": f"ngspice timed out after {timeout_s}s",
                "deck_filename": safe_deck,
                "wrdata_filename": safe_out,
                "deck_sha256": deck_sha,
                "returncode": None,
                "stderr_tail": (str(exc.stderr).strip().splitlines()[-8:] if exc.stderr else []),
                "spice_point_count": 0,
                "comparison": None,
            }

        stdout_tail = proc.stdout.strip().splitlines()[-8:] if proc.stdout else []
        stderr_tail = proc.stderr.strip().splitlines()[-8:] if proc.stderr else []

        # Gate 1: Non-zero exit code MUST fail closed even if partial output file exists!
        if proc.returncode != 0:
            return {
                "verification_tier": VERIFICATION_TIER,
                "execution_status": "FAILED_NONZERO_EXIT",
                "verification_status": "NOT_VERIFIED",
                "status": "SIMULATION_FAILED",
                "simulator": str(exe),
                "command": cmd,
                "reason": f"ngspice exited with non-zero returncode rc={proc.returncode}",
                "deck_filename": safe_deck,
                "wrdata_filename": safe_out,
                "deck_sha256": deck_sha,
                "returncode": proc.returncode,
                "stdout_tail": stdout_tail,
                "stderr_tail": stderr_tail,
                "spice_point_count": 0,
                "comparison": None,
            }

        # Gate 2: Output file must exist and be non-empty
        if not out_path.is_file() or out_path.stat().st_size == 0:
            return {
                "verification_tier": VERIFICATION_TIER,
                "execution_status": "FAILED_MISSING_OUTPUT",
                "verification_status": "NOT_VERIFIED",
                "status": "SIMULATION_FAILED",
                "simulator": str(exe),
                "command": cmd,
                "reason": f"ngspice exited rc=0 without writing non-empty {safe_out}",
                "deck_filename": safe_deck,
                "wrdata_filename": safe_out,
                "deck_sha256": deck_sha,
                "returncode": proc.returncode,
                "stdout_tail": stdout_tail,
                "stderr_tail": stderr_tail,
                "spice_point_count": 0,
                "comparison": None,
            }

        # Gate 3: Strict parse of AC output (corrupt or empty output -> PARSE_ERROR, never PASS)
        try:
            spice_sweep = parse_ngspice_ac_output(out_path, strict=True)
        except Exception as exc:
            return {
                "verification_tier": VERIFICATION_TIER,
                "execution_status": "FAILED_PARSE_ERROR",
                "verification_status": "NOT_VERIFIED",
                "status": "PARSE_ERROR",
                "simulator": str(exe),
                "command": cmd,
                "reason": f"Failed to parse ngspice AC output {safe_out}: {exc}",
                "deck_filename": safe_deck,
                "wrdata_filename": safe_out,
                "deck_sha256": deck_sha,
                "returncode": proc.returncode,
                "stdout_tail": stdout_tail,
                "stderr_tail": stderr_tail,
                "spice_point_count": 0,
                "comparison": None,
            }

        if not spice_sweep:
            return {
                "verification_tier": VERIFICATION_TIER,
                "execution_status": "FAILED_PARSE_ERROR",
                "verification_status": "NOT_VERIFIED",
                "status": "PARSE_ERROR",
                "simulator": str(exe),
                "command": cmd,
                "reason": f"ngspice AC output {safe_out} contained 0 data points",
                "deck_filename": safe_deck,
                "wrdata_filename": safe_out,
                "deck_sha256": deck_sha,
                "returncode": proc.returncode,
                "stdout_tail": stdout_tail,
                "stderr_tail": stderr_tail,
                "spice_point_count": 0,
                "comparison": None,
            }

        # Gate 4: Numerical verification requires explicit analytical comparison reference!
        has_analytical_ref = (
            analytical_sweep is not None
            or analytical_eval_fn is not None
            or pdn_params is not None
        )
        if not has_analytical_ref:
            return {
                "verification_tier": VERIFICATION_TIER,
                "execution_status": "OK",
                "verification_status": "UNVERIFIED",
                "status": "SIMULATED_UNVERIFIED",
                "simulator": str(exe),
                "command": cmd,
                "reason": "ngspice exited rc=0 with AC data, but no analytical comparison reference was provided; cannot claim PASS.",
                "deck_filename": safe_deck,
                "wrdata_filename": safe_out,
                "deck_sha256": deck_sha,
                "returncode": proc.returncode,
                "stdout_tail": stdout_tail,
                "stderr_tail": stderr_tail,
                "spice_point_count": len(spice_sweep),
                "comparison": None,
                "spice_sweep": spice_sweep,
            }

        comparison = compare_pdn_analytical_vs_spice(
            analytical_sweep,
            spice_sweep,
            freq_min_hz=freq_min_hz,
            freq_max_hz=freq_max_hz,
            points_per_decade=points_per_decade,
            analytical_eval_fn=analytical_eval_fn,
            pdn_params=pdn_params,
        )
        ver_passed = bool(comparison.get("passed"))
        status = "PASS" if ver_passed else "MISMATCH_EXCEEDS_THRESHOLD"
        return {
            "verification_tier": VERIFICATION_TIER,
            "execution_status": "OK",
            "verification_status": "PASS" if ver_passed else "FAIL",
            "status": status,
            "simulator": str(exe),
            "command": cmd,
            "reason": None if ver_passed else comparison.get("reason"),
            "deck_filename": safe_deck,
            "wrdata_filename": safe_out,
            "deck_sha256": deck_sha,
            "returncode": proc.returncode,
            "stdout_tail": stdout_tail,
            "stderr_tail": stderr_tail,
            "spice_point_count": len(spice_sweep),
            "comparison": comparison,
            "spice_sweep": spice_sweep,
        }


def run_spice_model(
    pdn_report: Dict[str, Any],
    *,
    run_simulator: bool = True,
    emit_dir: Optional[pathlib.Path] = None,
    ngspice_bin: Optional[str] = None,
) -> Dict[str, Any]:
    """Emit deterministic ngspice `.cir` deck(s) for analyzed PDN rails and optionally simulate."""
    rails_internal: Dict[str, Dict[str, Any]] = pdn_report.get("_rails_internal") or {}
    deck_entries: Dict[str, Dict[str, Any]] = {}

    if emit_dir is not None:
        emit_dir.mkdir(parents=True, exist_ok=True)

    for rail, rdata in sorted(rails_internal.items()):
        reg_caps = rdata.get("reg_caps") or []
        local_caps = rdata.get("local_caps") or []
        plane_cap_f = float(rdata.get("plane_cap_f") or 0.0)
        if not reg_caps and not local_caps and plane_cap_f <= 0.0:
            continue
        safe_tag = re.sub(r"[^A-Za-z0-9_]", "_", rail).strip("_") or "rail"
        cir_name = f"pdn_{safe_tag.lower()}.cir"
        out_name = f"pdn_{safe_tag.lower()}_ac.txt"
        r_trace = float(rdata.get("r_trace_ohm") or 0.0)
        l_loop = float(rdata.get("l_loop_h") or 0.0)
        deck_text = generate_pdn_spice_deck(
            rail_name=rail,
            reg_caps=reg_caps,
            local_caps=local_caps,
            r_trace_ohm=r_trace,
            l_loop_h=l_loop,
            plane_cap_f=plane_cap_f,
            freq_start_hz=SPICE_FREQ_START_HZ,
            freq_stop_hz=SPICE_FREQ_STOP_HZ,
            points_per_decade=SPICE_POINTS_PER_DECADE,
            wrdata_filename=out_name,
        )
        deck_sha = hashlib.sha256(deck_text.encode("utf-8")).hexdigest()

        if emit_dir is not None:
            (emit_dir / os.path.basename(cir_name)).write_text(deck_text, encoding="utf-8", newline="\n")

        if run_simulator:
            sim_res = run_ngspice_pdn_deck(
                deck_text,
                deck_filename=cir_name,
                wrdata_filename=out_name,
                analytical_sweep=rdata.get("_full_sweep"),
                pdn_params={
                    "reg_caps": reg_caps,
                    "local_caps": local_caps,
                    "r_trace_ohm": r_trace,
                    "l_loop_h": l_loop,
                    "plane_cap_f": plane_cap_f,
                },
                ngspice_bin=ngspice_bin,
            )
            sim_res.pop("spice_sweep", None)
        else:
            sim_res = {
                "verification_tier": VERIFICATION_TIER,
                "execution_status": "DECK_EMITTED_ONLY",
                "verification_status": "NOT_VERIFIED",
                "status": "DECK_EMITTED_ONLY",
                "simulator": None,
                "reason": "Simulator execution disabled by caller.",
                "deck_filename": os.path.basename(cir_name),
                "wrdata_filename": os.path.basename(out_name),
                "deck_sha256": deck_sha,
                "returncode": None,
                "spice_point_count": 0,
                "comparison": None,
            }

        deck_entries[rail] = {
            **sim_res,
            "deck_line_count": len(deck_text.splitlines()),
            "freq_start_hz": SPICE_FREQ_START_HZ,
            "freq_stop_hz": SPICE_FREQ_STOP_HZ,
            "points_per_decade": SPICE_POINTS_PER_DECADE,
        }

    required_rails = list(pdn_report.get("required_rails") or sorted(rails_internal.keys()))
    pdn_applicability = str(pdn_report.get("applicability") or ("NOT_APPLICABLE" if not required_rails else "REQUIRED"))
    missing_spice_rails = [r for r in required_rails if r not in deck_entries]

    statuses = {str(d.get("status") or "").upper() for d in deck_entries.values()}
    ver_statuses = {str(d.get("verification_status") or "").upper() for d in deck_entries.values()}
    _FAIL_STATUSES = {
        "FAIL",
        "SIMULATION_FAILED",
        "SIMULATION_TIMEOUT",
        "PARSE_ERROR",
        "MISMATCH_EXCEEDS_THRESHOLD",
        "VERIFICATION_FAILED",
    }
    _KNOWN_NONPASS_STATUSES = {
        "SIMULATED_UNVERIFIED",
        "SKIPPED_NO_SIMULATOR",
        "DECK_EMITTED_ONLY",
        "NO_PDN_RAILS",
        "INCOMPLETE",
        "UNKNOWN",
    }

    if pdn_applicability == "NOT_APPLICABLE" and not required_rails and not deck_entries:
        overall = "NOT_APPLICABLE"
        spice_exec = "NOT_APPLICABLE"
        spice_ver = "NOT_APPLICABLE"
        spice_app = "NOT_APPLICABLE"
        spice_app_reason = "No required power rails identified on board; SPICE PDN check is not applicable."
    elif not deck_entries:
        overall = "NO_PDN_RAILS"
        spice_exec = "NOT_EXECUTED"
        spice_ver = "NOT_VERIFIED"
        spice_app = "REQUIRED"
        spice_app_reason = (
            f"Required power rails {required_rails} had no simulatable PDN elements (caps/planes)."
        )
    elif statuses & _FAIL_STATUSES:
        overall = "FAIL"
        spice_exec = "FAILED" if (statuses & {"SIMULATION_FAILED", "SIMULATION_TIMEOUT", "PARSE_ERROR"}) else "EXECUTED"
        spice_ver = "VERIFICATION_FAILED"
        spice_app = "REQUIRED"
        spice_app_reason = "Required SPICE PDN verification failed."
    elif "SIMULATED_UNVERIFIED" in statuses:
        overall = "SIMULATED_UNVERIFIED"
        spice_exec = "EXECUTED"
        spice_ver = "NOT_VERIFIED"
        spice_app = "REQUIRED"
        spice_app_reason = "SPICE executed without passing numerical verification."
    elif "SKIPPED_NO_SIMULATOR" in statuses:
        overall = "SKIPPED_NO_SIMULATOR"
        spice_exec = "SKIPPED_NO_SIMULATOR"
        spice_ver = "NOT_VERIFIED"
        spice_app = "REQUIRED"
        spice_app_reason = "ngspice simulator binary not available."
    elif "DECK_EMITTED_ONLY" in statuses:
        overall = "DECK_EMITTED_ONLY"
        spice_exec = "DECK_EMITTED_ONLY"
        spice_ver = "NOT_VERIFIED"
        spice_app = "REQUIRED"
        spice_app_reason = "SPICE deck emitted without running simulator."
    elif statuses - {"PASS"}:
        overall = "UNKNOWN" if (statuses - {"PASS"}) <= _KNOWN_NONPASS_STATUSES else "INVALID_STATUS"
        spice_exec = "UNKNOWN"
        spice_ver = "NOT_VERIFIED"
        spice_app = "REQUIRED"
        spice_app_reason = f"Non-PASS rail SPICE status(es): {sorted(statuses - {'PASS'})}"
    elif missing_spice_rails:
        overall = "NO_PDN_RAILS"
        spice_exec = "PARTIAL"
        spice_ver = "NOT_VERIFIED"
        spice_app = "REQUIRED"
        spice_app_reason = f"Required power rail(s) missing SPICE verification: {missing_spice_rails}"
    elif ver_statuses and not (ver_statuses <= {"PASS", "VERIFIED_PASS"}):
        overall = "SIMULATED_UNVERIFIED"
        spice_exec = "EXECUTED"
        spice_ver = "NOT_VERIFIED"
        spice_app = "REQUIRED"
        spice_app_reason = f"SPICE verification_status not uniformly VERIFIED_PASS: {sorted(ver_statuses)}"
    else:
        overall = "PASS"
        spice_exec = "EXECUTED"
        spice_ver = "VERIFIED_PASS"
        spice_app = "REQUIRED"
        spice_app_reason = f"All {len(deck_entries)} required power rail(s) simulated and numerically verified."

    return {
        "verification_tier": VERIFICATION_TIER,
        "model_id": "SPICE-MODEL",
        "status": overall,
        "execution_status": spice_exec,
        "verification_status": spice_ver,
        "applicability": spice_app,
        "applicability_reason": spice_app_reason,
        "missing_required_rails": missing_spice_rails,
        "freq_start_hz": SPICE_FREQ_START_HZ,
        "freq_stop_hz": SPICE_FREQ_STOP_HZ,
        "points_per_decade": SPICE_POINTS_PER_DECADE,
        "max_rel_error_limit_pct": round(SPICE_MAX_REL_ERROR_LIMIT * 100.0, 2),
        "rails": deck_entries,
    }


# ---------------------------------------------------------------------------
# Main Board Analysis Orchestrator
# ---------------------------------------------------------------------------


def analyze_pcb_electrical(
    pcb_path: str | pathlib.Path,
    *,
    schematic_path: Optional[str | pathlib.Path] = None,
    constraints_path: Optional[str | pathlib.Path] = None,
    constraints_dict: Optional[Dict[str, Any]] = None,
    rail_specs: Optional[Dict[str, Dict[str, Any]]] = None,
    pdn_config_path: Optional[str | pathlib.Path] = None,
    default_i_trans_a: Optional[float] = None,
    default_ripple_pct: float = 5.0,
    run_spice: bool = True,
    emit_spice_dir: Optional[str | pathlib.Path] = None,
    ngspice_bin: Optional[str] = None,
    kicad_happy_dir: str | pathlib.Path = DEFAULT_KICAD_HAPPY_DIR,
) -> Dict[str, Any]:
    """Run full Phase 13 electrical analysis (RP + LOOP-L + SI-SKEW + PDN + SPICE)."""
    pcb_p = pathlib.Path(pcb_path).resolve()
    if not pcb_p.is_file():
        raise FileNotFoundError(f"PCB file not found: {pcb_p}")

    kh_dir = pathlib.Path(kicad_happy_dir).resolve()
    upstream = p9_adapter.verify_upstream_pin(kh_dir)
    kh = _load_kh_p13_modules(kh_dir)

    constraints_obj: Optional[Dict[str, Any]] = constraints_dict
    constraints_sha: Optional[str] = None
    constraints_name: Optional[str] = None
    if constraints_path is not None:
        cp = pathlib.Path(constraints_path).resolve()
        if not cp.is_file():
            raise FileNotFoundError(f"Constraints JSON not found: {cp}")
        constraints_obj = json.loads(cp.read_text(encoding="utf-8"))
        constraints_sha = p9_adapter.sha256_file(cp)
        constraints_name = cp.name

    board = kh["read_board"](str(pcb_p))
    stackup_info = _extract_stackup_summary(board, constraints_obj, kh)
    hints = _extract_constraints_hints(constraints_obj)

    # 1. RP-MODEL
    rp_res, rp_findings, rp_unknowns = run_rp_model(
        board, stackup_info, kh, constraints_hints=hints
    )

    # 2. LOOP-L-MODEL
    loop_res, loop_findings, rail_feed = run_loop_l_model(
        board, stackup_info, rp_res, kh, constraints_hints=hints
    )

    # 2b. SI-SKEW-MODEL
    skew_res, skew_findings, skew_unknowns = run_si_skew_model(
        board, stackup_info, kh, constraints_hints=hints
    )

    sch_p_resolved: Optional[pathlib.Path] = None
    sch_sha: Optional[str] = None
    if schematic_path is not None:
        sp = pathlib.Path(schematic_path).resolve()
        if sp.is_file():
            sch_p_resolved = sp
            sch_sha = p9_adapter.sha256_file(sp)

    pdn_cfg_sha: Optional[str] = None
    pdn_cfg_name: Optional[str] = None
    effective_rail_specs = rail_specs
    if pdn_config_path is not None:
        pdp = pathlib.Path(pdn_config_path).resolve()
        if not pdp.is_file():
            raise FileNotFoundError(f"PDN config JSON not found: {pdp}")
        pdn_cfg_sha = p9_adapter.sha256_file(pdp)
        pdn_cfg_name = pdp.name
        raw_pdn_doc = json.loads(pdp.read_text(encoding="utf-8"))
        board_dev = next(
            (str(fp.get("value") or "") for fp in (board.footprints or []) if str(fp.get("reference") or "") == "U1"),
            None,
        )
        validated_cfg = validate_pdn_config(raw_pdn_doc, board_device=board_dev)
        if effective_rail_specs is None:
            effective_rail_specs = validated_cfg["rail_specs"]

    # 3. PDN-MODEL
    pdn_res, pdn_findings, pdn_unknowns = run_pdn_model(
        board,
        stackup_info,
        rail_feed,
        kh,
        constraints_hints=hints,
        rail_specs=effective_rail_specs,
        schematic_path=sch_p_resolved,
        default_i_trans_a=default_i_trans_a,
        default_ripple_pct=default_ripple_pct,
    )

    # 4. SPICE-MODEL
    emit_dir_p = pathlib.Path(emit_spice_dir).resolve() if emit_spice_dir is not None else None
    spice_res = run_spice_model(
        pdn_res,
        run_simulator=run_spice,
        emit_dir=emit_dir_p,
        ngspice_bin=ngspice_bin,
    )
    # Strip internal full sweep arrays before serializing report
    pdn_public = {k: v for k, v in pdn_res.items() if k != "_rails_internal"}

    findings = rp_findings + loop_findings + skew_findings + pdn_findings
    findings.sort(
        key=lambda f: (
            str(f.get("model_id", "")),
            str(f.get("rule_id", "")),
            str(f.get("severity", "")),
            ",".join(f.get("nets") or []),
            ",".join(f.get("components") or []),
            str(f.get("summary", "")),
        )
    )

    loop_unknowns = list(loop_res.get("unknowns") or [])
    unknowns = rp_unknowns + loop_unknowns + skew_unknowns + pdn_unknowns
    if not stackup_info["authoritative"]:
        unknowns.append(
            {
                "domain": "stackup",
                "rule_id": "P13-UNK-STACKUP",
                "missing_authority": ["explicit_pcb_stackup"],
                "impact": "SIGN_OFF_BLOCKING",
                "reason": "PCB omits explicit (stackup ...); impedance, delay, and C_plane are UNKNOWN.",
            }
        )

    spice_st_up = str(spice_res.get("status") or "").upper()
    _SPICE_HARD_FAIL = {
        "FAIL",
        "SIMULATION_FAILED",
        "SIMULATION_TIMEOUT",
        "PARSE_ERROR",
        "MISMATCH_EXCEEDS_THRESHOLD",
        "VERIFICATION_FAILED",
        "INVALID_STATUS",
    }
    if spice_st_up not in ("PASS", "NOT_APPLICABLE") and spice_st_up not in _SPICE_HARD_FAIL:
        unknowns.append(
            {
                "domain": "spice_model",
                "rule_id": "P13-SPICE-UNVERIFIED",
                "missing_authority": [f"spice_verification:{spice_st_up}"],
                "impact": "SIGN_OFF_BLOCKING",
                "reason": (
                    f"Mandatory SPICE-MODEL status is {spice_st_up} "
                    f"(execution={spice_res.get('execution_status')}, "
                    f"verification={spice_res.get('verification_status')}); cannot promote to PASS."
                ),
            }
        )

    unknowns.sort(key=lambda u: (str(u.get("domain", "")), str(u.get("rule_id", "")), str(u.get("rail", ""))))

    sev_counts = {"error": 0, "warning": 0, "info": 0}
    for f in findings:
        sv = str(f.get("severity", "info"))
        sev_counts[sv] = sev_counts.get(sv, 0) + 1

    model_statuses = {
        "rp_model": {
            "execution_status": "EXECUTED",
            "verification_status": "VERIFIED" if rp_res["status"] in ("PASS", "WARN", "FAIL") else "NOT_VERIFIED",
            "applicability": "REQUIRED",
            "status": rp_res["status"],
        },
        "loop_l_model": {
            "execution_status": "EXECUTED",
            "verification_status": "VERIFIED" if loop_res["status"] in ("PASS", "WARN", "FAIL") else "NOT_VERIFIED",
            "applicability": "REQUIRED",
            "status": loop_res["status"],
        },
        "si_skew_model": {
            "execution_status": "EXECUTED",
            "verification_status": "VERIFIED" if skew_res["status"] in ("PASS", "WARN", "FAIL", "NOT_APPLICABLE") else "NOT_VERIFIED",
            "applicability": "NOT_APPLICABLE" if not (skew_res.get("pairs") or []) else "REQUIRED",
            "status": skew_res["status"],
        },
        "pdn_model": {
            "execution_status": "EXECUTED" if pdn_public["status"] != "BLOCKED" else "BLOCKED",
            "verification_status": (
                "NOT_APPLICABLE"
                if pdn_public["status"] == "NOT_APPLICABLE"
                else ("VERIFIED" if pdn_public["status"] in ("PASS", "FAIL") else "NOT_VERIFIED")
            ),
            "applicability": pdn_public.get("applicability", "REQUIRED"),
            "status": pdn_public["status"],
        },
        "spice_model": {
            "execution_status": spice_res.get("execution_status", "UNKNOWN"),
            "verification_status": spice_res.get("verification_status", "NOT_VERIFIED"),
            "applicability": spice_res.get("applicability", "REQUIRED"),
            "status": spice_res["status"],
        },
    }

    sub_statuses = {m["status"] for m in model_statuses.values()}
    has_blocking_unk = any(u.get("impact") == "SIGN_OFF_BLOCKING" for u in unknowns)
    if (
        sev_counts["error"] > 0
        or spice_st_up in _SPICE_HARD_FAIL
        or "FAIL" in sub_statuses
        or "INVALID_STATUS" in sub_statuses
    ):
        overall_status = "FAIL"
    elif "BLOCKED" in sub_statuses:
        overall_status = "BLOCKED"
    elif has_blocking_unk or any(st not in ("PASS", "WARN", "NOT_APPLICABLE") for st in sub_statuses):
        overall_status = "UNKNOWN"
    elif sev_counts["warning"] > 0 or "WARN" in sub_statuses:
        overall_status = "WARN"
    else:
        overall_status = "PASS"

    stackup_public = {
        "authoritative": stackup_info["authoritative"],
        "source": stackup_info["source"],
        "copper_order": stackup_info["copper_order"],
        "copper_layer_count": stackup_info["copper_layer_count"],
        "board_thickness_mm": stackup_info["board_thickness_mm"],
        "dielectric_er": stackup_info["dielectric_er"],
        "pair_dielectric_mm": stackup_info["pair_dielectric_mm"],
    }

    report_core: Dict[str, Any] = {
        "schema_version": SCHEMA_VERSION,
        "engine_version": ENGINE_VERSION,
        "verification_tier": VERIFICATION_TIER,
        "zero_llm": True,
        "physical_compliance_claim": False,
        "fab_signoff_claim": False,
        "model_disclaimer": MODEL_DISCLAIMER,
        "upstream": {
            "repo": upstream["repo"],
            "license": upstream["license"],
            "version": upstream["version"],
            "pinned_commit": upstream["pinned_commit"],
            "commit_verified": upstream["commit_verified"],
        },
        "inputs": {
            "pcb": pcb_p.name,
            "pcb_sha256": p9_adapter.sha256_file(pcb_p),
            "schematic": sch_p_resolved.name if sch_p_resolved is not None else None,
            "schematic_sha256": sch_sha,
            "constraints": constraints_name,
            "constraints_sha256": constraints_sha,
            "pdn_config": pdn_cfg_name,
            "pdn_config_sha256": pdn_cfg_sha,
            "default_i_trans_a": default_i_trans_a,
            "default_ripple_pct": default_ripple_pct,
        },
        "stackup": stackup_public,
        "rp_model": rp_res,
        "loop_l_model": loop_res,
        "si_skew_model": skew_res,
        "pdn_model": pdn_public,
        "spice_model": spice_res,
        "findings": findings,
        "unknowns": unknowns,
        "summary": {
            "overall_status": overall_status,
            "verification_tier": VERIFICATION_TIER,
            "finding_counts_by_severity": sev_counts,
            "rule_ids": sorted({f["rule_id"] for f in findings}),
            "unknown_count": len(unknowns),
            "has_signoff_unknown": has_blocking_unk,
            "rp_status": rp_res["status"],
            "loop_l_status": loop_res["status"],
            "si_skew_status": skew_res["status"],
            "pdn_status": pdn_public["status"],
            "spice_status": spice_res["status"],
            "model_statuses": model_statuses,
        },
    }

    validate_report_schema(report_core)
    digest = hashlib.sha256(
        json.dumps(report_core, sort_keys=True, separators=(",", ":")).encode("utf-8")
    ).hexdigest()
    return {"deterministic_sha256": digest, **report_core}


# ---------------------------------------------------------------------------
# CLI Entrypoint
# ---------------------------------------------------------------------------


def _atomic_write_json(path: pathlib.Path, data: Dict[str, Any], compact: bool = False) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(data, indent=None if compact else 2, sort_keys=True) + "\n"
    tmp_path = path.with_suffix(path.suffix + ".tmp")
    tmp_path.write_text(text, encoding="utf-8")
    os.replace(tmp_path, path)


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Phase 13 Electrical Analysis Engine (MODEL_LUMPED_PROXY): "
            "RP-MODEL, LOOP-L-MODEL, SI-SKEW-MODEL, PDN-MODEL, SPICE-MODEL."
        )
    )
    parser.add_argument("--pcb", default=None, help="Path to post-refill .kicad_pcb file")
    parser.add_argument("--constraints", default=None, help="Optional Phase 11 constraints.json")
    parser.add_argument(
        "--pdn-config",
        default=None,
        help="Optional JSON mapping rail -> {v_rail, i_trans_a, ripple_pct, f_eval_max_hz}",
    )
    parser.add_argument(
        "--i-trans",
        type=float,
        default=None,
        help="Explicit default PDN transient current (A); omit to fail-closed UNKNOWN if unconfigured",
    )
    parser.add_argument("--ripple-pct", type=float, default=5.0, help="Allowed PDN ripple %% (default 5.0)")
    parser.add_argument("--emit-spice-dir", default=None, help="Directory to write deterministic ngspice .cir decks")
    parser.add_argument("--no-spice-run", action="store_true", help="Emit SPICE decks without invoking ngspice")
    parser.add_argument(
        "--compare-analytical",
        default=None,
        help="Standalone comparison mode: analytical PDN JSON path",
    )
    parser.add_argument(
        "--compare-spice-output",
        default=None,
        help="Standalone comparison mode: ngspice wrdata/.print AC output path",
    )
    parser.add_argument(
        "--kicad-happy-dir",
        default=str(DEFAULT_KICAD_HAPPY_DIR),
        help="Path to read-only pinned kicad-happy-ref checkout",
    )
    parser.add_argument("--output", "-o", default=None, help="Write deterministic JSON report to path")
    parser.add_argument("--compact", action="store_true", help="Write compact JSON")
    parser.add_argument(
        "--strict",
        action="store_true",
        help="Exit rc=1 on FAIL, rc=2 on UNKNOWN/BLOCKED",
    )
    args = parser.parse_args(argv)

    # Standalone analytical vs ngspice comparison mode (for Colab cross-check)
    if args.compare_analytical and args.compare_spice_output:
        try:
            ana_doc = json.loads(pathlib.Path(args.compare_analytical).read_text(encoding="utf-8"))
            ana_sweep = ana_doc["sweep"] if isinstance(ana_doc, dict) and "sweep" in ana_doc else ana_doc
            pdn_params = (ana_doc.get("pdn_params") or ana_doc.get("params")) if isinstance(ana_doc, dict) else None
            sp_sweep = parse_ngspice_ac_output(pathlib.Path(args.compare_spice_output))
            cmp_res = compare_pdn_analytical_vs_spice(ana_sweep, sp_sweep, pdn_params=pdn_params)
        except Exception as exc:
            print(f"ERROR: {exc}", file=sys.stderr)
            return 2
        if args.output:
            _atomic_write_json(pathlib.Path(args.output), cmp_res, compact=args.compact)
        else:
            print(json.dumps(cmp_res, indent=None if args.compact else 2, sort_keys=True))
        return 0 if cmp_res.get("passed") else 1

    if not args.pcb:
        parser.error("Provide --pcb (or both --compare-analytical and --compare-spice-output).")

    rail_specs = None
    if args.pdn_config:
        rail_specs = json.loads(pathlib.Path(args.pdn_config).read_text(encoding="utf-8"))

    try:
        report = analyze_pcb_electrical(
            pcb_path=args.pcb,
            constraints_path=args.constraints,
            rail_specs=rail_specs,
            default_i_trans_a=args.i_trans,
            default_ripple_pct=args.ripple_pct,
            run_spice=not args.no_spice_run,
            emit_spice_dir=args.emit_spice_dir,
            kicad_happy_dir=args.kicad_happy_dir,
        )
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    if args.output:
        _atomic_write_json(pathlib.Path(args.output), report, compact=args.compact)
    else:
        print(json.dumps(report, indent=None if args.compact else 2, sort_keys=True))

    if args.strict:
        st = report["summary"]["overall_status"]
        if st in ("UNKNOWN", "BLOCKED"):
            return 2
        if st == "FAIL":
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
