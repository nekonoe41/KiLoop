#!/usr/bin/env python3
"""Phase 10 PCB Router (KiLoop).

Thin, toggleable runtime-patched wrapper over frozen upstream
`../pcb-phase7-ref/contrib/gemini/issue33/G75/p5_circuit_mechanics/real_board_eval.py`.

Preserves exact upstream geometry/legalization (`EPS=0.006`, `seg_clear_of_fixed`,
`via_clear_of_fixed`, `load_kicad_board`, `write_routed_kicad_pcb`,
`_compute_circuit_field_guidance`) and the PLAN.md filename invariant
(`<out_dir>/<mode>/routed_<board>_s<seed>.kicad_pcb`) without mutating upstream
files or module globals.

Toggleable single-factor flags (Phase 10, `pcb/phase9_15/PLAN.md` Section 2):
  (1) enable_thermal_guard   (Step 10.1): expand F&B.Cu / *.Cu on zones, parse
      thermal_gap / thermal_bridge_width / min_thickness / clearance / pad
      zone_connect & thermal_bridge_angle, build 4 thermal spokes per PTH zone
      pad, protect >=2 surviving spokes during candidate generation & CP-SAT,
      stitch isolated PTH zone pour islands, and add `py_starved_thermal` check
      to independent DRC.
  (2) enable_pad_raster_cache (Step 10.2a): O(N_pads) uint16 board-wide
      blocker-count raster (`tot_blk == own_blk[net]`) + cached plane-fanout
      raster (bit-identical legality).
  (3) enable_spatial_index    (Step 10.2b): per-layer 2D cell-hash broadphase
      for incremental `conflict_build` + cached `TrackSeg` LineStrings for
      `placed` and independent DRC.
  (4) enable_astar_noalloc    (Step 10.2c): preallocated buffers + generation
      stamp `visit_stamp` + cached byte masks + inline heuristic/guidance in A*.
  (5) enable_cpsat_prune      (Step 10.2d): dominance-safe candidate pruning,
      conflict clique compression (`AddAtMostOne`), and cross-round `AddHint`
      warm-starting.
  (6) mode `adaptive_photon_none` (Step 10.3): run PHOTON first, fallback to
      None only if `unrouted > 0` or `py_drc + py_starved_thermal > 0` within
      the 120s wall budget, recording both attempts and fallback cost.
"""
from __future__ import annotations

import os

# Pin BLAS/OpenMP threads before importing numpy/scipy for reproducible runs.
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import argparse
import dataclasses
import datetime
import fnmatch
import hashlib
import heapq
import inspect
import json
import math
import pathlib
import platform
import re
import resource
import shutil
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, FrozenSet, List, Optional, Sequence, Set, Tuple

import numpy as np
import shapely
from ortools.sat.python import cp_model
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import unary_union

LAB_ROOT = pathlib.Path(__file__).resolve().parent.parent.parent
PHASE7_REF_DIR = (LAB_ROOT.parent / "pcb-phase7-ref").resolve()
G75_DIR = PHASE7_REF_DIR / "contrib" / "gemini" / "issue33" / "G75"
P5_DIR = G75_DIR / "p5_circuit_mechanics"
PUBLIC_BOARDS_DIR = P5_DIR / "public_boards"

for _p in (str(P5_DIR), str(G75_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from drc_individual_diff import canonical_board_id  # noqa: E402
from kicad_io import _parse_sexpr, _tokenize_sexpr  # noqa: E402
import real_board_eval  # noqa: E402
from real_board_eval import (  # noqa: E402
    BoardPad,
    KiCadBoard,
    PlaneZone,
    TrackSeg,
    ViaItem,
    _find_child,
    _make_pad_geom,
    load_kicad_board as _load_kicad_board_upstream,
    run_independent_drc,
    write_routed_kicad_pcb,
)

EPS = 0.006

ALL_BOARDS: Tuple[str, ...] = (
    "sparkfun_lis3dh_micro",
    "sparkfun_qwiic_imu_bmi330",
    "sparkfun_bmv080",
    "sparkfun_qwiic_dpad",
    "sparkfun_qwiic_nav",
)
DEV_BOARDS: Tuple[str, ...] = (
    "sparkfun_lis3dh_micro",
    "sparkfun_qwiic_dpad",
)
SUPPORTED_MODES: Tuple[str, ...] = (
    "none",
    "cold_sparse",
    "photon",
    "adaptive_photon_none",
    "adaptive_none_photon",
    "adaptive_auto",
)


@dataclass(frozen=True)
class P10Config:
    """Single-factor toggles for Phase 10 features."""

    enable_thermal_guard: bool = True
    enable_pad_raster_cache: bool = True
    enable_spatial_index: bool = True
    enable_astar_noalloc: bool = True
    enable_cpsat_prune: bool = True
    enable_edge_cuts_keepout: bool = True
    enable_dense_astar_budget_guard: bool = True
    enable_clock_return_path_guard: bool = True

    def to_dict(self) -> Dict[str, bool]:
        return dataclasses.asdict(self)


# =============================================================================
# G3 & G4: KiCad Rule Resolution (Netclasses, Pad/Setup Mask, DRU, HARD Rules)
# =============================================================================


class UnsupportedHardConstraintError(ValueError):
    """Fail-closed exception raised when an unsupported HARD constraint is passed to the router."""


SUPPORTED_HARD_CONSTRAINT_KEYS: FrozenSet[str] = frozenset(
    {
        "min_trace_width_mm",
        "min_track_width_mm",
        "min_clearance_mm",
        "min_copper_edge_clearance_mm",
        "min_via_diameter_mm",
        "min_via_drill_mm",
        "min_via_annular_width_mm",
        "min_hole_clearance_mm",
        "min_hole_to_hole_mm",
        "solder_mask_min_width_mm",
        "min_resolved_spokes",
        "per_net_width_mm",
        "per_net_clearance_mm",
        "per_net_via_diameter_mm",
        "per_net_via_drill_mm",
    }
)

SUPPORTED_P11_HARD_TYPES: FrozenSet[str] = frozenset(
    {
        "board_min_track_width",
        "board_min_clearance",
        "board_min_via_geometry",
        "board_copper_edge_clearance",
        "board_thermal_spokes_min",
        "board_solder_mask_min_web",
        "net_track_width_min",
        "power_trace_width_ipc2152",
        "net_clearance_min",
        "net_via_geometry",
        "fixed_pin_lock",
        "voltage_domain_verified_tolerant",
    }
)


def _parse_kicad_unit_mm(raw: Any) -> Optional[float]:
    """Parse a KiCad dimensional token (e.g. '0.25mm', '6mil', '0.01in', '250um', '0.15') into mm."""
    if isinstance(raw, (int, float)):
        return float(raw)
    if not isinstance(raw, str):
        return None
    s = raw.strip().lower()
    if not s:
        return None
    m = re.match(r"^([+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:e[+-]?\d+)?)\s*(mm|mil|in|inch|um)?$", s)
    if not m:
        return None
    val = float(m.group(1))
    unit = m.group(2) or "mm"
    if unit == "mm":
        return val
    if unit == "mil":
        return val * 0.0254
    if unit in ("in", "inch"):
        return val * 25.4
    if unit == "um":
        return val * 0.001
    return val


@dataclass
class PadExtraInfo:
    pad_idx: int
    has_f_mask: bool = False
    has_b_mask: bool = False
    explicit_solder_mask_margin: Optional[float] = None
    explicit_clearance: Optional[float] = None
    custom_shape: bool = False
    oval_slot_drill: bool = False


@dataclass
class BoardRuleContext:
    """Resolved board, netclass, pad, solder-mask, DRU, and HARD routing rules."""

    min_clearance: float
    min_track_width: float
    min_via_diameter: float
    min_through_hole_diameter: float
    min_via_annular_width: float
    hole_clearance: float
    hole_to_hole: float
    copper_edge_clearance: float
    default_clearance: float
    default_track_width: float
    default_via_diameter: float
    default_via_drill: float
    pad_to_mask_clearance: float = 0.0
    solder_mask_min_width: float = 0.0
    tenting_front: bool = False
    tenting_back: bool = False
    min_resolved_spokes: int = 2
    net_clearances: Dict[str, float] = field(default_factory=dict)
    net_track_widths: Dict[str, float] = field(default_factory=dict)
    net_via_diameters: Dict[str, float] = field(default_factory=dict)
    net_via_drills: Dict[str, float] = field(default_factory=dict)
    layer_clearances: Dict[str, float] = field(default_factory=dict)
    pad_extras: Dict[int, PadExtraInfo] = field(default_factory=dict)
    dru_rules_loaded: int = 0
    unsupported_geometry_warnings: List[str] = field(default_factory=list)
    hard_constraints_applied: bool = False

    def base_clearance(self) -> float:
        return max(self.min_clearance, self.default_clearance)

    def base_track_width(self) -> float:
        return max(self.min_track_width, self.default_track_width)

    def base_via_size(self) -> Tuple[float, float]:
        vd = max(self.min_via_diameter, self.default_via_diameter, self.min_through_hole_diameter + 2.0 * self.min_via_annular_width)
        vdr = max(self.min_through_hole_diameter, self.default_via_drill)
        vd = max(vd, vdr + 2.0 * self.min_via_annular_width)
        return vd, vdr

    def base_min_via_size(self) -> Tuple[float, float]:
        vdr = self.min_through_hole_diameter
        vd = max(self.min_via_diameter, vdr + 2.0 * self.min_via_annular_width)
        return vd, vdr

    def net_clearance(self, net_name: str, layer: Optional[str] = None) -> float:
        c = self.base_clearance()
        if net_name and net_name in self.net_clearances:
            c = max(c, self.net_clearances[net_name])
        if layer and layer in self.layer_clearances:
            c = max(c, self.layer_clearances[layer])
        return c

    def pair_clearance(
        self,
        net1: str,
        net2: str,
        *,
        pad_idx: Optional[int] = None,
        layer: Optional[str] = None,
    ) -> float:
        c = max(self.net_clearance(net1, layer=layer), self.net_clearance(net2, layer=layer))
        if pad_idx is not None:
            pe = self.pad_extras.get(pad_idx)
            if pe is not None and pe.explicit_clearance is not None:
                c = max(c, pe.explicit_clearance)
        return c

    def net_track_width(self, net_name: str) -> float:
        w = self.base_track_width()
        if net_name and net_name in self.net_track_widths:
            w = max(w, self.net_track_widths[net_name])
        return w

    def net_via_size(self, net_name: str) -> Tuple[float, float]:
        vd, vdr = self.base_via_size()
        if net_name and net_name in self.net_via_drills:
            vdr = max(vdr, self.net_via_drills[net_name])
        if net_name and net_name in self.net_via_diameters:
            vd = max(vd, self.net_via_diameters[net_name])
        vd = max(vd, vdr + 2.0 * self.min_via_annular_width)
        return vd, vdr

    def net_min_via_size(self, net_name: str) -> Tuple[float, float]:
        vd, vdr = self.base_min_via_size()
        if net_name and net_name in self.net_via_drills:
            vdr = max(vdr, self.net_via_drills[net_name])
        if net_name and net_name in self.net_via_diameters:
            vd = max(vd, self.net_via_diameters[net_name])
        vd = max(vd, vdr + 2.0 * self.min_via_annular_width)
        return vd, vdr

    def has_per_net_overrides(self) -> bool:
        return bool(
            self.net_clearances
            or self.net_track_widths
            or self.net_via_diameters
            or self.net_via_drills
            or self.layer_clearances
        )

    def max_clearance(self) -> float:
        vals = [self.base_clearance()]
        vals.extend(self.net_clearances.values())
        vals.extend(self.layer_clearances.values())
        for pe in self.pad_extras.values():
            if pe.explicit_clearance is not None:
                vals.append(pe.explicit_clearance)
        return max(vals)

    def max_track_width(self) -> float:
        vals = [self.base_track_width()]
        vals.extend(self.net_track_widths.values())
        return max(vals)

    def max_via_diameter(self) -> float:
        vals = [self.base_via_size()[0]]
        vals.extend(self.net_via_diameters.values())
        return max(vals)

    def pad_mask_margin(self, pad_idx: int) -> float:
        pe = self.pad_extras.get(pad_idx)
        if pe is not None and pe.explicit_solder_mask_margin is not None:
            return pe.explicit_solder_mask_margin
        return self.pad_to_mask_clearance

    def via_pad_mask_bridge_dist(
        self,
        pad_idx: int,
        vd: float,
        vdr: float,
        *,
        eps: float = 0.0,
    ) -> float:
        """Minimum via-center to pad-copper-edge distance avoiding solder_mask_bridge."""
        pe = self.pad_extras.get(pad_idx)
        if pe is None:
            return 0.0
        shared_untented = (pe.has_f_mask and not self.tenting_front) or (pe.has_b_mask and not self.tenting_back)
        if not shared_untented:
            return 0.0
        via_mask_r = max(0.5 * vd, 0.5 * vdr) + max(0.0, self.pad_to_mask_clearance)
        pad_mask_exp = max(0.0, self.pad_mask_margin(pad_idx))
        web = max(0.0, self.solder_mask_min_width)
        return via_mask_r + pad_mask_exp + web + eps

    def via_via_mask_bridge_dist(
        self,
        sz1: float,
        dr1: float,
        sz2: float,
        dr2: float,
        *,
        eps: float = 0.0,
    ) -> float:
        """Minimum via-center to via-center distance avoiding solder_mask_bridge on untented vias."""
        if self.tenting_front and self.tenting_back:
            return 0.0
        r1 = max(0.5 * sz1, 0.5 * dr1) + max(0.0, self.pad_to_mask_clearance)
        r2 = max(0.5 * sz2, 0.5 * dr2) + max(0.0, self.pad_to_mask_clearance)
        web = max(0.0, self.solder_mask_min_width)
        return r1 + r2 + web + eps


def via_via_required_distance(
    net1: str,
    sz1: float,
    dr1: float,
    net2: str,
    sz2: float,
    dr2: float,
    rule_ctx: BoardRuleContext,
    *,
    eps: float = 0.0,
) -> float:
    """Exact KiCad via-to-via center distance requirement separating hole_clearance & hole_to_hole."""
    d_hh = 0.5 * (dr1 + dr2) + rule_ctx.hole_to_hole + eps
    if net1 == net2:
        return d_hh
    d_cu = 0.5 * (sz1 + sz2) + rule_ctx.pair_clearance(net1, net2) + eps
    d_hc1 = 0.5 * dr1 + 0.5 * sz2 + rule_ctx.hole_clearance + eps
    d_hc2 = 0.5 * sz1 + 0.5 * dr2 + rule_ctx.hole_clearance + eps
    d_mask = rule_ctx.via_via_mask_bridge_dist(sz1, dr1, sz2, dr2, eps=eps)
    return max(d_hh, d_cu, d_hc1, d_hc2, d_mask)


def via_pad_required_distances(
    v_net: str,
    vd: float,
    vdr: float,
    pad: BoardPad,
    pad_idx: int,
    rule_ctx: BoardRuleContext,
    *,
    eps: float = 0.0,
) -> Tuple[float, float]:
    """Return `(req_drill_center_dist, req_copper_edge_dist)` for via vs pad."""
    if pad.net_name and pad.net_name == v_net:
        d_hh = (0.5 * vdr + 0.5 * pad.drill + rule_ctx.hole_to_hole + eps) if pad.drill > 0.0 else 0.0
        return d_hh, 0.0
    req_drill = 0.0
    if pad.drill > 0.0:
        d_hh = 0.5 * vdr + 0.5 * pad.drill + rule_ctx.hole_to_hole + eps
        d_hc = 0.5 * vd + 0.5 * pad.drill + rule_ctx.hole_clearance + eps
        req_drill = max(d_hh, d_hc)
    if pad.pad_type == "np_thru_hole":
        return req_drill, 0.0
    req_cu = 0.5 * vd + rule_ctx.pair_clearance(v_net, pad.net_name, pad_idx=pad_idx) + eps
    req_vhole = 0.5 * vdr + rule_ctx.hole_clearance + eps
    req_pmask = 0.5 * vd + pad.solder_mask_margin + eps
    req_bridge = rule_ctx.via_pad_mask_bridge_dist(pad_idx, vd, vdr, eps=eps)
    return req_drill, max(req_cu, req_vhole, req_pmask, req_bridge)


def via_track_required_distance(
    v_net: str,
    vd: float,
    vdr: float,
    s_net: str,
    s_width: float,
    layer: str,
    rule_ctx: BoardRuleContext,
    *,
    eps: float = 0.0,
) -> float:
    """Exact via-center to foreign track-centerline distance requirement."""
    if v_net == s_net:
        return 0.0
    d_cu = 0.5 * (vd + s_width) + rule_ctx.pair_clearance(v_net, s_net, layer=layer) + eps
    d_hc = 0.5 * (vdr + s_width) + rule_ctx.hole_clearance + eps
    return max(d_cu, d_hc)


def compile_router_hard_constraints(raw: Any) -> Dict[str, Any]:
    """Compile and validate router-enforceable HARD constraints from a dict or Phase 11 constraints.json.

    Raises `UnsupportedHardConstraintError` on any unsupported HARD constraint type or unknown key
    (fail-closed: never silently ignores unsupported HARD constraints!).
    """
    if raw is None:
        return {}
    if not isinstance(raw, dict):
        raise UnsupportedHardConstraintError(f"hard_constraints must be a dict, got {type(raw).__name__}")

    out: Dict[str, Any] = {
        "per_net_width_mm": {},
        "per_net_clearance_mm": {},
        "per_net_via_diameter_mm": {},
        "per_net_via_drill_mm": {},
    }

    def _bump(key: str, val: Any) -> None:
        if val is None:
            return
        fv = float(val)
        if not math.isfinite(fv) or fv < 0.0:
            raise UnsupportedHardConstraintError(f"Invalid numeric HARD constraint {key}={val!r}")
        if key not in out or fv > out[key]:
            out[key] = fv

    def _bump_net(map_key: str, net_name: str, val: Any) -> None:
        fv = float(val)
        if not math.isfinite(fv) or fv < 0.0:
            raise UnsupportedHardConstraintError(f"Invalid numeric HARD constraint {map_key}[{net_name}]={val!r}")
        m = out[map_key]
        if net_name not in m or fv > m[net_name]:
            m[net_name] = fv

    # Case 1: Phase 11 constraints.json document (`{"constraints": {"hard": [...]}}` or `{"hard": [...]}`)
    hard_list: Optional[List[Any]] = None
    if isinstance(raw.get("constraints"), dict) and isinstance(raw["constraints"].get("hard"), list):
        hard_list = raw["constraints"]["hard"]
    elif isinstance(raw.get("hard"), list):
        hard_list = raw["hard"]

    if hard_list is not None:
        unsupported: List[str] = []
        for entry in hard_list:
            if not isinstance(entry, dict):
                unsupported.append(f"non_dict_entry:{type(entry).__name__}")
                continue
            ctype = str(entry.get("constraint_type") or "")
            params = entry.get("parameters") if isinstance(entry.get("parameters"), dict) else {}
            nets = [str(n) for n in (entry.get("nets") or []) if n]
            if ctype not in SUPPORTED_P11_HARD_TYPES:
                unsupported.append(ctype or "<missing_constraint_type>")
                continue
            if ctype == "board_min_track_width":
                _bump("min_trace_width_mm", params.get("min_track_width_mm") or params.get("min_width_mm"))
            elif ctype == "board_min_clearance":
                _bump("min_clearance_mm", params.get("min_clearance_mm"))
            elif ctype == "board_min_via_geometry":
                _bump("min_via_diameter_mm", params.get("min_via_diameter_mm"))
                _bump("min_via_drill_mm", params.get("min_via_drill_mm"))
                _bump("min_via_annular_width_mm", params.get("min_via_annular_width_mm"))
            elif ctype == "board_copper_edge_clearance":
                _bump("min_copper_edge_clearance_mm", params.get("min_copper_edge_clearance_mm"))
            elif ctype == "board_thermal_spokes_min":
                sp_raw = params.get("min_resolved_spokes")
                if sp_raw is None or isinstance(sp_raw, bool) or not isinstance(sp_raw, (int, float)) or not math.isfinite(float(sp_raw)):
                    raise UnsupportedHardConstraintError(f"Invalid min_resolved_spokes in board_thermal_spokes_min: {sp_raw!r}")
                sp_int = int(sp_raw)
                if float(sp_raw) != float(sp_int) or sp_int < 1 or sp_int > 4:
                    raise UnsupportedHardConstraintError(
                        f"min_resolved_spokes in board_thermal_spokes_min must be an integer in [1, 4], got {sp_raw!r}"
                    )
                out["min_resolved_spokes"] = max(int(out.get("min_resolved_spokes", 0)), sp_int)
            elif ctype == "board_solder_mask_min_web":
                _bump("solder_mask_min_width_mm", params.get("solder_mask_min_width_mm"))
            elif ctype in ("net_track_width_min", "power_trace_width_ipc2152"):
                w_val = params.get("min_width_mm")
                if w_val is None:
                    w_val = params.get("min_mm")
                if w_val is None:
                    unsupported.append(f"{ctype}(missing_min_width_mm)")
                    continue
                if nets:
                    for n in nets:
                        _bump_net("per_net_width_mm", n, w_val)
                else:
                    _bump("min_trace_width_mm", w_val)
            elif ctype == "net_clearance_min":
                c_val = params.get("min_clearance_mm")
                if c_val is None:
                    c_val = params.get("min_mm")
                if c_val is None:
                    unsupported.append(f"{ctype}(missing_min_clearance_mm)")
                    continue
                if nets:
                    for n in nets:
                        _bump_net("per_net_clearance_mm", n, c_val)
                else:
                    _bump("min_clearance_mm", c_val)
            elif ctype == "net_via_geometry":
                vd_val = params.get("via_diameter_mm") or params.get("min_mm")
                vdr_val = params.get("via_drill_mm")
                if nets:
                    for n in nets:
                        if vd_val is not None:
                            _bump_net("per_net_via_diameter_mm", n, vd_val)
                        if vdr_val is not None:
                            _bump_net("per_net_via_drill_mm", n, vdr_val)
                else:
                    _bump("min_via_diameter_mm", vd_val)
                    _bump("min_via_drill_mm", vdr_val)
            elif ctype in ("fixed_pin_lock", "voltage_domain_verified_tolerant"):
                pass
        if unsupported:
            raise UnsupportedHardConstraintError(
                f"Router cannot enforce unsupported HARD constraint types: {sorted(set(unsupported))}"
            )
        return out

    # Case 2: Direct router HARD constraints dict
    unknown_keys = sorted(set(raw.keys()) - SUPPORTED_HARD_CONSTRAINT_KEYS)
    if unknown_keys:
        raise UnsupportedHardConstraintError(
            f"Unsupported HARD constraint keys in router hard_constraints: {unknown_keys}"
        )

    for k in (
        "min_trace_width_mm",
        "min_track_width_mm",
        "min_clearance_mm",
        "min_copper_edge_clearance_mm",
        "min_via_diameter_mm",
        "min_via_drill_mm",
        "min_via_annular_width_mm",
        "min_hole_clearance_mm",
        "min_hole_to_hole_mm",
        "solder_mask_min_width_mm",
    ):
        if k in raw and raw[k] is not None:
            canon_k = "min_trace_width_mm" if k == "min_track_width_mm" else k
            _bump(canon_k, raw[k])
    if "min_resolved_spokes" in raw:
        sp_raw = raw["min_resolved_spokes"]
        if sp_raw is None or isinstance(sp_raw, bool) or not isinstance(sp_raw, (int, float)) or not math.isfinite(float(sp_raw)):
            raise UnsupportedHardConstraintError(f"Invalid min_resolved_spokes: {sp_raw!r}")
        sp_int = int(sp_raw)
        if float(sp_raw) != float(sp_int) or sp_int < 1 or sp_int > 4:
            raise UnsupportedHardConstraintError(f"min_resolved_spokes must be an integer in [1, 4], got {sp_raw!r}")
        out["min_resolved_spokes"] = sp_int
    for map_k in ("per_net_width_mm", "per_net_clearance_mm", "per_net_via_diameter_mm", "per_net_via_drill_mm"):
        if map_k in raw and raw[map_k] is not None:
            if not isinstance(raw[map_k], dict):
                raise UnsupportedHardConstraintError(f"{map_k} must be a dict")
            for nname, v in raw[map_k].items():
                _bump_net(map_k, str(nname), v)
    return out


def merge_router_hard_constraints(a: Dict[str, Any], b: Dict[str, Any]) -> Dict[str, Any]:
    """Merge two compiled router HARD constraint dicts taking the stricter max everywhere."""
    ca = compile_router_hard_constraints(a)
    cb = compile_router_hard_constraints(b)
    merged: Dict[str, Any] = {
        "per_net_width_mm": dict(ca.get("per_net_width_mm") or {}),
        "per_net_clearance_mm": dict(ca.get("per_net_clearance_mm") or {}),
        "per_net_via_diameter_mm": dict(ca.get("per_net_via_diameter_mm") or {}),
        "per_net_via_drill_mm": dict(ca.get("per_net_via_drill_mm") or {}),
    }
    for k in (
        "min_trace_width_mm",
        "min_clearance_mm",
        "min_copper_edge_clearance_mm",
        "min_via_diameter_mm",
        "min_via_drill_mm",
        "min_via_annular_width_mm",
        "min_hole_clearance_mm",
        "min_hole_to_hole_mm",
        "solder_mask_min_width_mm",
        "min_resolved_spokes",
    ):
        va = ca.get(k)
        vb = cb.get(k)
        if va is not None and vb is not None:
            merged[k] = max(va, vb)
        elif va is not None:
            merged[k] = va
        elif vb is not None:
            merged[k] = vb
    for map_k in ("per_net_width_mm", "per_net_clearance_mm", "per_net_via_diameter_mm", "per_net_via_drill_mm"):
        for nname, v in (cb.get(map_k) or {}).items():
            if nname not in merged[map_k] or v > merged[map_k][nname]:
                merged[map_k][nname] = v
    return merged


def apply_hard_constraints_to_rule_ctx(
    base_ctx: BoardRuleContext,
    hard_constraints: Optional[Dict[str, Any]],
) -> BoardRuleContext:
    """Return a derived BoardRuleContext with compiled HARD constraints strictly tightened."""
    if not hard_constraints:
        return base_ctx
    hc = compile_router_hard_constraints(hard_constraints)
    ctx = BoardRuleContext(
        min_clearance=max(base_ctx.min_clearance, float(hc.get("min_clearance_mm", 0.0))),
        min_track_width=max(base_ctx.min_track_width, float(hc.get("min_trace_width_mm", 0.0))),
        min_via_diameter=max(base_ctx.min_via_diameter, float(hc.get("min_via_diameter_mm", 0.0))),
        min_through_hole_diameter=max(base_ctx.min_through_hole_diameter, float(hc.get("min_via_drill_mm", 0.0))),
        min_via_annular_width=max(base_ctx.min_via_annular_width, float(hc.get("min_via_annular_width_mm", 0.0))),
        hole_clearance=max(base_ctx.hole_clearance, float(hc.get("min_hole_clearance_mm", 0.0))),
        hole_to_hole=max(base_ctx.hole_to_hole, float(hc.get("min_hole_to_hole_mm", 0.0))),
        copper_edge_clearance=max(base_ctx.copper_edge_clearance, float(hc.get("min_copper_edge_clearance_mm", 0.0))),
        default_clearance=max(base_ctx.default_clearance, float(hc.get("min_clearance_mm", 0.0))),
        default_track_width=max(base_ctx.default_track_width, float(hc.get("min_trace_width_mm", 0.0))),
        default_via_diameter=max(base_ctx.default_via_diameter, float(hc.get("min_via_diameter_mm", 0.0))),
        default_via_drill=max(base_ctx.default_via_drill, float(hc.get("min_via_drill_mm", 0.0))),
        pad_to_mask_clearance=base_ctx.pad_to_mask_clearance,
        solder_mask_min_width=max(base_ctx.solder_mask_min_width, float(hc.get("solder_mask_min_width_mm", 0.0))),
        tenting_front=base_ctx.tenting_front,
        tenting_back=base_ctx.tenting_back,
        min_resolved_spokes=max(base_ctx.min_resolved_spokes, int(hc.get("min_resolved_spokes", base_ctx.min_resolved_spokes))),
        net_clearances=dict(base_ctx.net_clearances),
        net_track_widths=dict(base_ctx.net_track_widths),
        net_via_diameters=dict(base_ctx.net_via_diameters),
        net_via_drills=dict(base_ctx.net_via_drills),
        layer_clearances=dict(base_ctx.layer_clearances),
        pad_extras=dict(base_ctx.pad_extras),
        dru_rules_loaded=base_ctx.dru_rules_loaded,
        unsupported_geometry_warnings=list(base_ctx.unsupported_geometry_warnings),
        hard_constraints_applied=True,
    )
    for n, w in (hc.get("per_net_width_mm") or {}).items():
        ctx.net_track_widths[n] = max(ctx.net_track_widths.get(n, 0.0), float(w))
    for n, c in (hc.get("per_net_clearance_mm") or {}).items():
        ctx.net_clearances[n] = max(ctx.net_clearances.get(n, 0.0), float(c))
    for n, vd in (hc.get("per_net_via_diameter_mm") or {}).items():
        ctx.net_via_diameters[n] = max(ctx.net_via_diameters.get(n, 0.0), float(vd))
    for n, vdr in (hc.get("per_net_via_drill_mm") or {}).items():
        ctx.net_via_drills[n] = max(ctx.net_via_drills.get(n, 0.0), float(vdr))
    return ctx


def _parse_dru_rules_into_ctx(
    dru_path: pathlib.Path,
    ctx: BoardRuleContext,
    all_nets: Sequence[str],
    netclass_to_nets: Dict[str, Set[str]],
) -> None:
    """Parse KiCad `.kicad_dru` custom rules into `BoardRuleContext`."""
    try:
        raw_dru = dru_path.read_text(encoding="utf-8")
        tokens = _tokenize_sexpr(raw_dru)
    except Exception:
        return
    if not tokens:
        return

    # Wrap top-level expressions into a list for _parse_sexpr
    try:
        wrapped = _parse_sexpr(["("] + tokens + [")"])
    except Exception:
        return

    rules_loaded = 0
    for node in wrapped:
        if not isinstance(node, list) or not node or node[0] != "rule":
            continue
        rules_loaded += 1
        layer_n = _find_child(node, "layer")
        rule_layer = str(layer_n[1]) if (layer_n and len(layer_n) >= 2) else None
        cond_n = _find_child(node, "condition")
        cond_str = str(cond_n[1]) if (cond_n and len(cond_n) >= 2) else ""

        # Resolve target nets if condition restricts A.NetName or A.NetClass
        target_nets: Optional[Set[str]] = None
        if cond_str:
            m_net = re.findall(r"""[AB]\.NetName\s*==\s*['"]([^'"]+)['"]""", cond_str)
            m_cls = re.findall(r"""[AB]\.NetClass\s*==\s*['"]([^'"]+)['"]""", cond_str)
            matched: Set[str] = set()
            for pat in m_net:
                for n in all_nets:
                    if n == pat or fnmatch.fnmatchcase(n, pat):
                        matched.add(n)
            for cname in m_cls:
                matched.update(netclass_to_nets.get(cname, set()))
            if m_net or m_cls:
                target_nets = matched

        for child in node[1:]:
            if not isinstance(child, list) or len(child) < 2 or child[0] != "constraint":
                continue
            ctype = str(child[1]).strip().lower()
            min_n = _find_child(child, "min")
            val_mm = _parse_kicad_unit_mm(min_n[1]) if (min_n and len(min_n) >= 2) else None
            if val_mm is None:
                continue
            if ctype == "clearance":
                if target_nets is not None:
                    for n in target_nets:
                        ctx.net_clearances[n] = max(ctx.net_clearances.get(n, 0.0), val_mm)
                elif rule_layer:
                    ctx.layer_clearances[rule_layer] = max(ctx.layer_clearances.get(rule_layer, 0.0), val_mm)
                else:
                    ctx.min_clearance = max(ctx.min_clearance, val_mm)
            elif ctype == "track_width":
                if target_nets is not None:
                    for n in target_nets:
                        ctx.net_track_widths[n] = max(ctx.net_track_widths.get(n, 0.0), val_mm)
                else:
                    ctx.min_track_width = max(ctx.min_track_width, val_mm)
            elif ctype == "hole_clearance":
                ctx.hole_clearance = max(ctx.hole_clearance, val_mm)
            elif ctype == "hole_to_hole":
                ctx.hole_to_hole = max(ctx.hole_to_hole, val_mm)
            elif ctype == "edge_clearance":
                ctx.copper_edge_clearance = max(ctx.copper_edge_clearance, val_mm)
            elif ctype == "via_diameter":
                if target_nets is not None:
                    for n in target_nets:
                        ctx.net_via_diameters[n] = max(ctx.net_via_diameters.get(n, 0.0), val_mm)
                else:
                    ctx.min_via_diameter = max(ctx.min_via_diameter, val_mm)
            elif ctype == "via_drill":
                if target_nets is not None:
                    for n in target_nets:
                        ctx.net_via_drills[n] = max(ctx.net_via_drills.get(n, 0.0), val_mm)
                else:
                    ctx.min_through_hole_diameter = max(ctx.min_through_hole_diameter, val_mm)
            elif ctype == "annular_width":
                ctx.min_via_annular_width = max(ctx.min_via_annular_width, val_mm)
            elif ctype in ("solder_mask_clearance", "solder_mask_min_width"):
                ctx.solder_mask_min_width = max(ctx.solder_mask_min_width, val_mm)
    ctx.dru_rules_loaded = rules_loaded


def _build_board_rule_context(
    board: KiCadBoard,
    *,
    dru_path: Optional[str] = None,
    fix_pad_angles: bool = True,
) -> BoardRuleContext:
    """Parse board setup, pad mask/angle/clearance attrs, .kicad_pro netclasses, and .kicad_dru rules."""
    tree = _parse_sexpr(_tokenize_sexpr(board.raw_text))
    rules = board.rules

    # 1. Board setup (pad_to_mask_clearance, solder_mask_min_width, tenting)
    pad_to_mask_clearance = 0.0
    solder_mask_min_width = 0.0
    tenting_front = False
    tenting_back = False
    setup_n = _find_child(tree, "setup")
    if setup_n:
        ptm_n = _find_child(setup_n, "pad_to_mask_clearance")
        if ptm_n and len(ptm_n) >= 2:
            pad_to_mask_clearance = _safe_float(ptm_n[1], 0.0)
        smw_n = _find_child(setup_n, "solder_mask_min_width")
        if smw_n and len(smw_n) >= 2:
            solder_mask_min_width = max(0.0, _safe_float(smw_n[1], 0.0))
        tent_n = _find_child(setup_n, "tenting")
        if tent_n:
            t_toks = {str(t).strip().lower() for t in tent_n[1:]}
            tenting_front = "front" in t_toks
            tenting_back = "back" in t_toks

    # 2. Pad-level angle fix (omitted KiCad pad angle == 0.0 board-absolute, NOT footprint angle!),
    #    mask layers, explicit solder_mask_margin, explicit pad clearance, and unsupported shapes
    pad_extras: Dict[int, PadExtraInfo] = {}
    unsupported_warnings: List[str] = []
    pad_idx = 0
    for c in tree[1:]:
        if not isinstance(c, list) or c[0] != "footprint":
            continue
        at_n = _find_child(c, "at")
        fang = float(at_n[3]) if (at_n and len(at_n) > 3) else 0.0
        for p in c[1:]:
            if not isinstance(p, list) or p[0] != "pad":
                continue
            if pad_idx >= len(board.pads):
                break
            bp = board.pads[pad_idx]
            pshape = str(p[3]) if len(p) > 3 else bp.shape
            pat = _find_child(p, "at")
            play = _find_child(p, "layers")
            pdrill = _find_child(p, "drill")
            pmask = _find_child(p, "solder_mask_margin")
            pclr = _find_child(p, "clearance")
            prratio = _find_child(p, "roundrect_rratio")
            rratio_val = _safe_float(prratio[1], 0.25) if (prratio and len(prratio) >= 2) else 0.25

            # Fix omitted pad angle in rotated footprints (KiCad S-expr stores absolute angle; omitted == 0.0)
            if fix_pad_angles and pat and len(pat) <= 3 and abs(fang % 360.0) > 1e-6:
                bp.angle = 0.0
                bp.geom = _make_pad_geom(bp.x, bp.y, bp.w, bp.h, bp.shape, angle=0.0, rratio=rratio_val)

            has_f_mask = False
            has_b_mask = False
            if play:
                for lyr in play[1:]:
                    ls = str(lyr)
                    if ls in ("F.Mask", "*.Mask", "F&B.Mask"):
                        has_f_mask = True
                    if ls in ("B.Mask", "*.Mask", "F&B.Mask"):
                        has_b_mask = True

            exp_sm = _safe_float(pmask[1], 0.0) if (pmask and len(pmask) >= 2) else None
            exp_clr = _safe_float(pclr[1], 0.0) if (pclr and len(pclr) >= 2) else None
            prims_node = _find_child(p, "primitives")
            is_custom = (pshape == "custom") or (prims_node is not None)
            is_oval_slot = bool(pdrill and len(pdrill) >= 3 and str(pdrill[1]) == "oval")
            if is_custom:
                if prims_node is not None:
                    try:
                        from shapely.geometry import Polygon as _ShPoly, Point as _ShPt, LineString as _ShLS, box as _sh_box
                        from shapely import affinity as _sh_aff
                        from shapely.ops import unary_union as _sh_union
                        prim_geoms = [bp.geom] if bp.geom is not None else []
                        for pr in prims_node[1:]:
                            if not isinstance(pr, list) or not pr:
                                continue
                            ptag = str(pr[0])
                            pw_n = _find_child(pr, "width")
                            pw_half = 0.5 * max(0.0, _safe_float(pw_n[1], 0.0)) if (pw_n and len(pw_n) >= 2) else 0.0
                            g_loc = None
                            if ptag == "gr_poly":
                                pts_n = _find_child(pr, "pts")
                                if pts_n:
                                    coords = []
                                    for pt_c in pts_n[1:]:
                                        if isinstance(pt_c, list) and len(pt_c) >= 3 and str(pt_c[0]) == "xy":
                                            coords.append((bp.x + _safe_float(pt_c[1], 0.0), bp.y + _safe_float(pt_c[2], 0.0)))
                                    if len(coords) >= 3:
                                        g_loc = _ShPoly(coords)
                                        if not g_loc.is_valid:
                                            g_loc = g_loc.buffer(0)
                                        if pw_half > 1e-4:
                                            g_loc = g_loc.buffer(pw_half, quad_segs=6)
                            elif ptag == "gr_rect":
                                s_n = _find_child(pr, "start")
                                e_n = _find_child(pr, "end")
                                if s_n and e_n and len(s_n) >= 3 and len(e_n) >= 3:
                                    x0 = bp.x + _safe_float(s_n[1], 0.0)
                                    y0 = bp.y + _safe_float(s_n[2], 0.0)
                                    x1 = bp.x + _safe_float(e_n[1], 0.0)
                                    y1 = bp.y + _safe_float(e_n[2], 0.0)
                                    g_loc = _sh_box(min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
                                    if pw_half > 1e-4:
                                        g_loc = g_loc.buffer(pw_half, quad_segs=6)
                            elif ptag == "gr_circle":
                                c_n = _find_child(pr, "center")
                                e_n = _find_child(pr, "end")
                                if c_n and e_n and len(c_n) >= 3 and len(e_n) >= 3:
                                    cx = bp.x + _safe_float(c_n[1], 0.0)
                                    cy = bp.y + _safe_float(c_n[2], 0.0)
                                    ex = bp.x + _safe_float(e_n[1], 0.0)
                                    ey = bp.y + _safe_float(e_n[2], 0.0)
                                    rad = math.hypot(ex - cx, ey - cy) + pw_half
                                    if rad > 1e-4:
                                        g_loc = _ShPt(cx, cy).buffer(rad, quad_segs=8)
                            elif ptag == "gr_line":
                                s_n = _find_child(pr, "start")
                                e_n = _find_child(pr, "end")
                                if s_n and e_n and len(s_n) >= 3 and len(e_n) >= 3:
                                    x0 = bp.x + _safe_float(s_n[1], 0.0)
                                    y0 = bp.y + _safe_float(s_n[2], 0.0)
                                    x1 = bp.x + _safe_float(e_n[1], 0.0)
                                    y1 = bp.y + _safe_float(e_n[2], 0.0)
                                    g_loc = _ShLS([(x0, y0), (x1, y1)]).buffer(max(pw_half, 0.05), quad_segs=6)
                            if g_loc is not None and not g_loc.is_empty:
                                if abs(bp.angle % 360.0) > 1e-6:
                                    g_loc = _sh_aff.rotate(g_loc, -bp.angle, origin=(bp.x, bp.y))
                                prim_geoms.append(g_loc)
                        if len(prim_geoms) > 1:
                            u_geom = _sh_union(prim_geoms)
                            if not u_geom.is_empty:
                                bp.geom = u_geom
                                bx0, by0, bx1, by1 = u_geom.bounds
                                bp.w = max(bp.w, bx1 - bx0)
                                bp.h = max(bp.h, by1 - by0)
                    except Exception:
                        unsupported_warnings.append(f"unsupported_custom_pad_shape:{bp.ref}.{bp.pad_num}")
                else:
                    unsupported_warnings.append(f"unsupported_custom_pad_shape:{bp.ref}.{bp.pad_num}")
            if is_oval_slot:
                unsupported_warnings.append(f"unsupported_oval_slot_drill:{bp.ref}.{bp.pad_num}")

            pad_extras[pad_idx] = PadExtraInfo(
                pad_idx=pad_idx,
                has_f_mask=has_f_mask,
                has_b_mask=has_b_mask,
                explicit_solder_mask_margin=exp_sm,
                explicit_clearance=exp_clr,
                custom_shape=is_custom,
                oval_slot_drill=is_oval_slot,
            )
            pad_idx += 1

    # 3. Resolve `.kicad_pro` design rules + ALL netclasses (never overwrite Default with smaller global!)
    default_clr = rules.class_clearance
    default_tw = rules.class_track_width
    default_vd = rules.class_via_diameter
    default_vdr = rules.class_via_drill
    min_spokes = 2
    net_clearances: Dict[str, float] = {}
    net_track_widths: Dict[str, float] = {}
    net_via_diameters: Dict[str, float] = {}
    net_via_drills: Dict[str, float] = {}
    netclass_to_nets: Dict[str, Set[str]] = {}
    all_nets = sorted({p.net_name for p in board.pads if p.net_name} | set(board.net_name_to_id.keys()))

    if board.pro_path and os.path.exists(board.pro_path):
        try:
            with open(board.pro_path, "r", encoding="utf-8") as f:
                pro = json.load(f)
            dr = (pro.get("board") or {}).get("design_settings", {}).get("rules") or {}
            if isinstance(dr.get("solder_mask_min_width"), (int, float)):
                solder_mask_min_width = max(solder_mask_min_width, float(dr["solder_mask_min_width"]))
            if isinstance(dr.get("solder_mask_clearance"), (int, float)) and float(dr["solder_mask_clearance"]) > 0.0:
                pad_to_mask_clearance = max(pad_to_mask_clearance, float(dr["solder_mask_clearance"]))
            if isinstance(dr.get("min_resolved_spokes"), (int, float)):
                min_spokes = max(1, int(dr["min_resolved_spokes"]))

            ns = pro.get("net_settings") or {}
            classes = ns.get("classes") or []
            class_by_name: Dict[str, Dict[str, Any]] = {}
            for cl in classes:
                if isinstance(cl, dict) and cl.get("name"):
                    class_by_name[str(cl["name"])] = cl

            def_cl = class_by_name.get("Default") or (classes[0] if classes else None)
            if isinstance(def_cl, dict):
                if isinstance(def_cl.get("clearance"), (int, float)):
                    default_clr = float(def_cl["clearance"])
                    rules.class_clearance = default_clr
                if isinstance(def_cl.get("track_width"), (int, float)):
                    default_tw = float(def_cl["track_width"])
                    rules.class_track_width = default_tw
                if isinstance(def_cl.get("via_diameter"), (int, float)):
                    default_vd = float(def_cl["via_diameter"])
                    rules.class_via_diameter = default_vd
                if isinstance(def_cl.get("via_drill"), (int, float)):
                    default_vdr = float(def_cl["via_drill"])
                    rules.class_via_drill = default_vdr

            # Map nets to non-Default netclasses via legacy `nets`, `netclass_assignments`, and `netclass_patterns`
            for cname, cl in class_by_name.items():
                if cname == "Default":
                    continue
                matched: Set[str] = set()
                for pat in cl.get("nets") or []:
                    for n in all_nets:
                        if n == pat or fnmatch.fnmatchcase(n, str(pat)):
                            matched.add(n)
                netclass_to_nets[cname] = matched

            assignments = ns.get("netclass_assignments") or {}
            if isinstance(assignments, dict):
                for nname, cval in assignments.items():
                    cnames = cval if isinstance(cval, list) else [cval]
                    for cn in cnames:
                        if cn and str(cn) in class_by_name and str(cn) != "Default":
                            netclass_to_nets.setdefault(str(cn), set()).add(str(nname))

            for pat_ent in ns.get("netclass_patterns") or []:
                if not isinstance(pat_ent, dict):
                    continue
                cn = str(pat_ent.get("netclass") or "")
                pat = str(pat_ent.get("pattern") or "")
                if cn and pat and cn in class_by_name and cn != "Default":
                    for n in all_nets:
                        if n == pat or fnmatch.fnmatchcase(n, pat):
                            netclass_to_nets.setdefault(cn, set()).add(n)

            for cname, mnets in netclass_to_nets.items():
                cl = class_by_name.get(cname) or {}
                c_clr = cl.get("clearance")
                c_tw = cl.get("track_width")
                c_vd = cl.get("via_diameter")
                c_vdr = cl.get("via_drill")
                for n in mnets:
                    if isinstance(c_clr, (int, float)):
                        net_clearances[n] = max(net_clearances.get(n, 0.0), float(c_clr))
                    if isinstance(c_tw, (int, float)):
                        net_track_widths[n] = max(net_track_widths.get(n, 0.0), float(c_tw))
                    if isinstance(c_vd, (int, float)):
                        net_via_diameters[n] = max(net_via_diameters.get(n, 0.0), float(c_vd))
                    if isinstance(c_vdr, (int, float)):
                        net_via_drills[n] = max(net_via_drills.get(n, 0.0), float(c_vdr))

            assigned = set().union(*netclass_to_nets.values()) if netclass_to_nets else set()
            netclass_to_nets["Default"] = set(all_nets) - assigned
        except Exception:
            pass

    ctx = BoardRuleContext(
        min_clearance=rules.min_clearance,
        min_track_width=rules.min_track_width,
        min_via_diameter=rules.min_via_diameter,
        min_through_hole_diameter=rules.min_through_hole_diameter,
        min_via_annular_width=rules.min_via_annular_width,
        hole_clearance=rules.min_hole_clearance,
        hole_to_hole=rules.min_hole_to_hole,
        copper_edge_clearance=rules.min_copper_edge_clearance,
        default_clearance=default_clr,
        default_track_width=default_tw,
        default_via_diameter=default_vd,
        default_via_drill=default_vdr,
        pad_to_mask_clearance=pad_to_mask_clearance,
        solder_mask_min_width=solder_mask_min_width,
        tenting_front=tenting_front,
        tenting_back=tenting_back,
        min_resolved_spokes=min_spokes,
        net_clearances=net_clearances,
        net_track_widths=net_track_widths,
        net_via_diameters=net_via_diameters,
        net_via_drills=net_via_drills,
        pad_extras=pad_extras,
        unsupported_geometry_warnings=unsupported_warnings,
    )

    # 4. Parse `.kicad_dru` custom rules if present
    cand_dru = pathlib.Path(dru_path) if dru_path else pathlib.Path(board.pcb_path).with_suffix(".kicad_dru")
    if cand_dru.is_file():
        _parse_dru_rules_into_ctx(cand_dru, ctx, all_nets, netclass_to_nets)

    return ctx


def load_kicad_board(
    name: str,
    pcb_path: str,
    pro_path: str,
    *,
    dru_path: Optional[str] = None,
) -> KiCadBoard:
    """Load KiCadBoard via upstream parser + G3 exact pad-angle, netclass, mask, and .kicad_dru rule resolution."""
    board = _load_kicad_board_upstream(name, pcb_path, pro_path)
    ctx = _build_board_rule_context(board, dru_path=dru_path, fix_pad_angles=True)
    setattr(board, "_p10_rule_ctx", ctx)
    return board


def get_board_rule_context(
    board: KiCadBoard,
    hard_constraints: Optional[Dict[str, Any]] = None,
) -> BoardRuleContext:
    """Retrieve (or build) BoardRuleContext for `board` and strictly apply any HARD constraints."""
    ctx = getattr(board, "_p10_rule_ctx", None)
    if ctx is None:
        ctx = _build_board_rule_context(board, fix_pad_angles=True)
        setattr(board, "_p10_rule_ctx", ctx)
    if hard_constraints:
        return apply_hard_constraints_to_rule_ctx(ctx, hard_constraints)
    return ctx


# =============================================================================
# File / Hash / Filename Invariant Helpers (PLAN.md compatible)
# =============================================================================


def sha256_file(path: pathlib.Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def resolve_board_inputs(
    board_id: str,
    public_boards_dir: pathlib.Path = PUBLIC_BOARDS_DIR,
) -> Tuple[pathlib.Path, pathlib.Path]:
    """Locate immutable unrouted .kicad_pcb and matching .kicad_pro for a board."""
    bdir = public_boards_dir / board_id
    if not bdir.is_dir():
        raise FileNotFoundError(f"Board directory not found: {bdir}")
    unrouted_pcbs = sorted(bdir.glob("*_unrouted.kicad_pcb"))
    if len(unrouted_pcbs) != 1:
        raise ValueError(
            f"Expected exactly 1 '*_unrouted.kicad_pcb' in {bdir}, found {len(unrouted_pcbs)}"
        )
    pcb_path = unrouted_pcbs[0]
    pro_path = pcb_path.with_suffix(".kicad_pro")
    if not pro_path.is_file():
        raise FileNotFoundError(f"Matching .kicad_pro not found: {pro_path}")
    return pcb_path, pro_path


def routed_pcb_path(out_dir: pathlib.Path, mode: str, board_id: str, seed: int) -> pathlib.Path:
    """PLAN.md filename invariant: `<out_dir>/<mode>/routed_<board>_s<seed>.kicad_pcb`."""
    return out_dir / mode / f"routed_{board_id}_s{seed}.kicad_pcb"


def routed_pro_path(pcb_path: pathlib.Path) -> pathlib.Path:
    return pcb_path.with_suffix(".kicad_pro")


def verify_filename_canonicalization(
    board_id: str,
    unrouted_pcb: pathlib.Path,
    routed_pcb: pathlib.Path,
) -> Tuple[str, str]:
    """Fail-closed check that frozen canonical_board_id matches board_id."""
    base_cid = canonical_board_id(unrouted_pcb.name)
    out_cid = canonical_board_id(routed_pcb.name)
    expected_cid = canonical_board_id(board_id)
    if base_cid != expected_cid or out_cid != expected_cid:
        raise ValueError(
            f"Filename canonicalization mismatch for board='{board_id}': "
            f"expected='{expected_cid}', unrouted='{unrouted_pcb.name}'->{base_cid}, "
            f"routed='{routed_pcb.name}'->{out_cid}"
        )
    refilled_name = routed_pcb.name.replace(".kicad_pcb", "_refilled.kicad_pcb")
    refilled_cid = canonical_board_id(refilled_name)
    if refilled_cid != expected_cid:
        raise ValueError(
            f"Refilled filename canonicalization mismatch: '{refilled_name}'->{refilled_cid} != '{expected_cid}'"
        )
    return base_cid, out_cid


def cpu_info() -> Dict[str, Any]:
    model = platform.processor() or "unknown"
    try:
        with open("/proc/cpuinfo", "r", encoding="utf-8") as f:
            for line in f:
                if line.startswith("model name"):
                    model = line.split(":", 1)[1].strip()
                    break
    except OSError:
        pass
    return {
        "cpu_model": model,
        "cpu_count": os.cpu_count(),
        "python_version": platform.python_version(),
        "platform": platform.platform(),
        "omp_num_threads": os.environ.get("OMP_NUM_THREADS"),
        "openblas_num_threads": os.environ.get("OPENBLAS_NUM_THREADS"),
    }


def git_head_or_none(repo_dir: pathlib.Path) -> Optional[str]:
    try:
        out = subprocess.check_output(
            ["git", "-C", str(repo_dir), "rev-parse", "HEAD"],
            stderr=subprocess.DEVNULL,
            text=True,
        ).strip()
        return out or None
    except Exception:
        return None


# =============================================================================
# Step 10.1: Thermal-Relief Zone Expansion, Spoke Geometry & Independent Check
# =============================================================================


@dataclass
class CopperZoneInfo:
    net_name: str
    layers: List[str]
    clearance: float
    min_thickness: float
    thermal_gap: float
    thermal_bridge_width: float
    connect_mode: str  # "thermal", "yes" (solid), "no", "thru_hole_only"
    min_spoke_count: int
    geom: Polygon


@dataclass
class PadThermalAttr:
    zone_connect: int = 0  # 0=inherited, 1=none, 2=thermal, 3=solid
    thermal_bridge_angle: Optional[float] = None


@dataclass
class ThermalSpoke:
    spoke_id: int
    group_id: int
    pad_idx: int
    pad_ref: str
    pad_num: str
    net_name: str
    layer: str
    angle_deg: float
    geom: Any  # Shapely Polygon (spoke + landing)
    bounds: Tuple[float, float, float, float]
    spoke_clr: float
    landing_pt: Tuple[float, float]


@dataclass
class ThermalPadGroup:
    group_id: int
    pad_idx: int
    pad: BoardPad
    zone: CopperZoneInfo
    layer: str
    all_spokes: List[ThermalSpoke]
    open_spokes: List[ThermalSpoke]  # surviving static spokes S_open
    hard_block: bool  # True when 1 <= |S_open| <= 2


@dataclass
class ThermalGuardContext:
    zones: List[CopperZoneInfo]
    pad_attrs: Dict[int, PadThermalAttr]
    groups: List[ThermalPadGroup]
    hard_spokes: List[ThermalSpoke]
    soft_spokes: List[ThermalSpoke]
    soft_groups: List[ThermalPadGroup]
    spoke_by_id: Dict[int, ThermalSpoke]
    hard_spokes_by_layer: Dict[str, List[ThermalSpoke]]
    soft_spokes_by_layer: Dict[str, List[ThermalSpoke]]


def expand_zone_layers(raw_layers: Sequence[str], copper_layers: Sequence[str]) -> List[str]:
    """Expand KiCad zone layer tokens including 'F&B.Cu' and '*.Cu'."""
    out: List[str] = []
    copper_set = set(copper_layers)
    for tok in raw_layers:
        s = str(tok)
        if s == "*.Cu":
            for cl in copper_layers:
                if cl not in out:
                    out.append(cl)
        elif s == "F&B.Cu":
            for cl in ("F.Cu", "B.Cu"):
                if cl in copper_set and cl not in out:
                    out.append(cl)
        elif s in copper_set and s not in out:
            out.append(s)
    return out


def _safe_float(val: Any, default: float) -> float:
    try:
        return float(val)
    except (TypeError, ValueError):
        return default


def _parse_zone_connect(node: Optional[List[Any]]) -> int:
    if not node or len(node) < 2:
        return 0
    v = str(node[1]).strip().lower()
    if v in ("0", "inherited"):
        return 0
    if v in ("1", "none", "no"):
        return 1
    if v in ("2", "thermal"):
        return 2
    if v in ("3", "solid", "yes"):
        return 3
    try:
        return int(v)
    except ValueError:
        return 0



def extract_margin_layer_geometries(raw_text: str) -> List[Any]:
    """Extract graphic segments/rects/polys on KiCad `Margin` layer (G3 copper_edge_clearance)."""
    geoms: List[Any] = []
    if not raw_text or '"Margin"' not in raw_text:
        return geoms
    try:
        tree = _parse_sexpr(_tokenize_sexpr(raw_text))
    except Exception:
        return geoms

    def _collect(nodes: List[Any], ox: float = 0.0, oy: float = 0.0, ang_deg: float = 0.0) -> None:
        rad = math.radians(ang_deg)
        ca, sa = math.cos(rad), math.sin(rad)
        def _xf(px: float, py: float) -> Tuple[float, float]:
            if ang_deg == 0.0:
                return (ox + px, oy + py)
            return (ox + px * ca - py * sa, oy + px * sa + py * ca)

        for n in nodes:
            if not isinstance(n, list) or not n:
                continue
            tag = n[0]
            if tag == "footprint":
                at_n = _find_child(n, "at")
                fx = _safe_float(at_n[1], 0.0) if (at_n and len(at_n) >= 3) else 0.0
                fy = _safe_float(at_n[2], 0.0) if (at_n and len(at_n) >= 3) else 0.0
                fa = _safe_float(at_n[3], 0.0) if (at_n and len(at_n) >= 4) else 0.0
                _collect(n[1:], fx, fy, fa)
                continue
            if tag not in ("gr_line", "fp_line", "gr_rect", "fp_rect", "gr_poly", "fp_poly", "gr_arc", "fp_arc"):
                continue
            lay_n = _find_child(n, "layer")
            if not lay_n or len(lay_n) < 2 or str(lay_n[1]) != "Margin":
                continue
            sw_n = _find_child(n, "stroke")
            w_n = _find_child(sw_n, "width") if sw_n else _find_child(n, "width")
            sw = _safe_float(w_n[1], 0.0) if (w_n and len(w_n) >= 2) else 0.0
            if tag in ("gr_line", "fp_line"):
                st = _find_child(n, "start")
                en = _find_child(n, "end")
                if st and en and len(st) >= 3 and len(en) >= 3:
                    p0 = _xf(_safe_float(st[1], 0.0), _safe_float(st[2], 0.0))
                    p1 = _xf(_safe_float(en[1], 0.0), _safe_float(en[2], 0.0))
                    ls = LineString([p0, p1])
                    geoms.append(ls.buffer(sw / 2.0) if sw > 0 else ls)
            elif tag in ("gr_arc", "fp_arc"):
                st = _find_child(n, "start")
                md = _find_child(n, "mid")
                en = _find_child(n, "end")
                if st and md and en and len(st) >= 3 and len(md) >= 3 and len(en) >= 3:
                    p0 = _xf(_safe_float(st[1], 0.0), _safe_float(st[2], 0.0))
                    p1 = _xf(_safe_float(md[1], 0.0), _safe_float(md[2], 0.0))
                    p2 = _xf(_safe_float(en[1], 0.0), _safe_float(en[2], 0.0))
                    ls = LineString([p0, p1, p2])
                    geoms.append(ls.buffer(sw / 2.0) if sw > 0 else ls)
            elif tag in ("gr_rect", "fp_rect"):
                st = _find_child(n, "start")
                en = _find_child(n, "end")
                if st and en and len(st) >= 3 and len(en) >= 3:
                    x0, y0 = _safe_float(st[1], 0.0), _safe_float(st[2], 0.0)
                    x1, y1 = _safe_float(en[1], 0.0), _safe_float(en[2], 0.0)
                    pts = [_xf(x0, y0), _xf(x1, y0), _xf(x1, y1), _xf(x0, y1), _xf(x0, y0)]
                    ls = LineString(pts)
                    geoms.append(ls.buffer(sw / 2.0) if sw > 0 else ls)
            elif tag in ("gr_poly", "fp_poly"):
                pts_n = _find_child(n, "pts")
                if pts_n:
                    pts = [_xf(_safe_float(pt[1], 0.0), _safe_float(pt[2], 0.0)) for pt in pts_n[1:] if isinstance(pt, list) and pt[0] == "xy" and len(pt) >= 3]
                    if len(pts) >= 3:
                        poly = Polygon(pts)
                        if not poly.is_valid:
                            poly = poly.buffer(0)
                        geoms.append(poly)

    _collect(tree[1:])
    return geoms


def _discretize_kicad_arc(
    p0: Tuple[float, float],
    p1: Tuple[float, float],
    p2: Tuple[float, float],
    n_seg: int = 12,
) -> List[Tuple[float, float]]:
    """Discretize a 3-point KiCad arc (start, mid, end) into polyline vertices."""
    x1, y1 = p0
    x2, y2 = p1
    x3, y3 = p2
    d = 2.0 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2))
    if abs(d) < 1e-9:
        return [p0, p1, p2]
    ux = ((x1 * x1 + y1 * y1) * (y2 - y3) + (x2 * x2 + y2 * y2) * (y3 - y1) + (x3 * x3 + y3 * y3) * (y1 - y2)) / d
    uy = ((x1 * x1 + y1 * y1) * (x3 - x2) + (x2 * x2 + y2 * y2) * (x1 - x3) + (x3 * x3 + y3 * y3) * (x2 - x1)) / d
    r = math.hypot(x1 - ux, y1 - uy)
    if r <= 1e-6 or r > 1e5:
        return [p0, p1, p2]
    a0 = math.atan2(y1 - uy, x1 - ux)
    a1 = math.atan2(y2 - uy, x2 - ux)
    a2 = math.atan2(y3 - uy, x3 - ux)

    def _norm(a: float) -> float:
        while a < 0.0:
            a += 2.0 * math.pi
        while a >= 2.0 * math.pi:
            a -= 2.0 * math.pi
        return a

    ccw_01 = _norm(a1 - a0)
    ccw_02 = _norm(a2 - a0)
    sweep = ccw_02 if ccw_01 <= ccw_02 + 1e-6 else -(2.0 * math.pi - ccw_02)
    pts: List[Tuple[float, float]] = []
    for k in range(n_seg + 1):
        ang = a0 + sweep * (k / float(n_seg))
        pts.append((ux + r * math.cos(ang), uy + r * math.sin(ang)))
    pts[0] = p0
    pts[-1] = p2
    return pts


def extract_edge_cuts_keepout_geometries(
    raw_text: str,
    bbox: Tuple[float, float, float, float],
    edge_clr_m: float,
) -> List[Any]:
    """Extract non-rectangular outer notches and internal cutouts on KiCad `Edge.Cuts` (R6 G5 Factor 1)."""
    from shapely.ops import polygonize, unary_union

    geoms: List[Any] = []
    if not raw_text or '"Edge.Cuts"' not in raw_text:
        return geoms
    try:
        tree = _parse_sexpr(_tokenize_sexpr(raw_text))
    except Exception:
        return geoms

    closed_polys: List[Any] = []
    line_segs: List[Any] = []

    def _collect(nodes: List[Any], ox: float = 0.0, oy: float = 0.0, ang_deg: float = 0.0) -> None:
        rad = math.radians(ang_deg)
        ca, sa = math.cos(rad), math.sin(rad)

        def _xf(px: float, py: float) -> Tuple[float, float]:
            if ang_deg == 0.0:
                return (ox + px, oy + py)
            return (ox + px * ca - py * sa, oy + px * sa + py * ca)

        for n in nodes:
            if not isinstance(n, list) or not n:
                continue
            tag = n[0]
            if tag == "footprint":
                at_n = _find_child(n, "at")
                fx = _safe_float(at_n[1], 0.0) if (at_n and len(at_n) >= 3) else 0.0
                fy = _safe_float(at_n[2], 0.0) if (at_n and len(at_n) >= 3) else 0.0
                fa = _safe_float(at_n[3], 0.0) if (at_n and len(at_n) >= 4) else 0.0
                _collect(n[1:], fx, fy, fa)
                continue
            if tag not in ("gr_line", "fp_line", "gr_rect", "fp_rect", "gr_poly", "fp_poly", "gr_arc", "fp_arc", "gr_circle", "fp_circle"):
                continue
            lay_n = _find_child(n, "layer")
            if not lay_n or len(lay_n) < 2 or str(lay_n[1]) != "Edge.Cuts":
                continue
            if tag in ("gr_line", "fp_line"):
                st = _find_child(n, "start")
                en = _find_child(n, "end")
                if st and en and len(st) >= 3 and len(en) >= 3:
                    p0 = _xf(_safe_float(st[1], 0.0), _safe_float(st[2], 0.0))
                    p1 = _xf(_safe_float(en[1], 0.0), _safe_float(en[2], 0.0))
                    if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) > 1e-6:
                        line_segs.append(LineString([p0, p1]))
            elif tag in ("gr_arc", "fp_arc"):
                st = _find_child(n, "start")
                md = _find_child(n, "mid")
                en = _find_child(n, "end")
                if st and md and en and len(st) >= 3 and len(md) >= 3 and len(en) >= 3:
                    p0 = _xf(_safe_float(st[1], 0.0), _safe_float(st[2], 0.0))
                    p1 = _xf(_safe_float(md[1], 0.0), _safe_float(md[2], 0.0))
                    p2 = _xf(_safe_float(en[1], 0.0), _safe_float(en[2], 0.0))
                    pts = _discretize_kicad_arc(p0, p1, p2, n_seg=12)
                    line_segs.append(LineString(pts))
            elif tag in ("gr_rect", "fp_rect"):
                st = _find_child(n, "start")
                en = _find_child(n, "end")
                if st and en and len(st) >= 3 and len(en) >= 3:
                    x0, y0 = _safe_float(st[1], 0.0), _safe_float(st[2], 0.0)
                    x1, y1 = _safe_float(en[1], 0.0), _safe_float(en[2], 0.0)
                    pts = [_xf(x0, y0), _xf(x1, y0), _xf(x1, y1), _xf(x0, y1), _xf(x0, y0)]
                    poly = Polygon(pts)
                    if not poly.is_valid:
                        poly = poly.buffer(0)
                    if not poly.is_empty and poly.area > 1e-4:
                        closed_polys.append(poly)
            elif tag in ("gr_poly", "fp_poly"):
                pts_n = _find_child(n, "pts")
                if pts_n:
                    pts = [_xf(_safe_float(pt[1], 0.0), _safe_float(pt[2], 0.0)) for pt in pts_n[1:] if isinstance(pt, list) and pt[0] == "xy" and len(pt) >= 3]
                    if len(pts) >= 3:
                        poly = Polygon(pts)
                        if not poly.is_valid:
                            poly = poly.buffer(0)
                        if not poly.is_empty and poly.area > 1e-4:
                            closed_polys.append(poly)
            elif tag in ("gr_circle", "fp_circle"):
                ct = _find_child(n, "center")
                en = _find_child(n, "end")
                if ct and en and len(ct) >= 3 and len(en) >= 3:
                    c0 = _xf(_safe_float(ct[1], 0.0), _safe_float(ct[2], 0.0))
                    e0 = _xf(_safe_float(en[1], 0.0), _safe_float(en[2], 0.0))
                    r = math.hypot(e0[0] - c0[0], e0[1] - c0[1])
                    if r > 1e-4:
                        closed_polys.append(Point(c0).buffer(r, resolution=16))

    _collect(tree[1:])

    if line_segs:
        try:
            merged = unary_union(line_segs)
            for poly in polygonize(merged):
                if not poly.is_empty and poly.area > 1e-4:
                    closed_polys.append(poly)
        except Exception:
            pass

    x_min, y_min, x_max, y_max = bbox
    bbox_poly = Polygon([(x_min, y_min), (x_max, y_min), (x_max, y_max), (x_min, y_max)])
    bbox_area = max(1e-6, bbox_poly.area)
    pad_buf = max(0.0, float(edge_clr_m)) + 0.03

    outer_idx = -1
    max_area = 0.0
    for idx, poly in enumerate(closed_polys):
        if poly.area > max_area:
            max_area = poly.area
            outer_idx = idx

    outer_poly = None
    if outer_idx >= 0 and max_area >= 0.35 * bbox_area:
        outer_poly = closed_polys[outer_idx]
        if outer_poly.area < 0.995 * bbox_area:
            safe_inner = outer_poly.buffer(-pad_buf)
            if not safe_inner.is_empty:
                outside_ko = bbox_poly.buffer(1.0).difference(safe_inner)
                if not outside_ko.is_empty:
                    geoms.append(outside_ko)

    for idx, poly in enumerate(closed_polys):
        if idx == outer_idx and outer_poly is not None:
            continue
        geoms.append(poly.buffer(pad_buf))

    if outer_poly is None and line_segs:
        inner_box = bbox_poly.buffer(-0.25)
        for ls in line_segs:
            if not inner_box.is_empty and ls.intersects(inner_box):
                geoms.append(ls.buffer(pad_buf))

    return geoms


def _normalize_official_drc_result_p10(raw: Any) -> Dict[str, Any]:
    """Fail-closed normalization of official KiCad DRC callback output inside P10 (G1-C/G3)."""
    if not isinstance(raw, dict):
        return {"closed_pass": False, "status": "BLOCKED", "new_errors": None, "unconnected": None, "reason": "callback_result_not_dict"}
    st = str(raw.get("status") or "").upper()
    if st in ("TIMEOUT", "BLOCKED"):
        return {**raw, "closed_pass": False, "status": st}
    new_e = raw.get("new_errors")
    unconn = raw.get("unconnected")
    if not isinstance(new_e, int) or isinstance(new_e, bool) or new_e < 0:
        return {**raw, "closed_pass": False, "status": "BLOCKED", "reason": f"incomplete_new_errors: {new_e!r}"}
    if not isinstance(unconn, int) or isinstance(unconn, bool) or unconn < 0:
        return {**raw, "closed_pass": False, "status": "BLOCKED", "reason": f"incomplete_unconnected: {unconn!r}"}
    if bool(raw.get("closed_pass")):
        if st != "PASS" or new_e != 0 or unconn != 0:
            return {**raw, "closed_pass": False, "status": "BLOCKED", "reason": f"inconsistent_pass: status={st}, new={new_e}, unconn={unconn}"}
        return {**raw, "closed_pass": True, "status": "PASS", "new_errors": 0, "unconnected": 0}
    return {**raw, "closed_pass": False, "status": "GATE_FAIL" if st in ("", "FAIL", "GATE_FAIL") else st}


def parse_board_zones_and_pad_thermals(
    board: KiCadBoard,
    min_resolved_spokes: int = 2,
) -> Tuple[List[CopperZoneInfo], Dict[int, PadThermalAttr]]:
    """Parse expanded copper zones and per-pad thermal properties from board.raw_text."""
    tree = _parse_sexpr(_tokenize_sexpr(board.raw_text))
    rules = board.rules
    default_clr = max(rules.min_clearance, rules.class_clearance, 0.15)

    # 1. Parse copper zones (non-keepout) with F&B.Cu and *.Cu expansion
    zones: List[CopperZoneInfo] = []
    for c in tree[1:]:
        if not isinstance(c, list) or c[0] != "zone":
            continue
        if _find_child(c, "keepout") is not None:
            continue
        poly_n = _find_child(c, "polygon")
        if not poly_n:
            continue
        pts_n = _find_child(poly_n, "pts")
        if not pts_n:
            continue
        coords = [
            (float(pt[1]), float(pt[2]))
            for pt in pts_n[1:]
            if isinstance(pt, list) and pt[0] == "xy" and len(pt) >= 3
        ]
        if len(coords) < 3:
            continue
        poly = Polygon(coords)
        if not poly.is_valid:
            poly = poly.buffer(0)

        raw_layers: List[str] = []
        lay_n = _find_child(c, "layer")
        lays_n = _find_child(c, "layers")
        if lay_n and len(lay_n) >= 2:
            raw_layers.append(str(lay_n[1]))
        if lays_n and len(lays_n) >= 2:
            raw_layers.extend(str(x) for x in lays_n[1:])
        exp_layers = expand_zone_layers(raw_layers, board.copper_layers)
        if not exp_layers:
            continue

        # Net name resolution
        net_n = _find_child(c, "net")
        nname_n = _find_child(c, "net_name")
        znet = ""
        if nname_n and len(nname_n) >= 2:
            znet = str(nname_n[1])
        elif net_n and len(net_n) >= 2:
            if len(net_n) >= 3:
                znet = str(net_n[2])
            elif str(net_n[1]).isdigit():
                znet = board.net_id_to_name.get(int(net_n[1]), "")
            else:
                znet = str(net_n[1])
        if not znet:
            continue

        # connect_pads: (connect_pads [yes|no|thru_hole_only] (clearance X))
        cp_n = _find_child(c, "connect_pads")
        connect_mode = "thermal"
        zone_clr = default_clr
        if cp_n:
            for item in cp_n[1:]:
                if isinstance(item, str) and item in ("yes", "no", "thru_hole_only"):
                    connect_mode = item
                elif isinstance(item, list) and item and item[0] == "clearance" and len(item) >= 2:
                    zone_clr = _safe_float(item[1], default_clr)

        mt_n = _find_child(c, "min_thickness")
        min_thickness = _safe_float(mt_n[1], 0.25) if (mt_n and len(mt_n) >= 2) else 0.25

        fill_n = _find_child(c, "fill")
        thermal_gap = 0.5
        thermal_bridge_width = 0.5
        if fill_n:
            tg_n = _find_child(fill_n, "thermal_gap")
            tb_n = _find_child(fill_n, "thermal_bridge_width")
            if tg_n and len(tg_n) >= 2:
                thermal_gap = _safe_float(tg_n[1], 0.5)
            if tb_n and len(tb_n) >= 2:
                thermal_bridge_width = _safe_float(tb_n[1], 0.5)

        zones.append(
            CopperZoneInfo(
                net_name=znet,
                layers=exp_layers,
                clearance=max(0.0, zone_clr),
                min_thickness=max(0.05, min_thickness),
                thermal_gap=max(0.05, thermal_gap),
                thermal_bridge_width=max(0.05, thermal_bridge_width),
                connect_mode=connect_mode,
                min_spoke_count=max(1, int(min_resolved_spokes)),
                geom=poly,
            )
        )

    # 2. Parse pad-level zone_connect & thermal_bridge_angle aligned with board.pads order
    pad_attrs: Dict[int, PadThermalAttr] = {}
    pad_idx = 0
    for c in tree[1:]:
        if not isinstance(c, list) or c[0] != "footprint":
            continue
        for p in c[1:]:
            if not isinstance(p, list) or p[0] != "pad":
                continue
            zc_n = _find_child(p, "zone_connect")
            tba_n = _find_child(p, "thermal_bridge_angle")
            zc = _parse_zone_connect(zc_n)
            tba = _safe_float(tba_n[1], 0.0) if (tba_n and len(tba_n) >= 2) else None
            if pad_idx < len(board.pads):
                pad_attrs[pad_idx] = PadThermalAttr(zone_connect=zc, thermal_bridge_angle=tba)
            pad_idx += 1

    return zones, pad_attrs


def _pad_ray_exit_distance(pad: BoardPad, ux: float, uy: float) -> float:
    """Distance from pad center (pad.x, pad.y) to pad boundary along unit vector (ux, uy)."""
    if pad.shape == "circle":
        return 0.5 * pad.w
    far = max(pad.w, pad.h) * 2.0 + 1.0
    ray = LineString([(pad.x, pad.y), (pad.x + far * ux, pad.y + far * uy)])
    inter = ray.intersection(pad.geom)
    if inter.is_empty:
        return 0.5 * max(pad.w, pad.h)
    # Distance to farthest point of intersection from pad center
    try:
        if hasattr(inter, "geoms"):
            pts = []
            for g in inter.geoms:
                pts.extend(list(g.coords))
        else:
            pts = list(inter.coords)
        if pts:
            return max(math.hypot(px - pad.x, py - pad.y) for px, py in pts)
    except Exception:
        pass
    return 0.5 * max(pad.w, pad.h)


def _construct_spoke_geometry(
    pad: BoardPad,
    angle_deg: float,
    thermal_gap: float,
    bridge_w: float,
    min_thickness: float,
) -> Tuple[Any, Tuple[float, float]]:
    """Construct spoke + landing polygon for a thermal relief spoke at angle_deg."""
    rad = math.radians(angle_deg)
    # KiCad Y-axis points downward; +angle is CCW on screen => (cos, -sin)
    ux = math.cos(rad)
    uy = -math.sin(rad)
    r_pad = _pad_ray_exit_distance(pad, ux, uy)
    r_start = max(0.0, r_pad - 0.02)
    r_land = r_pad + thermal_gap + min_thickness
    x0 = pad.x + r_start * ux
    y0 = pad.y + r_start * uy
    x1 = pad.x + r_land * ux
    y1 = pad.y + r_land * uy
    spoke_bar = LineString([(x0, y0), (x1, y1)]).buffer(0.5 * bridge_w, cap_style=2)
    # Landing zone tip at outer edge of thermal moat requiring >= min_thickness pour copper
    land_cx = pad.x + (r_pad + thermal_gap + 0.5 * min_thickness) * ux
    land_cy = pad.y + (r_pad + thermal_gap + 0.5 * min_thickness) * uy
    landing = Point(land_cx, land_cy).buffer(0.5 * min_thickness, quad_segs=6)
    geom = spoke_bar.union(landing)
    return geom, (land_cx, land_cy)


def build_thermal_guard_context(board: KiCadBoard, min_resolved_spokes: int = 2) -> ThermalGuardContext:
    """Build thermal spoke geometries & static surviving spoke sets S_open for all PTH zone pads."""
    zones, pad_attrs = parse_board_zones_and_pad_thermals(board, min_resolved_spokes=min_resolved_spokes)
    rules = board.rules
    eff_clr = max(rules.min_clearance, rules.class_clearance)
    edge_clr = max(0.0, rules.min_copper_edge_clearance)
    board_inner = box(
        board.x_min + edge_clr,
        board.y_min + edge_clr,
        board.x_max - edge_clr,
        board.y_max - edge_clr,
    )

    groups: List[ThermalPadGroup] = []
    hard_spokes: List[ThermalSpoke] = []
    soft_spokes: List[ThermalSpoke] = []
    soft_groups: List[ThermalPadGroup] = []
    spoke_by_id: Dict[int, ThermalSpoke] = {}
    hard_spokes_by_layer: Dict[str, List[ThermalSpoke]] = {}
    soft_spokes_by_layer: Dict[str, List[ThermalSpoke]] = {}

    next_spoke_id = 0
    next_group_id = 0
    seen_pad_layer: Set[Tuple[int, str]] = set()

    for zone in zones:
        if zone.connect_mode in ("yes", "no"):
            continue
        spoke_clr = max(zone.clearance, eff_clr)
        for p_idx, pad in enumerate(board.pads):
            if pad.pad_type != "thru_hole":
                continue
            if not pad.net_name or pad.net_name != zone.net_name:
                continue
            pattr = pad_attrs.get(p_idx, PadThermalAttr())
            if pattr.zone_connect in (1, 3):  # none or solid
                continue
            if not zone.geom.intersects(pad.geom):
                continue

            if pattr.thermal_bridge_angle is not None:
                base_ang = pattr.thermal_bridge_angle
            else:
                # KiCad default: 45 deg for circular pads, 0 deg for rect/oval/roundrect
                base_ang = 45.0 if pad.shape == "circle" else 0.0

            for lyr in zone.layers:
                if lyr not in pad.layers:
                    continue
                if (p_idx, lyr) in seen_pad_layer:
                    continue
                seen_pad_layer.add((p_idx, lyr))

                gid = next_group_id
                next_group_id += 1
                all_sp: List[ThermalSpoke] = []
                open_sp: List[ThermalSpoke] = []

                for k in range(4):
                    ang = (base_ang + 90.0 * k) % 360.0
                    sgeom, land_pt = _construct_spoke_geometry(
                        pad,
                        ang,
                        zone.thermal_gap,
                        zone.thermal_bridge_width,
                        zone.min_thickness,
                    )
                    sid = next_spoke_id
                    next_spoke_id += 1
                    sp = ThermalSpoke(
                        spoke_id=sid,
                        group_id=gid,
                        pad_idx=p_idx,
                        pad_ref=pad.ref,
                        pad_num=pad.pad_num,
                        net_name=pad.net_name,
                        layer=lyr,
                        angle_deg=ang,
                        geom=sgeom,
                        bounds=sgeom.bounds,
                        spoke_clr=spoke_clr,
                        landing_pt=land_pt,
                    )
                    all_sp.append(sp)
                    spoke_by_id[sid] = sp

                    # Static pre-filtering: Edge.Cuts, zone boundary, keepouts, copper graphics, foreign pads
                    static_ok = True
                    # Must remain inside board outline & zone polygon
                    if not board_inner.buffer(1e-4).contains(sgeom):
                        static_ok = False
                    elif not zone.geom.buffer(1e-4).contains(sgeom):
                        static_ok = False
                    if static_ok:
                        for ko in board.keepouts:
                            if ko.tracks_blocked and lyr in ko.layers and sgeom.intersects(ko.geom):
                                static_ok = False
                                break
                    if static_ok:
                        for cg_lyr, cg_poly in board.copper_graphics:
                            if cg_lyr == lyr and sgeom.distance(cg_poly) < spoke_clr:
                                static_ok = False
                                break
                    if static_ok:
                        for op_idx, op in enumerate(board.pads):
                            if op_idx == p_idx:
                                continue
                            if op.net_name and op.net_name == pad.net_name:
                                continue
                            if op.drill > 0.0:
                                req_h = 0.5 * op.drill + max(spoke_clr, rules.min_hole_clearance)
                                if sgeom.distance(Point(op.x, op.y)) < req_h:
                                    static_ok = False
                                    break
                            if lyr in op.layers and op.pad_type != "np_thru_hole":
                                if sgeom.distance(op.geom) < spoke_clr:
                                    static_ok = False
                                    break
                    if static_ok:
                        open_sp.append(sp)

                min_req_sp = max(1, int(zone.min_spoke_count))
                hard = (1 <= len(open_sp) <= min_req_sp)
                grp = ThermalPadGroup(
                    group_id=gid,
                    pad_idx=p_idx,
                    pad=pad,
                    zone=zone,
                    layer=lyr,
                    all_spokes=all_sp,
                    open_spokes=open_sp,
                    hard_block=hard,
                )
                groups.append(grp)
                if hard:
                    hard_spokes.extend(open_sp)
                    hard_spokes_by_layer.setdefault(lyr, []).extend(open_sp)
                elif len(open_sp) > min_req_sp:
                    soft_groups.append(grp)
                    soft_spokes.extend(open_sp)
                    soft_spokes_by_layer.setdefault(lyr, []).extend(open_sp)

    return ThermalGuardContext(
        zones=zones,
        pad_attrs=pad_attrs,
        groups=groups,
        hard_spokes=hard_spokes,
        soft_spokes=soft_spokes,
        soft_groups=soft_groups,
        spoke_by_id=spoke_by_id,
        hard_spokes_by_layer=hard_spokes_by_layer,
        soft_spokes_by_layer=soft_spokes_by_layer,
    )


def _simulate_zone_pour_islands(
    board: KiCadBoard,
    zone: CopperZoneInfo,
    layer: str,
    segments: Sequence[TrackSeg],
    vias: Sequence[ViaItem],
) -> List[Polygon]:
    """Compute post-routing filled copper pour polygons for (zone, layer)."""
    rules = board.rules
    clr = max(zone.clearance, rules.min_clearance, rules.class_clearance)
    edge_clr = max(0.0, rules.min_copper_edge_clearance)
    board_box = box(
        board.x_min + edge_clr,
        board.y_min + edge_clr,
        board.x_max - edge_clr,
        board.y_max - edge_clr,
    )
    pour_base = zone.geom.intersection(board_box)
    if pour_base.is_empty:
        return []

    obstacles: List[Any] = []
    for pad in board.pads:
        if pad.net_name and pad.net_name == zone.net_name:
            continue
        if pad.drill > 0.0:
            obstacles.append(Point(pad.x, pad.y).buffer(0.5 * pad.drill + clr, quad_segs=8))
        if layer in pad.layers and pad.pad_type != "np_thru_hole":
            obstacles.append(pad.geom.buffer(clr, quad_segs=6))
    for seg in segments:
        if seg.layer != layer or seg.net_name == zone.net_name:
            continue
        obstacles.append(
            LineString([(seg.x0, seg.y0), (seg.x1, seg.y1)]).buffer(
                0.5 * seg.width + clr, quad_segs=6
            )
        )
    for v in vias:
        if v.net_name == zone.net_name:
            continue
        obstacles.append(
            Point(v.x, v.y).buffer(
                max(0.5 * v.size + clr, 0.5 * v.drill + clr), quad_segs=8
            )
        )
    for ko in board.keepouts:
        if ko.tracks_blocked and layer in ko.layers:
            obstacles.append(ko.geom)
    for cg_lyr, cg_poly in board.copper_graphics:
        if cg_lyr == layer:
            obstacles.append(cg_poly.buffer(clr, quad_segs=6))

    if obstacles:
        pour = pour_base.difference(unary_union(obstacles))
    else:
        pour = pour_base

    # Enforce zone min_thickness via morphological opening
    half_mt = 0.5 * zone.min_thickness
    if half_mt > 1e-4 and not pour.is_empty:
        pour = pour.buffer(-half_mt, quad_segs=6).buffer(half_mt, quad_segs=6)
    if pour.is_empty:
        return []
    if hasattr(pour, "geoms"):
        return [g for g in pour.geoms if isinstance(g, Polygon) and g.area > 1e-4]
    if isinstance(pour, Polygon) and pour.area > 1e-4:
        return [pour]
    return []


def check_starved_thermals(
    board: KiCadBoard,
    segments: Optional[Sequence[TrackSeg]] = None,
    vias: Optional[Sequence[ViaItem]] = None,
    ctx: Optional[ThermalGuardContext] = None,
    *,
    min_resolved_spokes: Optional[int] = None,
    rule_ctx: Optional[BoardRuleContext] = None,
) -> Dict[str, Any]:
    """Independent pre-refill thermal-spoke & isolated pour-island checker (`py_starved_thermal`).

    Checks every PTH pad inside a thermal-relief copper zone:
      1. Local spoke survival: counts surviving spokes among the 4 pad spokes
         against Edge.Cuts, keepouts, copper graphics, foreign pads/drills,
         foreign segments, and foreign vias. Flags if surviving spokes < 2.
      2. Zone pour-island isolation: simulates the post-routing copper pour on
         `layer` (using exact zone clearance and min_thickness) and checks if
         the island(s) reached by the pad's surviving spokes connect to at least
         one other same-net copper item (pad, via, or segment) on `layer`.
         Flags `isolated_island` when a PTH zone pad is stranded alone on a pour
         island (matching KiCad 10's `3 spokes connected to isolated island`).
    """
    segs = board.segments if segments is None else segments
    vs = board.vias if vias is None else vias
    eff_rule_ctx = rule_ctx if rule_ctx is not None else getattr(board, "_p10_rule_ctx", None)
    req_spokes = (
        int(min_resolved_spokes)
        if min_resolved_spokes is not None
        else int(getattr(eff_rule_ctx, "min_resolved_spokes", getattr(board.rules, "min_resolved_spokes", 2)))
    )
    tctx = build_thermal_guard_context(board, min_resolved_spokes=req_spokes) if ctx is None else ctx
    rules = board.rules
    TOL = 1e-3

    # Pre-build segment LineStrings and via Points for fast checking
    seg_by_layer: Dict[str, List[Tuple[TrackSeg, LineString, Tuple[float, float, float, float]]]] = {}
    for s in segs:
        ls = LineString([(s.x0, s.y0), (s.x1, s.y1)])
        seg_by_layer.setdefault(s.layer, []).append((s, ls, ls.bounds))
    via_pts = [(v, Point(v.x, v.y)) for v in vs]

    # Cache pour islands per (zone_id, layer)
    pour_cache: Dict[Tuple[int, str], List[Polygon]] = {}
    zone_ids = {id(z): i for i, z in enumerate(tctx.zones)}

    violations: List[Dict[str, Any]] = []

    for grp in tctx.groups:
        pad = grp.pad
        zone = grp.zone
        lyr = grp.layer

        # 1. Check local spoke survival among statically open spokes S_open
        surviving: List[ThermalSpoke] = []
        for sp in grp.open_spokes:
            blocked = False
            b = sp.bounds
            for s, ls, sb in seg_by_layer.get(lyr, []):
                if s.net_name == pad.net_name:
                    continue
                req = 0.5 * s.width + sp.spoke_clr - TOL
                if sb[2] + req < b[0] or b[2] + req < sb[0] or sb[3] + req < b[1] or b[3] + req < sb[1]:
                    continue
                if ls.distance(sp.geom) < req:
                    blocked = True
                    break
            if not blocked:
                for v, vpt in via_pts:
                    if v.net_name == pad.net_name:
                        continue
                    req_v = max(
                        0.5 * v.size + sp.spoke_clr - TOL,
                        0.5 * v.drill + rules.min_hole_clearance - TOL,
                    )
                    if (
                        v.x + req_v < b[0]
                        or v.x - req_v > b[2]
                        or v.y + req_v < b[1]
                        or v.y - req_v > b[3]
                    ):
                        continue
                    if vpt.distance(sp.geom) < req_v:
                        blocked = True
                        break
            if not blocked:
                surviving.append(sp)

        eff_min_spokes = max(int(req_spokes), int(zone.min_spoke_count))
        if len(surviving) < eff_min_spokes:
            violations.append(
                {
                    "type": "starved_thermal",
                    "reason": "insufficient_spokes",
                    "pad": f"{pad.ref}.{pad.pad_num}",
                    "net": pad.net_name,
                    "layer": lyr,
                    "static_open_spokes": len(grp.open_spokes),
                    "surviving_spokes": len(surviving),
                    "min_spokes": eff_min_spokes,
                    "pos": {"x": round(pad.x, 4), "y": round(pad.y, 4)},
                }
            )
            continue

        # 2. Check whether surviving spokes connect to a non-isolated pour island
        zkey = (zone_ids.get(id(zone), 0), lyr)
        if zkey not in pour_cache:
            pour_cache[zkey] = _simulate_zone_pour_islands(board, zone, lyr, segs, vs)
        islands = pour_cache[zkey]

        # Find pour islands touched by this pad's surviving spokes (or within thermal_gap + min_thickness)
        reach_tol = zone.thermal_gap + 0.5 * zone.min_thickness + 0.08
        touched_islands: List[Polygon] = []
        for pl in islands:
            hit = False
            for sp in surviving:
                if pl.intersects(sp.geom) or pl.distance(Point(sp.landing_pt)) < 0.5 * zone.min_thickness + 0.05:
                    hit = True
                    break
            if not hit and pl.distance(pad.geom) < reach_tol:
                hit = True
            if hit:
                touched_islands.append(pl)

        if not touched_islands:
            violations.append(
                {
                    "type": "starved_thermal",
                    "reason": "no_pour_reached",
                    "pad": f"{pad.ref}.{pad.pad_num}",
                    "net": pad.net_name,
                    "layer": lyr,
                    "static_open_spokes": len(grp.open_spokes),
                    "surviving_spokes": len(surviving),
                    "min_spokes": zone.min_spoke_count,
                    "pos": {"x": round(pad.x, 4), "y": round(pad.y, 4)},
                }
            )
            continue

        # Determine if at least one touched island connects to another same-net copper item on lyr
        # (only require another item if the net actually has >= 2 pads/items on the board)
        net_has_other_copper = any(
            (op_idx != grp.pad_idx and op.net_name == pad.net_name)
            for op_idx, op in enumerate(board.pads)
        )
        if net_has_other_copper:
            connected_to_main = False
            for pl in touched_islands:
                # Other same-net pad on this layer
                for op_idx, op in enumerate(board.pads):
                    if op_idx == grp.pad_idx or op.net_name != pad.net_name:
                        continue
                    if lyr in op.layers and pl.distance(op.geom) < reach_tol + 0.15:
                        connected_to_main = True
                        break
                if connected_to_main:
                    break
                # Any same-net via inside/touching this island
                for v, vpt in via_pts:
                    if v.net_name == pad.net_name and pl.distance(vpt) < 0.5 * v.size + 0.1:
                        connected_to_main = True
                        break
                if connected_to_main:
                    break
                # Any same-net segment on this layer touching this island
                for s, ls, _sb in seg_by_layer.get(lyr, []):
                    if s.net_name == pad.net_name and pl.distance(ls) < 0.5 * s.width + 0.1:
                        connected_to_main = True
                        break
                if connected_to_main:
                    break

            if not connected_to_main:
                violations.append(
                    {
                        "type": "starved_thermal",
                        "reason": "isolated_island",
                        "pad": f"{pad.ref}.{pad.pad_num}",
                        "net": pad.net_name,
                        "layer": lyr,
                        "static_open_spokes": len(grp.open_spokes),
                        "surviving_spokes": len(surviving),
                        "min_spokes": zone.min_spoke_count,
                        "island_area_mm2": round(sum(pl.area for pl in touched_islands), 3),
                        "pos": {"x": round(pad.x, 4), "y": round(pad.y, 4)},
                    }
                )

    return {
        "py_starved_thermal": len(violations),
        "py_starved_thermal_details": violations,
        "thermal_pad_groups_checked": len(tctx.groups),
        "expanded_zone_count": len(tctx.zones),
    }


def _repair_isolated_thermal_islands(
    board: KiCadBoard,
    tctx: ThermalGuardContext,
    placed_segs: List[TrackSeg],
    placed_vias: List[ViaItem],
    via_d: float,
    via_dr: float,
    min_via_d: float,
    min_via_dr: float,
    via_clear_of_fixed: Callable[..., bool],
    via_clear_of_placed: Callable[..., bool],
) -> int:
    """Stitch any isolated PTH zone pour island to a non-isolated same-net pour on another layer.

    Uses exact `via_clear_of_fixed` and `via_clear_of_placed` (`EPS=0.006`) so zero DRC
    violations are introduced and foreign thermal spokes are never harmed.
    """
    added = 0
    if not tctx.groups:
        return 0
    check = check_starved_thermals(board, placed_segs, placed_vias, ctx=tctx)
    iso_viols = [
        v for v in check["py_starved_thermal_details"] if v.get("reason") == "isolated_island"
    ]
    if not iso_viols:
        return 0

    for viol in iso_viols:
        # Locate matching group
        grp = next(
            (
                g
                for g in tctx.groups
                if f"{g.pad.ref}.{g.pad.pad_num}" == viol["pad"] and g.layer == viol["layer"]
            ),
            None,
        )
        if grp is None:
            continue
        pad = grp.pad
        zone = grp.zone
        lyr = grp.layer
        other_layers = [cl for cl in zone.layers if cl != lyr]
        if not other_layers:
            continue

        islands_iso = _simulate_zone_pour_islands(board, zone, lyr, placed_segs, placed_vias)
        reach_tol = zone.thermal_gap + 0.5 * zone.min_thickness + 0.08
        iso_polys = [pl for pl in islands_iso if pl.distance(pad.geom) < reach_tol]
        if not iso_polys:
            continue
        iso_union = unary_union(iso_polys)

        # Find non-isolated target pour on another layer of the same zone
        target_polys: List[Polygon] = []
        for ol in other_layers:
            o_islands = _simulate_zone_pour_islands(board, zone, ol, placed_segs, placed_vias)
            for opl in o_islands:
                # Must connect to at least one other same-net copper item on ol
                has_other = any(
                    (op_idx != grp.pad_idx and op.net_name == pad.net_name and ol in op.layers and opl.distance(op.geom) < reach_tol + 0.15)
                    for op_idx, op in enumerate(board.pads)
                ) or any(
                    (v.net_name == pad.net_name and opl.distance(Point(v.x, v.y)) < 0.5 * v.size + 0.1)
                    for v in placed_vias
                )
                if has_other:
                    target_polys.append(opl)
        if not target_polys:
            continue
        target_union = unary_union(target_polys)
        overlap = iso_union.intersection(target_union)
        if overlap.is_empty:
            continue

        # Search radially outward from pad center for a strictly legal stitching via
        placed_one = False
        for (uvd, uvdr) in ((via_d, via_dr), (min_via_d, min_via_dr)):
            if placed_one:
                break
            shrunk = overlap.buffer(-(0.5 * uvd + 0.05), quad_segs=6)
            if shrunk.is_empty:
                shrunk = overlap.buffer(-0.05, quad_segs=6)
            if shrunk.is_empty:
                continue
            for rad_mm in (1.6, 2.0, 2.5, 3.0, 3.6, 4.3, 5.0, 6.0):
                if placed_one:
                    break
                for ang_deg in range(0, 360, 15):
                    ar = math.radians(ang_deg)
                    vx = round(pad.x + rad_mm * math.cos(ar), 4)
                    vy = round(pad.y - rad_mm * math.sin(ar), 4)
                    vpt = Point(vx, vy)
                    if not shrunk.contains(vpt):
                        continue
                    if not via_clear_of_fixed(vx, vy, pad.net_name, uvd, uvdr):
                        continue
                    if not via_clear_of_placed(vx, vy, pad.net_name, uvd, uvdr):
                        continue
                    # Do not block any foreign thermal spoke
                    foreign_spoke_hit = False
                    for sp in tctx.soft_spokes:
                        if sp.net_name == pad.net_name:
                            continue
                        req_sv = max(
                            0.5 * uvd + sp.spoke_clr + EPS,
                            0.5 * uvdr + board.rules.min_hole_clearance + EPS,
                        )
                        if vpt.distance(sp.geom) < req_sv:
                            foreign_spoke_hit = True
                            break
                    if foreign_spoke_hit:
                        continue
                    placed_vias.append(
                        ViaItem(pad.net_name, vx, vy, uvd, uvdr, ("F.Cu", "B.Cu"))
                    )
                    added += 1
                    placed_one = True
                    break

    return added


# =============================================================================
# Step 10.2a: O(N_pads) uint16 Pad Raster Cache (Bit-Identical Legality)
# =============================================================================


class PadRasterCache:
    """O(N_pads) board-wide uint16 blocker-count array for bit-identical net pad masks.

    For every pad `p`, rasterizes its exact clearance/drill footprint ONCE into
    board-wide `uint16` blocker-count arrays (`tot_tr_blk`, `tot_vi_blk`), while
    storing each net-owned pad's small bounding-box boolean masks.

    To obtain `(base_tr, base_vi)` for net `nname`:
      1. Temporarily subtract `nname`'s own pad slices from `tot_tr_blk` / `tot_vi_blk`
      2. `base_tr = static_track_ok & (tot_tr_blk == 0)`
      3. `base_vi = static_via_ok & always_drill_vi_ok & (tot_vi_blk == 0)`
      4. Add `nname`'s own pad slices back in-place.

    Guaranteed bit-identical to upstream's O(N_nets * N_pads) loop.
    """

    def __init__(
        self,
        board: KiCadBoard,
        route_layers: Sequence[str],
        xs_grid: np.ndarray,
        ys_grid: np.ndarray,
        pitch: float,
        half_t: float,
        half_vmin: float,
        min_via_dr: float,
        req_t: float,
        req_v: float,
        eps: float = EPS,
    ) -> None:
        rules = board.rules
        nx = len(xs_grid)
        ny = len(ys_grid)
        n_lay = len(route_layers)
        layer_to_idx = {lyr: i for i, lyr in enumerate(route_layers)}
        all_layer_indices = tuple(range(n_lay))

        self.tot_tr_blk = np.zeros((n_lay, ny, nx), dtype=np.uint16)
        self.tot_vi_blk = np.zeros((ny, nx), dtype=np.uint16)
        # Same-net pads with drill > 0 still enforce hole-to-hole via clearance d_hh
        # (and since d_hh <= d_hv for foreign pads too, it holds universally for all nets).
        self.always_drill_vi_ok = np.ones((ny, nx), dtype=bool)
        # Per-net sparse list of (iy0, iy1, ix0, ix1, layer_indices, tr_mask_or_None, vi_mask_or_None)
        self.own_slices: Dict[str, List[Tuple[int, int, int, int, Tuple[int, ...], Optional[np.ndarray], Optional[np.ndarray]]]] = {}

        def _raster_event(
            net_name: str,
            geom: Any,
            layer_indices: Tuple[int, ...],
            pad_t: float,
            pad_v: float,
        ) -> None:
            m = max(pad_t, pad_v)
            minx, miny, maxx, maxy = geom.bounds
            ix0 = max(0, int(math.floor((minx - m - board.x_min) / pitch)))
            ix1 = min(nx - 1, int(math.ceil((maxx + m - board.x_min) / pitch)))
            iy0 = max(0, int(math.floor((miny - m - board.y_min) / pitch)))
            iy1 = min(ny - 1, int(math.ceil((maxy + m - board.y_min) / pitch)))
            if ix0 > ix1 or iy0 > iy1:
                return
            XX, YY = np.meshgrid(xs_grid[ix0 : ix1 + 1], ys_grid[iy0 : iy1 + 1])
            if isinstance(geom, Point):
                dists = np.hypot(XX - geom.x, YY - geom.y)
            else:
                dists = shapely.distance(shapely.points(XX, YY), geom)

            vi_blk: Optional[np.ndarray] = None
            tr_blk: Optional[np.ndarray] = None
            if pad_v > 0.0:
                vi_blk = dists < pad_v
                if np.any(vi_blk):
                    self.tot_vi_blk[iy0 : iy1 + 1, ix0 : ix1 + 1] += vi_blk
                else:
                    vi_blk = None
            if pad_t > 0.0 and layer_indices:
                tr_blk = dists < pad_t
                if np.any(tr_blk):
                    for li in layer_indices:
                        self.tot_tr_blk[li, iy0 : iy1 + 1, ix0 : ix1 + 1] += tr_blk
                else:
                    tr_blk = None

            if net_name and (tr_blk is not None or vi_blk is not None):
                self.own_slices.setdefault(net_name, []).append(
                    (iy0, iy1 + 1, ix0, ix1 + 1, layer_indices, tr_blk, vi_blk)
                )

        for p in board.pads:
            if p.drill > 0.0:
                pt = Point(p.x, p.y)
                # Always-on hole-to-hole clearance for vias (same-net & foreign-net)
                d_hh = 0.5 * min_via_dr + 0.5 * p.drill + rules.min_hole_to_hole + eps
                ix0 = max(0, int(math.floor((p.x - d_hh - board.x_min) / pitch)))
                ix1 = min(nx - 1, int(math.ceil((p.x + d_hh - board.x_min) / pitch)))
                iy0 = max(0, int(math.floor((p.y - d_hh - board.y_min) / pitch)))
                iy1 = min(ny - 1, int(math.ceil((p.y + d_hh - board.y_min) / pitch)))
                if ix0 <= ix1 and iy0 <= iy1:
                    XX, YY = np.meshgrid(xs_grid[ix0 : ix1 + 1], ys_grid[iy0 : iy1 + 1])
                    self.always_drill_vi_ok[iy0 : iy1 + 1, ix0 : ix1 + 1] &= (
                        np.hypot(XX - p.x, YY - p.y) >= d_hh
                    )

                d_ht = 0.5 * p.drill + half_t + rules.min_hole_clearance + eps
                d_hv = max(
                    d_hh,
                    0.5 * p.drill + half_vmin + rules.min_hole_clearance + eps,
                )
                _raster_event(p.net_name, pt, all_layer_indices, d_ht, d_hv)

            if p.pad_type != "np_thru_hole":
                req_tp = max(req_t, half_t + p.solder_mask_margin + eps)
                req_vp = max(req_v, half_vmin + p.solder_mask_margin + eps)
                l_idxs = tuple(layer_to_idx[l] for l in p.layers if l in layer_to_idx)
                _raster_event(p.net_name, p.geom, l_idxs, req_tp, req_vp)

    def get_net_masks(
        self,
        nname: str,
        static_track_ok: np.ndarray,
        static_via_ok: np.ndarray,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Compute bit-identical (base_tr, base_vi) for net `nname` in O(N_own_pads)."""
        slices = self.own_slices.get(nname)
        if slices:
            for (y0, y1, x0, x1, l_idxs, tr_blk, vi_blk) in slices:
                if vi_blk is not None:
                    self.tot_vi_blk[y0:y1, x0:x1] -= vi_blk
                if tr_blk is not None:
                    for li in l_idxs:
                        self.tot_tr_blk[li, y0:y1, x0:x1] -= tr_blk

        base_tr = static_track_ok & (self.tot_tr_blk == 0)
        base_vi = static_via_ok & self.always_drill_vi_ok & (self.tot_vi_blk == 0)

        if slices:
            for (y0, y1, x0, x1, l_idxs, tr_blk, vi_blk) in slices:
                if vi_blk is not None:
                    self.tot_vi_blk[y0:y1, x0:x1] += vi_blk
                if tr_blk is not None:
                    for li in l_idxs:
                        self.tot_tr_blk[li, y0:y1, x0:x1] += tr_blk

        return base_tr, base_vi


def compute_net_pad_masks_comparison(
    board: KiCadBoard,
    use_cache: bool = True,
) -> Dict[str, Tuple[np.ndarray, np.ndarray]]:
    """Standalone helper used by unit tests to verify bit-identical pad raster cache legality."""
    rules = board.rules
    clr = max(rules.min_clearance, rules.class_clearance)
    tw = max(rules.min_track_width, rules.class_track_width)
    min_via_d = max(
        rules.min_via_diameter,
        rules.min_through_hole_diameter + 2.0 * rules.min_via_annular_width,
    )
    min_via_dr = rules.min_through_hole_diameter
    edge_clr = rules.min_copper_edge_clearance

    board_area = (board.x_max - board.x_min) * (board.y_max - board.y_min)
    blocked_track_layers = {
        lyr
        for ko in board.keepouts
        if ko.tracks_blocked and ko.geom.area > 0.8 * board_area
        for lyr in ko.layers
    }
    plane_nets = {pl.net_name: pl for pl in board.planes if pl.layer in blocked_track_layers}
    route_layers = [lyr for lyr in board.copper_layers if lyr not in blocked_track_layers]
    if not route_layers:
        route_layers = ["F.Cu", "B.Cu"]

    net_pads: Dict[str, List[BoardPad]] = {}
    for p in board.pads:
        if p.net_name:
            net_pads.setdefault(p.net_name, []).append(p)
    signal_nets = {k: v for k, v in net_pads.items() if k not in plane_nets and len(v) >= 2}

    if len(signal_nets) <= 4 and len(board.keepouts) == 0:
        pitch = 0.20
    elif board_area < 200.0 and len(board.keepouts) >= 3:
        pitch = 0.10
    elif board_area < 220.0:
        pitch = 0.12
    else:
        pitch = 0.15

    nx = int(round((board.x_max - board.x_min) / pitch)) + 1
    ny = int(round((board.y_max - board.y_min) / pitch)) + 1
    n_lay = len(route_layers)
    half_t = 0.5 * tw
    half_vmin = 0.5 * min_via_d
    req_t = half_t + clr + EPS
    req_v = max(half_vmin + clr + EPS, 0.5 * min_via_dr + rules.min_hole_clearance + EPS)

    xs_grid = board.x_min + np.arange(nx, dtype=np.float64) * pitch
    ys_grid = board.y_min + np.arange(ny, dtype=np.float64) * pitch
    static_track_ok = np.ones((n_lay, ny, nx), dtype=bool)
    static_via_ok = np.ones((ny, nx), dtype=bool)
    x_ok_t = (xs_grid - half_t >= board.x_min + edge_clr + EPS) & (
        xs_grid + half_t <= board.x_max - edge_clr - EPS
    )
    y_ok_t = (ys_grid - half_t >= board.y_min + edge_clr + EPS) & (
        ys_grid + half_t <= board.y_max - edge_clr - EPS
    )
    static_track_ok &= (y_ok_t[:, None] & x_ok_t[None, :])[None, :, :]
    x_ok_v = (xs_grid - half_vmin >= board.x_min + edge_clr + EPS) & (
        xs_grid + half_vmin <= board.x_max - edge_clr - EPS
    )
    y_ok_v = (ys_grid - half_vmin >= board.y_min + edge_clr + EPS) & (
        ys_grid + half_vmin <= board.y_max - edge_clr - EPS
    )
    static_via_ok &= (y_ok_v[:, None] & x_ok_v[None, :])

    out: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}
    if use_cache:
        cache = PadRasterCache(
            board, route_layers, xs_grid, ys_grid, pitch, half_t, half_vmin, min_via_dr, req_t, req_v
        )
        for nname in sorted(signal_nets.keys()):
            out[nname] = cache.get_net_masks(nname, static_track_ok, static_via_ok)
        return out

    # Exact upstream reference loop
    def _block_geom_vec(
        tr_arr: np.ndarray, vi_arr: np.ndarray, geom: Any, layers_affected: List[str], pad_t: float, pad_v: float
    ) -> None:
        m = max(pad_t, pad_v)
        minx, miny, maxx, maxy = geom.bounds
        ix0 = max(0, int(math.floor((minx - m - board.x_min) / pitch)))
        ix1 = min(nx - 1, int(math.ceil((maxx + m - board.x_min) / pitch)))
        iy0 = max(0, int(math.floor((miny - m - board.y_min) / pitch)))
        iy1 = min(ny - 1, int(math.ceil((maxy + m - board.y_min) / pitch)))
        if ix0 > ix1 or iy0 > iy1:
            return
        XX, YY = np.meshgrid(xs_grid[ix0 : ix1 + 1], ys_grid[iy0 : iy1 + 1])
        if isinstance(geom, Point):
            dists = np.hypot(XX - geom.x, YY - geom.y)
        else:
            dists = shapely.distance(shapely.points(XX, YY), geom)
        if pad_v > 0.0:
            vi_arr[iy0 : iy1 + 1, ix0 : ix1 + 1] &= dists >= pad_v
        if pad_t > 0.0 and layers_affected:
            mask_t = dists >= pad_t
            for li, lyr in enumerate(route_layers):
                if lyr in layers_affected:
                    tr_arr[li, iy0 : iy1 + 1, ix0 : ix1 + 1] &= mask_t

    for nname in sorted(signal_nets.keys()):
        base_tr = static_track_ok.copy()
        base_vi = static_via_ok.copy()
        for p in board.pads:
            if p.net_name and p.net_name == nname:
                if p.drill > 0.0:
                    d_hh = 0.5 * min_via_dr + 0.5 * p.drill + rules.min_hole_to_hole + EPS
                    _block_geom_vec(base_tr, base_vi, Point(p.x, p.y), [], 0.0, d_hh)
                continue
            if p.drill > 0.0:
                d_ht = 0.5 * p.drill + half_t + rules.min_hole_clearance + EPS
                d_hv = max(
                    0.5 * min_via_dr + 0.5 * p.drill + rules.min_hole_to_hole + EPS,
                    0.5 * p.drill + half_vmin + rules.min_hole_clearance + EPS,
                )
                _block_geom_vec(base_tr, base_vi, Point(p.x, p.y), route_layers, d_ht, d_hv)
            if p.pad_type != "np_thru_hole":
                req_tp = max(req_t, half_t + p.solder_mask_margin + EPS)
                req_vp = max(req_v, half_vmin + p.solder_mask_margin + EPS)
                _block_geom_vec(base_tr, base_vi, p.geom, p.layers, req_tp, req_vp)
        out[nname] = (base_tr, base_vi)
    return out


# =============================================================================
# Step 10.2b: 2D Cell-Hash Broadphase for Incremental Conflict Build
# =============================================================================


class SpatialConflictIndex:
    """Per-layer 2D uniform cell-hash broadphase for exact conflict graph maintenance.

    Every candidate segment/via envelope is expanded by `half_m` (= 0.5 * exact
    conflict margin + 1e-6). Any two conflicting geometries are guaranteed to
    share at least one cell (midpoint theorem), giving zero false negatives.
    """

    def __init__(self, margin: float, cell_size: Optional[float] = None) -> None:
        self.half_m = 0.5 * margin + 1e-6
        self.cell_size = cell_size if cell_size is not None else max(1.2, 1.5 * margin)
        self.inv_cell = 1.0 / self.cell_size
        self.seg_cells: Dict[str, Dict[Tuple[int, int], List[Tuple[int, int]]]] = {}
        self.via_cells: Dict[Tuple[int, int], List[Tuple[int, int]]] = {}
        self.adj: Dict[Tuple[int, int], Set[Tuple[int, int]]] = {}
        self.edges: Set[Tuple[Tuple[int, int], Tuple[int, int]]] = set()

    def _cells_for_bbox(
        self, xmin: float, ymin: float, xmax: float, ymax: float
    ) -> List[Tuple[int, int]]:
        hm = self.half_m
        inv = self.inv_cell
        cx0 = int(math.floor((xmin - hm) * inv))
        cx1 = int(math.floor((xmax + hm) * inv))
        cy0 = int(math.floor((ymin - hm) * inv))
        cy1 = int(math.floor((ymax + hm) * inv))
        return [(cx, cy) for cx in range(cx0, cx1 + 1) for cy in range(cy0, cy1 + 1)]

    def add_candidate(
        self,
        si: int,
        ci: int,
        cand_geom: Tuple[Any, List[Any], List[Any]],
        check_conflict_fn: Callable[[int, int, int, int], bool],
    ) -> None:
        """Insert (si, ci) and incrementally record exact conflicts with spatial neighbors."""
        node = (si, ci)
        self.adj.setdefault(node, set())
        _bb, sg, vg = cand_geom

        potential: Set[Tuple[int, int]] = set()
        seg_layer_touched: Dict[str, Set[Tuple[int, int]]] = {}
        via_touched: Set[Tuple[int, int]] = set()

        for (lay, _w, _ls, b) in sg:
            s_set = seg_layer_touched.setdefault(lay, set())
            for cell in self._cells_for_bbox(b[0], b[1], b[2], b[3]):
                s_set.add(cell)

        for (vx, vy, _vsz, _vdr, _vpt) in vg:
            for cell in self._cells_for_bbox(vx, vy, vx, vy):
                via_touched.add(cell)

        # Gather potential neighbors before insertion:
        # 1. Segments vs same-layer segments & vs all vias
        for lay, cells in seg_layer_touched.items():
            lgrid = self.seg_cells.setdefault(lay, {})
            for cell in cells:
                lst = lgrid.get(cell)
                if lst:
                    potential.update(lst)
                vlst = self.via_cells.get(cell)
                if vlst:
                    potential.update(vlst)
                lgrid.setdefault(cell, []).append(node)

        # 2. Vias vs all vias & vs segments on all layers
        for cell in via_touched:
            vlst = self.via_cells.get(cell)
            if vlst:
                potential.update(vlst)
            for lgrid in self.seg_cells.values():
                slst = lgrid.get(cell)
                if slst:
                    potential.update(slst)
            self.via_cells.setdefault(cell, []).append(node)

        for other in potential:
            sj, cj = other
            if sj == si:
                continue
            if check_conflict_fn(si, ci, sj, cj):
                self.adj[node].add(other)
                self.adj.setdefault(other, set()).add(node)
                edge = (node, other) if node < other else (other, node)
                self.edges.add(edge)


# =============================================================================
# Step 10.2d: Dominance-Safe Candidate Pruning & Clique Compression
# =============================================================================


def dominance_prune_candidates(
    n_subnets: int,
    cand_pool: Sequence[Sequence[Tuple[List[TrackSeg], List[ViaItem], float]]],
    conflict_adj: Dict[Tuple[int, int], Set[Tuple[int, int]]],
    cand_spoke_blocks: Optional[Sequence[Sequence[FrozenSet[int]]]] = None,
) -> Tuple[List[List[int]], Dict[Tuple[int, int], int], int]:
    """Prune strictly dominated candidates per subnet without losing optimality.

    Candidate `b` of subnet `si` is pruned iff there exists `a != b` in `si` such that:
      - `int_cost(a) <= int_cost(b)`
      - `conflicts(a) <= conflicts(b)`
      - `spoke_blocks(a) <= spoke_blocks(b)`
      (tie-broken deterministically by `a < b` when all three are equal).

    Returns `(active_indices_per_subnet, dominator_map, total_pruned)`.
    """
    active_per_sub: List[List[int]] = []
    dominator_map: Dict[Tuple[int, int], int] = {}
    pruned_count = 0

    for si in range(n_subnets):
        cands = cand_pool[si]
        m = len(cands)
        if m <= 1:
            active_per_sub.append(list(range(m)))
            continue
        costs = [int(round(c[2] * 100)) for c in cands]
        confs = [conflict_adj.get((si, ci), set()) for ci in range(m)]
        spks = [
            (cand_spoke_blocks[si][ci] if isinstance(cand_spoke_blocks, list) else (cand_spoke_blocks.get((si, ci), frozenset()) if isinstance(cand_spoke_blocks, dict) and (si, ci) in cand_spoke_blocks else (cand_spoke_blocks.get(si, {}).get(ci, frozenset()) if isinstance(cand_spoke_blocks, dict) and isinstance(cand_spoke_blocks.get(si), dict) else (cand_spoke_blocks[si][ci] if isinstance(cand_spoke_blocks, dict) and si in cand_spoke_blocks else frozenset())))) if cand_spoke_blocks is not None else frozenset()
            for ci in range(m)
        ]

        # Sort by (cost, len(confs), len(spks), ci) so potential dominators appear first
        order = sorted(range(m), key=lambda ci: (costs[ci], len(confs[ci]), len(spks[ci]), ci))
        kept: List[int] = []
        for b in order:
            cb = costs[b]
            conf_b = confs[b]
            spk_b = spks[b]
            dom_by: Optional[int] = None
            for a in kept:
                if costs[a] > cb:
                    continue
                if len(confs[a]) > len(conf_b) or len(spks[a]) > len(spk_b):
                    continue
                if spks[a].issubset(spk_b) and confs[a].issubset(conf_b):
                    if (
                        costs[a] < cb
                        or len(confs[a]) < len(conf_b)
                        or len(spks[a]) < len(spk_b)
                        or a < b
                    ):
                        dom_by = a
                        break
            if dom_by is not None:
                dominator_map[(si, b)] = dom_by
                pruned_count += 1
            else:
                kept.append(b)
        kept.sort()
        active_per_sub.append(kept)

    return active_per_sub, dominator_map, pruned_count


def cover_conflicts_with_cliques(
    active_nodes: Set[Tuple[int, int]],
    conflict_adj: Dict[Tuple[int, int], Set[Tuple[int, int]]],
) -> List[List[Tuple[int, int]]]:
    """Greedy maximal clique cover over active conflict graph for CP-SAT AddAtMostOne.

    Guarantees:
      - Every conflict edge `(u, v)` between active nodes is covered by >=1 clique.
      - Every pair of vertices in an emitted clique is a genuine conflict edge.
    """
    # Filter adjacency to active nodes only
    sub_adj: Dict[Tuple[int, int], Set[Tuple[int, int]]] = {}
    uncovered: Set[Tuple[Tuple[int, int], Tuple[int, int]]] = set()
    for u in active_nodes:
        nbrs = conflict_adj.get(u)
        if not nbrs:
            continue
        anbrs = nbrs & active_nodes
        if anbrs:
            sub_adj[u] = anbrs
            for v in anbrs:
                if u < v:
                    uncovered.add((u, v))

    if not uncovered:
        return []

    cliques: List[List[Tuple[int, int]]] = []
    # Process edges sorted deterministically by sum of endpoint degrees descending
    sorted_edges = sorted(
        uncovered,
        key=lambda e: (-(len(sub_adj[e[0]]) + len(sub_adj[e[1]])), e[0], e[1]),
    )
    for u, v in sorted_edges:
        if (u, v) not in uncovered:
            continue
        clique = [u, v]
        common = sub_adj[u] & sub_adj[v]
        if common:
            # Greedily add highest-degree common neighbors that form a clique
            candidates = sorted(common, key=lambda w: (-len(sub_adj[w]), w))
            for w in candidates:
                wnbrs = sub_adj[w]
                if all(w in sub_adj[x] and x in wnbrs for x in clique):
                    clique.append(w)
        cliques.append(clique)
        # Mark all edges in this clique as covered
        for i in range(len(clique)):
            a = clique[i]
            for j in range(i + 1, len(clique)):
                b = clique[j]
                edge = (a, b) if a < b else (b, a)
                uncovered.discard(edge)

    return cliques


# =============================================================================
# Runtime-Patched P10 Router Core (wraps frozen real_board_eval.py)
# =============================================================================


_CACHED_P10_ROUTER: Optional[Callable[..., Tuple[List[TrackSeg], List[ViaItem], Dict[str, Any]]]] = None


def _patch_once(src: str, target: str, replacement: str, label: str) -> str:
    cnt = src.count(target)
    if cnt != 1:
        raise RuntimeError(f"P10 runtime patch anchor mismatch for {label} (count={cnt})")
    return src.replace(target, replacement, 1)


def _build_p10_router() -> Callable[..., Tuple[List[TrackSeg], List[ViaItem], Dict[str, Any]]]:
    """Build runtime-patched Phase 10 router from frozen `real_board_eval._route_board_circuit_mechanics`.

    Upstream `real_board_eval` module globals remain completely untouched.
    Every single-factor flag in `P10Config` is independently toggleable at call time.
    """
    global _CACHED_P10_ROUTER
    if _CACHED_P10_ROUTER is not None:
        return _CACHED_P10_ROUTER

    src = inspect.getsource(real_board_eval._route_board_circuit_mechanics)

    # 1. Inject `p10_config`, `wall_deadline`, and `hard_constraints` parameters
    src = _patch_once(
        src,
        "    enable_ripup_reroute: bool = False,\n) -> Tuple[List[TrackSeg], List[ViaItem], Dict[str, Any]]:\n",
        "    enable_ripup_reroute: bool = False,\n"
        "    p10_config: Any = None,\n"
        "    wall_deadline: Optional[float] = None,\n"
        "    hard_constraints: Optional[Dict[str, Any]] = None,\n"
        ") -> Tuple[List[TrackSeg], List[ViaItem], Dict[str, Any]]:\n",
        "signature",
    )

    # 1b. Resolve full BoardRuleContext (netclasses, DRU, mask/tenting, HARD constraints) & deadline helper
    src = _patch_once(
        src,
        "    rules = board.rules\n"
        "    clr = max(rules.min_clearance, rules.class_clearance)\n"
        "    tw = max(rules.min_track_width, rules.class_track_width)\n"
        "    via_d = max(rules.min_via_diameter, rules.class_via_diameter)\n"
        "    via_dr = max(rules.min_through_hole_diameter, rules.class_via_drill)\n"
        "    # Board-minimum via allowed by rules (for dense escapes where class default doesn't fit)\n"
        "    min_via_d = max(rules.min_via_diameter, rules.min_through_hole_diameter + 2.0 * rules.min_via_annular_width)\n"
        "    min_via_dr = rules.min_through_hole_diameter\n"
        "    edge_clr = rules.min_copper_edge_clearance\n",
        "    rules = board.rules\n"
        "    rule_ctx = get_board_rule_context(board, hard_constraints=hard_constraints)\n"
        "    clr = rule_ctx.base_clearance()\n"
        "    tw = rule_ctx.base_track_width()\n"
        "    via_d, via_dr = rule_ctx.base_via_size()\n"
        "    min_via_d, min_via_dr = rule_ctx.base_min_via_size()\n"
        "    edge_clr = rule_ctx.copper_edge_clearance\n"
        "    _deadline_exceeded = False\n"
        "\n"
        "    def _past_deadline() -> bool:\n"
        "        nonlocal _deadline_exceeded\n"
        "        if wall_deadline is not None and time.monotonic() >= wall_deadline:\n"
        "            _deadline_exceeded = True\n"
        "            return True\n"
        "        return False\n",
        "rule_ctx_init",
    )

    # 2. Initialize P10 config, timing accumulators, and thermal guard context after EPS/use_fast
    src = _patch_once(
        src,
        "    # Pre-buffer safety margin epsilon (0.006 mm) so we stay strictly above DRC floor\n"
        "    EPS = 0.006\n"
        "    use_fast = (accel_mode == \"fast\")\n",
        "    # Pre-buffer safety margin epsilon (0.006 mm) so we stay strictly above DRC floor\n"
        "    EPS = 0.006\n"
        "    use_fast = (accel_mode == \"fast\")\n"
        "    cfg = p10_config if p10_config is not None else P10Config()\n"
        "    pad_mask_ms = 0.0\n"
        "    astar_ms = 0.0\n"
        "    _cur_fb_iter = 0\n"
        "    thermal_guard_ms = 0.0\n"
        "    t_tg0 = time.perf_counter()\n"
        "    thermal_ctx = build_thermal_guard_context(board, min_resolved_spokes=getattr(rule_ctx, 'min_resolved_spokes', 2) if 'rule_ctx' in locals() and rule_ctx is not None else 2) if cfg.enable_thermal_guard else None\n"
        "    thermal_guard_ms += (time.perf_counter() - t_tg0) * 1000.0\n",
        "init_p10",
    )

    # 3 & 4. Full G3/G4 rule-aware seg_clear_of_fixed & via_clear_of_fixed (hole_clearance vs hole_to_hole,
    #        netclass/pad/DRU/HARD clearance, solder_mask_bridge, and hard thermal spokes)
    src = _patch_once(
        src,
        "    def seg_clear_of_fixed(\n"
        "        x0: float, y0: float, x1: float, y1: float, layer: str, net_name: str, width: float\n"
        "    ) -> bool:\n"
        "        half_w = 0.5 * width\n"
        "        if (\n"
        "            min(x0, x1) - half_w < board.x_min + edge_clr + EPS\n"
        "            or max(x0, x1) + half_w > board.x_max - edge_clr - EPS\n"
        "            or min(y0, y1) - half_w < board.y_min + edge_clr + EPS\n"
        "            or max(y0, y1) + half_w > board.y_max - edge_clr - EPS\n"
        "        ):\n"
        "            return False\n"
        "        ls = LineString([(x0, y0), (x1, y1)])\n"
        "        req = half_w + clr + EPS\n"
        "        req_hole_seg = half_w + rules.min_hole_clearance + EPS\n"
        "        if use_fast:\n"
        "            xmin_s, xmax_s = (x0, x1) if x0 < x1 else (x1, x0)\n"
        "            ymin_s, ymax_s = (y0, y1) if y0 < y1 else (y1, y0)\n"
        "            if ko_tree is not None:\n"
        "                m_ko = half_w + EPS\n"
        "                qbox = box(xmin_s - m_ko, ymin_s - m_ko, xmax_s + m_ko, ymax_s + m_ko)\n"
        "                for idx_k in ko_tree.query(qbox):\n"
        "                    ko = board.keepouts[int(idx_k)]\n"
        "                    if ko.tracks_blocked and layer in ko.layers and ls.distance(ko.geom) < m_ko:\n"
        "                        return False\n"
        "            if cg_tree is not None:\n"
        "                qbox = box(xmin_s - req, ymin_s - req, xmax_s + req, ymax_s + req)\n"
        "                for idx_c in cg_tree.query(qbox):\n"
        "                    cg_lyr, cg_poly = board.copper_graphics[int(idx_c)]\n"
        "                    if cg_lyr == layer and ls.distance(cg_poly) < req:\n"
        "                        return False\n"
        "            if pad_tree is not None:\n"
        "                m_pad = max(req, max_pad_drill_half + req_hole_seg)\n"
        "                qbox = box(xmin_s - m_pad, ymin_s - m_pad, xmax_s + m_pad, ymax_s + m_pad)\n"
        "                for idx_p in pad_tree.query(qbox):\n"
        "                    p = board.pads[int(idx_p)]\n"
        "                    if p.net_name and p.net_name == net_name:\n"
        "                        continue\n"
        "                    if p.drill > 0.0 and ls.distance(pad_drill_pts[int(idx_p)]) < 0.5 * p.drill + req_hole_seg:\n"
        "                        return False\n"
        "                    if layer in p.layers and p.pad_type != \"np_thru_hole\":\n"
        "                        req_p = max(req, half_w + p.solder_mask_margin + EPS)\n"
        "                        if ls.distance(p.geom) < req_p:\n"
        "                            return False\n"
        "            return True\n"
        "        for ko in board.keepouts:\n"
        "            if ko.tracks_blocked and layer in ko.layers:\n"
        "                if ls.distance(ko.geom) < half_w + EPS:\n"
        "                    return False\n"
        "        for cg_lyr, cg_poly in board.copper_graphics:\n"
        "            if cg_lyr == layer:\n"
        "                if ls.distance(cg_poly) < half_w + clr + EPS:\n"
        "                    return False\n"
        "        for p in board.pads:\n"
        "            if p.net_name and p.net_name == net_name:\n"
        "                continue\n"
        "            if p.drill > 0.0:\n"
        "                if ls.distance(Point(p.x, p.y)) < 0.5 * p.drill + req_hole_seg:\n"
        "                    return False\n"
        "            if layer in p.layers and p.pad_type != \"np_thru_hole\":\n"
        "                req_p = max(req, half_w + p.solder_mask_margin + EPS)\n"
        "                if ls.distance(p.geom) < req_p:\n"
        "                    return False\n"
        "        return True\n"
        "\n"
        "    def via_clear_of_fixed(x: float, y: float, net_name: str, vd: float, vdr: float) -> bool:\n"
        "        half_v = 0.5 * vd\n"
        "        if (\n"
        "            x - half_v < board.x_min + edge_clr + EPS\n"
        "            or x + half_v > board.x_max - edge_clr - EPS\n"
        "            or y - half_v < board.y_min + edge_clr + EPS\n"
        "            or y + half_v > board.y_max - edge_clr - EPS\n"
        "        ):\n"
        "            return False\n"
        "        pt = Point(x, y)\n"
        "        req_cg_via = max(half_v + clr + EPS, 0.5 * vdr + rules.min_hole_clearance + EPS)\n"
        "        req_cu = half_v + clr + EPS\n"
        "        req_hole = 0.5 * vdr + rules.min_hole_clearance + EPS\n"
        "        req = max(req_cu, req_hole)\n"
        "        if use_fast:\n"
        "            if ko_tree is not None:\n"
        "                m_ko = half_v + EPS\n"
        "                qbox = box(x - m_ko, y - m_ko, x + m_ko, y + m_ko)\n"
        "                for idx_k in ko_tree.query(qbox):\n"
        "                    ko = board.keepouts[int(idx_k)]\n"
        "                    if ko.vias_blocked and pt.distance(ko.geom) < m_ko:\n"
        "                        return False\n"
        "            if cg_tree is not None:\n"
        "                qbox = box(x - req_cg_via, y - req_cg_via, x + req_cg_via, y + req_cg_via)\n"
        "                for idx_c in cg_tree.query(qbox):\n"
        "                    if pt.distance(board.copper_graphics[int(idx_c)][1]) < req_cg_via:\n"
        "                        return False\n"
        "            if pad_tree is not None:\n"
        "                m_pad = max(req, 0.5 * vd + max_pad_drill_half + max(rules.min_hole_to_hole, rules.min_hole_clearance) + EPS)\n"
        "                qbox = box(x - m_pad, y - m_pad, x + m_pad, y + m_pad)\n"
        "                for idx_p in pad_tree.query(qbox):\n"
        "                    p = board.pads[int(idx_p)]\n"
        "                    if p.net_name and p.net_name == net_name:\n"
        "                        if p.drill > 0.0:\n"
        "                            d_hh = 0.5 * vdr + 0.5 * p.drill + rules.min_hole_to_hole + EPS\n"
        "                            if math.hypot(x - p.x, y - p.y) < d_hh:\n"
        "                                return False\n"
        "                        continue\n"
        "                    if p.drill > 0.0:\n"
        "                        d_hh = 0.5 * vdr + 0.5 * p.drill + rules.min_hole_to_hole + EPS\n"
        "                        d_hc = 0.5 * vd + 0.5 * p.drill + rules.min_hole_clearance + EPS\n"
        "                        if math.hypot(x - p.x, y - p.y) < max(d_hh, d_hc):\n"
        "                            return False\n"
        "                    if p.pad_type != \"np_thru_hole\":\n"
        "                        req_vp = max(req, half_v + p.solder_mask_margin + EPS)\n"
        "                        if pt.distance(p.geom) < req_vp:\n"
        "                            return False\n"
        "            return True\n"
        "        for ko in board.keepouts:\n"
        "            if ko.vias_blocked:\n"
        "                if pt.distance(ko.geom) < half_v + EPS:\n"
        "                    return False\n"
        "        for _cg_lyr, cg_poly in board.copper_graphics:\n"
        "            if pt.distance(cg_poly) < req_cg_via:\n"
        "                return False\n"
        "        for p in board.pads:\n"
        "            if p.net_name and p.net_name == net_name:\n"
        "                if p.drill > 0.0:\n"
        "                    d_hh = 0.5 * vdr + 0.5 * p.drill + rules.min_hole_to_hole + EPS\n"
        "                    if math.hypot(x - p.x, y - p.y) < d_hh:\n"
        "                        return False\n"
        "                continue\n"
        "            if p.drill > 0.0:\n"
        "                d_hh = 0.5 * vdr + 0.5 * p.drill + rules.min_hole_to_hole + EPS\n"
        "                d_hc = 0.5 * vd + 0.5 * p.drill + rules.min_hole_clearance + EPS\n"
        "                if math.hypot(x - p.x, y - p.y) < max(d_hh, d_hc):\n"
        "                    return False\n"
        "            if p.pad_type != \"np_thru_hole\":\n"
        "                req_vp = max(req, half_v + p.solder_mask_margin + EPS)\n"
        "                if pt.distance(p.geom) < req_vp:\n"
        "                    return False\n"
        "        return True\n",
        "    _max_clr_board = rule_ctx.max_clearance()\n"
        "    _max_mask_pad = max((rule_ctx.pad_mask_margin(i) for i in range(len(board.pads))), default=0.0)\n"
        "\n"
        "    def seg_clear_of_fixed(\n"
        "        x0: float, y0: float, x1: float, y1: float, layer: str, net_name: str, width: float\n"
        "    ) -> bool:\n"
        "        half_w = 0.5 * width\n"
        "        if (\n"
        "            min(x0, x1) - half_w < board.x_min + edge_clr + EPS\n"
        "            or max(x0, x1) + half_w > board.x_max - edge_clr - EPS\n"
        "            or min(y0, y1) - half_w < board.y_min + edge_clr + EPS\n"
        "            or max(y0, y1) + half_w > board.y_max - edge_clr - EPS\n"
        "        ):\n"
        "            return False\n"
        "        ls = LineString([(x0, y0), (x1, y1)])\n"
        "        req_cg = half_w + rule_ctx.net_clearance(net_name, layer=layer) + EPS\n"
        "        req_hole_seg = half_w + rule_ctx.hole_clearance + EPS\n"
        "        if use_fast:\n"
        "            xmin_s, xmax_s = (x0, x1) if x0 < x1 else (x1, x0)\n"
        "            ymin_s, ymax_s = (y0, y1) if y0 < y1 else (y1, y0)\n"
        "            if ko_tree is not None:\n"
        "                m_ko = half_w + EPS\n"
        "                qbox = box(xmin_s - m_ko, ymin_s - m_ko, xmax_s + m_ko, ymax_s + m_ko)\n"
        "                for idx_k in ko_tree.query(qbox):\n"
        "                    ko = board.keepouts[int(idx_k)]\n"
        "                    if ko.tracks_blocked and layer in ko.layers and ls.distance(ko.geom) < m_ko:\n"
        "                        return False\n"
        "            if cg_tree is not None:\n"
        "                qbox = box(xmin_s - req_cg, ymin_s - req_cg, xmax_s + req_cg, ymax_s + req_cg)\n"
        "                for idx_c in cg_tree.query(qbox):\n"
        "                    cg_lyr, cg_poly = board.copper_graphics[int(idx_c)]\n"
        "                    if cg_lyr == layer and ls.distance(cg_poly) < req_cg:\n"
        "                        return False\n"
        "            if pad_tree is not None:\n"
        "                m_pad = max(half_w + _max_clr_board + EPS, half_w + _max_mask_pad + EPS, max_pad_drill_half + req_hole_seg)\n"
        "                qbox = box(xmin_s - m_pad, ymin_s - m_pad, xmax_s + m_pad, ymax_s + m_pad)\n"
        "                for idx_p_raw in pad_tree.query(qbox):\n"
        "                    idx_p = int(idx_p_raw)\n"
        "                    p = board.pads[idx_p]\n"
        "                    if p.net_name and p.net_name == net_name:\n"
        "                        continue\n"
        "                    if p.drill > 0.0 and ls.distance(pad_drill_pts[idx_p]) < 0.5 * p.drill + req_hole_seg:\n"
        "                        return False\n"
        "                    if layer in p.layers and p.pad_type != \"np_thru_hole\":\n"
        "                        p_clr = rule_ctx.pair_clearance(net_name, p.net_name, pad_idx=idx_p, layer=layer)\n"
        "                        req_p = max(half_w + p_clr + EPS, half_w + p.solder_mask_margin + EPS)\n"
        "                        if ls.distance(p.geom) < req_p:\n"
        "                            return False\n"
        "            if thermal_ctx is not None:\n"
        "                h_spks = thermal_ctx.hard_spokes_by_layer.get(layer)\n"
        "                if h_spks:\n"
        "                    for sp in h_spks:\n"
        "                        if sp.net_name == net_name:\n"
        "                            continue\n"
        "                        req_sp = half_w + max(sp.spoke_clr, rule_ctx.pair_clearance(net_name, sp.net_name, layer=layer)) + EPS\n"
        "                        sb = sp.bounds\n"
        "                        if xmax_s + req_sp < sb[0] or sb[2] + req_sp < xmin_s or ymax_s + req_sp < sb[1] or sb[3] + req_sp < ymin_s:\n"
        "                            continue\n"
        "                        if ls.distance(sp.geom) < req_sp:\n"
        "                            return False\n"
        "            return True\n"
        "        for ko in board.keepouts:\n"
        "            if ko.tracks_blocked and layer in ko.layers:\n"
        "                if ls.distance(ko.geom) < half_w + EPS:\n"
        "                    return False\n"
        "        for cg_lyr, cg_poly in board.copper_graphics:\n"
        "            if cg_lyr == layer:\n"
        "                if ls.distance(cg_poly) < req_cg:\n"
        "                    return False\n"
        "        for idx_p, p in enumerate(board.pads):\n"
        "            if p.net_name and p.net_name == net_name:\n"
        "                continue\n"
        "            if p.drill > 0.0:\n"
        "                if ls.distance(Point(p.x, p.y)) < 0.5 * p.drill + req_hole_seg:\n"
        "                    return False\n"
        "            if layer in p.layers and p.pad_type != \"np_thru_hole\":\n"
        "                p_clr = rule_ctx.pair_clearance(net_name, p.net_name, pad_idx=idx_p, layer=layer)\n"
        "                req_p = max(half_w + p_clr + EPS, half_w + p.solder_mask_margin + EPS)\n"
        "                if ls.distance(p.geom) < req_p:\n"
        "                    return False\n"
        "        if thermal_ctx is not None:\n"
        "            for sp in thermal_ctx.hard_spokes_by_layer.get(layer, ()):\n"
        "                if sp.net_name != net_name and ls.distance(sp.geom) < half_w + max(sp.spoke_clr, rule_ctx.pair_clearance(net_name, sp.net_name, layer=layer)) + EPS:\n"
        "                    return False\n"
        "        return True\n"
        "\n"
        "    def via_clear_of_fixed(x: float, y: float, net_name: str, vd: float, vdr: float) -> bool:\n"
        "        half_v = 0.5 * vd\n"
        "        if (\n"
        "            x - half_v < board.x_min + edge_clr + EPS\n"
        "            or x + half_v > board.x_max - edge_clr - EPS\n"
        "            or y - half_v < board.y_min + edge_clr + EPS\n"
        "            or y + half_v > board.y_max - edge_clr - EPS\n"
        "        ):\n"
        "            return False\n"
        "        pt = Point(x, y)\n"
        "        req_cg_via = max(half_v + rule_ctx.net_clearance(net_name) + EPS, 0.5 * vdr + rule_ctx.hole_clearance + EPS)\n"
        "        if use_fast:\n"
        "            if ko_tree is not None:\n"
        "                m_ko = half_v + EPS\n"
        "                qbox = box(x - m_ko, y - m_ko, x + m_ko, y + m_ko)\n"
        "                for idx_k in ko_tree.query(qbox):\n"
        "                    ko = board.keepouts[int(idx_k)]\n"
        "                    if ko.vias_blocked and pt.distance(ko.geom) < m_ko:\n"
        "                        return False\n"
        "            if cg_tree is not None:\n"
        "                qbox = box(x - req_cg_via, y - req_cg_via, x + req_cg_via, y + req_cg_via)\n"
        "                for idx_c in cg_tree.query(qbox):\n"
        "                    if pt.distance(board.copper_graphics[int(idx_c)][1]) < req_cg_via:\n"
        "                        return False\n"
        "            if pad_tree is not None:\n"
        "                m_mask = half_v + max(0.0, rule_ctx.pad_to_mask_clearance) + max(0.0, _max_mask_pad) + max(0.0, rule_ctx.solder_mask_min_width) + EPS\n"
        "                m_pad = max(\n"
        "                    half_v + _max_clr_board + EPS,\n"
        "                    0.5 * vdr + rule_ctx.hole_clearance + EPS,\n"
        "                    m_mask,\n"
        "                    0.5 * vd + max_pad_drill_half + max(rule_ctx.hole_to_hole, rule_ctx.hole_clearance) + EPS,\n"
        "                )\n"
        "                qbox = box(x - m_pad, y - m_pad, x + m_pad, y + m_pad)\n"
        "                for idx_p_raw in pad_tree.query(qbox):\n"
        "                    idx_p = int(idx_p_raw)\n"
        "                    p = board.pads[idx_p]\n"
        "                    req_drill, req_cu = via_pad_required_distances(net_name, vd, vdr, p, idx_p, rule_ctx, eps=EPS)\n"
        "                    if req_drill > 0.0 and math.hypot(x - p.x, y - p.y) < req_drill:\n"
        "                        return False\n"
        "                    if req_cu > 0.0 and pt.distance(p.geom) < req_cu:\n"
        "                        return False\n"
        "            if thermal_ctx is not None and thermal_ctx.hard_spokes:\n"
        "                for sp in thermal_ctx.hard_spokes:\n"
        "                    if sp.net_name == net_name:\n"
        "                        continue\n"
        "                    req_spv = max(half_v + max(sp.spoke_clr, rule_ctx.pair_clearance(net_name, sp.net_name)) + EPS, 0.5 * vdr + rule_ctx.hole_clearance + EPS)\n"
        "                    sb = sp.bounds\n"
        "                    if x + req_spv < sb[0] or x - req_spv > sb[2] or y + req_spv < sb[1] or y - req_spv > sb[3]:\n"
        "                        continue\n"
        "                    if pt.distance(sp.geom) < req_spv:\n"
        "                        return False\n"
        "            return True\n"
        "        for ko in board.keepouts:\n"
        "            if ko.vias_blocked:\n"
        "                if pt.distance(ko.geom) < half_v + EPS:\n"
        "                    return False\n"
        "        for _cg_lyr, cg_poly in board.copper_graphics:\n"
        "            if pt.distance(cg_poly) < req_cg_via:\n"
        "                return False\n"
        "        for idx_p, p in enumerate(board.pads):\n"
        "            req_drill, req_cu = via_pad_required_distances(net_name, vd, vdr, p, idx_p, rule_ctx, eps=EPS)\n"
        "            if req_drill > 0.0 and math.hypot(x - p.x, y - p.y) < req_drill:\n"
        "                return False\n"
        "            if req_cu > 0.0 and pt.distance(p.geom) < req_cu:\n"
        "                return False\n"
        "        if thermal_ctx is not None and thermal_ctx.hard_spokes:\n"
        "            for sp in thermal_ctx.hard_spokes:\n"
        "                if sp.net_name != net_name:\n"
        "                    req_spv = max(half_v + max(sp.spoke_clr, rule_ctx.pair_clearance(net_name, sp.net_name)) + EPS, 0.5 * vdr + rule_ctx.hole_clearance + EPS)\n"
        "                    if pt.distance(sp.geom) < req_spv:\n"
        "                        return False\n"
        "        return True\n",
        "fixed_clearance_g3_g4",
    )

    # 5. Cached LineStrings & AABB filtering for seg_clear_of_placed / via_clear_of_placed (G3 hole_clearance + G4)
    src = _patch_once(
        src,
        "    placed_segs: List[TrackSeg] = []\n"
        "    placed_vias: List[ViaItem] = []\n"
        "\n"
        "    def seg_clear_of_placed(x0: float, y0: float, x1: float, y1: float, layer: str, net_name: str, width: float) -> bool:\n"
        "        ls = LineString([(x0, y0), (x1, y1)])\n"
        "        half_w = 0.5 * width\n"
        "        for s in placed_segs:\n"
        "            if s.net_name == net_name or s.layer != layer:\n"
        "                continue\n"
        "            if ls.distance(LineString([(s.x0, s.y0), (s.x1, s.y1)])) < half_w + 0.5 * s.width + clr + EPS:\n"
        "                return False\n"
        "        for v in placed_vias:\n"
        "            if v.net_name == net_name:\n"
        "                continue\n"
        "            d_sv = max(half_w + 0.5 * v.size + clr + EPS, half_w + 0.5 * v.drill + rules.min_hole_clearance + EPS)\n"
        "            if ls.distance(Point(v.x, v.y)) < d_sv:\n"
        "                return False\n"
        "        return True\n"
        "\n"
        "    def via_clear_of_placed(x: float, y: float, net_name: str, vd: float, vdr: float) -> bool:\n"
        "        pt = Point(x, y)\n"
        "        half_v = 0.5 * vd\n"
        "        for s in placed_segs:\n"
        "            if s.net_name == net_name:\n"
        "                continue\n"
        "            d_vs = max(half_v + 0.5 * s.width + clr + EPS, 0.5 * vdr + 0.5 * s.width + rules.min_hole_clearance + EPS)\n"
        "            if pt.distance(LineString([(s.x0, s.y0), (s.x1, s.y1)])) < d_vs:\n"
        "                return False\n"
        "        for v in placed_vias:\n"
        "            d_hh = 0.5 * vdr + 0.5 * v.drill + rules.min_hole_to_hole + EPS\n"
        "            dist_v = math.hypot(x - v.x, y - v.y)\n"
        "            if v.net_name == net_name:\n"
        "                if dist_v < d_hh:\n"
        "                    return False\n"
        "                continue\n"
        "            d_cu = half_v + 0.5 * v.size + clr + EPS\n"
        "            if dist_v < max(d_cu, d_hh):\n"
        "                return False\n"
        "        return True\n",
        "    placed_segs: List[TrackSeg] = []\n"
        "    placed_vias: List[ViaItem] = []\n"
        "    _placed_seg_ls_cache: Dict[int, Tuple[LineString, Tuple[float, float, float, float]]] = {}\n"
        "    _placed_via_pt_cache: Dict[int, Point] = {}\n"
        "\n"
        "    def _get_seg_geom(s: TrackSeg) -> Tuple[LineString, Tuple[float, float, float, float]]:\n"
        "        sid = id(s)\n"
        "        entry = _placed_seg_ls_cache.get(sid)\n"
        "        if entry is None:\n"
        "            ls_s = LineString([(s.x0, s.y0), (s.x1, s.y1)])\n"
        "            entry = (ls_s, ls_s.bounds)\n"
        "            _placed_seg_ls_cache[sid] = entry\n"
        "        return entry\n"
        "\n"
        "    def _get_via_pt(v: ViaItem) -> Point:\n"
        "        vid = id(v)\n"
        "        pt_v = _placed_via_pt_cache.get(vid)\n"
        "        if pt_v is None:\n"
        "            pt_v = Point(v.x, v.y)\n"
        "            _placed_via_pt_cache[vid] = pt_v\n"
        "        return pt_v\n"
        "\n"
        "    def seg_clear_of_placed(x0: float, y0: float, x1: float, y1: float, layer: str, net_name: str, width: float) -> bool:\n"
        "        if not placed_segs and not placed_vias:\n"
        "            return True\n"
        "        ls = LineString([(x0, y0), (x1, y1)])\n"
        "        half_w = 0.5 * width\n"
        "        if cfg.enable_spatial_index:\n"
        "            xmin_s, xmax_s = (x0, x1) if x0 < x1 else (x1, x0)\n"
        "            ymin_s, ymax_s = (y0, y1) if y0 < y1 else (y1, y0)\n"
        "            for s in placed_segs:\n"
        "                if s.net_name == net_name or s.layer != layer:\n"
        "                    continue\n"
        "                req_s = half_w + 0.5 * s.width + rule_ctx.pair_clearance(net_name, s.net_name, layer=layer) + EPS\n"
        "                ls_s, sb = _get_seg_geom(s)\n"
        "                if xmax_s + req_s < sb[0] or sb[2] + req_s < xmin_s or ymax_s + req_s < sb[1] or sb[3] + req_s < ymin_s:\n"
        "                    continue\n"
        "                if ls.distance(ls_s) < req_s:\n"
        "                    return False\n"
        "            for v in placed_vias:\n"
        "                if v.net_name == net_name:\n"
        "                    continue\n"
        "                d_sv = via_track_required_distance(v.net_name, v.size, v.drill, net_name, width, layer, rule_ctx, eps=EPS)\n"
        "                if v.x + d_sv < xmin_s or v.x - d_sv > xmax_s or v.y + d_sv < ymin_s or v.y - d_sv > ymax_s:\n"
        "                    continue\n"
        "                if ls.distance(_get_via_pt(v)) < d_sv:\n"
        "                    return False\n"
        "            return True\n"
        "        for s in placed_segs:\n"
        "            if s.net_name == net_name or s.layer != layer:\n"
        "                continue\n"
        "            req_s = half_w + 0.5 * s.width + rule_ctx.pair_clearance(net_name, s.net_name, layer=layer) + EPS\n"
        "            if ls.distance(LineString([(s.x0, s.y0), (s.x1, s.y1)])) < req_s:\n"
        "                return False\n"
        "        for v in placed_vias:\n"
        "            if v.net_name == net_name:\n"
        "                continue\n"
        "            d_sv = via_track_required_distance(v.net_name, v.size, v.drill, net_name, width, layer, rule_ctx, eps=EPS)\n"
        "            if ls.distance(Point(v.x, v.y)) < d_sv:\n"
        "                return False\n"
        "        return True\n"
        "\n"
        "    def via_clear_of_placed(x: float, y: float, net_name: str, vd: float, vdr: float) -> bool:\n"
        "        if not placed_segs and not placed_vias:\n"
        "            return True\n"
        "        pt = Point(x, y)\n"
        "        if cfg.enable_spatial_index:\n"
        "            for s in placed_segs:\n"
        "                if s.net_name == net_name:\n"
        "                    continue\n"
        "                d_vs = via_track_required_distance(net_name, vd, vdr, s.net_name, s.width, s.layer, rule_ctx, eps=EPS)\n"
        "                ls_s, sb = _get_seg_geom(s)\n"
        "                if x + d_vs < sb[0] or x - d_vs > sb[2] or y + d_vs < sb[1] or y - d_vs > sb[3]:\n"
        "                    continue\n"
        "                if pt.distance(ls_s) < d_vs:\n"
        "                    return False\n"
        "        else:\n"
        "            for s in placed_segs:\n"
        "                if s.net_name == net_name:\n"
        "                    continue\n"
        "                d_vs = via_track_required_distance(net_name, vd, vdr, s.net_name, s.width, s.layer, rule_ctx, eps=EPS)\n"
        "                if pt.distance(LineString([(s.x0, s.y0), (s.x1, s.y1)])) < d_vs:\n"
        "                    return False\n"
        "        for v in placed_vias:\n"
        "            dist_v = math.hypot(x - v.x, y - v.y)\n"
        "            req_vv = via_via_required_distance(net_name, vd, vdr, v.net_name, v.size, v.drill, rule_ctx, eps=EPS)\n"
        "            if v.net_name == net_name:\n"
        "                if dist_v < req_vv:\n"
        "                    return False\n"
        "                continue\n"
        "            if dist_v < req_vv:\n"
        "                return False\n"
        "        return True\n",
        "placed_geom_cache",
    )

    # 6. Preallocate PadRasterCache (10.2a), plane-fanout raster cache, and A* no-alloc buffers (10.2c)
    src = _patch_once(
        src,
        "    net_pad_mask_cache: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}\n",
        "    net_pad_mask_cache: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}\n"
        "    _req_t_global = half_t + clr + EPS\n"
        "    _req_v_global = max(half_vmin + clr + EPS, 0.5 * min_via_dr + rule_ctx.hole_clearance + EPS)\n"
        "    _can_use_uniform_pad_cache = (\n"
        "        use_fast\n"
        "        and cfg.enable_pad_raster_cache\n"
        "        and (not rule_ctx.has_per_net_overrides())\n"
        "        and rule_ctx.tenting_front\n"
        "        and rule_ctx.tenting_back\n"
        "        and not any(pe.explicit_clearance is not None for pe in rule_ctx.pad_extras.values())\n"
        "        and abs(rule_ctx.hole_clearance - rules.min_hole_clearance) < 1e-9\n"
        "        and abs(rule_ctx.hole_to_hole - rules.min_hole_to_hole) < 1e-9\n"
        "    )\n"
        "    _t_pmc0 = time.perf_counter()\n"
        "    pad_raster_cache = (\n"
        "        PadRasterCache(\n"
        "            board, route_layers, xs_grid, ys_grid, pitch,\n"
        "            half_t, half_vmin, min_via_dr, _req_t_global, _req_v_global, eps=EPS,\n"
        "        )\n"
        "        if _can_use_uniform_pad_cache\n"
        "        else None\n"
        "    )\n"
        "    pad_mask_ms += (time.perf_counter() - _t_pmc0) * 1000.0\n"
        "    _plane_fanout_sig: Tuple[int, int] = (-1, -1)\n"
        "    _plane_fanout_tr_ok: Optional[np.ndarray] = None\n"
        "    _plane_fanout_vi_ok: Optional[np.ndarray] = None\n"
        "    _net_bytes_cache: Dict[Tuple[str, int, int], Tuple[bytes, bytes]] = {}\n"
        "    _plane_sz = nx * ny\n"
        "    _total_nodes = n_lay * _plane_sz\n"
        "    if use_fast and cfg.enable_astar_noalloc:\n"
        "        _astar_g_buf = [0.0] * _total_nodes\n"
        "        _astar_par_buf = [-1] * _total_nodes\n"
        "        _astar_stamp_buf = [0] * _total_nodes\n"
        "        _astar_gen = 0\n"
        "        _dyn_pen_buf = [0.0] * _total_nodes\n"
        "        _dyn_stamp_buf = [0] * _total_nodes\n"
        "        _dyn_gen = 0\n"
        "        _hist_flat = [0.0] * _total_nodes\n"
        "        _hist_nonzero = False\n"
        "        _gr_idx_cache: Dict[int, List[int]] = {}\n"
        "        _gc_idx_cache: Dict[int, List[int]] = {}\n"
        "        _gmap_rows_cache: Dict[int, List[List[float]]] = {}\n"
        "    else:\n"
        "        _astar_g_buf = []\n"
        "        _astar_par_buf = []\n"
        "        _astar_stamp_buf = []\n"
        "        _astar_gen = 0\n"
        "        _dyn_pen_buf = []\n"
        "        _dyn_stamp_buf = []\n"
        "        _dyn_gen = 0\n"
        "        _hist_flat = []\n"
        "        _hist_nonzero = False\n"
        "        _gr_idx_cache = {}\n"
        "        _gc_idx_cache = {}\n"
        "        _gmap_rows_cache = {}\n"
        "    _cur_bpen_sparse: Optional[Dict[int, float]] = None\n"
        "    _cur_use_zero_hist: bool = False\n"
        "    _in_cleanup_phase: bool = False\n",
        "init_raster_and_astar_bufs",
    )

    # 7. Patch per-net pad rasterization inside extract_candidates_for_subnet (per-net width/clearance/mask + hard spokes)
    src = _patch_once(
        src,
        "        req_t = half_t + clr + EPS\n"
        "        req_v = max(half_vmin + clr + EPS, 0.5 * min_via_dr + rules.min_hole_clearance + EPS)\n",
        "        tw_net = rule_ctx.net_track_width(nname)\n"
        "        half_t_net = 0.5 * tw_net\n"
        "        via_d_net, via_dr_net = rule_ctx.net_via_size(nname)\n"
        "        min_via_d_net, min_via_dr_net = rule_ctx.net_min_via_size(nname)\n"
        "        half_vmin_net = 0.5 * min_via_d_net\n"
        "        clr_net = rule_ctx.net_clearance(nname)\n"
        "        req_t = half_t_net + clr_net + EPS\n"
        "        req_v = max(half_vmin_net + clr_net + EPS, 0.5 * min_via_dr_net + rule_ctx.hole_clearance + EPS)\n",
        "per_net_rule_vars",
    )

    src = _patch_once(
        src,
        "        if use_fast:\n"
        "            if nname not in net_pad_mask_cache:\n"
        "                base_tr = static_track_ok.copy()\n"
        "                base_vi = static_via_ok.copy()\n"
        "                for p in board.pads:\n"
        "                    if p.net_name and p.net_name == nname:\n"
        "                        if p.drill > 0.0:\n"
        "                            d_hh = 0.5 * min_via_dr + 0.5 * p.drill + rules.min_hole_to_hole + EPS\n"
        "                            _block_geom_vec(base_tr, base_vi, Point(p.x, p.y), [], 0.0, d_hh)\n"
        "                        continue\n"
        "                    if p.drill > 0.0:\n"
        "                        d_ht = 0.5 * p.drill + half_t + rules.min_hole_clearance + EPS\n"
        "                        d_hv = max(0.5 * min_via_dr + 0.5 * p.drill + rules.min_hole_to_hole + EPS,\n"
        "                                   0.5 * p.drill + half_vmin + rules.min_hole_clearance + EPS)\n"
        "                        _block_geom_vec(base_tr, base_vi, Point(p.x, p.y), route_layers, d_ht, d_hv)\n"
        "                    if p.pad_type != \"np_thru_hole\":\n"
        "                        req_tp = max(req_t, half_t + p.solder_mask_margin + EPS)\n"
        "                        req_vp = max(req_v, half_vmin + p.solder_mask_margin + EPS)\n"
        "                        _block_geom_vec(base_tr, base_vi, p.geom, p.layers, req_tp, req_vp)\n"
        "                net_pad_mask_cache[nname] = (base_tr, base_vi)\n"
        "            tr_ok = net_pad_mask_cache[nname][0].copy()\n"
        "            vi_ok = net_pad_mask_cache[nname][1].copy()\n",
        "        nonlocal pad_mask_ms, astar_ms, _plane_fanout_sig, _plane_fanout_tr_ok, _plane_fanout_vi_ok\n"
        "        nonlocal _astar_gen, _dyn_gen\n"
        "        _t_pm0 = time.perf_counter()\n"
        "        if use_fast:\n"
        "            if nname not in net_pad_mask_cache:\n"
        "                if pad_raster_cache is not None:\n"
        "                    base_tr, base_vi = pad_raster_cache.get_net_masks(nname, static_track_ok, static_via_ok)\n"
        "                else:\n"
        "                    base_tr = static_track_ok.copy()\n"
        "                    base_vi = static_via_ok.copy()\n"
        "                    if half_t_net > half_t + 1e-6:\n"
        "                        x_ok_tn = (xs_grid - half_t_net >= board.x_min + edge_clr + EPS) & (xs_grid + half_t_net <= board.x_max - edge_clr - EPS)\n"
        "                        y_ok_tn = (ys_grid - half_t_net >= board.y_min + edge_clr + EPS) & (ys_grid + half_t_net <= board.y_max - edge_clr - EPS)\n"
        "                        base_tr &= (y_ok_tn[:, None] & x_ok_tn[None, :])[None, :, :]\n"
        "                    if half_vmin_net > half_vmin + 1e-6:\n"
        "                        x_ok_vn = (xs_grid - half_vmin_net >= board.x_min + edge_clr + EPS) & (xs_grid + half_vmin_net <= board.x_max - edge_clr - EPS)\n"
        "                        y_ok_vn = (ys_grid - half_vmin_net >= board.y_min + edge_clr + EPS) & (ys_grid + half_vmin_net <= board.y_max - edge_clr - EPS)\n"
        "                        base_vi &= (y_ok_vn[:, None] & x_ok_vn[None, :])\n"
        "                    for idx_p, p in enumerate(board.pads):\n"
        "                        req_drill, req_cu = via_pad_required_distances(nname, min_via_d_net, min_via_dr_net, p, idx_p, rule_ctx, eps=EPS)\n"
        "                        if p.net_name and p.net_name == nname:\n"
        "                            if req_drill > 0.0:\n"
        "                                _block_geom_vec(base_tr, base_vi, Point(p.x, p.y), [], 0.0, req_drill)\n"
        "                            continue\n"
        "                        if p.drill > 0.0:\n"
        "                            d_ht = 0.5 * p.drill + half_t_net + rule_ctx.hole_clearance + EPS\n"
        "                            _block_geom_vec(base_tr, base_vi, Point(p.x, p.y), route_layers, d_ht, req_drill)\n"
        "                        if p.pad_type != \"np_thru_hole\":\n"
        "                            p_clr = rule_ctx.pair_clearance(nname, p.net_name, pad_idx=idx_p)\n"
        "                            req_tp = max(half_t_net + p_clr + EPS, half_t_net + p.solder_mask_margin + EPS)\n"
        "                            _block_geom_vec(base_tr, base_vi, p.geom, p.layers, req_tp, req_cu)\n"
        "                if thermal_ctx is not None and thermal_ctx.hard_spokes:\n"
        "                    for sp in thermal_ctx.hard_spokes:\n"
        "                        if sp.net_name == nname:\n"
        "                            continue\n"
        "                        sp_clr = max(sp.spoke_clr, rule_ctx.pair_clearance(nname, sp.net_name, layer=sp.layer))\n"
        "                        _block_geom_vec(\n"
        "                            base_tr, base_vi, sp.geom, [sp.layer],\n"
        "                            half_t_net + sp_clr + EPS,\n"
        "                            max(half_vmin_net + sp_clr + EPS, 0.5 * min_via_dr_net + rule_ctx.hole_clearance + EPS),\n"
        "                        )\n"
        "                net_pad_mask_cache[nname] = (base_tr, base_vi)\n"
        "            tr_ok = net_pad_mask_cache[nname][0].copy()\n"
        "            vi_ok = net_pad_mask_cache[nname][1].copy()\n",
        "pad_raster_cache_lookup",
    )

    # 8. Cache plane-fanout rasterization (Step 10.2a) with separated hole_clearance & per-net rules
    src = _patch_once(
        src,
        "        for s in placed_segs:\n"
        "            if s.net_name == nname:\n"
        "                continue\n"
        "            ls = LineString([(s.x0, s.y0), (s.x1, s.y1)])\n"
        "            block_geom_on_grid(ls, [s.layer], half_t + 0.5 * s.width + clr + EPS, half_vmin + 0.5 * s.width + clr + EPS)\n"
        "        for v in placed_vias:\n"
        "            if v.net_name == nname:\n"
        "                continue\n"
        "            pt = Point(v.x, v.y)\n"
        "            d_vt = max(half_t + 0.5 * v.size + clr + EPS, half_t + 0.5 * v.drill + rules.min_hole_clearance + EPS)\n"
        "            d_vv = max(half_vmin + 0.5 * v.size + clr + EPS, 0.5 * min_via_dr + 0.5 * v.drill + rules.min_hole_to_hole + EPS)\n"
        "            block_geom_on_grid(pt, route_layers, d_vt, d_vv)\n",
        "        if _can_use_uniform_pad_cache and not _in_cleanup_phase and (placed_segs or placed_vias):\n"
        "            cur_sig = (len(placed_segs), len(placed_vias))\n"
        "            if cur_sig != _plane_fanout_sig:\n"
        "                pf_tr = np.ones((n_lay, ny, nx), dtype=bool)\n"
        "                pf_vi = np.ones((ny, nx), dtype=bool)\n"
        "                for s in placed_segs:\n"
        "                    ls_pf = _get_seg_geom(s)[0] if cfg.enable_spatial_index else LineString([(s.x0, s.y0), (s.x1, s.y1)])\n"
        "                    d_sv_pf = max(half_vmin + 0.5 * s.width + clr + EPS, 0.5 * min_via_dr + 0.5 * s.width + rule_ctx.hole_clearance + EPS)\n"
        "                    _block_geom_vec(pf_tr, pf_vi, ls_pf, [s.layer], half_t + 0.5 * s.width + clr + EPS, d_sv_pf)\n"
        "                for v in placed_vias:\n"
        "                    pt_pf = _get_via_pt(v) if cfg.enable_spatial_index else Point(v.x, v.y)\n"
        "                    d_vt = max(half_t + 0.5 * v.size + clr + EPS, half_t + 0.5 * v.drill + rule_ctx.hole_clearance + EPS)\n"
        "                    d_vv = via_via_required_distance(\"__pf__\", min_via_d, min_via_dr, v.net_name, v.size, v.drill, rule_ctx, eps=EPS)\n"
        "                    _block_geom_vec(pf_tr, pf_vi, pt_pf, route_layers, d_vt, d_vv)\n"
        "                _plane_fanout_tr_ok = pf_tr\n"
        "                _plane_fanout_vi_ok = pf_vi\n"
        "                _plane_fanout_sig = cur_sig\n"
        "            tr_ok &= _plane_fanout_tr_ok\n"
        "            vi_ok &= _plane_fanout_vi_ok\n"
        "        else:\n"
        "            for s in placed_segs:\n"
        "                if s.net_name == nname:\n"
        "                    continue\n"
        "                ls = _get_seg_geom(s)[0] if cfg.enable_spatial_index else LineString([(s.x0, s.y0), (s.x1, s.y1)])\n"
        "                d_st = half_t_net + 0.5 * s.width + rule_ctx.pair_clearance(nname, s.net_name, layer=s.layer) + EPS\n"
        "                d_sv = via_track_required_distance(nname, min_via_d_net, min_via_dr_net, s.net_name, s.width, s.layer, rule_ctx, eps=EPS)\n"
        "                block_geom_on_grid(ls, [s.layer], d_st, d_sv)\n"
        "            for v in placed_vias:\n"
        "                if v.net_name == nname:\n"
        "                    d_hh_same = via_via_required_distance(nname, min_via_d_net, min_via_dr_net, v.net_name, v.size, v.drill, rule_ctx, eps=EPS)\n"
        "                    pt = _get_via_pt(v) if cfg.enable_spatial_index else Point(v.x, v.y)\n"
        "                    block_geom_on_grid(pt, [], 0.0, d_hh_same)\n"
        "                    continue\n"
        "                pt = _get_via_pt(v) if cfg.enable_spatial_index else Point(v.x, v.y)\n"
        "                d_vt = via_track_required_distance(v.net_name, v.size, v.drill, nname, tw_net, route_layers[0], rule_ctx, eps=EPS)\n"
        "                d_vv = via_via_required_distance(nname, min_via_d_net, min_via_dr_net, v.net_name, v.size, v.drill, rule_ctx, eps=EPS)\n"
        "                block_geom_on_grid(pt, route_layers, d_vt, d_vv)\n"
        "        pad_mask_ms += (time.perf_counter() - _t_pm0) * 1000.0\n",
        "plane_fanout_raster_cache",
    )

    # 8b. Use per-net track width and via sizes in find_access_nodes & path reconstruction
    src = _patch_once(
        src,
        "                                    if seg_clear_of_fixed(ax, ay, wx, wy, route_layers[li_p], nname, tw) and seg_clear_of_placed(ax, ay, wx, wy, route_layers[li_p], nname, tw):\n",
        "                                    if seg_clear_of_fixed(ax, ay, wx, wy, route_layers[li_p], nname, tw_net) and seg_clear_of_placed(ax, ay, wx, wy, route_layers[li_p], nname, tw_net):\n",
        "access_node_tw_net",
    )
    src = _patch_once(
        src,
        "                for (uvd, uvdr) in [(via_d, via_dr), (min_via_d, min_via_dr)]:\n"
        "                    for (ax, ay) in via_anchors:\n"
        "                        for (ox, oy) in via_offsets:\n"
        "                            vx, vy = round(ax + ox, 4), round(ay + oy, 4)\n"
        "                            if via_clear_of_fixed(vx, vy, nname, uvd, uvdr) and via_clear_of_placed(vx, vy, nname, uvd, uvdr):\n"
        "                                vix, viy = w2g(vx, vy)\n"
        "                                other_l = 1 - lay_idx\n"
        "                                wx, wy = g2w(vix, viy)\n"
        "                                if tr_ok[other_l, viy, vix] and seg_clear_of_fixed(vx, vy, wx, wy, route_layers[other_l], nname, tw):\n"
        "                                    if math.hypot(vx - ax, vy - ay) < 1e-4 or (\n"
        "                                        seg_clear_of_fixed(ax, ay, vx, vy, route_layers[lay_idx], nname, tw)\n"
        "                                        and seg_clear_of_placed(ax, ay, vx, vy, route_layers[lay_idx], nname, tw)\n"
        "                                    ):\n",
        "                for (uvd, uvdr) in [(via_d_net, via_dr_net), (min_via_d_net, min_via_dr_net)]:\n"
        "                    for (ax, ay) in via_anchors:\n"
        "                        for (ox, oy) in via_offsets:\n"
        "                            vx, vy = round(ax + ox, 4), round(ay + oy, 4)\n"
        "                            if via_clear_of_fixed(vx, vy, nname, uvd, uvdr) and via_clear_of_placed(vx, vy, nname, uvd, uvdr):\n"
        "                                vix, viy = w2g(vx, vy)\n"
        "                                other_l = 1 - lay_idx\n"
        "                                wx, wy = g2w(vix, viy)\n"
        "                                if tr_ok[other_l, viy, vix] and seg_clear_of_fixed(vx, vy, wx, wy, route_layers[other_l], nname, tw_net):\n"
        "                                    if math.hypot(vx - ax, vy - ay) < 1e-4 or (\n"
        "                                        seg_clear_of_fixed(ax, ay, vx, vy, route_layers[lay_idx], nname, tw_net)\n"
        "                                        and seg_clear_of_placed(ax, ay, vx, vy, route_layers[lay_idx], nname, tw_net)\n"
        "                                    ):\n",
        "access_via_tw_net",
    )
    src = _patch_once(
        src,
        "                if math.hypot(svia.x - sax, svia.y - say) > 1e-4:\n"
        "                    segs.append(TrackSeg(nname, p0.layers[0], sax, say, svia.x, svia.y, tw))\n"
        "                wx0, wy0 = g2w(path[0][1], path[0][2])\n"
        "                if math.hypot(wx0 - svia.x, wy0 - svia.y) > 1e-4:\n"
        "                    segs.append(TrackSeg(nname, route_layers[path[0][0]], svia.x, svia.y, wx0, wy0, tw))\n"
        "            else:\n"
        "                wx0, wy0 = g2w(path[0][1], path[0][2])\n"
        "                if math.hypot(wx0 - sax, wy0 - say) > 1e-4:\n"
        "                    segs.append(TrackSeg(nname, route_layers[path[0][0]], sax, say, wx0, wy0, tw))\n"
        "\n"
        "            run_lay = path[0][0]\n"
        "            run_pts = [g2w(path[0][1], path[0][2])]\n"
        "            valid_route = True\n"
        "            for node in path[1:]:\n"
        "                nlay, nix, niy = node\n"
        "                wx, wy = g2w(nix, niy)\n"
        "                if nlay != run_lay:\n"
        "                    simp = _simplify_polyline(run_pts)\n"
        "                    for a, b in zip(simp[:-1], simp[1:]):\n"
        "                        segs.append(TrackSeg(nname, route_layers[run_lay], a[0], a[1], b[0], b[1], tw))\n"
        "                    if via_clear_of_fixed(wx, wy, nname, via_d, via_dr) and via_clear_of_placed(wx, wy, nname, via_d, via_dr):\n"
        "                        vias.append(ViaItem(nname, wx, wy, via_d, via_dr, (\"F.Cu\", \"B.Cu\")))\n"
        "                    elif via_clear_of_fixed(wx, wy, nname, min_via_d, min_via_dr) and via_clear_of_placed(wx, wy, nname, min_via_d, min_via_dr):\n"
        "                        vias.append(ViaItem(nname, wx, wy, min_via_d, min_via_dr, (\"F.Cu\", \"B.Cu\")))\n"
        "                    else:\n"
        "                        valid_route = False\n"
        "                        break\n"
        "                    run_lay = nlay\n"
        "                    run_pts = [(wx, wy)]\n"
        "                else:\n"
        "                    run_pts.append((wx, wy))\n"
        "            if valid_route:\n"
        "                simp = _simplify_polyline(run_pts)\n"
        "                for a, b in zip(simp[:-1], simp[1:]):\n"
        "                    segs.append(TrackSeg(nname, route_layers[run_lay], a[0], a[1], b[0], b[1], tw))\n"
        "                gvia, gax, gay = goal_map.get(path[-1], (None, p1.x, p1.y))\n"
        "                wxe, wye = g2w(path[-1][1], path[-1][2])\n"
        "                if gvia is not None:\n"
        "                    vias.append(gvia)\n"
        "                    if math.hypot(wxe - gvia.x, wye - gvia.y) > 1e-4:\n"
        "                        segs.append(TrackSeg(nname, route_layers[path[-1][0]], wxe, wye, gvia.x, gvia.y, tw))\n"
        "                    if math.hypot(gvia.x - gax, gvia.y - gay) > 1e-4:\n"
        "                        segs.append(TrackSeg(nname, p1.layers[0], gvia.x, gvia.y, gax, gay, tw))\n"
        "                else:\n"
        "                    if math.hypot(wxe - gax, wye - gay) > 1e-4:\n"
        "                        segs.append(TrackSeg(nname, route_layers[path[-1][0]], wxe, wye, gax, gay, tw))\n",
        "                if math.hypot(svia.x - sax, svia.y - say) > 1e-4:\n"
        "                    segs.append(TrackSeg(nname, p0.layers[0], sax, say, svia.x, svia.y, tw_net))\n"
        "                wx0, wy0 = g2w(path[0][1], path[0][2])\n"
        "                if math.hypot(wx0 - svia.x, wy0 - svia.y) > 1e-4:\n"
        "                    segs.append(TrackSeg(nname, route_layers[path[0][0]], svia.x, svia.y, wx0, wy0, tw_net))\n"
        "            else:\n"
        "                wx0, wy0 = g2w(path[0][1], path[0][2])\n"
        "                if math.hypot(wx0 - sax, wy0 - say) > 1e-4:\n"
        "                    segs.append(TrackSeg(nname, route_layers[path[0][0]], sax, say, wx0, wy0, tw_net))\n"
        "\n"
        "            run_lay = path[0][0]\n"
        "            run_pts = [g2w(path[0][1], path[0][2])]\n"
        "            valid_route = True\n"
        "            for node in path[1:]:\n"
        "                nlay, nix, niy = node\n"
        "                wx, wy = g2w(nix, niy)\n"
        "                if nlay != run_lay:\n"
        "                    simp = _simplify_polyline(run_pts)\n"
        "                    for a, b in zip(simp[:-1], simp[1:]):\n"
        "                        segs.append(TrackSeg(nname, route_layers[run_lay], a[0], a[1], b[0], b[1], tw_net))\n"
        "                    if via_clear_of_fixed(wx, wy, nname, via_d_net, via_dr_net) and via_clear_of_placed(wx, wy, nname, via_d_net, via_dr_net):\n"
        "                        vias.append(ViaItem(nname, wx, wy, via_d_net, via_dr_net, (\"F.Cu\", \"B.Cu\")))\n"
        "                    elif via_clear_of_fixed(wx, wy, nname, min_via_d_net, min_via_dr_net) and via_clear_of_placed(wx, wy, nname, min_via_d_net, min_via_dr_net):\n"
        "                        vias.append(ViaItem(nname, wx, wy, min_via_d_net, min_via_dr_net, (\"F.Cu\", \"B.Cu\")))\n"
        "                    else:\n"
        "                        valid_route = False\n"
        "                        break\n"
        "                    run_lay = nlay\n"
        "                    run_pts = [(wx, wy)]\n"
        "                else:\n"
        "                    run_pts.append((wx, wy))\n"
        "            if valid_route:\n"
        "                simp = _simplify_polyline(run_pts)\n"
        "                for a, b in zip(simp[:-1], simp[1:]):\n"
        "                    segs.append(TrackSeg(nname, route_layers[run_lay], a[0], a[1], b[0], b[1], tw_net))\n"
        "                gvia, gax, gay = goal_map.get(path[-1], (None, p1.x, p1.y))\n"
        "                wxe, wye = g2w(path[-1][1], path[-1][2])\n"
        "                if gvia is not None:\n"
        "                    vias.append(gvia)\n"
        "                    if math.hypot(wxe - gvia.x, wye - gvia.y) > 1e-4:\n"
        "                        segs.append(TrackSeg(nname, route_layers[path[-1][0]], wxe, wye, gvia.x, gvia.y, tw_net))\n"
        "                    if math.hypot(gvia.x - gax, gvia.y - gay) > 1e-4:\n"
        "                        segs.append(TrackSeg(nname, p1.layers[0], gvia.x, gvia.y, gax, gay, tw_net))\n"
        "                else:\n"
        "                    if math.hypot(wxe - gax, wye - gay) > 1e-4:\n"
        "                        segs.append(TrackSeg(nname, route_layers[path[-1][0]], wxe, wye, gax, gay, tw_net))\n",
        "emit_per_net_tw_and_via",
    )

    # 9. Patch A* loop for Step 10.2c (preallocated buffers + generation stamp + inline heuristic)
    src = _patch_once(
        src,
        "        cands: List[Tuple[List[TrackSeg], List[ViaItem], float]] = []\n"
        "        dyn_pen = np.zeros((n_lay, ny, nx), dtype=np.float64)\n"
        "        dirs = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142))\n"
        "\n"
        "        if use_fast:\n"
        "            if gmap is not None and guidance_weight > 1e-6:\n"
        "                gr_idx = np.minimum(Lg - 1, (np.arange(ny) * Lg) // ny)\n"
        "                gc_idx = np.minimum(Lg - 1, (np.arange(nx) * Lg) // nx)\n"
        "                phys_w_flat = (1.0 + 0.43 * guidance_weight - guidance_weight * gmap[np.ix_(gr_idx, gc_idx)]).ravel().tolist()\n"
        "            else:\n"
        "                phys_w_flat = None\n"
        "            h_grid = np.hypot(gx_avg - np.arange(nx)[None, :], gy_avg - np.arange(ny)[:, None]).ravel().tolist()\n"
        "            tr_ok_flat = tr_ok.ravel().tolist()\n"
        "            vi_ok_flat = vi_ok.ravel().tolist()\n"
        "            plane_sz = nx * ny\n"
        "            total_nodes = n_lay * plane_sz\n"
        "            goal_flat = {(gl * plane_sz + gy * nx + gx) for (gl, gx, gy) in goal_map}\n"
        "\n"
        "        for attempt in range(k_paths):\n"
        "            subnet_gen_diag[si_idx][\"attempts\"] += 1\n"
        "            start_via_map: Dict[Tuple[int, int, int], Tuple[Optional[ViaItem], float, float]] = {}\n"
        "            if use_fast:\n"
        "                pen_flat = (history_grid + dyn_pen).ravel().tolist()\n"
        "                g_arr = [1e18] * total_nodes\n"
        "                par_arr = [-1] * total_nodes\n"
        "                pq_f: List[Tuple[float, float, int]] = []\n"
        "                for (sl, sx, sy, svia, sax, say) in starts:\n"
        "                    idx0 = sl * plane_sz + sy * nx + sx\n"
        "                    init_g = 3.0 if svia is not None else 0.0\n"
        "                    g_arr[idx0] = init_g\n"
        "                    start_via_map[(sl, sx, sy)] = (svia, sax, say)\n"
        "                    heapq.heappush(pq_f, (init_g + h_grid[sy * nx + sx], init_g, idx0))\n"
        "\n"
        "                reached_idx = -1\n"
        "                expansions = 0\n"
        "                max_exp = total_nodes * 2\n"
        "                via_cost = 2.5 if attempt % 2 == 1 else 6.0\n"
        "                _heappop = heapq.heappop\n"
        "                _heappush = heapq.heappush\n"
        "\n"
        "                while pq_f and expansions < max_exp:\n"
        "                    _f, g, idx = _heappop(pq_f)\n"
        "                    if g > g_arr[idx]:\n"
        "                        continue\n"
        "                    expansions += 1\n"
        "                    if idx in goal_flat:\n"
        "                        reached_idx = idx\n"
        "                        break\n"
        "                    lay = idx // plane_sz\n"
        "                    rem = idx - lay * plane_sz\n"
        "                    iy = rem // nx\n"
        "                    ix = rem - iy * nx\n"
        "                    lay_off = lay * plane_sz\n"
        "\n"
        "                    for dx, dy, step_len in dirs:\n"
        "                        nix = ix + dx\n"
        "                        niy = iy + dy\n"
        "                        if nix < 0 or nix >= nx or niy < 0 or niy >= ny:\n"
        "                            continue\n"
        "                        nrem = niy * nx + nix\n"
        "                        nidx = lay_off + nrem\n"
        "                        if not tr_ok_flat[nidx]:\n"
        "                            continue\n"
        "                        if dx != 0 and dy != 0:\n"
        "                            if not tr_ok_flat[lay_off + iy * nx + nix] or not tr_ok_flat[lay_off + niy * nx + ix]:\n"
        "                                continue\n"
        "                        pw = phys_w_flat[nrem] if phys_w_flat is not None else 1.0\n"
        "                        ng = g + step_len * pw + pen_flat[nidx]\n"
        "                        if ng < g_arr[nidx]:\n"
        "                            g_arr[nidx] = ng\n"
        "                            par_arr[nidx] = idx\n"
        "                            _heappush(pq_f, (ng + h_grid[nrem], ng, nidx))\n"
        "\n"
        "                    if n_lay > 1 and vi_ok_flat[rem]:\n"
        "                        for nlay in range(n_lay):\n"
        "                            if nlay == lay:\n"
        "                                continue\n"
        "                            nidx = nlay * plane_sz + rem\n"
        "                            if not tr_ok_flat[nidx]:\n"
        "                                continue\n"
        "                            ng = g + via_cost + pen_flat[nidx]\n"
        "                            if ng < g_arr[nidx]:\n"
        "                                g_arr[nidx] = ng\n"
        "                                par_arr[nidx] = idx\n"
        "                                _heappush(pq_f, (ng + h_grid[rem], ng, nidx))\n"
        "\n"
        "                if reached_idx < 0:\n"
        "                    break\n"
        "                subnet_gen_diag[si_idx][\"reached\"] += 1\n"
        "                path = []\n"
        "                cur_i = reached_idx\n"
        "                while cur_i >= 0:\n"
        "                    cl = cur_i // plane_sz\n"
        "                    crem = cur_i - cl * plane_sz\n"
        "                    cy = crem // nx\n"
        "                    cx = crem - cy * nx\n"
        "                    path.append((cl, cx, cy))\n"
        "                    cur_i = par_arr[cur_i]\n"
        "                path.reverse()\n",
        "        cands: List[Tuple[List[TrackSeg], List[ViaItem], float]] = []\n"
        "        dirs = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142))\n"
        "        _t_as_setup0 = time.perf_counter()\n"
        "        _use_noalloc = (use_fast and cfg.enable_astar_noalloc)\n"
        "        if _use_noalloc:\n"
        "            _dyn_gen += 1\n"
        "            _cur_dyn_gen = _dyn_gen\n"
        "            _dyn_has_any = False\n"
        "            plane_sz = _plane_sz\n"
        "            total_nodes = _total_nodes\n"
        "            goal_flat = {(gl * plane_sz + gy * nx + gx) for (gl, gx, gy) in goal_map}\n"
        "            if not _in_cleanup_phase:\n"
        "                bkey = (nname, len(placed_segs), len(placed_vias))\n"
        "                bpair = _net_bytes_cache.get(bkey)\n"
        "                if bpair is None:\n"
        "                    bpair = (tr_ok.tobytes(), vi_ok.tobytes())\n"
        "                    _net_bytes_cache[bkey] = bpair\n"
        "                tr_ok_bytes, vi_ok_bytes = bpair\n"
        "            else:\n"
        "                tr_ok_bytes = tr_ok.tobytes()\n"
        "                vi_ok_bytes = vi_ok.tobytes()\n"
        "            if gmap is not None and guidance_weight > 1e-6:\n"
        "                gr_idx_l = _gr_idx_cache.get(Lg)\n"
        "                if gr_idx_l is None:\n"
        "                    gr_idx_l = [min(Lg - 1, (y * Lg) // ny) for y in range(ny)]\n"
        "                    _gr_idx_cache[Lg] = gr_idx_l\n"
        "                gc_idx_l = _gc_idx_cache.get(Lg)\n"
        "                if gc_idx_l is None:\n"
        "                    gc_idx_l = [min(Lg - 1, (x * Lg) // nx) for x in range(nx)]\n"
        "                    _gc_idx_cache[Lg] = gc_idx_l\n"
        "                gmap_id = id(gmap)\n"
        "                gmap_rows = _gmap_rows_cache.get(gmap_id)\n"
        "                if gmap_rows is None:\n"
        "                    gmap_rows = gmap.tolist()\n"
        "                    _gmap_rows_cache[gmap_id] = gmap_rows\n"
        "                _pw_base = 1.0 + 0.43 * guidance_weight\n"
        "                _use_gmap = True\n"
        "            else:\n"
        "                gr_idx_l = []\n"
        "                gc_idx_l = []\n"
        "                gmap_rows = []\n"
        "                _pw_base = 1.0\n"
        "                _use_gmap = False\n"
        "            dyn_pen = None\n"
        "        else:\n"
        "            dyn_pen = np.zeros((n_lay, ny, nx), dtype=np.float64)\n"
        "            if use_fast:\n"
        "                if gmap is not None and guidance_weight > 1e-6:\n"
        "                    gr_idx = np.minimum(Lg - 1, (np.arange(ny) * Lg) // ny)\n"
        "                    gc_idx = np.minimum(Lg - 1, (np.arange(nx) * Lg) // nx)\n"
        "                    phys_w_flat = (1.0 + 0.43 * guidance_weight - guidance_weight * gmap[np.ix_(gr_idx, gc_idx)]).ravel().tolist()\n"
        "                else:\n"
        "                    phys_w_flat = None\n"
        "                h_grid = np.hypot(gx_avg - np.arange(nx)[None, :], gy_avg - np.arange(ny)[:, None]).ravel().tolist()\n"
        "                tr_ok_flat = tr_ok.ravel().tolist()\n"
        "                vi_ok_flat = vi_ok.ravel().tolist()\n"
        "                plane_sz = nx * ny\n"
        "                total_nodes = n_lay * plane_sz\n"
        "                goal_flat = {(gl * plane_sz + gy * nx + gx) for (gl, gx, gy) in goal_map}\n"
        "        astar_ms += (time.perf_counter() - _t_as_setup0) * 1000.0\n"
        "\n"
        "        for attempt in range(k_paths):\n"
        "            if _past_deadline():\n"
        "                break\n"
        "            subnet_gen_diag[si_idx][\"attempts\"] += 1\n"
        "            start_via_map: Dict[Tuple[int, int, int], Tuple[Optional[ViaItem], float, float]] = {}\n"
        "            _t_as0 = time.perf_counter()\n"
        "            if _use_noalloc:\n"
        "                _astar_gen += 1\n"
        "                _cur_gen = _astar_gen\n"
        "                g_buf = _astar_g_buf\n"
        "                par_buf = _astar_par_buf\n"
        "                st_buf = _astar_stamp_buf\n"
        "                dp_buf = _dyn_pen_buf\n"
        "                ds_buf = _dyn_stamp_buf\n"
        "                h_flat = _hist_flat\n"
        "                use_hist_flag = (_hist_nonzero and not _cur_use_zero_hist)\n"
        "                bpen_sp = None if _cur_use_zero_hist else _cur_bpen_sparse\n"
        "                _hypot = math.hypot\n"
        "                _heappop = heapq.heappop\n"
        "                _heappush = heapq.heappush\n"
        "                pq_f: List[Tuple[float, float, int]] = []\n"
        "                for (sl, sx, sy, svia, sax, say) in starts:\n"
        "                    idx0 = sl * plane_sz + sy * nx + sx\n"
        "                    init_g = 3.0 if svia is not None else 0.0\n"
        "                    g_buf[idx0] = init_g\n"
        "                    par_buf[idx0] = -1\n"
        "                    st_buf[idx0] = _cur_gen\n"
        "                    start_via_map[(sl, sx, sy)] = (svia, sax, say)\n"
        "                    _heappush(pq_f, (init_g + _hypot(gx_avg - sx, gy_avg - sy), init_g, idx0))\n"
        "\n"
        "                reached_idx = -1\n"
        "                expansions = 0\n"
        "                _dense_guard = bool(cfg.enable_dense_astar_budget_guard and total_nodes > 40000)\n"
        "                _h_w = 1.15 if _dense_guard else 1.0\n"
        "                max_exp = min(total_nodes * 2, 20000 if _cur_fb_iter == 0 else 80000) if _dense_guard else (total_nodes * 2)\n"
        "                via_cost = 2.5 if attempt % 2 == 1 else 6.0\n"
        "                gw_loc = guidance_weight\n"
        "                has_pen = use_hist_flag or (bpen_sp is not None) or _dyn_has_any\n"
        "\n"
        "                while pq_f and expansions < max_exp:\n"
        "                    if (expansions & 511) == 0 and _past_deadline():\n"
        "                        break\n"
        "                    _f, g, idx = _heappop(pq_f)\n"
        "                    if g > g_buf[idx]:\n"
        "                        continue\n"
        "                    expansions += 1\n"
        "                    if idx in goal_flat:\n"
        "                        reached_idx = idx\n"
        "                        break\n"
        "                    lay = idx // plane_sz\n"
        "                    rem = idx - lay * plane_sz\n"
        "                    iy = rem // nx\n"
        "                    ix = rem - iy * nx\n"
        "                    lay_off = lay * plane_sz\n"
        "                    row_off = lay_off + iy * nx\n"
        "\n"
        "                    for dx, dy, step_len in dirs:\n"
        "                        nix = ix + dx\n"
        "                        niy = iy + dy\n"
        "                        if nix < 0 or nix >= nx or niy < 0 or niy >= ny:\n"
        "                            continue\n"
        "                        nrem = niy * nx + nix\n"
        "                        nidx = lay_off + nrem\n"
        "                        if not tr_ok_bytes[nidx]:\n"
        "                            continue\n"
        "                        if dx != 0 and dy != 0:\n"
        "                            if not tr_ok_bytes[row_off + nix] or not tr_ok_bytes[lay_off + niy * nx + ix]:\n"
        "                                continue\n"
        "                        if _use_gmap:\n"
        "                            ng = g + step_len * (_pw_base - gw_loc * gmap_rows[gr_idx_l[niy]][gc_idx_l[nix]])\n"
        "                        else:\n"
        "                            ng = g + step_len\n"
        "                        if has_pen:\n"
        "                            if use_hist_flag:\n"
        "                                ng += h_flat[nidx]\n"
        "                            if bpen_sp is not None:\n"
        "                                bpv = bpen_sp.get(nidx)\n"
        "                                if bpv is not None:\n"
        "                                    ng += bpv\n"
        "                            if _dyn_has_any and ds_buf[nidx] == _cur_dyn_gen:\n"
        "                                ng += dp_buf[nidx]\n"
        "                        if st_buf[nidx] != _cur_gen or ng < g_buf[nidx]:\n"
        "                            st_buf[nidx] = _cur_gen\n"
        "                            g_buf[nidx] = ng\n"
        "                            par_buf[nidx] = idx\n"
        "                            _heappush(pq_f, (ng + _h_w * _hypot(gx_avg - nix, gy_avg - niy), ng, nidx))\n"
        "\n"
        "                    if n_lay > 1 and vi_ok_bytes[rem]:\n"
        "                        hv_cur = _hypot(gx_avg - ix, gy_avg - iy)\n"
        "                        for nlay in range(n_lay):\n"
        "                            if nlay == lay:\n"
        "                                continue\n"
        "                            nidx = nlay * plane_sz + rem\n"
        "                            if not tr_ok_bytes[nidx]:\n"
        "                                continue\n"
        "                            ng = g + via_cost\n"
        "                            if has_pen:\n"
        "                                if use_hist_flag:\n"
        "                                    ng += h_flat[nidx]\n"
        "                                if bpen_sp is not None:\n"
        "                                    bpv = bpen_sp.get(nidx)\n"
        "                                    if bpv is not None:\n"
        "                                        ng += bpv\n"
        "                                if _dyn_has_any and ds_buf[nidx] == _cur_dyn_gen:\n"
        "                                    ng += dp_buf[nidx]\n"
        "                            if st_buf[nidx] != _cur_gen or ng < g_buf[nidx]:\n"
        "                                st_buf[nidx] = _cur_gen\n"
        "                                g_buf[nidx] = ng\n"
        "                                par_buf[nidx] = idx\n"
        "                                _heappush(pq_f, (ng + _h_w * hv_cur, ng, nidx))\n"
        "\n"
        "                astar_ms += (time.perf_counter() - _t_as0) * 1000.0\n"
        "                if reached_idx < 0:\n"
        "                    break\n"
        "                subnet_gen_diag[si_idx][\"reached\"] += 1\n"
        "                path = []\n"
        "                cur_i = reached_idx\n"
        "                while cur_i >= 0:\n"
        "                    cl = cur_i // plane_sz\n"
        "                    crem = cur_i - cl * plane_sz\n"
        "                    cy = crem // nx\n"
        "                    cx = crem - cy * nx\n"
        "                    path.append((cl, cx, cy))\n"
        "                    cur_i = par_buf[cur_i]\n"
        "                path.reverse()\n"
        "            elif use_fast:\n"
        "                pen_flat = (history_grid + dyn_pen).ravel().tolist()\n"
        "                g_arr = [1e18] * total_nodes\n"
        "                par_arr = [-1] * total_nodes\n"
        "                pq_f: List[Tuple[float, float, int]] = []\n"
        "                for (sl, sx, sy, svia, sax, say) in starts:\n"
        "                    idx0 = sl * plane_sz + sy * nx + sx\n"
        "                    init_g = 3.0 if svia is not None else 0.0\n"
        "                    g_arr[idx0] = init_g\n"
        "                    start_via_map[(sl, sx, sy)] = (svia, sax, say)\n"
        "                    heapq.heappush(pq_f, (init_g + h_grid[sy * nx + sx], init_g, idx0))\n"
        "\n"
        "                reached_idx = -1\n"
        "                expansions = 0\n"
        "                _dense_guard = bool(cfg.enable_dense_astar_budget_guard and total_nodes > 40000)\n"
        "                _h_w = 1.15 if _dense_guard else 1.0\n"
        "                max_exp = min(total_nodes * 2, 20000 if _cur_fb_iter == 0 else 80000) if _dense_guard else (total_nodes * 2)\n"
        "                via_cost = 2.5 if attempt % 2 == 1 else 6.0\n"
        "                _heappop = heapq.heappop\n"
        "                _heappush = heapq.heappush\n"
        "\n"
        "                while pq_f and expansions < max_exp:\n"
        "                    if (expansions & 511) == 0 and _past_deadline():\n"
        "                        break\n"
        "                    _f, g, idx = _heappop(pq_f)\n"
        "                    if g > g_arr[idx]:\n"
        "                        continue\n"
        "                    expansions += 1\n"
        "                    if idx in goal_flat:\n"
        "                        reached_idx = idx\n"
        "                        break\n"
        "                    lay = idx // plane_sz\n"
        "                    rem = idx - lay * plane_sz\n"
        "                    iy = rem // nx\n"
        "                    ix = rem - iy * nx\n"
        "                    lay_off = lay * plane_sz\n"
        "\n"
        "                    for dx, dy, step_len in dirs:\n"
        "                        nix = ix + dx\n"
        "                        niy = iy + dy\n"
        "                        if nix < 0 or nix >= nx or niy < 0 or niy >= ny:\n"
        "                            continue\n"
        "                        nrem = niy * nx + nix\n"
        "                        nidx = lay_off + nrem\n"
        "                        if not tr_ok_flat[nidx]:\n"
        "                            continue\n"
        "                        if dx != 0 and dy != 0:\n"
        "                            if not tr_ok_flat[lay_off + iy * nx + nix] or not tr_ok_flat[lay_off + niy * nx + ix]:\n"
        "                                continue\n"
        "                        pw = phys_w_flat[nrem] if phys_w_flat is not None else 1.0\n"
        "                        ng = g + step_len * pw + pen_flat[nidx]\n"
        "                        if ng < g_arr[nidx]:\n"
        "                            g_arr[nidx] = ng\n"
        "                            par_arr[nidx] = idx\n"
        "                            _heappush(pq_f, (ng + _h_w * h_grid[nrem], ng, nidx))\n"
        "\n"
        "                    if n_lay > 1 and vi_ok_flat[rem]:\n"
        "                        for nlay in range(n_lay):\n"
        "                            if nlay == lay:\n"
        "                                continue\n"
        "                            nidx = nlay * plane_sz + rem\n"
        "                            if not tr_ok_flat[nidx]:\n"
        "                                continue\n"
        "                            ng = g + via_cost + pen_flat[nidx]\n"
        "                            if ng < g_arr[nidx]:\n"
        "                                g_arr[nidx] = ng\n"
        "                                par_arr[nidx] = idx\n"
        "                                _heappush(pq_f, (ng + _h_w * h_grid[rem], ng, nidx))\n"
        "\n"
        "                astar_ms += (time.perf_counter() - _t_as0) * 1000.0\n"
        "                if reached_idx < 0:\n"
        "                    break\n"
        "                subnet_gen_diag[si_idx][\"reached\"] += 1\n"
        "                path = []\n"
        "                cur_i = reached_idx\n"
        "                while cur_i >= 0:\n"
        "                    cl = cur_i // plane_sz\n"
        "                    crem = cur_i - cl * plane_sz\n"
        "                    cy = crem // nx\n"
        "                    cx = crem - cy * nx\n"
        "                    path.append((cl, cx, cy))\n"
        "                    cur_i = par_arr[cur_i]\n"
        "                path.reverse()\n",
        "astar_noalloc_loop",
    )

    # 10. Update dyn_pen in noalloc mode + reject single-route thermal spoke starvation
    src = _patch_once(
        src,
        "                for s in segs:\n"
        "                    if not (seg_clear_of_fixed(s.x0, s.y0, s.x1, s.y1, s.layer, nname, s.width)\n"
        "                            and seg_clear_of_placed(s.x0, s.y0, s.x1, s.y1, s.layer, nname, s.width)):\n"
        "                        valid_route = False\n"
        "                        break\n"
        "\n"
        "            if valid_route:\n"
        "                subnet_gen_diag[si_idx][\"valid\"] += 1\n"
        "                wl = sum(math.hypot(s.x1 - s.x0, s.y1 - s.y0) for s in segs)\n"
        "                cands.append((segs, vias, wl + 1.5 * len(vias)))\n"
        "\n"
        "            for (lay, ix, iy) in path[1:-1]:\n"
        "                dyn_pen[lay, iy, ix] += 4.0 + 1.0 * attempt\n",
        "                for s in segs:\n"
        "                    if not (seg_clear_of_fixed(s.x0, s.y0, s.x1, s.y1, s.layer, nname, s.width)\n"
        "                            and seg_clear_of_placed(s.x0, s.y0, s.x1, s.y1, s.layer, nname, s.width)):\n"
        "                        valid_route = False\n"
        "                        break\n"
        "                if valid_route and thermal_ctx is not None and thermal_ctx.soft_groups:\n"
        "                    # Reject a candidate if by itself (or with placed routes in cleanup) it leaves <2 spokes\n"
        "                    blocked_sids = _compute_route_spoke_blocks(nname, segs, vias)\n"
        "                    if blocked_sids:\n"
        "                        for grp_t in thermal_ctx.soft_groups:\n"
        "                            if grp_t.pad.net_name == nname:\n"
        "                                continue\n"
        "                            already_blk = _placed_blocked_spokes if _in_cleanup_phase else ()\n"
        "                            surv = sum(1 for sp in grp_t.open_spokes if sp.spoke_id not in blocked_sids and sp.spoke_id not in already_blk)\n"
        "                            if surv < grp_t.zone.min_spoke_count:\n"
        "                                valid_route = False\n"
        "                                break\n"
        "\n"
        "            if valid_route:\n"
        "                subnet_gen_diag[si_idx][\"valid\"] += 1\n"
        "                wl = sum(math.hypot(s.x1 - s.x0, s.y1 - s.y0) for s in segs)\n"
        "                cands.append((segs, vias, wl + 1.5 * len(vias)))\n"
        "\n"
        "            pen_inc = 4.0 + 1.0 * attempt\n"
        "            if _use_noalloc:\n"
        "                _dyn_has_any = True\n"
        "                for (lay, ix, iy) in path[1:-1]:\n"
        "                    pidx = lay * plane_sz + iy * nx + ix\n"
        "                    if _dyn_stamp_buf[pidx] != _cur_dyn_gen:\n"
        "                        _dyn_stamp_buf[pidx] = _cur_dyn_gen\n"
        "                        _dyn_pen_buf[pidx] = pen_inc\n"
        "                    else:\n"
        "                        _dyn_pen_buf[pidx] += pen_inc\n"
        "            else:\n"
        "                for (lay, ix, iy) in path[1:-1]:\n"
        "                    dyn_pen[lay, iy, ix] += pen_inc\n",
        "dyn_pen_and_soft_spoke_filter",
    )

    # 11. Add _compute_route_spoke_blocks helper before extract_candidates_for_subnet
    src = _patch_once(
        src,
        "    def extract_candidates_for_subnet(\n",
        "    _placed_blocked_spokes: Set[int] = set()\n"
        "\n"
        "    def _compute_route_spoke_blocks(\n"
        "        nname_r: str, segs_r: Sequence[TrackSeg], vias_r: Sequence[ViaItem]\n"
        "    ) -> FrozenSet[int]:\n"
        "        if thermal_ctx is None or not thermal_ctx.soft_spokes:\n"
        "            return frozenset()\n"
        "        hit_ids: Set[int] = set()\n"
        "        for s in segs_r:\n"
        "            spks = thermal_ctx.soft_spokes_by_layer.get(s.layer)\n"
        "            if not spks:\n"
        "                continue\n"
        "            xmin_s, xmax_s = (s.x0, s.x1) if s.x0 < s.x1 else (s.x1, s.x0)\n"
        "            ymin_s, ymax_s = (s.y0, s.y1) if s.y0 < s.y1 else (s.y1, s.y0)\n"
        "            hw_s = 0.5 * s.width\n"
        "            ls_s: Optional[LineString] = None\n"
        "            for sp in spks:\n"
        "                if sp.net_name == nname_r or sp.spoke_id in hit_ids:\n"
        "                    continue\n"
        "                req_sp = hw_s + sp.spoke_clr + EPS\n"
        "                sb = sp.bounds\n"
        "                if xmax_s + req_sp < sb[0] or sb[2] + req_sp < xmin_s or ymax_s + req_sp < sb[1] or sb[3] + req_sp < ymin_s:\n"
        "                    continue\n"
        "                if ls_s is None:\n"
        "                    ls_s = LineString([(s.x0, s.y0), (s.x1, s.y1)])\n"
        "                if ls_s.distance(sp.geom) < req_sp:\n"
        "                    hit_ids.add(sp.spoke_id)\n"
        "        for v in vias_r:\n"
        "            hv_v = 0.5 * v.size\n"
        "            hdr_v = 0.5 * v.drill\n"
        "            vpt: Optional[Point] = None\n"
        "            for sp in thermal_ctx.soft_spokes:\n"
        "                if sp.net_name == nname_r or sp.spoke_id in hit_ids:\n"
        "                    continue\n"
        "                req_sv = max(hv_v + sp.spoke_clr + EPS, hdr_v + rules.min_hole_clearance + EPS)\n"
        "                sb = sp.bounds\n"
        "                if v.x + req_sv < sb[0] or v.x - req_sv > sb[2] or v.y + req_sv < sb[1] or v.y - req_sv > sb[3]:\n"
        "                    continue\n"
        "                if vpt is None:\n"
        "                    vpt = Point(v.x, v.y)\n"
        "                if vpt.distance(sp.geom) < req_sv:\n"
        "                    hit_ids.add(sp.spoke_id)\n"
        "        return frozenset(hit_ids)\n"
        "\n"
        "    def extract_candidates_for_subnet(\n",
        "helper_route_spoke_blocks",
    )

    # 11b. Upgrade routes_conflict & _routes_conflict_fast for G3 hole_clearance (both directions),
    #      hole_to_hole, per-net/DRU/HARD clearance, and solder_mask_bridge!
    src = _patch_once(
        src,
        "    def routes_conflict(\n"
        "        n1: str, r1: Tuple[List[TrackSeg], List[ViaItem], float],\n"
        "        n2: str, r2: Tuple[List[TrackSeg], List[ViaItem], float],\n"
        "    ) -> bool:\n"
        "        segs1, vias1, _ = r1\n"
        "        segs2, vias2, _ = r2\n"
        "        if n1 == n2:\n"
        "            for v1 in vias1:\n"
        "                for v2 in vias2:\n"
        "                    d = math.hypot(v1.x - v2.x, v1.y - v2.y)\n"
        "                    if 1e-4 < d < 0.5 * (v1.drill + v2.drill) + rules.min_hole_to_hole + EPS:\n"
        "                        return True\n"
        "            return False\n"
        "        margin = max(via_d, tw) + clr + rules.min_hole_to_hole + 2 * EPS\n"
        "        xs1 = [s.x0 for s in segs1] + [s.x1 for s in segs1] + [v.x for v in vias1]\n"
        "        ys1 = [s.y0 for s in segs1] + [s.y1 for s in segs1] + [v.y for v in vias1]\n"
        "        xs2 = [s.x0 for s in segs2] + [s.x1 for s in segs2] + [v.x for v in vias2]\n"
        "        ys2 = [s.y0 for s in segs2] + [s.y1 for s in segs2] + [v.y for v in vias2]\n"
        "        if not xs1 or not xs2:\n"
        "            return False\n"
        "        if (max(xs1) + margin < min(xs2) or max(xs2) + margin < min(xs1)\n"
        "                or max(ys1) + margin < min(ys2) or max(ys2) + margin < min(ys1)):\n"
        "            return False\n"
        "        for s1 in segs1:\n"
        "            l1 = LineString([(s1.x0, s1.y0), (s1.x1, s1.y1)])\n"
        "            for s2 in segs2:\n"
        "                if s1.layer != s2.layer:\n"
        "                    continue\n"
        "                if l1.distance(LineString([(s2.x0, s2.y0), (s2.x1, s2.y1)])) < 0.5 * (s1.width + s2.width) + clr + EPS:\n"
        "                    return True\n"
        "            for v2 in vias2:\n"
        "                d_sv = max(0.5 * (s1.width + v2.size) + clr + EPS, 0.5 * (s1.width + v2.drill) + rules.min_hole_clearance + EPS)\n"
        "                if l1.distance(Point(v2.x, v2.y)) < d_sv:\n"
        "                    return True\n"
        "        for v1 in vias1:\n"
        "            p1_pt = Point(v1.x, v1.y)\n"
        "            for s2 in segs2:\n"
        "                d_vs = max(0.5 * (v1.size + s2.width) + clr + EPS, 0.5 * (v1.drill + s2.width) + rules.min_hole_clearance + EPS)\n"
        "                if p1_pt.distance(LineString([(s2.x0, s2.y0), (s2.x1, s2.y1)])) < d_vs:\n"
        "                    return True\n"
        "            for v2 in vias2:\n"
        "                d_cu = 0.5 * (v1.size + v2.size) + clr + EPS\n"
        "                d_hh = 0.5 * (v1.drill + v2.drill) + rules.min_hole_to_hole + EPS\n"
        "                if math.hypot(v1.x - v2.x, v1.y - v2.y) < max(d_cu, d_hh):\n"
        "                    return True\n"
        "        return False\n"
        "\n"
        "    # Memoize pairwise conflict decisions across feedback iterations\n"
        "    conflict_cache: Dict[Tuple[int, int, int, int], bool] = {}\n"
        "\n"
        "    def _routes_conflict_fast(s1: int, c1: int, s2: int, c2: int) -> bool:\n"
        "        n1, n2 = subnets[s1][0], subnets[s2][0]\n"
        "        bb1, sg1, vg1 = cand_geoms[s1][c1]\n"
        "        bb2, sg2, vg2 = cand_geoms[s2][c2]\n"
        "        if n1 == n2:\n"
        "            for (x1, y1, _sz1, dr1, _p1) in vg1:\n"
        "                for (x2, y2, _sz2, dr2, _p2) in vg2:\n"
        "                    d = math.hypot(x1 - x2, y1 - y2)\n"
        "                    if 1e-4 < d < 0.5 * (dr1 + dr2) + rules.min_hole_to_hole + EPS:\n"
        "                        return True\n"
        "            return False\n"
        "        margin = max(via_d, tw) + clr + rules.min_hole_to_hole + 2 * EPS\n"
        "        if (bb1[2] + margin < bb2[0] or bb2[2] + margin < bb1[0]\n"
        "                or bb1[3] + margin < bb2[1] or bb2[3] + margin < bb1[1]):\n"
        "            return False\n"
        "        for (lay1, w1, ls1, b1) in sg1:\n"
        "            for (lay2, w2, ls2, b2) in sg2:\n"
        "                if lay1 != lay2:\n"
        "                    continue\n"
        "                req = 0.5 * (w1 + w2) + clr + EPS\n"
        "                if b1[2] + req < b2[0] or b2[2] + req < b1[0] or b1[3] + req < b2[1] or b2[3] + req < b1[1]:\n"
        "                    continue\n"
        "                if ls1.distance(ls2) < req:\n"
        "                    return True\n"
        "            for (vx2, vy2, vsz2, vdr2, vp2) in vg2:\n"
        "                d_sv = max(0.5 * (w1 + vsz2) + clr + EPS, 0.5 * (w1 + vdr2) + rules.min_hole_clearance + EPS)\n"
        "                if vx2 + d_sv < b1[0] or vx2 - d_sv > b1[2] or vy2 + d_sv < b1[1] or vy2 - d_sv > b1[3]:\n"
        "                    continue\n"
        "                if ls1.distance(vp2) < d_sv:\n"
        "                    return True\n"
        "        for (vx1, vy1, vsz1, vdr1, vp1) in vg1:\n"
        "            for (_lay2, w2, ls2, b2) in sg2:\n"
        "                d_vs = max(0.5 * (vsz1 + w2) + clr + EPS, 0.5 * (vdr1 + w2) + rules.min_hole_clearance + EPS)\n"
        "                if vx1 + d_vs < b2[0] or vx1 - d_vs > b2[2] or vy1 + d_vs < b2[1] or vy1 - d_vs > b2[3]:\n"
        "                    continue\n"
        "                if vp1.distance(ls2) < d_vs:\n"
        "                    return True\n"
        "            for (vx2, vy2, vsz2, vdr2, _vp2) in vg2:\n"
        "                d_cu = 0.5 * (vsz1 + vsz2) + clr + EPS\n"
        "                d_hh = 0.5 * (vdr1 + vdr2) + rules.min_hole_to_hole + EPS\n"
        "                if math.hypot(vx1 - vx2, vy1 - vy2) < max(d_cu, d_hh):\n"
        "                    return True\n"
        "        return False\n",
        "    _g3_conflict_margin = (\n"
        "        max(rule_ctx.max_via_diameter(), rule_ctx.max_track_width())\n"
        "        + rule_ctx.max_clearance()\n"
        "        + max(rule_ctx.hole_clearance, rule_ctx.hole_to_hole)\n"
        "        + 2.0 * max(0.0, rule_ctx.pad_to_mask_clearance)\n"
        "        + max(0.0, rule_ctx.solder_mask_min_width)\n"
        "        + 2 * EPS\n"
        "    )\n"
        "\n"
        "    def routes_conflict(\n"
        "        n1: str, r1: Tuple[List[TrackSeg], List[ViaItem], float],\n"
        "        n2: str, r2: Tuple[List[TrackSeg], List[ViaItem], float],\n"
        "    ) -> bool:\n"
        "        segs1, vias1, _ = r1\n"
        "        segs2, vias2, _ = r2\n"
        "        if n1 == n2:\n"
        "            for v1 in vias1:\n"
        "                for v2 in vias2:\n"
        "                    d = math.hypot(v1.x - v2.x, v1.y - v2.y)\n"
        "                    if 1e-4 < d < 0.5 * (v1.drill + v2.drill) + rule_ctx.hole_to_hole + EPS:\n"
        "                        return True\n"
        "            return False\n"
        "        margin = _g3_conflict_margin\n"
        "        xs1 = [s.x0 for s in segs1] + [s.x1 for s in segs1] + [v.x for v in vias1]\n"
        "        ys1 = [s.y0 for s in segs1] + [s.y1 for s in segs1] + [v.y for v in vias1]\n"
        "        xs2 = [s.x0 for s in segs2] + [s.x1 for s in segs2] + [v.x for v in vias2]\n"
        "        ys2 = [s.y0 for s in segs2] + [s.y1 for s in segs2] + [v.y for v in vias2]\n"
        "        if not xs1 or not xs2:\n"
        "            return False\n"
        "        if (max(xs1) + margin < min(xs2) or max(xs2) + margin < min(xs1)\n"
        "                or max(ys1) + margin < min(ys2) or max(ys2) + margin < min(ys1)):\n"
        "            return False\n"
        "        for s1 in segs1:\n"
        "            l1 = LineString([(s1.x0, s1.y0), (s1.x1, s1.y1)])\n"
        "            for s2 in segs2:\n"
        "                if s1.layer != s2.layer:\n"
        "                    continue\n"
        "                req_ss = 0.5 * (s1.width + s2.width) + rule_ctx.pair_clearance(n1, n2, layer=s1.layer) + EPS\n"
        "                if l1.distance(LineString([(s2.x0, s2.y0), (s2.x1, s2.y1)])) < req_ss:\n"
        "                    return True\n"
        "            for v2 in vias2:\n"
        "                d_sv = via_track_required_distance(n2, v2.size, v2.drill, n1, s1.width, s1.layer, rule_ctx, eps=EPS)\n"
        "                if l1.distance(Point(v2.x, v2.y)) < d_sv:\n"
        "                    return True\n"
        "        for v1 in vias1:\n"
        "            p1_pt = Point(v1.x, v1.y)\n"
        "            for s2 in segs2:\n"
        "                d_vs = via_track_required_distance(n1, v1.size, v1.drill, n2, s2.width, s2.layer, rule_ctx, eps=EPS)\n"
        "                if p1_pt.distance(LineString([(s2.x0, s2.y0), (s2.x1, s2.y1)])) < d_vs:\n"
        "                    return True\n"
        "            for v2 in vias2:\n"
        "                req_vv = via_via_required_distance(n1, v1.size, v1.drill, n2, v2.size, v2.drill, rule_ctx, eps=EPS)\n"
        "                if math.hypot(v1.x - v2.x, v1.y - v2.y) < req_vv:\n"
        "                    return True\n"
        "        return False\n"
        "\n"
        "    # Memoize pairwise conflict decisions across feedback iterations\n"
        "    conflict_cache: Dict[Tuple[int, int, int, int], bool] = {}\n"
        "\n"
        "    def _routes_conflict_fast(s1: int, c1: int, s2: int, c2: int) -> bool:\n"
        "        n1, n2 = subnets[s1][0], subnets[s2][0]\n"
        "        bb1, sg1, vg1 = cand_geoms[s1][c1]\n"
        "        bb2, sg2, vg2 = cand_geoms[s2][c2]\n"
        "        if n1 == n2:\n"
        "            for (x1, y1, _sz1, dr1, _p1) in vg1:\n"
        "                for (x2, y2, _sz2, dr2, _p2) in vg2:\n"
        "                    d = math.hypot(x1 - x2, y1 - y2)\n"
        "                    if 1e-4 < d < 0.5 * (dr1 + dr2) + rule_ctx.hole_to_hole + EPS:\n"
        "                        return True\n"
        "            return False\n"
        "        margin = _g3_conflict_margin\n"
        "        if (bb1[2] + margin < bb2[0] or bb2[2] + margin < bb1[0]\n"
        "                or bb1[3] + margin < bb2[1] or bb2[3] + margin < bb1[1]):\n"
        "            return False\n"
        "        for (lay1, w1, ls1, b1) in sg1:\n"
        "            for (lay2, w2, ls2, b2) in sg2:\n"
        "                if lay1 != lay2:\n"
        "                    continue\n"
        "                req = 0.5 * (w1 + w2) + rule_ctx.pair_clearance(n1, n2, layer=lay1) + EPS\n"
        "                if b1[2] + req < b2[0] or b2[2] + req < b1[0] or b1[3] + req < b2[1] or b2[3] + req < b1[1]:\n"
        "                    continue\n"
        "                if ls1.distance(ls2) < req:\n"
        "                    return True\n"
        "            for (vx2, vy2, vsz2, vdr2, vp2) in vg2:\n"
        "                d_sv = via_track_required_distance(n2, vsz2, vdr2, n1, w1, lay1, rule_ctx, eps=EPS)\n"
        "                if vx2 + d_sv < b1[0] or vx2 - d_sv > b1[2] or vy2 + d_sv < b1[1] or vy2 - d_sv > b1[3]:\n"
        "                    continue\n"
        "                if ls1.distance(vp2) < d_sv:\n"
        "                    return True\n"
        "        for (vx1, vy1, vsz1, vdr1, vp1) in vg1:\n"
        "            for (lay2, w2, ls2, b2) in sg2:\n"
        "                d_vs = via_track_required_distance(n1, vsz1, vdr1, n2, w2, lay2, rule_ctx, eps=EPS)\n"
        "                if vx1 + d_vs < b2[0] or vx1 - d_vs > b2[2] or vy1 + d_vs < b2[1] or vy1 - d_vs > b2[3]:\n"
        "                    continue\n"
        "                if vp1.distance(ls2) < d_vs:\n"
        "                    return True\n"
        "            for (vx2, vy2, vsz2, vdr2, _vp2) in vg2:\n"
        "                req_vv = via_via_required_distance(n1, vsz1, vdr1, n2, vsz2, vdr2, rule_ctx, eps=EPS)\n"
        "                if math.hypot(vx1 - vx2, vy1 - vy2) < req_vv:\n"
        "                    return True\n"
        "        return False\n",
        "routes_conflict_g3_g4",
    )

    # 12. Spatial index init, cand_spoke_blocks init, CP-SAT build/prune/thermal/warmstart, and deadline propagation
    src = _patch_once(
        src,
        "    reextract_targets: Set[int] = set(range(len(subnets)))\n"
        "    blocker_corridor_pen: Dict[int, np.ndarray] = {}\n"
        "    for fb in range(max_fb_iters):\n"
        "        feedback_iters = fb + 1\n"
        "        t_cg0 = time.perf_counter()\n"
        "        for si in sorted(reextract_targets):\n"
        "            nname, p0, p1 = subnets[si]\n"
        "            use_hist = history_grid\n"
        "            if si in blocker_corridor_pen:\n"
        "                use_hist = history_grid + blocker_corridor_pen[si]\n"
        "            # Adaptive circuit-field controller: preserve full field guidance through fb < max_fb_iters-1\n"
        "            # and inject geodesic (gw=0.0) candidates on the final feedback round if any subnet remains unrouted\n"
        "            gw_fb = 0.35 if fb < max_fb_iters - 1 else 0.0\n"
        "            new_c = extract_candidates_for_subnet(\n"
        "                si, nname, p0, p1, use_hist, k_paths=k_paths_init if fb == 0 else k_paths_fb,\n"
        "                guidance_weight=gw_fb,\n"
        "            )\n"
        "            for cand in new_c:\n"
        "                sig = _cand_signature(cand)\n"
        "                if sig not in cand_sigs[si]:\n"
        "                    cand_sigs[si].add(sig)\n"
        "                    cand_pool[si].append(cand)\n"
        "                    cand_geoms[si].append(_build_cand_geom(cand))\n"
        "        candidate_gen_ms += (time.perf_counter() - t_cg0) * 1000.0\n"
        "\n"
        "        # Build exact CP-SAT model + conflict exclusions\n"
        "        t_cb0 = time.perf_counter()\n"
        "        model = cp_model.CpModel()\n"
        "        x_vars: List[List[cp_model.IntVar]] = []\n"
        "        unrouted_vars: List[cp_model.IntVar] = []\n"
        "        obj_terms = []\n"
        "\n"
        "        for si in range(len(subnets)):\n"
        "            kv = []\n"
        "            for ci, (_s, _v, cost) in enumerate(cand_pool[si]):\n"
        "                var = model.NewBoolVar(f\"r_{si}_{ci}\")\n"
        "                kv.append(var)\n"
        "                obj_terms.append(int(round(cost * 100)) * var)\n"
        "            unr = model.NewBoolVar(f\"unr_{si}\")\n"
        "            unrouted_vars.append(unr)\n"
        "            model.Add(sum(kv) + unr == 1)\n"
        "            obj_terms.append(1_000_000 * unr)\n"
        "            x_vars.append(kv)\n"
        "\n"
        "        for s1 in range(len(subnets)):\n"
        "            for s2 in range(s1 + 1, len(subnets)):\n"
        "                for c1 in range(len(cand_pool[s1])):\n"
        "                    for c2 in range(len(cand_pool[s2])):\n"
        "                        if check_conflict_cached(s1, c1, s2, c2):\n"
        "                            model.Add(x_vars[s1][c1] + x_vars[s2][c2] <= 1)\n"
        "\n"
        "        model.Minimize(sum(obj_terms))\n"
        "        conflict_build_ms += (time.perf_counter() - t_cb0) * 1000.0\n"
        "\n"
        "        t_cp0 = time.perf_counter()\n"
        "        solver = cp_model.CpSolver()\n"
        "        solver.parameters.max_time_in_seconds = cpsat_time_limit_s\n"
        "        solver.parameters.num_search_workers = 4\n"
        "        solver.parameters.random_seed = seed\n"
        "        status = solver.Solve(model)\n"
        "        last_cpsat_status = solver.StatusName(status)\n"
        "        cpsat_ms += (time.perf_counter() - t_cp0) * 1000.0\n"
        "\n"
        "        unrouted_indices: List[int] = []\n"
        "        if status in (cp_model.OPTIMAL, cp_model.FEASIBLE):\n"
        "            for si in range(len(subnets)):\n"
        "                chosen = None\n"
        "                chosen_ci = None\n"
        "                for ci, var in enumerate(x_vars[si]):\n"
        "                    if solver.Value(var) == 1:\n"
        "                        chosen = cand_pool[si][ci]\n"
        "                        chosen_ci = ci\n"
        "                        break\n"
        "                best_selection[si] = chosen\n"
        "                best_sel_idx[si] = chosen_ci\n"
        "                if chosen is None:\n"
        "                    unrouted_indices.append(si)\n",
        "    _conflict_margin = _g3_conflict_margin\n"
        "    spatial_index = SpatialConflictIndex(_conflict_margin) if cfg.enable_spatial_index else None\n"
        "    cand_spoke_blocks: List[List[FrozenSet[int]]] = [[] for _ in range(len(subnets))]\n"
        "    _new_cands_queue: List[Tuple[int, int]] = []\n"
        "    cpsat_pruned_total = 0\n"
        "    cpsat_cliques_total = 0\n"
        "    prev_best_sel_idx: List[Optional[int]] = [None] * len(subnets)\n"
        "    blocker_corridor_sparse: Dict[int, Dict[int, float]] = {}\n"
        "    reextract_targets: Set[int] = set(range(len(subnets)))\n"
        "    blocker_corridor_pen: Dict[int, np.ndarray] = {}\n"
        "    _run_t0_mono = time.monotonic()\n"
        "    _total_run_budget_s = max(1.0, (wall_deadline - _run_t0_mono)) if wall_deadline is not None else 120.0\n"
        "    _is_dense_board = (len(subnets) >= 50) or (len(route_layers) >= 4)\n"
        "    _cleanup_reserve_s = min(10.0, max(3.5, 0.30 * _total_run_budget_s)) if (cfg.enable_dense_astar_budget_guard and _is_dense_board and wall_deadline is not None) else 0.0\n"
        "    _use_clk_rp_guard = bool(cfg.enable_clock_return_path_guard and len(route_layers) == 2 and route_layers[0] == 'F.Cu' and route_layers[1] == 'B.Cu')\n"
        "    def _is_clk_rp_net(_nm: str) -> bool:\n"
        "        _u = (_nm or '').upper()\n"
        "        return any(_tok in _u for _tok in ('SCK', 'SCLK', 'CLK', 'CLOCK', 'OSCI', 'OSCO', 'XTAL'))\n"
        "    _clk_rp_bcu_sparse: Dict[int, float] = {}\n"
        "    _clk_rp_bcu_arr = np.zeros((n_lay, ny, nx), dtype=np.float64) if (_use_clk_rp_guard and not (use_fast and cfg.enable_astar_noalloc)) else None\n"
        "    for fb in range(max_fb_iters):\n"
        "        _cur_fb_iter = fb\n"
        "        if _past_deadline():\n"
        "            break\n"
        "        if fb >= 1 and _cleanup_reserve_s > 0.0 and wall_deadline is not None and (wall_deadline - time.monotonic()) <= _cleanup_reserve_s:\n"
        "            break\n"
        "        feedback_iters = fb + 1\n"
        "        t_cg0 = time.perf_counter()\n"
        "        _cp_reserve_s = (min(6.0, max(2.5, 0.20 * _total_run_budget_s)) + _cleanup_reserve_s) if (cfg.enable_dense_astar_budget_guard and _is_dense_board and fb == 0 and wall_deadline is not None) else (_cleanup_reserve_s if (fb >= 1 and _cleanup_reserve_s > 0.0) else 0.0)\n"
        "        if cfg.enable_dense_astar_budget_guard and _is_dense_board and fb == 0:\n"
        "            _ordered_targets = sorted(reextract_targets, key=lambda _i: (0 if (_use_clk_rp_guard and _is_clk_rp_net(subnets[_i][0])) else 1, abs(subnets[_i][1].x - subnets[_i][2].x) + abs(subnets[_i][1].y - subnets[_i][2].y)))\n"
        "        elif _use_clk_rp_guard and fb == 0:\n"
        "            _ordered_targets = sorted(reextract_targets, key=lambda _i: (0 if _is_clk_rp_net(subnets[_i][0]) else 1, _i))\n"
        "        else:\n"
        "            _ordered_targets = sorted(reextract_targets)\n"
        "        for si in _ordered_targets:\n"
        "            if _past_deadline():\n"
        "                break\n"
        "            if _cp_reserve_s > 0.0 and wall_deadline is not None and (wall_deadline - time.monotonic()) <= _cp_reserve_s:\n"
        "                break\n"
        "            nname, p0, p1 = subnets[si]\n"
        "            _is_clk_cur = _use_clk_rp_guard and _is_clk_rp_net(nname)\n"
        "            _cur_use_zero_hist = False\n"
        "            if use_fast and cfg.enable_astar_noalloc:\n"
        "                _b_sp = blocker_corridor_sparse.get(si)\n"
        "                if _use_clk_rp_guard and fb >= 1 and not _is_clk_cur and _clk_rp_bcu_sparse:\n"
        "                    if _b_sp:\n"
        "                        _merged_sp = dict(_clk_rp_bcu_sparse)\n"
        "                        for _k_sp, _v_sp in _b_sp.items():\n"
        "                            _merged_sp[_k_sp] = max(_merged_sp.get(_k_sp, 0.0), _v_sp)\n"
        "                        _cur_bpen_sparse = _merged_sp\n"
        "                    else:\n"
        "                        _cur_bpen_sparse = _clk_rp_bcu_sparse\n"
        "                else:\n"
        "                    _cur_bpen_sparse = _b_sp\n"
        "                use_hist = history_grid\n"
        "            else:\n"
        "                _cur_bpen_sparse = None\n"
        "                use_hist = history_grid\n"
        "                if si in blocker_corridor_pen:\n"
        "                    use_hist = use_hist + blocker_corridor_pen[si]\n"
        "                if _clk_rp_bcu_arr is not None and not _is_clk_cur:\n"
        "                    use_hist = use_hist + _clk_rp_bcu_arr\n"
        "            gw_fb = 0.35 if fb < max_fb_iters - 1 else 0.0\n"
        "            new_c = extract_candidates_for_subnet(\n"
        "                si, nname, p0, p1, use_hist, k_paths=(min(k_paths_init, 2) if (cfg.enable_dense_astar_budget_guard and _is_dense_board and fb == 0) else (k_paths_init if fb == 0 else k_paths_fb)),\n"
        "                guidance_weight=gw_fb,\n"
        "            )\n"
        "            if _is_clk_cur and new_c:\n"
        "                _best_clk_c = min(new_c, key=lambda _c: _c[2])\n"
        "                for _cseg in _best_clk_c[0]:\n"
        "                    if _cseg.layer == 'F.Cu':\n"
        "                        _n_pts_c = max(2, int(math.hypot(_cseg.x1 - _cseg.x0, _cseg.y1 - _cseg.y0) / pitch) + 1)\n"
        "                        for _tc in np.linspace(0.0, 1.0, _n_pts_c):\n"
        "                            _cix, _ciy = w2g(_cseg.x0 + _tc * (_cseg.x1 - _cseg.x0), _cseg.y0 + _tc * (_cseg.y1 - _cseg.y0))\n"
        "                            for _cdy in range(-3, 4):\n"
        "                                _cny = _ciy + _cdy\n"
        "                                if 0 <= _cny < ny:\n"
        "                                    _crow = _plane_sz + _cny * nx\n"
        "                                    for _cdx in range(-3, 4):\n"
        "                                        _cnx = _cix + _cdx\n"
        "                                        if 0 <= _cnx < nx:\n"
        "                                            if use_fast and cfg.enable_astar_noalloc:\n"
        "                                                _clk_rp_bcu_sparse[_crow + _cnx] = 60.0\n"
        "                                            elif _clk_rp_bcu_arr is not None:\n"
        "                                                _clk_rp_bcu_arr[1, _cny, _cnx] = 60.0\n"
        "            for cand in new_c:\n"
        "                if _use_clk_rp_guard:\n"
        "                    if _is_clk_cur:\n"
        "                        _bcu_l = sum(math.hypot(_sg.x1 - _sg.x0, _sg.y1 - _sg.y0) for _sg in cand[0] if _sg.layer == 'B.Cu')\n"
        "                        if _bcu_l > 1e-3:\n"
        "                            cand = (cand[0], cand[1], float(cand[2]) + 5000.0 + 50.0 * _bcu_l)\n"
        "                    elif nname != 'GND' and _clk_rp_bcu_sparse:\n"
        "                        _bh = 0\n"
        "                        for _sg in cand[0]:\n"
        "                            if _sg.layer == 'B.Cu':\n"
        "                                _npt_b = max(2, int(math.hypot(_sg.x1 - _sg.x0, _sg.y1 - _sg.y0) / pitch) + 1)\n"
        "                                for _tb in np.linspace(0.0, 1.0, _npt_b):\n"
        "                                    _bx, _by = w2g(_sg.x0 + _tb * (_sg.x1 - _sg.x0), _sg.y0 + _tb * (_sg.y1 - _sg.y0))\n"
        "                                    if (_plane_sz + _by * nx + _bx) in _clk_rp_bcu_sparse:\n"
        "                                        _bh += 1\n"
        "                                        break\n"
        "                        if _bh > 0:\n"
        "                            cand = (cand[0], cand[1], float(cand[2]) + 200.0 * _bh)\n"
        "                sig = _cand_signature(cand)\n"
        "                if sig not in cand_sigs[si]:\n"
        "                    cand_sigs[si].add(sig)\n"
        "                    ci_new = len(cand_pool[si])\n"
        "                    cand_pool[si].append(cand)\n"
        "                    cg_new = _build_cand_geom(cand)\n"
        "                    cand_geoms[si].append(cg_new)\n"
        "                    cand_spoke_blocks[si].append(_compute_route_spoke_blocks(nname, cand[0], cand[1]))\n"
        "                    _new_cands_queue.append((si, ci_new))\n"
        "        candidate_gen_ms += (time.perf_counter() - t_cg0) * 1000.0\n"
        "\n"
        "        # Build exact CP-SAT model + conflict exclusions\n"
        "        t_cb0 = time.perf_counter()\n"
        "        if spatial_index is not None:\n"
        "            for (si_n, ci_n) in _new_cands_queue:\n"
        "                spatial_index.add_candidate(si_n, ci_n, cand_geoms[si_n][ci_n], check_conflict_cached)\n"
        "            _new_cands_queue.clear()\n"
        "            conflict_adj_cur = spatial_index.adj\n"
        "        else:\n"
        "            _new_cands_queue.clear()\n"
        "            conflict_adj_cur = {}\n"
        "            if cfg.enable_cpsat_prune:\n"
        "                for s1 in range(len(subnets)):\n"
        "                    for s2 in range(s1 + 1, len(subnets)):\n"
        "                        for c1 in range(len(cand_pool[s1])):\n"
        "                            for c2 in range(len(cand_pool[s2])):\n"
        "                                if check_conflict_cached(s1, c1, s2, c2):\n"
        "                                    conflict_adj_cur.setdefault((s1, c1), set()).add((s2, c2))\n"
        "                                    conflict_adj_cur.setdefault((s2, c2), set()).add((s1, c1))\n"
        "\n"
        "        if cfg.enable_cpsat_prune:\n"
        "            active_indices, dom_map, n_pruned = dominance_prune_candidates(\n"
        "                len(subnets), cand_pool, conflict_adj_cur,\n"
        "                cand_spoke_blocks if cfg.enable_thermal_guard else None,\n"
        "            )\n"
        "            cpsat_pruned_total += n_pruned\n"
        "        else:\n"
        "            active_indices = [list(range(len(cand_pool[si]))) for si in range(len(subnets))]\n"
        "            dom_map = {}\n"
        "\n"
        "        model = cp_model.CpModel()\n"
        "        x_vars: List[List[cp_model.IntVar]] = []\n"
        "        var_by_node: Dict[Tuple[int, int], cp_model.IntVar] = {}\n"
        "        unrouted_vars: List[cp_model.IntVar] = []\n"
        "        obj_terms = []\n"
        "\n"
        "        for si in range(len(subnets)):\n"
        "            kv = []\n"
        "            _si_nname = subnets[si][0]\n"
        "            _si_is_clk = _use_clk_rp_guard and _is_clk_rp_net(_si_nname)\n"
        "            for ci in active_indices[si]:\n"
        "                _s, _v, cost = cand_pool[si][ci]\n"
        "                _eff_cost = float(cost)\n"
        "                if _use_clk_rp_guard:\n"
        "                    if _si_is_clk:\n"
        "                        _bcu_len = sum(math.hypot(_sg.x1 - _sg.x0, _sg.y1 - _sg.y0) for _sg in _s if _sg.layer == 'B.Cu')\n"
        "                        if _bcu_len > 1e-3:\n"
        "                            _eff_cost += 5000.0 + 50.0 * _bcu_len\n"
        "                    elif _si_nname != 'GND' and _clk_rp_bcu_sparse:\n"
        "                        _bcu_hits = 0\n"
        "                        for _sg in _s:\n"
        "                            if _sg.layer == 'B.Cu':\n"
        "                                _mx, _my = w2g(0.5 * (_sg.x0 + _sg.x1), 0.5 * (_sg.y0 + _sg.y1))\n"
        "                                if (_plane_sz + _my * nx + _mx) in _clk_rp_bcu_sparse:\n"
        "                                    _bcu_hits += 1\n"
        "                        if _bcu_hits > 0:\n"
        "                            _eff_cost += 200.0 * _bcu_hits\n"
        "                var = model.NewBoolVar(f\"r_{si}_{ci}\")\n"
        "                kv.append(var)\n"
        "                var_by_node[(si, ci)] = var\n"
        "                obj_terms.append(int(round(_eff_cost * 100)) * var)\n"
        "            unr = model.NewBoolVar(f\"unr_{si}\")\n"
        "            unrouted_vars.append(unr)\n"
        "            if cfg.enable_cpsat_prune:\n"
        "                model.AddExactlyOne(kv + [unr])\n"
        "            else:\n"
        "                model.Add(sum(kv) + unr == 1)\n"
        "            obj_terms.append(1_000_000 * unr)\n"
        "            x_vars.append(kv)\n"
        "\n"
        "        if cfg.enable_cpsat_prune:\n"
        "            cliques = cover_conflicts_with_cliques(set(var_by_node.keys()), conflict_adj_cur)\n"
        "            cpsat_cliques_total += len(cliques)\n"
        "            for clq in cliques:\n"
        "                model.AddAtMostOne([var_by_node[n] for n in clq])\n"
        "            # Warm-start via AddHint across feedback rounds\n"
        "            if fb > 0:\n"
        "                for si in range(len(subnets)):\n"
        "                    prev_ci = prev_best_sel_idx[si]\n"
        "                    if prev_ci is not None and (si, prev_ci) not in var_by_node:\n"
        "                        prev_ci = dom_map.get((si, prev_ci))\n"
        "                    if prev_ci is not None and (si, prev_ci) in var_by_node:\n"
        "                        model.AddHint(unrouted_vars[si], 0)\n"
        "                        for ci_a, var_a in zip(active_indices[si], x_vars[si]):\n"
        "                            model.AddHint(var_a, 1 if ci_a == prev_ci else 0)\n"
        "                    else:\n"
        "                        model.AddHint(unrouted_vars[si], 1)\n"
        "                        for var_a in x_vars[si]:\n"
        "                            model.AddHint(var_a, 0)\n"
        "        elif spatial_index is not None:\n"
        "            for (n1, n2) in spatial_index.edges:\n"
        "                v1 = var_by_node.get(n1)\n"
        "                v2 = var_by_node.get(n2)\n"
        "                if v1 is not None and v2 is not None:\n"
        "                    model.Add(v1 + v2 <= 1)\n"
        "        else:\n"
        "            for s1 in range(len(subnets)):\n"
        "                for s2 in range(s1 + 1, len(subnets)):\n"
        "                    for c1 in range(len(cand_pool[s1])):\n"
        "                        for c2 in range(len(cand_pool[s2])):\n"
        "                            if check_conflict_cached(s1, c1, s2, c2):\n"
        "                                model.Add(x_vars[s1][c1] + x_vars[s2][c2] <= 1)\n"
        "\n"
        "        # Step 10.1: CP-SAT thermal spoke-survival constraints (sum y_{p,k} >= 2 for |S_open| >= 3)\n"
        "        if thermal_ctx is not None and thermal_ctx.soft_groups:\n"
        "            spoke_blockers: Dict[int, List[cp_model.IntVar]] = {}\n"
        "            for (si_b, ci_b), var_b in var_by_node.items():\n"
        "                sblks = cand_spoke_blocks[si_b][ci_b]\n"
        "                if sblks:\n"
        "                    for sid in sblks:\n"
        "                        spoke_blockers.setdefault(sid, []).append(var_b)\n"
        "            for grp_t in thermal_ctx.soft_groups:\n"
        "                if not any(sp.spoke_id in spoke_blockers for sp in grp_t.open_spokes):\n"
        "                    continue\n"
        "                y_vars = []\n"
        "                for sp in grp_t.open_spokes:\n"
        "                    yv = model.NewBoolVar(f\"th_{grp_t.group_id}_{sp.spoke_id}\")\n"
        "                    y_vars.append(yv)\n"
        "                    for bvar in spoke_blockers.get(sp.spoke_id, ()):\n"
        "                        model.Add(yv + bvar <= 1)\n"
        "                model.Add(sum(y_vars) >= grp_t.zone.min_spoke_count)\n"
        "\n"
        "        model.Minimize(sum(obj_terms))\n"
        "        conflict_build_ms += (time.perf_counter() - t_cb0) * 1000.0\n"
        "\n"
        "        t_cp0 = time.perf_counter()\n"
        "        _has_any_sel = any(s is not None for s in best_selection)\n"
        "        _has_any_cand = any(len(cp) > 0 for cp in cand_pool)\n"
        "        if _past_deadline() and not (cfg.enable_dense_astar_budget_guard and not _has_any_sel and _has_any_cand):\n"
        "            last_cpsat_status = \"DEADLINE_EXCEEDED\"\n"
        "            break\n"
        "        solver = cp_model.CpSolver()\n"
        "        _cp_lim = float(cpsat_time_limit_s)\n"
        "        if wall_deadline is not None:\n"
        "            _rem_cp = wall_deadline - time.monotonic() - (_cleanup_reserve_s if fb >= 1 else 0.0)\n"
        "            if _rem_cp <= 0.05:\n"
        "                if cfg.enable_dense_astar_budget_guard and not _has_any_sel and _has_any_cand:\n"
        "                    _cp_lim = min(_cp_lim, 2.0)\n"
        "                else:\n"
        "                    _deadline_exceeded = True\n"
        "                    last_cpsat_status = \"DEADLINE_EXCEEDED\"\n"
        "                    break\n"
        "            else:\n"
        "                _cp_lim = min(_cp_lim, max(0.05, _rem_cp))\n"
        "        solver.parameters.max_time_in_seconds = _cp_lim\n"
        "        solver.parameters.num_search_workers = 4\n"
        "        solver.parameters.random_seed = seed\n"
        "        status = solver.Solve(model)\n"
        "        last_cpsat_status = solver.StatusName(status)\n"
        "        cpsat_ms += (time.perf_counter() - t_cp0) * 1000.0\n"
        "\n"
        "        unrouted_indices: List[int] = []\n"
        "        if status in (cp_model.OPTIMAL, cp_model.FEASIBLE):\n"
        "            for si in range(len(subnets)):\n"
        "                chosen = None\n"
        "                chosen_ci = None\n"
        "                for ci_orig, var in zip(active_indices[si], x_vars[si]):\n"
        "                    if solver.Value(var) == 1:\n"
        "                        chosen = cand_pool[si][ci_orig]\n"
        "                        chosen_ci = ci_orig\n"
        "                        break\n"
        "                best_selection[si] = chosen\n"
        "                best_sel_idx[si] = chosen_ci\n"
        "                prev_best_sel_idx[si] = chosen_ci\n"
        "                if chosen is None:\n"
        "                    unrouted_indices.append(si)\n",
        "cpsat_spatial_prune_thermal",
    )

    # 12b. Targeted return-path crossing re-extraction on 2-layer boards when clock F.Cu is crossed on B.Cu
    src = _patch_once(
        src,
        "        if not unrouted_indices:\n"
        "            break\n",
        "        if not unrouted_indices:\n"
        "            _rp_cross_reext: Set[int] = set()\n"
        "            if _use_clk_rp_guard and fb < 2:\n"
        "                _clk_rp_bcu_sparse.clear()\n"
        "                for _si_ck, _sel_ck in enumerate(best_selection):\n"
        "                    if _sel_ck is not None and _is_clk_rp_net(subnets[_si_ck][0]):\n"
        "                        for _cseg in _sel_ck[0]:\n"
        "                            if _cseg.layer == 'F.Cu':\n"
        "                                _n_pts_c = max(2, int(math.hypot(_cseg.x1 - _cseg.x0, _cseg.y1 - _cseg.y0) / pitch) + 1)\n"
        "                                for _tc in np.linspace(0.0, 1.0, _n_pts_c):\n"
        "                                    _cix, _ciy = w2g(_cseg.x0 + _tc * (_cseg.x1 - _cseg.x0), _cseg.y0 + _tc * (_cseg.y1 - _cseg.y0))\n"
        "                                    for _cdy in range(-3, 4):\n"
        "                                        _cny = _ciy + _cdy\n"
        "                                        if 0 <= _cny < ny:\n"
        "                                            _crow = _plane_sz + _cny * nx\n"
        "                                            for _cdx in range(-3, 4):\n"
        "                                                _cnx = _cix + _cdx\n"
        "                                                if 0 <= _cnx < nx:\n"
        "                                                    _clk_rp_bcu_sparse[_crow + _cnx] = 80.0\n"
        "                if _clk_rp_bcu_sparse:\n"
        "                    for _si_nc, _sel_nc in enumerate(best_selection):\n"
        "                        if _sel_nc is None or _is_clk_rp_net(subnets[_si_nc][0]) or subnets[_si_nc][0] == 'GND':\n"
        "                            continue\n"
        "                        for _sg in _sel_nc[0]:\n"
        "                            if _sg.layer == 'B.Cu':\n"
        "                                _npt_b = max(2, int(math.hypot(_sg.x1 - _sg.x0, _sg.y1 - _sg.y0) / pitch) + 1)\n"
        "                                for _tb in np.linspace(0.0, 1.0, _npt_b):\n"
        "                                    _bx, _by = w2g(_sg.x0 + _tb * (_sg.x1 - _sg.x0), _sg.y0 + _tb * (_sg.y1 - _sg.y0))\n"
        "                                    if (_plane_sz + _by * nx + _bx) in _clk_rp_bcu_sparse:\n"
        "                                        _rp_cross_reext.add(_si_nc)\n"
        "                                        break\n"
        "            if _rp_cross_reext:\n"
        "                reextract_targets = _rp_cross_reext\n"
        "                continue\n"
        "            break\n",
        "clk_rp_crossing_reextract",
    )

    # 13. Keep _hist_flat and blocker_corridor_sparse synchronized during feedback penalty updates
    src = _patch_once(
        src,
        "        blocker_corridor_pen = {}\n"
        "        if fix_blocker_reextract:\n"
        "            # Identify direct blocking subnets whose selected route conflicts with\n"
        "            # candidates of any unrouted subnet, and re-extract them while penalizing\n"
        "            # the unrouted subnet's shortest candidate corridor so blockers yield space.\n"
        "            blocker_to_unrouted: Dict[int, Set[int]] = {}\n"
        "            for ui in unrouted_indices:\n"
        "                for ci_u in range(len(cand_pool[ui])):\n"
        "                    for sj in range(len(subnets)):\n"
        "                        sel_cj = best_sel_idx[sj]\n"
        "                        if sj == ui or sel_cj is None:\n"
        "                            continue\n"
        "                        if check_conflict_cached(ui, ci_u, sj, sel_cj):\n"
        "                            blocker_indices.add(sj)\n"
        "                            blocker_to_unrouted.setdefault(sj, set()).add(ui)\n"
        "            for sj, u_set in blocker_to_unrouted.items():\n"
        "                bpen = np.zeros((n_lay, ny, nx), dtype=np.float64)\n"
        "                for ui in u_set:\n"
        "                    if not cand_pool[ui]:\n"
        "                        continue\n"
        "                    best_u_cand = min(cand_pool[ui], key=lambda c: c[2])\n"
        "                    for seg in best_u_cand[0]:\n"
        "                        li = route_layers.index(seg.layer) if seg.layer in route_layers else 0\n"
        "                        n_pts = max(2, int(math.hypot(seg.x1 - seg.x0, seg.y1 - seg.y0) / pitch) + 1)\n"
        "                        for t in np.linspace(0.0, 1.0, n_pts):\n"
        "                            ix, iy = w2g(seg.x0 + t * (seg.x1 - seg.x0), seg.y0 + t * (seg.y1 - seg.y0))\n"
        "                            for dy_h in range(-2, 3):\n"
        "                                for dx_h in range(-2, 3):\n"
        "                                    nx_i, ny_i = ix + dx_h, iy + dy_h\n"
        "                                    if 0 <= nx_i < nx and 0 <= ny_i < ny:\n"
        "                                        bpen[li, ny_i, nx_i] = max(bpen[li, ny_i, nx_i], 35.0)\n"
        "                blocker_corridor_pen[sj] = bpen\n"
        "            reextract_targets |= blocker_indices\n"
        "\n"
        "        for si, sel in enumerate(best_selection):\n"
        "            if sel is None:\n"
        "                continue\n"
        "            pen_val = 12.0 if (fix_blocker_reextract and si in blocker_indices) else 5.0\n"
        "            for seg in sel[0]:\n"
        "                li = route_layers.index(seg.layer) if seg.layer in route_layers else 0\n"
        "                n_pts = max(2, int(math.hypot(seg.x1 - seg.x0, seg.y1 - seg.y0) / pitch) + 1)\n"
        "                for t in np.linspace(0.0, 1.0, n_pts):\n"
        "                    ix, iy = w2g(seg.x0 + t * (seg.x1 - seg.x0), seg.y0 + t * (seg.y1 - seg.y0))\n"
        "                    history_grid[li, iy, ix] += pen_val\n",
        "        blocker_corridor_pen = {}\n"
        "        blocker_corridor_sparse = {}\n"
        "        if fix_blocker_reextract:\n"
        "            blocker_to_unrouted: Dict[int, Set[int]] = {}\n"
        "            for ui in unrouted_indices:\n"
        "                for ci_u in range(len(cand_pool[ui])):\n"
        "                    for sj in range(len(subnets)):\n"
        "                        sel_cj = best_sel_idx[sj]\n"
        "                        if sj == ui or sel_cj is None:\n"
        "                            continue\n"
        "                        if check_conflict_cached(ui, ci_u, sj, sel_cj):\n"
        "                            blocker_indices.add(sj)\n"
        "                            blocker_to_unrouted.setdefault(sj, set()).add(ui)\n"
        "            for sj, u_set in blocker_to_unrouted.items():\n"
        "                if use_fast and cfg.enable_astar_noalloc:\n"
        "                    bsp: Dict[int, float] = {}\n"
        "                    for ui in u_set:\n"
        "                        if not cand_pool[ui]:\n"
        "                            continue\n"
        "                        best_u_cand = min(cand_pool[ui], key=lambda c: c[2])\n"
        "                        for seg in best_u_cand[0]:\n"
        "                            li = route_layers.index(seg.layer) if seg.layer in route_layers else 0\n"
        "                            li_off = li * _plane_sz\n"
        "                            n_pts = max(2, int(math.hypot(seg.x1 - seg.x0, seg.y1 - seg.y0) / pitch) + 1)\n"
        "                            for t in np.linspace(0.0, 1.0, n_pts):\n"
        "                                ix, iy = w2g(seg.x0 + t * (seg.x1 - seg.x0), seg.y0 + t * (seg.y1 - seg.y0))\n"
        "                                for dy_h in range(-2, 3):\n"
        "                                    ny_i = iy + dy_h\n"
        "                                    if 0 <= ny_i < ny:\n"
        "                                        row_i = li_off + ny_i * nx\n"
        "                                        for dx_h in range(-2, 3):\n"
        "                                            nx_i = ix + dx_h\n"
        "                                            if 0 <= nx_i < nx:\n"
        "                                                bsp[row_i + nx_i] = 35.0\n"
        "                    blocker_corridor_sparse[sj] = bsp\n"
        "                else:\n"
        "                    bpen = np.zeros((n_lay, ny, nx), dtype=np.float64)\n"
        "                    for ui in u_set:\n"
        "                        if not cand_pool[ui]:\n"
        "                            continue\n"
        "                        best_u_cand = min(cand_pool[ui], key=lambda c: c[2])\n"
        "                        for seg in best_u_cand[0]:\n"
        "                            li = route_layers.index(seg.layer) if seg.layer in route_layers else 0\n"
        "                            n_pts = max(2, int(math.hypot(seg.x1 - seg.x0, seg.y1 - seg.y0) / pitch) + 1)\n"
        "                            for t in np.linspace(0.0, 1.0, n_pts):\n"
        "                                ix, iy = w2g(seg.x0 + t * (seg.x1 - seg.x0), seg.y0 + t * (seg.y1 - seg.y0))\n"
        "                                for dy_h in range(-2, 3):\n"
        "                                    for dx_h in range(-2, 3):\n"
        "                                        nx_i, ny_i = ix + dx_h, iy + dy_h\n"
        "                                        if 0 <= nx_i < nx and 0 <= ny_i < ny:\n"
        "                                            bpen[li, ny_i, nx_i] = max(bpen[li, ny_i, nx_i], 35.0)\n"
        "                    blocker_corridor_pen[sj] = bpen\n"
        "            reextract_targets |= blocker_indices\n"
        "\n"
        "        for si, sel in enumerate(best_selection):\n"
        "            if sel is None:\n"
        "                continue\n"
        "            pen_val = 12.0 if (fix_blocker_reextract and si in blocker_indices) else 5.0\n"
        "            for seg in sel[0]:\n"
        "                li = route_layers.index(seg.layer) if seg.layer in route_layers else 0\n"
        "                n_pts = max(2, int(math.hypot(seg.x1 - seg.x0, seg.y1 - seg.y0) / pitch) + 1)\n"
        "                for t in np.linspace(0.0, 1.0, n_pts):\n"
        "                    ix, iy = w2g(seg.x0 + t * (seg.x1 - seg.x0), seg.y0 + t * (seg.y1 - seg.y0))\n"
        "                    history_grid[li, iy, ix] += pen_val\n"
        "                    if use_fast and cfg.enable_astar_noalloc:\n"
        "                        _hist_flat[li * _plane_sz + iy * nx + ix] += pen_val\n"
        "                        _hist_nonzero = True\n",
        "sparse_blocker_and_hist_sync",
    )

    # 14. Mark cleanup phase + deadline guards + track _placed_blocked_spokes + isolated-island stitching guard
    src = _patch_once(
        src,
        "    # Step 4: Post-CP-SAT sequential detailed cleanup for any residual open subnets\n"
        "    t_clean0 = time.perf_counter()\n"
        "    zero_hist = np.zeros((n_lay, ny, nx), dtype=np.float64)\n"
        "    for si, (nname, p0, p1) in enumerate(subnets):\n"
        "        if best_selection[si] is not None:\n"
        "            continue\n",
        "    # Step 4: Post-CP-SAT sequential detailed cleanup for any residual open subnets\n"
        "    t_clean0 = time.perf_counter()\n"
        "    _in_cleanup_phase = True\n"
        "    _cur_use_zero_hist = True\n"
        "    _cur_bpen_sparse = None\n"
        "    if thermal_ctx is not None and thermal_ctx.soft_spokes:\n"
        "        for si_p, sel_p in enumerate(best_selection):\n"
        "            if sel_p is not None:\n"
        "                _placed_blocked_spokes.update(_compute_route_spoke_blocks(subnets[si_p][0], sel_p[0], sel_p[1]))\n"
        "    zero_hist = np.zeros((n_lay, ny, nx), dtype=np.float64)\n"
        "    for si, (nname, p0, p1) in enumerate(subnets):\n"
        "        if _past_deadline():\n"
        "            break\n"
        "        if best_selection[si] is not None:\n"
        "            continue\n",
        "cleanup_phase_init",
    )

    src = _patch_once(
        src,
        "            for rip_list in trials:\n"
        "                saved_sel = list(best_selection)\n",
        "            for rip_list in trials:\n"
        "                if _past_deadline():\n"
        "                    break\n"
        "                saved_sel = list(best_selection)\n",
        "ripup_deadline_guard",
    )

    src = _patch_once(
        src,
        "    cleanup_ms = (time.perf_counter() - t_clean0) * 1000.0\n",
        "    thermal_stitch_vias_added = 0\n"
        "    if thermal_ctx is not None and not _past_deadline():\n"
        "        _t_st0 = time.perf_counter()\n"
        "        thermal_stitch_vias_added = _repair_isolated_thermal_islands(\n"
        "            board, thermal_ctx, placed_segs, placed_vias,\n"
        "            via_d, via_dr, min_via_d, min_via_dr,\n"
        "            via_clear_of_fixed, via_clear_of_placed,\n"
        "        )\n"
        "        thermal_guard_ms += (time.perf_counter() - _t_st0) * 1000.0\n"
        "    cleanup_ms = (time.perf_counter() - t_clean0) * 1000.0\n",
        "thermal_island_stitch",
    )

    # 15. Enrich returned meta with P10 stage breakdown, deadline status, and G3/G4 rule stats
    src = _patch_once(
        src,
        "            \"cleanup_ms\": round(cleanup_ms, 3),\n"
        "            \"total_ms\": round(elapsed * 1000.0, 3),\n"
        "        },\n",
        "            \"cleanup_ms\": round(cleanup_ms, 3),\n"
        "            \"pad_mask_ms\": round(pad_mask_ms, 3),\n"
        "            \"astar_ms\": round(astar_ms, 3),\n"
        "            \"thermal_guard_ms\": round(thermal_guard_ms, 3),\n"
        "            \"total_ms\": round(elapsed * 1000.0, 3),\n"
        "        },\n"
        "        \"p10_config\": cfg.to_dict(),\n"
        "        \"deadline_exceeded\": bool(_deadline_exceeded),\n"
        "        \"remaining_budget_s\": round(max(0.0, wall_deadline - time.monotonic()), 4) if wall_deadline is not None else None,\n"
        "        \"hard_constraints_applied\": bool(rule_ctx.hard_constraints_applied),\n"
        "        \"cpsat_pruned_cands\": cpsat_pruned_total,\n"
        "        \"cpsat_cliques\": cpsat_cliques_total,\n"
        "        \"thermal_guard_stats\": {\n"
        "            \"enabled\": bool(cfg.enable_thermal_guard),\n"
        "            \"expanded_zones\": len(thermal_ctx.zones) if thermal_ctx is not None else 0,\n"
        "            \"protected_pad_groups\": len(thermal_ctx.groups) if thermal_ctx is not None else 0,\n"
        "            \"hard_spokes\": len(thermal_ctx.hard_spokes) if thermal_ctx is not None else 0,\n"
        "            \"soft_spokes\": len(thermal_ctx.soft_spokes) if thermal_ctx is not None else 0,\n"
        "            \"stitch_vias_added\": thermal_stitch_vias_added,\n"
        "        },\n",
        "meta_enrichment",
    )

    ns: Dict[str, Any] = dict(real_board_eval.__dict__)
    ns.update(
        {
            "P10Config": P10Config,
            "PadRasterCache": PadRasterCache,
            "SpatialConflictIndex": SpatialConflictIndex,
            "build_thermal_guard_context": build_thermal_guard_context,
            "dominance_prune_candidates": dominance_prune_candidates,
            "cover_conflicts_with_cliques": cover_conflicts_with_cliques,
            "_repair_isolated_thermal_islands": _repair_isolated_thermal_islands,
            "get_board_rule_context": get_board_rule_context,
            "via_via_required_distance": via_via_required_distance,
            "via_pad_required_distances": via_pad_required_distances,
            "via_track_required_distance": via_track_required_distance,
        }
    )
    exec(compile(src, "<p10_router:runtime_patch>", "exec"), ns)
    _CACHED_P10_ROUTER = ns["_route_board_circuit_mechanics"]
    return _CACHED_P10_ROUTER


# =============================================================================
# Independent Python DRC + Thermal Check
# =============================================================================


def run_independent_drc_p10(
    pcb_path: str,
    pro_path: str,
    name: str,
    check_thermal: bool = True,
    *,
    dru_path: Optional[str] = None,
    hard_constraints: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Independent read-back Python DRC with G3 separated hole_clearance/hole_to_hole,
    netclass/DRU/pad clearance, solder_mask_bridge, G4 HARD constraints, and Step 10.1 thermal check.
    """
    b = load_kicad_board(name, pcb_path, pro_path, dru_path=dru_path)
    rctx = get_board_rule_context(b, hard_constraints=hard_constraints)
    TOL = 1e-3  # 1 micron numerical tolerance

    violations: List[str] = []
    hole_clearance_viols: List[str] = []
    mask_bridge_viols: List[str] = []

    # 1. Track width, edge clearance, keepouts
    for s in b.segments:
        req_tw = rctx.net_track_width(s.net_name)
        if req_tw > 0 and s.width + TOL < req_tw:
            violations.append(f"track_width({s.net_name}:{s.width:.4f}<{req_tw:.4f})")
        hw = 0.5 * s.width
        edge_c = rctx.copper_edge_clearance
        if (
            min(s.x0, s.x1) - hw + TOL < b.x_min + edge_c
            or max(s.x0, s.x1) + hw - TOL > b.x_max - edge_c
            or min(s.y0, s.y1) - hw + TOL < b.y_min + edge_c
            or max(s.y0, s.y1) + hw - TOL > b.y_max - edge_c
        ):
            violations.append(f"track_edge_clearance({s.net_name}@{s.layer})")
        ls = LineString([(s.x0, s.y0), (s.x1, s.y1)])
        for ko in b.keepouts:
            if ko.tracks_blocked and s.layer in ko.layers and ls.distance(ko.geom) + TOL < hw:
                violations.append(f"track_keepout({s.net_name}@{s.layer})")
        for cg_lyr, cg_poly in b.copper_graphics:
            if cg_lyr == s.layer:
                req_cg = hw + rctx.net_clearance(s.net_name, layer=s.layer)
                if ls.distance(cg_poly) + TOL < req_cg:
                    violations.append(f"track_copper_graphic_clr({s.net_name}@{s.layer})")

    # 2. Via dimensions, annular ring, edge clearance, keepouts, copper graphics
    for v in b.vias:
        min_vd_n, min_vdr_n = rctx.net_min_via_size(v.net_name)
        if v.size + TOL < min_vd_n:
            violations.append(f"via_size({v.net_name}:{v.size:.4f}<{min_vd_n:.4f})")
        if v.drill + TOL < min_vdr_n:
            violations.append(f"via_drill({v.net_name}:{v.drill:.4f}<{min_vdr_n:.4f})")
        if 0.5 * (v.size - v.drill) + TOL < rctx.min_via_annular_width:
            violations.append(f"via_annular({v.net_name})")
        hv = 0.5 * v.size
        edge_c = rctx.copper_edge_clearance
        if (
            v.x - hv + TOL < b.x_min + edge_c
            or v.x + hv - TOL > b.x_max - edge_c
            or v.y - hv + TOL < b.y_min + edge_c
            or v.y + hv - TOL > b.y_max - edge_c
        ):
            violations.append(f"via_edge_clearance({v.net_name})")
        pt = Point(v.x, v.y)
        for ko in b.keepouts:
            if ko.vias_blocked and pt.distance(ko.geom) + TOL < hv:
                violations.append(f"via_keepout({v.net_name})")
        req_cg_v = max(hv + rctx.net_clearance(v.net_name), 0.5 * v.drill + rctx.hole_clearance)
        for _cg_lyr, cg_poly in b.copper_graphics:
            if pt.distance(cg_poly) + TOL < req_cg_v:
                violations.append(f"via_copper_graphic_clr({v.net_name})")

    # 3. Pairwise clearances (seg-seg, seg-pad, seg-via, via-via, via-pad) + solder_mask_bridge
    min_aggressor_spacing = float("inf")
    seg_geoms = [LineString([(s.x0, s.y0), (s.x1, s.y1)]) for s in b.segments]
    via_pts = [Point(v.x, v.y) for v in b.vias]

    for i, s1 in enumerate(b.segments):
        for j in range(i + 1, len(b.segments)):
            s2 = b.segments[j]
            if s1.net_name == s2.net_name or s1.layer != s2.layer:
                continue
            gap = seg_geoms[i].distance(seg_geoms[j]) - 0.5 * (s1.width + s2.width)
            if gap < min_aggressor_spacing:
                min_aggressor_spacing = gap
            req_clr = rctx.pair_clearance(s1.net_name, s2.net_name, layer=s1.layer)
            if gap + TOL < req_clr:
                violations.append(f"seg_seg_clr({s1.net_name},{s2.net_name}@{s1.layer}:gap={gap:.4f}<{req_clr:.4f})")
        for idx_p, p in enumerate(b.pads):
            if p.net_name and p.net_name == s1.net_name:
                continue
            if p.drill > 0.0:
                hgap = seg_geoms[i].distance(Point(p.x, p.y)) - 0.5 * (s1.width + p.drill)
                if hgap + TOL < rctx.hole_clearance:
                    msg = f"hole_clearance:seg_pad({s1.net_name},{p.ref}.{p.pad_num}:actual={hgap:.4f}<{rctx.hole_clearance:.4f})"
                    violations.append(msg)
                    hole_clearance_viols.append(msg)
            if s1.layer not in p.layers or p.pad_type == "np_thru_hole":
                continue
            gap = seg_geoms[i].distance(p.geom) - 0.5 * s1.width
            req_clr = rctx.pair_clearance(s1.net_name, p.net_name, pad_idx=idx_p, layer=s1.layer)
            if gap + TOL < req_clr:
                violations.append(f"seg_pad_clr({s1.net_name},{p.ref}.{p.pad_num}:gap={gap:.4f}<{req_clr:.4f})")
        for vi, v in enumerate(b.vias):
            if v.net_name == s1.net_name:
                continue
            d_sv = seg_geoms[i].distance(via_pts[vi])
            gap = d_sv - 0.5 * (s1.width + v.size)
            hgap = d_sv - 0.5 * (s1.width + v.drill)
            req_clr = rctx.pair_clearance(s1.net_name, v.net_name, layer=s1.layer)
            if gap + TOL < req_clr:
                violations.append(f"seg_via_clr({s1.net_name},{v.net_name}:gap={gap:.4f}<{req_clr:.4f})")
            if hgap + TOL < rctx.hole_clearance:
                msg = f"hole_clearance:seg_via({s1.net_name},{v.net_name}:actual={hgap:.4f}<{rctx.hole_clearance:.4f})"
                violations.append(msg)
                hole_clearance_viols.append(msg)

    for i, v1 in enumerate(b.vias):
        for j in range(i + 1, len(b.vias)):
            v2 = b.vias[j]
            d = math.hypot(v1.x - v2.x, v1.y - v2.y)
            h2h = d - 0.5 * (v1.drill + v2.drill)
            if v1.net_name == v2.net_name:
                if d > 1e-4 and h2h + TOL < rctx.hole_to_hole:
                    violations.append(f"via_hole_to_hole_samenet({v1.net_name}:h2h={h2h:.4f}<{rctx.hole_to_hole:.4f})")
                continue
            gap = d - 0.5 * (v1.size + v2.size)
            req_clr = rctx.pair_clearance(v1.net_name, v2.net_name)
            if gap + TOL < req_clr:
                violations.append(f"via_via_clr({v1.net_name},{v2.net_name}:gap={gap:.4f}<{req_clr:.4f})")
            if h2h + TOL < rctx.hole_to_hole:
                violations.append(f"hole_to_hole:via_via({v1.net_name},{v2.net_name}:h2h={h2h:.4f}<{rctx.hole_to_hole:.4f})")
            # Separate hole_clearance: BOTH v1 hole -> v2 copper AND v2 hole -> v1 copper!
            hc1 = d - 0.5 * v1.drill - 0.5 * v2.size
            hc2 = d - 0.5 * v1.size - 0.5 * v2.drill
            if hc1 + TOL < rctx.hole_clearance:
                msg = f"hole_clearance:via_via({v1.net_name}_hole,{v2.net_name}_cu:actual={hc1:.4f}<{rctx.hole_clearance:.4f})"
                violations.append(msg)
                hole_clearance_viols.append(msg)
            if hc2 + TOL < rctx.hole_clearance:
                msg = f"hole_clearance:via_via({v2.net_name}_hole,{v1.net_name}_cu:actual={hc2:.4f}<{rctx.hole_clearance:.4f})"
                violations.append(msg)
                hole_clearance_viols.append(msg)
            req_mb_vv = rctx.via_via_mask_bridge_dist(v1.size, v1.drill, v2.size, v2.drill)
            if req_mb_vv > 0.0 and d + TOL < req_mb_vv:
                msg = f"solder_mask_bridge:via_via({v1.net_name},{v2.net_name}:d={d:.4f}<{req_mb_vv:.4f})"
                violations.append(msg)
                mask_bridge_viols.append(msg)

        for idx_p, p in enumerate(b.pads):
            if p.net_name and p.net_name == v1.net_name:
                if p.drill > 0.0:
                    h2h = math.hypot(v1.x - p.x, v1.y - p.y) - 0.5 * (v1.drill + p.drill)
                    if h2h + TOL < rctx.hole_to_hole:
                        violations.append(f"via_pad_h2h_samenet({v1.net_name},{p.ref}.{p.pad_num}:h2h={h2h:.4f}<{rctx.hole_to_hole:.4f})")
                continue
            if p.drill > 0.0:
                dcc = math.hypot(v1.x - p.x, v1.y - p.y)
                h2h = dcc - 0.5 * (v1.drill + p.drill)
                if h2h + TOL < rctx.hole_to_hole:
                    violations.append(f"hole_to_hole:via_pad({v1.net_name},{p.ref}.{p.pad_num}:h2h={h2h:.4f}<{rctx.hole_to_hole:.4f})")
                hc_ph = dcc - 0.5 * (v1.size + p.drill)
                if hc_ph + TOL < rctx.hole_clearance:
                    msg = f"hole_clearance:pad_hole_to_via({v1.net_name},{p.ref}.{p.pad_num}:actual={hc_ph:.4f}<{rctx.hole_clearance:.4f})"
                    violations.append(msg)
                    hole_clearance_viols.append(msg)
            if p.pad_type == "np_thru_hole":
                continue
            d_edge = via_pts[i].distance(p.geom)
            gap = d_edge - 0.5 * v1.size
            req_clr = rctx.pair_clearance(v1.net_name, p.net_name, pad_idx=idx_p)
            if gap + TOL < req_clr:
                violations.append(f"via_pad_clr({v1.net_name},{p.ref}.{p.pad_num}:gap={gap:.4f}<{req_clr:.4f})")
            hc_vh = d_edge - 0.5 * v1.drill
            if hc_vh + TOL < rctx.hole_clearance:
                msg = f"hole_clearance:via_hole_to_pad({v1.net_name},{p.ref}.{p.pad_num}:actual={hc_vh:.4f}<{rctx.hole_clearance:.4f})"
                violations.append(msg)
                hole_clearance_viols.append(msg)
            req_mb = rctx.via_pad_mask_bridge_dist(idx_p, v1.size, v1.drill)
            if req_mb > 0.0 and d_edge + TOL < req_mb:
                msg = f"solder_mask_bridge:via_pad({v1.net_name},{p.ref}.{p.pad_num}:d={d_edge:.4f}<{req_mb:.4f})"
                violations.append(msg)
                mask_bridge_viols.append(msg)

    # 4. Exact electrical connectivity check per net (pads + segments + vias + dedicated inner planes)
    blocked_track_layers = {
        lyr
        for ko in b.keepouts
        if ko.tracks_blocked and ko.geom.area > 0.8 * (b.x_max - b.x_min) * (b.y_max - b.y_min)
        for lyr in ko.layers
    }
    net_pads: Dict[str, List[BoardPad]] = {}
    for p in b.pads:
        if p.net_name:
            net_pads.setdefault(p.net_name, []).append(p)
    planes_by_net: Dict[str, List[PlaneZone]] = {}
    for pl in b.planes:
        if pl.layer in blocked_track_layers:
            planes_by_net.setdefault(pl.net_name, []).append(pl)

    total_conns = 0
    routed_conns = 0
    unrouted_nets: List[str] = []
    for nname, npads in sorted(net_pads.items()):
        if len(npads) < 2:
            continue
        total_conns += len(npads) - 1
        items: List[Tuple[Any, Set[str]]] = []
        for p in npads:
            items.append((p.geom.buffer(0.01), set(p.layers)))
        for s in b.segments:
            if s.net_name == nname:
                items.append((LineString([(s.x0, s.y0), (s.x1, s.y1)]).buffer(0.5 * s.width + 0.01), {s.layer}))
        for v in b.vias:
            if v.net_name == nname:
                items.append((Point(v.x, v.y).buffer(0.5 * v.size + 0.01), set(b.copper_layers)))
        for pl in planes_by_net.get(nname, []):
            items.append((pl.geom, {pl.layer}))

        parent_uf = list(range(len(items)))

        def _find(x: int) -> int:
            while parent_uf[x] != x:
                parent_uf[x] = parent_uf[parent_uf[x]]
                x = parent_uf[x]
            return x

        def _union(x: int, y: int) -> None:
            rx, ry = _find(x), _find(y)
            if rx != ry:
                parent_uf[rx] = ry

        for ii in range(len(items)):
            gi, li = items[ii]
            for jj in range(ii + 1, len(items)):
                gj, lj = items[jj]
                if li & lj and gi.intersects(gj):
                    _union(ii, jj)

        pad_roots = {_find(ii) for ii in range(len(npads))}
        n_comp = len(pad_roots)
        routed_conns += len(npads) - n_comp
        if n_comp > 1:
            unrouted_nets.append(f"{nname}({n_comp-1} open)")

    # 5. Wirelength, vias, congestion proxy, and thermal guard
    total_wl = sum(math.hypot(s.x1 - s.x0, s.y1 - s.y0) for s in b.segments)
    bx = max(1, int(math.ceil((b.x_max - b.x_min) / 2.0)))
    by = max(1, int(math.ceil((b.y_max - b.y_min) / 2.0)))
    bin_wl = np.zeros((by, bx), dtype=np.float64)
    for s in b.segments:
        mx, my = 0.5 * (s.x0 + s.x1), 0.5 * (s.y0 + s.y1)
        ix = max(0, min(bx - 1, int((mx - b.x_min) / 2.0)))
        iy = max(0, min(by - 1, int((my - b.y_min) / 2.0)))
        bin_wl[iy, ix] += math.hypot(s.x1 - s.x0, s.y1 - s.y0)

    drc: Dict[str, Any] = {
        "total_connections": total_conns,
        "routed_connections": routed_conns,
        "completion_pct": round(100.0 * routed_conns / max(1, total_conns), 2),
        "unrouted_nets": unrouted_nets,
        "total_wirelength_mm": round(total_wl, 3),
        "segment_count": len(b.segments),
        "via_count": len(b.vias),
        "independent_python_drc_violations": len(violations),
        "independent_python_drc_sample": violations[:15],
        "hole_clearance_violations": len(hole_clearance_viols),
        "hole_clearance_sample": hole_clearance_viols[:10],
        "solder_mask_bridge_violations": len(mask_bridge_viols),
        "solder_mask_bridge_sample": mask_bridge_viols[:10],
        "unsupported_geometry_warnings": list(rctx.unsupported_geometry_warnings),
        "si_pi_min_aggressor_spacing_mm": round(min_aggressor_spacing, 4) if math.isfinite(min_aggressor_spacing) else None,
        "congestion_peak_2mm_bin_wl_mm": round(float(np.max(bin_wl)), 3),
        "official_kicad_cli_drc": "NOT_AVAILABLE_IN_SANDBOX",
        "official_kicad_zone_fill": "NOT_AVAILABLE_IN_SANDBOX",
    }

    if check_thermal:
        th = check_starved_thermals(b, min_resolved_spokes=rctx.min_resolved_spokes)
        drc["min_resolved_spokes_required"] = int(rctx.min_resolved_spokes)
        drc["py_starved_thermal"] = int(th["py_starved_thermal"])
        drc["py_starved_thermal_details"] = list(th["py_starved_thermal_details"])
        drc["thermal_pad_groups_checked"] = int(th["thermal_pad_groups_checked"])
        drc["expanded_zone_count"] = int(th["expanded_zone_count"])
    else:
        drc["py_starved_thermal"] = 0
        drc["py_starved_thermal_details"] = []
        drc["thermal_pad_groups_checked"] = 0
        drc["expanded_zone_count"] = 0
    return drc


def _invoke_official_drc_validator(
    validator: Callable[..., Dict[str, Any]],
    pcb_path: pathlib.Path,
    pro_path: pathlib.Path,
    remaining_s: float,
) -> Dict[str, Any]:
    """Invoke optional official DRC callback with flexible signature & fail-closed normalization."""
    if remaining_s <= 0.0:
        return {"closed_pass": False, "status": "TIMEOUT", "new_errors": None, "unconnected": None, "reason": "deadline_exhausted"}
    try:
        sig = inspect.signature(validator)
        params = list(sig.parameters.values())
        positional_cnt = sum(
            1
            for p in params
            if p.kind in (inspect.Parameter.POSITIONAL_ONLY, inspect.Parameter.POSITIONAL_OR_KEYWORD)
        )
        has_varargs = any(p.kind == inspect.Parameter.VAR_POSITIONAL for p in params)
        has_varkw = any(p.kind == inspect.Parameter.VAR_KEYWORD for p in params)
        if has_varargs or positional_cnt >= 3:
            raw = validator(pcb_path, pro_path, remaining_s)
        elif "remaining_s" in sig.parameters or has_varkw:
            raw = validator(pcb_path, pro_path, remaining_s=remaining_s)
        elif positional_cnt == 2:
            raw = validator(pcb_path, pro_path)
        else:
            raw = validator(pcb_path)
    except Exception as exc:
        return {"closed_pass": False, "status": "BLOCKED", "new_errors": None, "unconnected": None, "reason": str(exc)}

    if not isinstance(raw, dict):
        return {"closed_pass": False, "status": "BLOCKED", "new_errors": None, "unconnected": None, "reason": "validator_returned_non_dict"}

    status = str(raw.get("status") or ("PASS" if raw.get("closed_pass") else "FAIL")).upper()
    new_errors = raw.get("new_errors")
    if new_errors is None:
        new_errors = raw.get("new")
    unconnected = raw.get("unconnected")
    if unconnected is None:
        unconnected = raw.get("unconnected_items")
        if isinstance(unconnected, list):
            unconnected = len(unconnected)

    if "closed_pass" in raw:
        closed_pass = bool(raw["closed_pass"])
    else:
        closed_pass = (status == "PASS") and (new_errors == 0) and (unconnected == 0)

    # Fail closed if unconnected > 0 or new_errors > 0 or status is not PASS
    if isinstance(unconnected, int) and unconnected > 0:
        closed_pass = False
    if isinstance(new_errors, int) and new_errors > 0:
        closed_pass = False
    if status in ("BLOCKED", "TIMEOUT", "FAIL", "GATE_FAIL", "ERROR"):
        closed_pass = False

    out = dict(raw)
    out["closed_pass"] = closed_pass
    out["status"] = status
    out["new_errors"] = int(new_errors) if isinstance(new_errors, (int, float)) else new_errors
    out["unconnected"] = int(unconnected) if isinstance(unconnected, (int, float)) else unconnected
    return out


def _evaluate_routed_in_temp(
    board: KiCadBoard,
    segs: List[TrackSeg],
    vias: List[ViaItem],
    check_thermal: bool = True,
    *,
    hard_constraints: Optional[Dict[str, Any]] = None,
    official_drc_validator: Optional[Callable[..., Dict[str, Any]]] = None,
    wall_deadline: Optional[float] = None,
) -> Tuple[Dict[str, Any], Optional[Dict[str, Any]]]:
    """Serialize routed board (+ .kicad_pro + .kicad_dru) to a temp dir and run pyDRC (+ optional official DRC)."""
    with tempfile.TemporaryDirectory(prefix="p10_eval_") as td:
        tmp_pcb = os.path.join(td, f"routed_{board.name}_s0.kicad_pcb")
        tmp_pro = tmp_pcb[:-10] + ".kicad_pro"
        tmp_dru = tmp_pcb[:-10] + ".kicad_dru"
        write_routed_kicad_pcb(board, segs, vias, tmp_pcb)
        if board.pro_path and os.path.exists(board.pro_path) and not os.path.exists(tmp_pro):
            shutil.copyfile(board.pro_path, tmp_pro)
        orig_dru = pathlib.Path(board.pcb_path).with_suffix(".kicad_dru") if board.pcb_path else None
        if orig_dru is not None and orig_dru.is_file():
            shutil.copyfile(orig_dru, tmp_dru)

        py_drc = run_independent_drc_p10(
            tmp_pcb,
            tmp_pro,
            board.name,
            check_thermal=check_thermal,
            dru_path=tmp_dru if os.path.exists(tmp_dru) else None,
            hard_constraints=hard_constraints,
        )
        official_res: Optional[Dict[str, Any]] = None
        if official_drc_validator is not None:
            cand_pcb_sha = hashlib.sha256(pathlib.Path(tmp_pcb).read_bytes()).hexdigest()
            cand_pro_sha = hashlib.sha256(pathlib.Path(tmp_pro).read_bytes()).hexdigest() if os.path.exists(tmp_pro) else None
            cand_dru_sha = hashlib.sha256(pathlib.Path(tmp_dru).read_bytes()).hexdigest() if os.path.exists(tmp_dru) else None
            rem_s = (wall_deadline - time.monotonic()) if wall_deadline is not None else 60.0
            official_res = _invoke_official_drc_validator(
                official_drc_validator,
                pathlib.Path(tmp_pcb),
                pathlib.Path(tmp_pro),
                rem_s,
            )
            official_res["_expected_candidate_pcb_sha256"] = cand_pcb_sha
            official_res["_expected_candidate_pro_sha256"] = cand_pro_sha
            official_res["_expected_candidate_dru_sha256"] = cand_dru_sha
            official_res["_expected_board_id"] = board.name
            # Enforce shared G1 callback contract immediately during candidate selection/fallback
            try:
                from pcb.engine import cli as _cli_mod
                official_res = _cli_mod.normalize_official_drc_callback_result(
                    official_res,
                    expected_candidate_pcb_sha256=cand_pcb_sha,
                    expected_candidate_pro_sha256=cand_pro_sha,
                    expected_candidate_dru_sha256=cand_dru_sha,
                    check_candidate_sidecars=True,
                    expected_board_id=board.name,
                )
            except Exception as _norm_exc:
                official_res = {
                    "closed_pass": False,
                    "status": "BLOCKED",
                    "new_errors": None,
                    "unconnected": None,
                    "reason": f"official_drc_contract_error: {_norm_exc}",
                }
            completed_in_time = (wall_deadline is None) or (time.monotonic() <= wall_deadline)
            official_res["completed_within_deadline"] = completed_in_time
            if not completed_in_time:
                official_res["closed_pass"] = False
                official_res["status"] = "TIMEOUT"
        return py_drc, official_res


# =============================================================================
# Public Routing API & Step 10.3 Adaptive `PHOTON -> None` Mode
# =============================================================================


def route_board_p10(
    board: KiCadBoard,
    mode: str = "photon",
    seed: int = 42,
    config: Optional[P10Config] = None,
    accel_mode: str = "fast",
    enable_ripup_reroute: bool = True,
    wall_budget_s: float = 120.0,
    cpsat_time_limit_s: float = 10.0,
    wall_deadline: Optional[float] = None,
    official_drc_validator: Optional[Callable[..., Dict[str, Any]]] = None,
    hard_constraints: Optional[Dict[str, Any]] = None,
) -> Tuple[List[TrackSeg], List[ViaItem], Dict[str, Any]]:
    """Route a KiCadBoard using the runtime-patched Phase 10 engine.

    Modes:
      - "none", "cold_sparse", "photon": single-mode run with active `P10Config` flags
      - "adaptive_photon_none" (Step 10.3 + G3): run PHOTON first; fallback to None
        whenever `unrouted > 0`, `py_drc + py_starved_thermal > 0`, OR (when
        `official_drc_validator` is provided) official DRC fails or unconnected > 0,
        under a single shared monotonic `wall_deadline`.
    """
    compiled_hard: Optional[Dict[str, Any]] = (
        compile_router_hard_constraints(hard_constraints) if hard_constraints is not None else None
    )
    cfg = config if config is not None else P10Config()
    # G3: Inject KiCad `Margin` layer geometries as copper-edge clearance keepout zones on all copper layers
    margin_geoms = extract_margin_layer_geometries(getattr(board, "raw_text", ""))
    if margin_geoms and not getattr(board, "_r3_margin_injected", False):
        edge_clr_m = max(
            float(getattr(board.rules, "min_copper_edge_clearance", 0.0) or 0.0),
            float((compiled_hard or {}).get("min_copper_edge_clearance_mm", 0.0) or 0.0),
            0.0762,
        )
        all_cu = list(getattr(board, "copper_layers", None) or getattr(board, "layers", None) or ["F.Cu", "B.Cu"])
        for mg in margin_geoms:
            buf_g = mg.buffer(edge_clr_m + 0.02)
            board.keepouts.append(
                real_board_eval.KeepoutZone(
                    layers=list(all_cu),
                    tracks_blocked=True,
                    vias_blocked=True,
                    geom=buf_g,
                )
            )
        setattr(board, "_r3_margin_injected", True)
    # R6 G5 Factor 1: Inject KiCad `Edge.Cuts` internal cutouts & non-rectangular outer notches as keepouts
    if cfg.enable_edge_cuts_keepout and not getattr(board, "_r6_edge_cuts_injected", False):
        edge_clr_ec = max(
            float(getattr(board.rules, "min_copper_edge_clearance", 0.0) or 0.0),
            float((compiled_hard or {}).get("min_copper_edge_clearance_mm", 0.0) or 0.0),
            0.0762,
        )
        ec_bbox = (
            float(getattr(board, "x_min", 0.0)),
            float(getattr(board, "y_min", 0.0)),
            float(getattr(board, "x_max", 0.0)),
            float(getattr(board, "y_max", 0.0)),
        )
        ec_geoms = extract_edge_cuts_keepout_geometries(getattr(board, "raw_text", ""), ec_bbox, edge_clr_ec)
        if ec_geoms:
            all_cu = list(getattr(board, "copper_layers", None) or getattr(board, "layers", None) or ["F.Cu", "B.Cu"])
            for eg in ec_geoms:
                board.keepouts.append(
                    real_board_eval.KeepoutZone(
                        layers=list(all_cu),
                        tracks_blocked=True,
                        vias_blocked=True,
                        geom=eg,
                    )
                )
        setattr(board, "_r6_edge_cuts_injected", True)
    router = _build_p10_router()
    t_mono0 = time.monotonic()
    deadline = float(wall_deadline) if wall_deadline is not None else (t_mono0 + float(wall_budget_s))

    if mode in ("none", "cold_sparse", "photon"):
        segs, vias, meta = router(
            board,
            guidance_mode=mode,
            seed=seed,
            cpsat_time_limit_s=cpsat_time_limit_s,
            accel_mode=accel_mode,
            enable_ripup_reroute=enable_ripup_reroute,
            p10_config=cfg,
            wall_deadline=deadline,
            hard_constraints=compiled_hard,
        )
        if official_drc_validator is not None:
            _py_drc, off_res = _evaluate_routed_in_temp(
                board,
                segs,
                vias,
                check_thermal=True,
                hard_constraints=compiled_hard,
                official_drc_validator=official_drc_validator,
                wall_deadline=deadline,
            )
            meta["official_drc_used"] = True
            off_res = _normalize_official_drc_result_p10(off_res)
            meta["official_drc"] = off_res
            meta["official_drc_result"] = off_res
            meta["official_closed_pass"] = bool(off_res.get("closed_pass"))
        else:
            meta["official_drc_used"] = False
            meta["official_closed_pass"] = None
        total_s = time.monotonic() - t_mono0
        meta["total_wall_s"] = round(total_s, 4)
        meta["runtime_s"] = round(total_s, 4)
        meta["within_wall_budget"] = (time.monotonic() <= deadline) and (not meta.get("deadline_exceeded", False))
        meta["fallback_triggered"] = False
        meta["fallback_used"] = False
        meta["fallback_selected"] = False
        meta["selected_attempt_id"] = f"attempt_1_{mode}"
        return segs, vias, meta

    if mode not in ("adaptive_photon_none", "adaptive_none_photon", "adaptive_auto"):
        raise ValueError(f"Unsupported P10 routing mode: {mode!r}")

    n_cu_layers = len(getattr(board, "copper_layers", None) or getattr(board, "layers", None) or [])
    n_board_pads = len(getattr(board, "pads", None) or [])
    is_dense_or_multilayer = (n_cu_layers >= 4) or (n_board_pads >= 120)
    if mode == "adaptive_auto":
        first_mode, second_mode = ("none", "photon") if is_dense_or_multilayer else ("photon", "none")
    else:
        first_mode, second_mode = ("photon", "none") if mode == "adaptive_photon_none" else ("none", "photon")

    # Step 10.3 + G3 + R5: Fail-Closed Adaptive 2-stage under common monotonic wall_deadline
    total_avail_s = max(0.0, deadline - t_mono0)
    drc_reserve_s = (
        min(15.0, max(5.0, 0.15 * total_avail_s))
        if (mode == "adaptive_auto" and official_drc_validator is not None and total_avail_s >= 15.0)
        else 0.0
    )
    route_deadline = max(t_mono0 + 1.0, deadline - drc_reserve_s) if drc_reserve_s > 0.0 else deadline
    route_avail_s = max(0.0, route_deadline - t_mono0)
    att1_frac = 0.78 if (mode == "adaptive_auto" and is_dense_or_multilayer) else 0.55
    att1_deadline = (
        min(route_deadline, t_mono0 + max(1.5, att1_frac * route_avail_s))
        if route_avail_s >= 5.0
        else route_deadline
    )

    # Attempt 1
    t1_0 = time.monotonic()
    segs1, vias1, meta1 = router(
        board,
        guidance_mode=first_mode,
        seed=seed,
        cpsat_time_limit_s=cpsat_time_limit_s,
        accel_mode=accel_mode,
        enable_ripup_reroute=enable_ripup_reroute,
        p10_config=cfg,
        wall_deadline=att1_deadline,
        hard_constraints=compiled_hard,
    )
    att1_route_s = time.monotonic() - t1_0
    t1_drc0 = time.monotonic()
    drc1, off1 = _evaluate_routed_in_temp(
        board,
        segs1,
        vias1,
        check_thermal=True,
        hard_constraints=compiled_hard,
        official_drc_validator=official_drc_validator,
        wall_deadline=deadline,
    )
    att1_drc_s = time.monotonic() - t1_drc0

    unr1 = int(meta1["signal_subnets_total"]) - int(meta1["signal_subnets_routed"])
    unr_conn1 = int(drc1["total_connections"]) - int(drc1["routed_connections"])
    py_drc1 = int(drc1["independent_python_drc_violations"])
    py_th1 = int(drc1["py_starved_thermal"])
    wl1 = float(drc1["total_wirelength_mm"])
    vias_cnt1 = int(drc1["via_count"])
    off1 = _normalize_official_drc_result_p10(off1) if official_drc_validator is not None else None
    off1_pass = bool(off1 and off1.get("closed_pass")) if official_drc_validator is not None else None
    off1_unconn = int(off1["unconnected"]) if (off1 and isinstance(off1.get("unconnected"), int)) else 0
    off1_new_err = int(off1["new_errors"]) if (off1 and isinstance(off1.get("new_errors"), int)) else 0

    att1_rec: Dict[str, Any] = {
        "attempt": 1,
        "attempt_id": f"attempt_1_{first_mode}",
        "mode": first_mode,
        "route_s": round(att1_route_s, 4),
        "eval_drc_s": round(att1_drc_s, 4),
        "signal_subnets_routed": int(meta1["signal_subnets_routed"]),
        "signal_subnets_total": int(meta1["signal_subnets_total"]),
        "unrouted_subnets": max(unr1, unr_conn1),
        "py_drc_violations": py_drc1,
        "py_starved_thermal": py_th1,
        "wirelength_mm": wl1,
        "via_count": vias_cnt1,
        "official_drc": off1,
        "official_closed_pass": off1_pass,
        "deadline_exceeded": bool(meta1.get("deadline_exceeded", False)),
        "timing_ms": dict(meta1.get("timing_ms", {})),
    }

    attempts: List[Dict[str, Any]] = [att1_rec]
    need_fallback = (
        (max(unr1, unr_conn1) > 0)
        or ((py_drc1 + py_th1) > 0)
        or (official_drc_validator is not None and not off1_pass)
    )

    selected_segs = segs1
    selected_vias = vias1
    selected_meta = dict(meta1)
    selected_attempt = first_mode
    selected_attempt_id = f"attempt_1_{first_mode}"
    selected_off = off1
    selected_off_pass = off1_pass
    fallback_triggered = False
    fallback_cost_s = 0.0
    fallback_skipped_reason: Optional[str] = None

    if need_fallback:
        remaining_s = route_deadline - time.monotonic()
        if remaining_s > 0.5:
            fallback_triggered = True
            t2_0 = time.monotonic()
            capped_cpsat = min(cpsat_time_limit_s, max(0.5, remaining_s * 0.25))
            segs2, vias2, meta2 = router(
                board,
                guidance_mode=second_mode,
                seed=seed,
                cpsat_time_limit_s=capped_cpsat,
                accel_mode=accel_mode,
                enable_ripup_reroute=enable_ripup_reroute,
                p10_config=cfg,
                wall_deadline=route_deadline,
                hard_constraints=compiled_hard,
            )
            att2_route_s = time.monotonic() - t2_0
            t2_drc0 = time.monotonic()
            drc2, off2 = _evaluate_routed_in_temp(
                board,
                segs2,
                vias2,
                check_thermal=True,
                hard_constraints=compiled_hard,
                official_drc_validator=official_drc_validator,
                wall_deadline=deadline,
            )
            att2_drc_s = time.monotonic() - t2_drc0
            fallback_cost_s = att2_route_s + att2_drc_s

            unr2 = int(meta2["signal_subnets_total"]) - int(meta2["signal_subnets_routed"])
            unr_conn2 = int(drc2["total_connections"]) - int(drc2["routed_connections"])
            py_drc2 = int(drc2["independent_python_drc_violations"])
            py_th2 = int(drc2["py_starved_thermal"])
            wl2 = float(drc2["total_wirelength_mm"])
            vias_cnt2 = int(drc2["via_count"])
            off2 = _normalize_official_drc_result_p10(off2) if official_drc_validator is not None else None
            off2_pass = bool(off2 and off2.get("closed_pass")) if official_drc_validator is not None else None
            off2_unconn = int(off2["unconnected"]) if (off2 and isinstance(off2.get("unconnected"), int)) else 0
            off2_new_err = int(off2["new_errors"]) if (off2 and isinstance(off2.get("new_errors"), int)) else 0

            att2_rec: Dict[str, Any] = {
                "attempt": 2,
                "attempt_id": f"attempt_2_{second_mode}",
                "mode": second_mode,
                "route_s": round(att2_route_s, 4),
                "eval_drc_s": round(att2_drc_s, 4),
                "signal_subnets_routed": int(meta2["signal_subnets_routed"]),
                "signal_subnets_total": int(meta2["signal_subnets_total"]),
                "unrouted_subnets": max(unr2, unr_conn2),
                "py_drc_violations": py_drc2,
                "py_starved_thermal": py_th2,
                "wirelength_mm": wl2,
                "via_count": vias_cnt2,
                "official_drc": off2,
                "official_closed_pass": off2_pass,
                "deadline_exceeded": bool(meta2.get("deadline_exceeded", False)),
                "timing_ms": dict(meta2.get("timing_ms", {})),
            }
            attempts.append(att2_rec)

            # Lexicographic winner: prioritize official closed_pass within deadline first when validator present!
            if official_drc_validator is not None:
                score1 = (
                    1 if off1_pass else 0,
                    -off1_unconn if off1 and off1.get("unconnected") is not None else -10_000,
                    -off1_new_err if off1 and off1.get("new_errors") is not None else -10_000,
                    1 if (py_drc1 + py_th1 == 0) else 0,
                    int(drc1["routed_connections"]),
                    int(meta1["signal_subnets_routed"]),
                    -vias_cnt1,
                    -wl1,
                )
                score2 = (
                    1 if off2_pass else 0,
                    -off2_unconn if off2 and off2.get("unconnected") is not None else -10_000,
                    -off2_new_err if off2 and off2.get("new_errors") is not None else -10_000,
                    1 if (py_drc2 + py_th2 == 0) else 0,
                    int(drc2["routed_connections"]),
                    int(meta2["signal_subnets_routed"]),
                    -vias_cnt2,
                    -wl2,
                )
            else:
                score1 = (
                    1 if (py_drc1 + py_th1 == 0) else 0,
                    int(drc1["routed_connections"]),
                    int(meta1["signal_subnets_routed"]),
                    -vias_cnt1,
                    -wl1,
                )
                score2 = (
                    1 if (py_drc2 + py_th2 == 0) else 0,
                    int(drc2["routed_connections"]),
                    int(meta2["signal_subnets_routed"]),
                    -vias_cnt2,
                    -wl2,
                )
            if score2 > score1:
                selected_segs = segs2
                selected_vias = vias2
                selected_meta = dict(meta2)
                selected_attempt = second_mode
                selected_attempt_id = f"attempt_2_{second_mode}"
                selected_off = off2
                selected_off_pass = off2_pass
        else:
            fallback_skipped_reason = "wall_budget_exhausted"

    total_wall_s = time.monotonic() - t_mono0
    within_deadline = time.monotonic() <= deadline
    selected_meta["guidance_mode"] = mode
    selected_meta["adaptive_schedule_policy"] = {
        "first_mode": first_mode,
        "second_mode": second_mode,
        "n_cu_layers": n_cu_layers,
        "n_board_pads": n_board_pads,
        "is_dense_or_multilayer": is_dense_or_multilayer,
        "drc_reserve_s": round(drc_reserve_s, 3),
    }
    selected_meta["adaptive_mode"] = True
    selected_meta["selected_attempt"] = selected_attempt
    selected_meta["selected_attempt_id"] = selected_attempt_id
    selected_meta["fallback_triggered"] = bool(fallback_triggered)
    selected_meta["fallback_used"] = bool(fallback_triggered)
    selected_meta["fallback_selected"] = bool(fallback_triggered and selected_attempt == second_mode)
    selected_meta["fallback_cost_s"] = round(fallback_cost_s, 4)
    selected_meta["fallback_cost_ms"] = round(fallback_cost_s * 1000.0, 3)
    selected_meta["fallback_skipped_reason"] = fallback_skipped_reason
    selected_meta["attempts"] = attempts
    selected_meta["official_drc_used"] = official_drc_validator is not None
    selected_meta["official_drc"] = selected_off
    selected_meta["official_drc_result"] = selected_off
    selected_meta["official_closed_pass"] = selected_off_pass
    selected_meta["total_wall_s"] = round(total_wall_s, 4)
    selected_meta["runtime_s"] = round(total_wall_s, 4)
    selected_meta["within_wall_budget"] = within_deadline and (total_wall_s <= wall_budget_s)
    selected_meta["deadline_exceeded"] = (not within_deadline) or bool(selected_meta.get("deadline_exceeded", False))
    t_ms = dict(selected_meta.get("timing_ms", {}))
    t_ms["fallback_ms"] = round(fallback_cost_s * 1000.0, 3)
    t_ms["adaptive_total_ms"] = round(total_wall_s * 1000.0, 3)
    selected_meta["timing_ms"] = t_ms
    return selected_segs, selected_vias, selected_meta


# =============================================================================
# Single-Factor Dev Ablation Runner & CLI
# =============================================================================


ABLATION_PROFILES: Tuple[Tuple[str, str, P10Config], ...] = (
    (
        "baseline_photon",
        "photon",
        P10Config(
            enable_thermal_guard=False,
            enable_pad_raster_cache=False,
            enable_spatial_index=False,
            enable_astar_noalloc=False,
            enable_cpsat_prune=False,
        ),
    ),
    (
        "f1_thermal_guard",
        "photon",
        P10Config(
            enable_thermal_guard=True,
            enable_pad_raster_cache=False,
            enable_spatial_index=False,
            enable_astar_noalloc=False,
            enable_cpsat_prune=False,
        ),
    ),
    (
        "f2_pad_raster_cache",
        "photon",
        P10Config(
            enable_thermal_guard=False,
            enable_pad_raster_cache=True,
            enable_spatial_index=False,
            enable_astar_noalloc=False,
            enable_cpsat_prune=False,
        ),
    ),
    (
        "f3_spatial_index",
        "photon",
        P10Config(
            enable_thermal_guard=False,
            enable_pad_raster_cache=False,
            enable_spatial_index=True,
            enable_astar_noalloc=False,
            enable_cpsat_prune=False,
        ),
    ),
    (
        "f4_astar_noalloc",
        "photon",
        P10Config(
            enable_thermal_guard=False,
            enable_pad_raster_cache=False,
            enable_spatial_index=False,
            enable_astar_noalloc=True,
            enable_cpsat_prune=False,
        ),
    ),
    (
        "f5_cpsat_prune",
        "photon",
        P10Config(
            enable_thermal_guard=False,
            enable_pad_raster_cache=False,
            enable_spatial_index=False,
            enable_astar_noalloc=False,
            enable_cpsat_prune=True,
        ),
    ),
    (
        "all_p10_photon",
        "photon",
        P10Config(
            enable_thermal_guard=True,
            enable_pad_raster_cache=True,
            enable_spatial_index=True,
            enable_astar_noalloc=True,
            enable_cpsat_prune=True,
        ),
    ),
    (
        "all_p10_adaptive",
        "adaptive_photon_none",
        P10Config(
            enable_thermal_guard=True,
            enable_pad_raster_cache=True,
            enable_spatial_index=True,
            enable_astar_noalloc=True,
            enable_cpsat_prune=True,
        ),
    ),
)


def run_dev_ablation(
    boards: Sequence[str] = DEV_BOARDS,
    seeds: Sequence[int] = (42,),
    out_json: pathlib.Path = LAB_ROOT / "runs" / "phase9_15" / "p10_ablation_dev.json",
    out_dir: Optional[pathlib.Path] = None,
    wall_budget_s: float = 120.0,
) -> Dict[str, Any]:
    """Run single-factor ablation across `ABLATION_PROFILES` and save timing JSON."""
    out_json.parent.mkdir(parents=True, exist_ok=True)
    save_dir = out_dir if out_dir is not None else (out_json.parent / "p10_ablation_dev_boards")
    save_dir.mkdir(parents=True, exist_ok=True)

    report: Dict[str, Any] = {
        "schema_version": 1,
        "phase": "Phase 10",
        "timestamp_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "cwd": os.getcwd(),
        "lab_git_commit": git_head_or_none(LAB_ROOT),
        "phase7_ref_dir": str(PHASE7_REF_DIR),
        "system": cpu_info(),
        "boards": list(boards),
        "seeds": list(seeds),
        "wall_budget_s": wall_budget_s,
        "runs": [],
        "speedups_vs_baseline": {},
    }

    baseline_by_key: Dict[Tuple[str, int], Dict[str, Any]] = {}

    for board_id in boards:
        unr_pcb, unr_pro = resolve_board_inputs(board_id)
        in_pcb_sha = sha256_file(unr_pcb)
        in_pro_sha = sha256_file(unr_pro)
        board = load_kicad_board(board_id, str(unr_pcb), str(unr_pro))

        for seed in seeds:
            for prof_name, mode, cfg in ABLATION_PROFILES:
                out_pcb = routed_pcb_path(save_dir, prof_name, board_id, seed)
                out_pro = routed_pro_path(out_pcb)
                verify_filename_canonicalization(board_id, unr_pcb, out_pcb)
                out_pcb.parent.mkdir(parents=True, exist_ok=True)

                t0 = time.perf_counter()
                segs, vias, meta = route_board_p10(
                    board,
                    mode=mode,
                    seed=seed,
                    config=cfg,
                    accel_mode="fast",
                    enable_ripup_reroute=True,
                    wall_budget_s=wall_budget_s,
                )
                wall_s = time.perf_counter() - t0

                write_routed_kicad_pcb(board, segs, vias, str(out_pcb))
                shutil.copyfile(unr_pro, out_pro)

                t_drc0 = time.perf_counter()
                py_drc = run_independent_drc_p10(str(out_pcb), str(out_pro), board_id, check_thermal=True)
                py_drc_ms = (time.perf_counter() - t_drc0) * 1000.0

                if sha256_file(unr_pcb) != in_pcb_sha or sha256_file(unr_pro) != in_pro_sha:
                    raise RuntimeError(f"Upstream input hash mutated for {board_id}!")

                t_ms = dict(meta.get("timing_ms", {}))
                rec: Dict[str, Any] = {
                    "board": board_id,
                    "seed": seed,
                    "profile": prof_name,
                    "mode": mode,
                    "config": cfg.to_dict(),
                    "routed_pcb": str(out_pcb.relative_to(save_dir)),
                    "routed_pcb_sha256": sha256_file(out_pcb),
                    "input_pcb_sha256": in_pcb_sha,
                    "routed_connections": int(py_drc["routed_connections"]),
                    "total_connections": int(py_drc["total_connections"]),
                    "completion_pct": float(py_drc["completion_pct"]),
                    "unrouted_nets": list(py_drc.get("unrouted_nets", [])),
                    "py_drc_violations": int(py_drc["independent_python_drc_violations"]),
                    "py_starved_thermal": int(py_drc["py_starved_thermal"]),
                    "py_starved_thermal_details": list(py_drc.get("py_starved_thermal_details", [])),
                    "wirelength_mm": float(py_drc["total_wirelength_mm"]),
                    "via_count": int(py_drc["via_count"]),
                    "segment_count": int(py_drc["segment_count"]),
                    "total_s": round(wall_s, 4),
                    "total_ms": round(wall_s * 1000.0, 3),
                    "within_wall_budget": wall_s <= wall_budget_s,
                    "timing_ms": t_ms,
                    "py_drc_ms": round(py_drc_ms, 3),
                    "feedback_iters": int(meta.get("feedback_iters", 0)),
                    "cpsat_pruned_cands": int(meta.get("cpsat_pruned_cands", 0)),
                    "cpsat_cliques": int(meta.get("cpsat_cliques", 0)),
                    "thermal_guard_stats": meta.get("thermal_guard_stats", {}),
                    "selected_attempt": meta.get("selected_attempt", mode),
                    "fallback_triggered": bool(meta.get("fallback_triggered", False)),
                    "fallback_cost_ms": float(meta.get("fallback_cost_ms", 0.0)),
                    "attempts": meta.get("attempts"),
                    "peak_rss_mb": round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0, 2),
                }
                report["runs"].append(rec)
                if prof_name == "baseline_photon":
                    baseline_by_key[(board_id, seed)] = rec

    # Compute per-factor speedups vs baseline_photon
    for rec in report["runs"]:
        bkey = (rec["board"], rec["seed"])
        base = baseline_by_key.get(bkey)
        if base is None:
            continue
        bt = base["timing_ms"]
        rt = rec["timing_ms"]

        def _ratio(num: float, den: float) -> Optional[float]:
            if den <= 1e-6 or num <= 1e-6:
                return None
            return round(num / den, 3)

        sp_entry = {
            "total_speedup": _ratio(base["total_ms"], rec["total_ms"]),
            "pad_mask_speedup": _ratio(bt.get("pad_mask_ms", 0.0), rt.get("pad_mask_ms", 0.0)),
            "astar_speedup": _ratio(bt.get("astar_ms", 0.0), rt.get("astar_ms", 0.0)),
            "candidate_gen_speedup": _ratio(bt.get("candidate_gen_ms", 0.0), rt.get("candidate_gen_ms", 0.0)),
            "conflict_build_speedup": _ratio(bt.get("conflict_build_ms", 0.0), rt.get("conflict_build_ms", 0.0)),
            "cpsat_speedup": _ratio(bt.get("cpsat_ms", 0.0), rt.get("cpsat_ms", 0.0)),
        }
        report["speedups_vs_baseline"][f"{rec['board']}_s{rec['seed']}_{rec['profile']}"] = sp_entry

    out_json.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description="Phase 10 PCB Router & Single-Factor Ablation")
    parser.add_argument("--ablation-dev", action="store_true", help="Run dev-only single-factor ablation")
    parser.add_argument("--boards", default="sparkfun_lis3dh_micro,sparkfun_qwiic_dpad")
    parser.add_argument("--seeds", default="42")
    parser.add_argument("--mode", default="adaptive_photon_none", choices=list(SUPPORTED_MODES))
    parser.add_argument("--out-dir", default="runs/phase9_15/p10_out")
    parser.add_argument("--out-json", default="runs/phase9_15/p10_ablation_dev.json")
    parser.add_argument("--wall-budget-s", type=float, default=120.0)
    args = parser.parse_args()

    boards = [b.strip() for b in args.boards.split(",") if b.strip()]
    seeds = [int(s.strip()) for s in args.seeds.split(",") if s.strip()]

    if args.ablation_dev:
        rep = run_dev_ablation(
            boards=boards,
            seeds=seeds,
            out_json=pathlib.Path(args.out_json),
            wall_budget_s=args.wall_budget_s,
        )
        for r in rep["runs"]:
            tm = r["timing_ms"]
            print(
                f"{r['board']:22s} {r['profile']:20s} comp={r['completion_pct']:6.2f}% "
                f"pyDRC={r['py_drc_violations']} th={r['py_starved_thermal']} "
                f"tot={r['total_ms']:7.1f}ms pm={tm.get('pad_mask_ms',0):6.1f} "
                f"as={tm.get('astar_ms',0):6.1f} cg={tm.get('candidate_gen_ms',0):6.1f} "
                f"cb={tm.get('conflict_build_ms',0):6.1f} cp={tm.get('cpsat_ms',0):6.1f} "
                f"wl={r['wirelength_mm']:6.2f} vias={r['via_count']:2d}"
            )
        print(f"Saved ablation JSON to {args.out_json}")
        return

    out_dir = pathlib.Path(args.out_dir)
    cfg = P10Config()
    for board_id in boards:
        unr_pcb, unr_pro = resolve_board_inputs(board_id)
        board = load_kicad_board(board_id, str(unr_pcb), str(unr_pro))
        for seed in seeds:
            out_pcb = routed_pcb_path(out_dir, args.mode, board_id, seed)
            out_pro = routed_pro_path(out_pcb)
            verify_filename_canonicalization(board_id, unr_pcb, out_pcb)
            out_pcb.parent.mkdir(parents=True, exist_ok=True)
            segs, vias, meta = route_board_p10(
                board,
                mode=args.mode,
                seed=seed,
                config=cfg,
                wall_budget_s=args.wall_budget_s,
            )
            write_routed_kicad_pcb(board, segs, vias, str(out_pcb))
            shutil.copyfile(unr_pro, out_pro)
            drc = run_independent_drc_p10(str(out_pcb), str(out_pro), board_id)
            print(
                f"{board_id:24s} {args.mode:20s} s{seed}: "
                f"comp={drc['completion_pct']:.2f}% pyDRC={drc['independent_python_drc_violations']} "
                f"th={drc['py_starved_thermal']} total={meta['runtime_s']:.3f}s "
                f"wl={drc['total_wirelength_mm']:.2f} vias={drc['via_count']}"
            )


if __name__ == "__main__":
    main()
