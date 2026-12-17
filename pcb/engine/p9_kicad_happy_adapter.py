#!/usr/bin/env python3
"""Phase 9 thin, zero-LLM, deterministic adapter over pinned `../kicad-happy-ref`.

Wraps read-only `../kicad-happy-ref` (MIT License, pinned commit
`6b9767e19979cdef91631573753b1547efdbeab9`) CLI analyzers:
  - `analyze_schematic.py`
  - `analyze_pcb.py` (`--full`)
  - `analyze_emc.py`
  - `cross_analysis.py`
  - `cross_verify.py`

Design invariants (read-only adapter & fail-closed boundaries):
  - Read-only upstream invocation; never mutates `../kicad-happy-ref` or copies trees.
  - Strictly zero-LLM (`--only-deterministic`), offline, no distributor/fab APIs.
  - Explicit applicability & fail-closed `UNKNOWN` tracking: missing stackup,
    missing schematic, missing filled zones, missing footprints/components, or
    missing official KiCad 10 DRC JSON are NEVER silently converted to `PASS`.
  - Deterministic geometric pre-checks (`P9-CONN-001`, `P9-CLR-001`, `P9-THM-001`,
    `P9-KO-TRACK`, `P9-MASK-BRIDGE`) built directly over read-only
    `kicad-happy-ref` S-expr/PCB parsers to expose `kicad-happy` coverage gaps
    prior to official Colab `kicad-cli 10.x` DRC cross-check.
  - Every report carries `verification_tier = "STATIC_ADAPTER_PLUS_MODEL_PROXY"`
    and never claims physical SI/PI/EMI compliance or production DRC sign-off.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import pathlib
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

ADAPTER_VERSION = "0.9.0"
SCHEMA_VERSION = 1
VERIFICATION_TIER = "STATIC_ADAPTER_PLUS_MODEL_PROXY"

PINNED_COMMIT = "6b9767e19979cdef91631573753b1547efdbeab9"
UPSTREAM_LICENSE = "MIT"
UPSTREAM_VERSION = "3.0.2"

ENGINE_DIR = pathlib.Path(__file__).resolve().parent
LAB_ROOT = ENGINE_DIR.parent.parent
DEFAULT_KICAD_HAPPY_DIR = (LAB_ROOT.parent / "kicad-happy-ref").resolve()

ANALYZER_RELPATHS: Dict[str, str] = {
    "schematic": "skills/kicad/scripts/analyze_schematic.py",
    "pcb": "skills/kicad/scripts/analyze_pcb.py",
    "emc": "skills/emc/scripts/analyze_emc.py",
    "cross_analysis": "skills/kicad/scripts/cross_analysis.py",
    "cross_verify": "skills/kicad/scripts/cross_verify.py",
}

EXPECTED_SCRIPT_SHA256S: Dict[str, str] = {
    "skills/kicad/scripts/analyze_schematic.py": "d38efadd34dd238d357841c48ea58ce59a8758b4810bcf82d5d42da1fe4506c0",
    "skills/kicad/scripts/analyze_pcb.py": "32c611525e1a674ddd4c6809a860062b809511cd4e56be40ea70b65e7f876328",
    "skills/emc/scripts/analyze_emc.py": "b555c133b7d8eb1237bbf3f19172c0e7047f84115a935d4ee1120b6b16fd5147",
    "skills/kicad/scripts/cross_analysis.py": "1f06ecfac0b9d1d9994094bc3ad0057443513e7ca54a0aee1c9c4bb8b39d4978",
    "skills/kicad/scripts/cross_verify.py": "35f2c34193d6da319c35412f764ebd03b44a031a9df9065df466e6e8f506272f",
}

DISPOSITION_TABLE: List[Dict[str, Any]] = [
    {
        "disposition": "REUSE",
        "modules": [
            "skills/kicad/scripts/kicad_core/sexp.py",
            "skills/kicad/scripts/kicad_core/netnames.py",
            "skills/kicad/scripts/kicad_core/values.py",
            "skills/kicad/scripts/kicad_core/passives.py",
            "skills/kicad/scripts/kicad_core/project.py",
            "skills/kicad/scripts/kicad_core/pairing.py",
            "skills/kicad/scripts/kicad_core/coords.py",
            "skills/kicad/scripts/kicad_core/instances.py",
            "skills/kicad/scripts/kicad_core/pdn.py",
            "skills/kicad/scripts/schematic/reader.py",
            "skills/kicad/scripts/schematic/hierarchy.py",
            "skills/kicad/scripts/schematic/connectivity.py",
            "skills/kicad/scripts/schematic/erc_pins.py",
            "skills/kicad/scripts/pcb/reader.py",
            "skills/kicad/scripts/pcb/geometry.py",
            "skills/kicad/scripts/pcb/connectivity.py",
            "skills/kicad/scripts/pcb/dfm.py",
            "skills/kicad/scripts/analyze_schematic.py",
            "skills/kicad/scripts/analyze_pcb.py",
            "skills/kicad/scripts/cross_analysis.py",
            "skills/kicad/scripts/cross_verify.py",
            "skills/kicad/scripts/diff_analysis.py",
        ],
        "target_phases": ["Phase 9", "Phase 10", "Phase 11", "Phase 12", "Phase 13", "Phase 14"],
        "rationale": (
            "Frozen KiCad 5-10 S-expr/DRU/project parsing, hierarchical netlists, "
            "ZoneFills strip index, schematic<->PCB pairing (pair_by_path), and "
            "deterministic regression diffing."
        ),
    },
    {
        "disposition": "ADAPT",
        "modules": [
            "skills/kicad/scripts/schematic/net_analysis.py",
            "skills/kicad/scripts/signal_detectors.py",
            "skills/kicad/scripts/domain_detectors.py",
            "skills/kicad/scripts/validation_detectors.py",
            "skills/datasheets/datasheet_types/cache_reader.py",
            "skills/spice/scripts/extract_parasitics.py",
            "skills/spice/scripts/simulate_subcircuits.py",
        ],
        "target_phases": ["Phase 11", "Phase 13"],
        "rationale": (
            "Wrap detectors with Phase 11 HARD/SOFT/UNKNOWN epistemic gates; restrict "
            "datasheets to offline SHA-verified cache (quality >= 75, stale == False); "
            "run local ngspice only (MODEL-tagged, no PSpice)."
        ),
    },
    {
        "disposition": "IMPROVE",
        "modules": [
            "skills/kicad/scripts/pcb/routing.py",
            "skills/kicad/scripts/pcb/copper.py",
            "skills/kicad/scripts/kicad_core/hotloop.py",
            "skills/emc/scripts/emc_formulas.py",
            "skills/emc/scripts/emc_rules.py",
            "skills/emc/scripts/emc_spice.py",
        ],
        "target_phases": ["Phase 10", "Phase 13"],
        "rationale": (
            "Replace 2.0 mm coarse GP-001 sampling, self-canceling 6-pad shoelace "
            "polygon_loop_area, and return-blind via self-L with 0.25 mm post-refill "
            "return-path tracing, 3D routed loop inductance, thermal-spoke checks, "
            "and unified G07 PDN."
        ),
    },
    {
        "disposition": "DEFER",
        "modules": [
            "skills/bom/scripts/bom_manager.py",
            "skills/bom/scripts/translate_bom_pnp.py",
            "skills/kicad/scripts/analyze_gerbers.py",
            "skills/kicad/scripts/analyze_thermal.py",
            "skills/kicad/scripts/lifecycle_audit.py",
            "skills/kicad/scripts/what_if.py",
            "skills/kicad/scripts/fab_release_gate.py",
        ],
        "target_phases": ["Post-Phase 15"],
        "rationale": (
            "Out of routing/co-design critical path; optional read-only DFM/BOM "
            "reporting only after Phase 15 holdout closure (never fab sign-off)."
        ),
    },
    {
        "disposition": "NOT_ADOPTED",
        "modules": [
            "skills/digikey/*",
            "skills/mouser/*",
            "skills/lcsc/*",
            "skills/element14/*",
            "skills/jlcpcb/*",
            "skills/pcbway/*",
            "skills/datasheets/distributor_core/download.py",
            "skills/datasheets/distributor_core/token_cache.py",
            "skills/kicad/scripts/export_issues.py",
            "skills/bom/scripts/edit_properties.py",
        ],
        "target_phases": [],
        "rationale": (
            "Live APIs, OAuth tokens, Playwright scraping, fab ordering, gh "
            "publishing, and unguarded schematic mutation violate AGENTS.md."
        ),
    },
]

_VALID_DISPOSITIONS = frozenset({"REUSE", "ADAPT", "IMPROVE", "DEFER", "NOT_ADOPTED"})
_NOT_ADOPTED_PREFIXES = (
    "skills/digikey/",
    "skills/mouser/",
    "skills/lcsc/",
    "skills/element14/",
    "skills/jlcpcb/",
    "skills/pcbway/",
)


def get_disposition_table() -> List[Dict[str, Any]]:
    """Return a deep copy of the Phase 9 kicad-happy disposition table."""
    return json.loads(json.dumps(DISPOSITION_TABLE))


def sha256_file(path: pathlib.Path) -> str:
    """Return lowercase hex SHA-256 of a file."""
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def verify_upstream_pin(
    kicad_happy_dir: pathlib.Path = DEFAULT_KICAD_HAPPY_DIR,
    expected_commit: str = PINNED_COMMIT,
    expected_script_sha256s: Optional[Dict[str, str]] = None,
) -> Dict[str, Any]:
    """Verify `kicad-happy-ref` HEAD, clean git status, and expected entrypoint SHA-256 hashes."""
    kh_dir = pathlib.Path(kicad_happy_dir).resolve()
    if not kh_dir.is_dir():
        raise FileNotFoundError(f"kicad-happy-ref directory not found: {kh_dir}")

    proc = subprocess.run(
        ["git", "-C", str(kh_dir), "rev-parse", "HEAD"],
        capture_output=True,
        text=True,
        check=False,
    )
    actual_commit = proc.stdout.strip() if proc.returncode == 0 else ""
    commit_verified = actual_commit == expected_commit
    if not commit_verified:
        raise RuntimeError(
            f"kicad-happy-ref commit mismatch: expected {expected_commit}, got {actual_commit!r}"
        )

    # Reject any modified, staged, or untracked files in pinned upstream checkout
    st_proc = subprocess.run(
        ["git", "-C", str(kh_dir), "status", "--porcelain"],
        capture_output=True,
        text=True,
        check=False,
    )
    if st_proc.returncode != 0:
        raise RuntimeError(
            f"kicad-happy-ref git status failed (rc={st_proc.returncode}): {st_proc.stderr.strip()}"
        )
    dirty_entries = [line for line in st_proc.stdout.splitlines() if line.strip()]
    if dirty_entries:
        raise RuntimeError(
            f"kicad-happy-ref working tree is dirty ({len(dirty_entries)} modified/untracked entries): "
            f"{dirty_entries[:5]}"
        )

    expected_hashes = (
        dict(EXPECTED_SCRIPT_SHA256S)
        if expected_script_sha256s is None
        else dict(expected_script_sha256s)
    )
    script_sha256s: Dict[str, str] = {}
    hash_mismatches: List[str] = []
    for name, rel in ANALYZER_RELPATHS.items():
        if any(rel.startswith(p) for p in _NOT_ADOPTED_PREFIXES):
            raise RuntimeError(f"Refusing to invoke NOT_ADOPTED script: {rel}")
        sp = kh_dir / rel
        if not sp.is_file():
            raise FileNotFoundError(f"Missing kicad-happy script ({name}): {sp}")
        actual_sha = sha256_file(sp)
        script_sha256s[rel] = actual_sha
        exp_sha = expected_hashes.get(rel)
        if exp_sha is None:
            hash_mismatches.append(f"{rel}: missing expected SHA-256")
        elif actual_sha != exp_sha:
            hash_mismatches.append(f"{rel}: expected {exp_sha}, got {actual_sha}")

    if hash_mismatches:
        raise RuntimeError(
            "kicad-happy-ref entrypoint SHA-256 verification failed: " + "; ".join(hash_mismatches)
        )

    return {
        "repo": "kicad-happy-ref",
        "path": str(kh_dir),
        "license": UPSTREAM_LICENSE,
        "version": UPSTREAM_VERSION,
        "pinned_commit": expected_commit,
        "actual_commit": actual_commit,
        "commit_verified": commit_verified,
        "working_tree_clean": True,
        "dirty_entries": [],
        "script_hashes_verified": True,
        "script_sha256s": script_sha256s,
    }


def _run_cli_json(
    cmd: Sequence[str],
    output_path: pathlib.Path,
    timeout_s: float = 60.0,
) -> Dict[str, Any]:
    """Invoke a zero-LLM kicad-happy CLI script writing JSON to `output_path`."""
    t0 = time.monotonic()
    env = dict(os.environ)
    env["PYTHONHASHSEED"] = "0"
    proc = subprocess.run(
        list(cmd),
        capture_output=True,
        text=True,
        timeout=timeout_s,
        env=env,
        check=False,
    )
    elapsed_ms = round((time.monotonic() - t0) * 1000.0, 2)
    payload: Optional[Dict[str, Any]] = None
    parse_error: Optional[str] = None
    if proc.returncode == 0 and output_path.is_file():
        try:
            payload = json.loads(output_path.read_text(encoding="utf-8"))
        except Exception as exc:
            parse_error = f"JSON parse error: {exc}"
    elif proc.returncode == 0:
        parse_error = f"Expected JSON output file missing: {output_path}"

    return {
        "ran": True,
        "returncode": proc.returncode,
        "elapsed_ms": elapsed_ms,
        "parse_error": parse_error,
        "stderr_tail": proc.stderr.strip().splitlines()[-8:] if proc.stderr.strip() else [],
        "payload": payload,
    }


# ---------------------------------------------------------------------------
# Read-only geometric helpers using kicad-happy-ref's own S-expr & PCB reader
# ---------------------------------------------------------------------------


_KH_MODULES_CACHE: Dict[str, Dict[str, Any]] = {}


def _load_kh_modules(kh_dir: pathlib.Path) -> Dict[str, Any]:
    """Import read-only `kicad-happy-ref` modules without colliding with repo `pcb` package."""
    scripts_dir = str((kh_dir / "skills" / "kicad" / "scripts").resolve())
    cached = _KH_MODULES_CACHE.get(scripts_dir)
    if cached is not None:
        return cached

    import importlib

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
        sexp_mod = importlib.import_module("kicad_core.sexp")
        proj_mod = importlib.import_module("kicad_core.project")
        pipe_mod = importlib.import_module("pcb.pipeline")
        rdr_mod = importlib.import_module("pcb.reader")
        bundle = {
            "find_all": sexp_mod.find_all,
            "find_first": sexp_mod.find_first,
            "get_value": sexp_mod.get_value,
            "load_kicad_pro": proj_mod.load_kicad_pro,
            "read_board": pipe_mod.read_board,
            "_extract_keepout_zones": rdr_mod._extract_keepout_zones,
        }
        _KH_MODULES_CACHE[scripts_dir] = bundle
        return bundle
    finally:
        # Remove kicad-happy `pcb.*` from sys.modules and restore repo `pcb.*`
        for k in [k for k in list(sys.modules.keys()) if k == "pcb" or k.startswith("pcb.")]:
            sys.modules.pop(k, None)
        sys.modules.update(saved_pcb)
        if path_added and scripts_dir in sys.path:
            sys.path.remove(scripts_dir)


def _point_to_segment_dist(
    px: float, py: float, x1: float, y1: float, x2: float, y2: float
) -> float:
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 <= 1e-18:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def _segments_intersect(
    a1: Tuple[float, float],
    a2: Tuple[float, float],
    b1: Tuple[float, float],
    b2: Tuple[float, float],
) -> bool:
    def _orient(p: Tuple[float, float], q: Tuple[float, float], r: Tuple[float, float]) -> float:
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    def _on_seg(p: Tuple[float, float], q: Tuple[float, float], r: Tuple[float, float]) -> bool:
        return (
            min(p[0], r[0]) - 1e-9 <= q[0] <= max(p[0], r[0]) + 1e-9
            and min(p[1], r[1]) - 1e-9 <= q[1] <= max(p[1], r[1]) + 1e-9
        )

    o1 = _orient(a1, a2, b1)
    o2 = _orient(a1, a2, b2)
    o3 = _orient(b1, b2, a1)
    o4 = _orient(b1, b2, a2)
    if (o1 > 1e-12 and o2 < -1e-12 or o1 < -1e-12 and o2 > 1e-12) and (
        o3 > 1e-12 and o4 < -1e-12 or o3 < -1e-12 and o4 > 1e-12
    ):
        return True
    if abs(o1) <= 1e-12 and _on_seg(a1, b1, a2):
        return True
    if abs(o2) <= 1e-12 and _on_seg(a1, b2, a2):
        return True
    if abs(o3) <= 1e-12 and _on_seg(b1, a1, b2):
        return True
    if abs(o4) <= 1e-12 and _on_seg(b1, a2, b2):
        return True
    return False


def _segment_to_segment_dist(
    a1: Tuple[float, float],
    a2: Tuple[float, float],
    b1: Tuple[float, float],
    b2: Tuple[float, float],
) -> float:
    if _segments_intersect(a1, a2, b1, b2):
        return 0.0
    return min(
        _point_to_segment_dist(a1[0], a1[1], b1[0], b1[1], b2[0], b2[1]),
        _point_to_segment_dist(a2[0], a2[1], b1[0], b1[1], b2[0], b2[1]),
        _point_to_segment_dist(b1[0], b1[1], a1[0], a1[1], a2[0], a2[1]),
        _point_to_segment_dist(b2[0], b2[1], a1[0], a1[1], a2[0], a2[1]),
    )


def _point_in_poly(px: float, py: float, poly: Sequence[Tuple[float, float]]) -> bool:
    inside = False
    n = len(poly)
    if n < 3:
        return False
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > py) != (yj > py)) and (
            px < (xj - xi) * (py - yi) / ((yj - yi) if (yj != yi) else 1e-18) + xi
        ):
            inside = not inside
        j = i
    return inside


def _segment_to_aabb_dist(
    x1: float, y1: float, x2: float, y2: float, hx: float, hy: float
) -> float:
    """Exact Euclidean distance from segment (x1,y1)-(x2,y2) to centered box [-hx,hx]x[-hy,hy]."""
    # Check endpoints inside box
    if (-hx <= x1 <= hx and -hy <= y1 <= hy) or (-hx <= x2 <= hx and -hy <= y2 <= hy):
        return 0.0
    corners = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
    edges = [(corners[i], corners[(i + 1) % 4]) for i in range(4)]
    for e1, e2 in edges:
        if _segments_intersect((x1, y1), (x2, y2), e1, e2):
            return 0.0
    return min(_segment_to_segment_dist((x1, y1), (x2, y2), e1, e2) for e1, e2 in edges)


def _pad_to_segment_edge_dist(
    pad: Dict[str, Any], seg: Dict[str, Any]
) -> float:
    """Exact edge-to-edge distance (mm) between a PCB pad and a copper track segment."""
    px = float(pad.get("abs_x", pad.get("x", 0.0)))
    py = float(pad.get("abs_y", pad.get("y", 0.0)))
    w = float(pad.get("width", 0.0) or 0.0)
    h = float(pad.get("height", 0.0) or 0.0)
    angle_deg = float(pad.get("abs_angle", pad.get("angle", 0.0)) or 0.0)
    shape = str(pad.get("shape", "rect")).lower()

    sx1, sy1 = float(seg["x1"]), float(seg["y1"])
    sx2, sy2 = float(seg["x2"]), float(seg["y2"])
    half_sw = float(seg.get("width", 0.0) or 0.0) / 2.0

    # Transform segment into pad-local coordinates
    rad = math.radians(-angle_deg)
    ca, sa = math.cos(rad), math.sin(rad)
    lx1 = (sx1 - px) * ca - (sy1 - py) * sa
    ly1 = (sx1 - px) * sa + (sy1 - py) * ca
    lx2 = (sx2 - px) * ca - (sy2 - py) * sa
    ly2 = (sx2 - px) * sa + (sy2 - py) * ca

    if shape == "circle":
        d_center = _point_to_segment_dist(0.0, 0.0, lx1, ly1, lx2, ly2)
        return max(0.0, d_center - w / 2.0 - half_sw)
    if shape == "oval":
        if abs(w - h) < 1e-6:
            d_center = _point_to_segment_dist(0.0, 0.0, lx1, ly1, lx2, ly2)
            return max(0.0, d_center - w / 2.0 - half_sw)
        r = min(w, h) / 2.0
        if w > h:
            span = (w - h) / 2.0
            d_core = _segment_to_segment_dist((-span, 0.0), (span, 0.0), (lx1, ly1), (lx2, ly2))
        else:
            span = (h - w) / 2.0
            d_core = _segment_to_segment_dist((0.0, -span), (0.0, span), (lx1, ly1), (lx2, ly2))
        return max(0.0, d_core - r - half_sw)
    if shape == "roundrect":
        rr = float(pad.get("roundrect_rratio", 0.25) or 0.25)
        r = min(w, h) * min(max(rr, 0.0), 0.5)
        hx = max(0.0, w / 2.0 - r)
        hy = max(0.0, h / 2.0 - r)
        d_core = _segment_to_aabb_dist(lx1, ly1, lx2, ly2, hx, hy)
        return max(0.0, d_core - r - half_sw)
    # Default rectangular pad
    d_box = _segment_to_aabb_dist(lx1, ly1, lx2, ly2, w / 2.0, h / 2.0)
    return max(0.0, d_box - half_sw)


def _pad_on_copper_layer(pad: Dict[str, Any], layer: str) -> bool:
    layers = pad.get("layers") or []
    for pl in layers:
        if pl == layer or pl == "*.Cu" or (pl == "F&B.Cu" and layer in ("F.Cu", "B.Cu")):
            return True
    return False


def _pad_on_mask_layer(pad: Dict[str, Any], mask_layer: str) -> bool:
    layers = pad.get("layers") or []
    for pl in layers:
        if pl == mask_layer or pl == "*.Mask":
            return True
    return False


def _expand_zone_copper_layers(layers: Sequence[str], board_copper_layers: Sequence[str]) -> List[str]:
    out: List[str] = []
    for l in layers:
        if l == "*.Cu":
            out.extend(board_copper_layers)
        elif l == "F&B.Cu":
            for c in ("F.Cu", "B.Cu"):
                if c in board_copper_layers:
                    out.append(c)
        elif l in board_copper_layers:
            out.append(l)
    # Preserve order, deduplicate
    seen = set()
    uniq = []
    for c in out:
        if c not in seen:
            seen.add(c)
            uniq.append(c)
    return uniq


def _extract_raw_pad_and_mask_details(
    root: list,
    find_all: Any,
    get_value: Any,
    find_first: Any,
) -> Tuple[Dict[Tuple[str, str], Dict[str, Any]], List[Dict[str, Any]], float]:
    """Extract pad thermal_bridge_angle, solder_mask_margin, zone_connect, and F/B.Mask graphics."""
    pad_extras: Dict[Tuple[str, str], Dict[str, Any]] = {}
    for fp in find_all(root, "footprint") + find_all(root, "module"):
        ref = ""
        for prop in find_all(fp, "property"):
            if len(prop) >= 3 and prop[1] == "Reference":
                ref = str(prop[2])
                break
        if not ref:
            for ft in find_all(fp, "fp_text"):
                if len(ft) >= 3 and ft[1] == "reference":
                    ref = str(ft[2])
                    break
        for pnode in find_all(fp, "pad"):
            pnum = str(pnode[1]) if len(pnode) > 1 else ""
            tba = get_value(pnode, "thermal_bridge_angle")
            smm = get_value(pnode, "solder_mask_margin")
            zc = get_value(pnode, "zone_connect")
            pad_extras[(ref, pnum)] = {
                "thermal_bridge_angle": float(tba) if tba is not None else None,
                "solder_mask_margin": float(smm) if smm is not None else None,
                "zone_connect": str(zc) if zc is not None else None,
            }

    mask_apertures: List[Dict[str, Any]] = []
    for gtype in ("gr_rect", "gr_poly"):
        for node in find_all(root, gtype):
            layer = get_value(node, "layer")
            if layer not in ("F.Mask", "B.Mask"):
                continue
            pts: List[Tuple[float, float]] = []
            if gtype == "gr_rect":
                st = find_first(node, "start")
                en = find_first(node, "end")
                if st and en and len(st) >= 3 and len(en) >= 3:
                    x1, y1 = float(st[1]), float(st[2])
                    x2, y2 = float(en[1]), float(en[2])
                    pts = [
                        (min(x1, x2), min(y1, y2)),
                        (max(x1, x2), min(y1, y2)),
                        (max(x1, x2), max(y1, y2)),
                        (min(x1, x2), max(y1, y2)),
                    ]
            else:
                pblk = find_first(node, "pts")
                if pblk:
                    for xy in find_all(pblk, "xy"):
                        if len(xy) >= 3:
                            pts.append((float(xy[1]), float(xy[2])))
            if len(pts) >= 3:
                mask_apertures.append({"layer": layer, "kind": gtype, "pts": pts})

    pad_to_mask_clearance = 0.0
    setup_node = find_first(root, "setup")
    if setup_node:
        pmc = get_value(setup_node, "pad_to_mask_clearance")
        if pmc is not None:
            try:
                pad_to_mask_clearance = float(pmc)
            except (ValueError, TypeError):
                pass

    return pad_extras, mask_apertures, pad_to_mask_clearance


def _run_adapter_geometry_checks(
    pcb_path: pathlib.Path,
    pcb_json: Optional[Dict[str, Any]],
    kh_dir: pathlib.Path,
) -> List[Dict[str, Any]]:
    """Deterministic geometric checks filling kicad-happy PCB coverage gaps (D1-D4).

    Uses kicad-happy-ref's own frozen `kicad_core.sexp`, `kicad_core.project`,
    and `pcb.reader` (read-only) so S-expr parsing is never duplicated.
    """
    kh = _load_kh_modules(kh_dir)
    find_all = kh["find_all"]
    find_first = kh["find_first"]
    get_value = kh["get_value"]
    load_kicad_pro = kh["load_kicad_pro"]
    read_board = kh["read_board"]
    _extract_keepout_zones = kh["_extract_keepout_zones"]

    board = read_board(str(pcb_path))
    pro = load_kicad_pro(str(pcb_path), exact=True) or {}
    pro_rules = (pro.get("board") or {}).get("design_settings", {}).get("rules") or {}
    pro_classes = (pro.get("net_settings") or {}).get("classes") or []

    # Effective minimum clearance & thermal spoke rules
    default_cls_clr = 0.0
    for cls in pro_classes:
        if cls.get("name") == "Default" and isinstance(cls.get("clearance"), (int, float)):
            default_cls_clr = float(cls["clearance"])
            break
    min_clearance_mm = max(
        float(pro_rules.get("min_clearance", 0.0) or 0.0),
        default_cls_clr,
    )
    min_resolved_spokes = int(pro_rules.get("min_resolved_spokes", 2) or 2)
    solder_mask_min_width = float(pro_rules.get("solder_mask_min_width", 0.0) or 0.0)
    copper_edge_clr = float(pro_rules.get("min_copper_edge_clearance", 0.25) or 0.25)

    pad_extras, mask_apertures, pad_to_mask_clearance = _extract_raw_pad_and_mask_details(
        board.root, find_all, get_value, find_first
    )

    board_copper_layers = [
        l["name"] for l in board.layers if l.get("type") in ("signal", "power", "mixed") or str(l.get("name", "")).endswith(".Cu")
    ]
    segments = board.tracks.get("segments", [])
    vias = board.vias.get("vias", [])

    # Flatten pads with owner ref and net
    all_pads: List[Dict[str, Any]] = []
    for fp in board.footprints:
        ref = fp.get("reference", "")
        for p in fp.get("pads", []):
            p_copy = dict(p)
            p_copy["ref"] = ref
            p_copy["extras"] = pad_extras.get((ref, str(p.get("number", ""))), {})
            all_pads.append(p_copy)

    findings: List[Dict[str, Any]] = []

    # ------------------------------------------------------------------
    # 1. Partial open ratline check (P9-CONN-001): complements RT-001
    #    when a net has >=3 pads and some segments exist, leaving an island.
    # ------------------------------------------------------------------
    pads_by_net: Dict[int, List[Dict[str, Any]]] = {}
    for p in all_pads:
        nid = int(p.get("net_number", 0) or 0)
        if nid > 0:
            pads_by_net.setdefault(nid, []).append(p)

    zone_nets_with_copper: Dict[int, List[Dict[str, Any]]] = {}
    for z in board.zones:
        if z.get("is_keepout"):
            continue
        zn = int(z.get("net", 0) or 0)
        if zn > 0:
            zone_nets_with_copper.setdefault(zn, []).append(z)

    already_unrouted_nets = {
        u.get("net_name")
        for u in ((pcb_json or {}).get("connectivity") or {}).get("unrouted", [])
        if u.get("net_name")
    }

    for nid, npads in sorted(pads_by_net.items()):
        net_name = board.net_names.get(nid, f"net_{nid}")
        if len(npads) < 2 or net_name in already_unrouted_nets:
            continue
        if nid in zone_nets_with_copper:
            # Zone-connected nets are checked by zone/thermal checks below.
            continue
        nsegs = [s for s in segments if int(s.get("net", 0) or 0) == nid]
        nvias = [v for v in vias if int(v.get("net", 0) or 0) == nid]
        if not nsegs and not nvias:
            continue  # Already caught by kicad-happy RT-001
        # Union-find over pads + segment endpoints + vias
        nodes: List[Tuple[float, float, str]] = []
        parent: List[int] = []

        def _find(a: int) -> int:
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        def _union(a: int, b: int) -> None:
            ra, rb = _find(a), _find(b)
            if ra != rb:
                parent[ra] = rb

        pad_indices: List[int] = []
        for p in npads:
            idx = len(nodes)
            nodes.append((float(p["abs_x"]), float(p["abs_y"]), "pad"))
            parent.append(idx)
            pad_indices.append(idx)

        seg_pairs: List[Tuple[int, int, str]] = []
        for s in nsegs:
            i1 = len(nodes)
            nodes.append((float(s["x1"]), float(s["y1"]), s["layer"]))
            parent.append(i1)
            i2 = len(nodes)
            nodes.append((float(s["x2"]), float(s["y2"]), s["layer"]))
            parent.append(i2)
            _union(i1, i2)
            seg_pairs.append((i1, i2, s["layer"]))

        via_indices: List[int] = []
        for v in nvias:
            iv = len(nodes)
            nodes.append((float(v["x"]), float(v["y"]), "*.Cu"))
            parent.append(iv)
            via_indices.append(iv)

        # Connect touching/T-junction segments on same layer
        for idx_a, (sa, (a1, _a2, la)) in enumerate(zip(nsegs, seg_pairs)):
            p_a1 = (float(sa["x1"]), float(sa["y1"]))
            p_a2 = (float(sa["x2"]), float(sa["y2"]))
            for idx_b in range(idx_a + 1, len(nsegs)):
                sb, (b1, _b2, lb) = nsegs[idx_b], seg_pairs[idx_b]
                if la != lb:
                    continue
                p_b1 = (float(sb["x1"]), float(sb["y1"]))
                p_b2 = (float(sb["x2"]), float(sb["y2"]))
                tol = (float(sa.get("width", 0.0)) + float(sb.get("width", 0.0))) / 2.0 + 0.02
                if _segment_to_segment_dist(p_a1, p_a2, p_b1, p_b2) <= tol:
                    _union(a1, b1)

        # Connect vias to touching segments (on any copper layer for through vias)
        for iv, v in zip(via_indices, nvias):
            vx, vy = float(v["x"]), float(v["y"])
            vr = float(v.get("size", 0.0) or 0.0) / 2.0
            for sa, (a1, _a2, _la) in zip(nsegs, seg_pairs):
                d = _point_to_segment_dist(vx, vy, float(sa["x1"]), float(sa["y1"]), float(sa["x2"]), float(sa["y2"]))
                if d <= vr + float(sa.get("width", 0.0)) / 2.0 + 0.02:
                    _union(iv, a1)

        # Connect pads to touching segments/vias
        for pi, p in zip(pad_indices, npads):
            for s, (i1, _i2, sl) in zip(nsegs, seg_pairs):
                if _pad_on_copper_layer(p, sl) and _pad_to_segment_edge_dist(p, s) <= 0.02:
                    _union(pi, i1)
            for iv, v in zip(via_indices, nvias):
                vr = float(v.get("size", 0.0) or 0.0) / 2.0
                if math.hypot(float(p["abs_x"]) - float(v["x"]), float(p["abs_y"]) - float(v["y"])) <= max(
                    float(p.get("width", 0.0) or 0.0), float(p.get("height", 0.0) or 0.0)
                ) / 2.0 + vr + 0.02:
                    _union(pi, iv)

        roots = {_find(pi) for pi in pad_indices}
        if len(roots) > 1:
            comps = sorted({p["ref"] for p in npads if p["ref"]})
            findings.append({
                "rule_id": "P9-CONN-001",
                "source": "p9_adapter_geom",
                "category": "connectivity",
                "severity": "error",
                "status_tier": "HARD_DEFECT",
                "summary": f"Partial open ratline on net {net_name} ({len(roots)} disconnected islands)",
                "description": (
                    f"Net {net_name} has {len(npads)} pads split into {len(roots)} disconnected copper islands."
                ),
                "nets": [net_name],
                "components": comps,
                "metrics": {"island_count": len(roots), "pad_count": len(npads)},
            })

    # ------------------------------------------------------------------
    # 2. Trace-to-pad clearance breach check (P9-CLR-001) -> catches D2
    # ------------------------------------------------------------------
    if min_clearance_mm > 0.0:
        for seg in segments:
            s_net = int(seg.get("net", 0) or 0)
            s_layer = str(seg.get("layer", ""))
            s_net_name = board.net_names.get(s_net, f"net_{s_net}") if s_net > 0 else ""
            sx_min = min(float(seg["x1"]), float(seg["x2"])) - float(seg.get("width", 0.0)) / 2.0 - min_clearance_mm - 2.0
            sx_max = max(float(seg["x1"]), float(seg["x2"])) + float(seg.get("width", 0.0)) / 2.0 + min_clearance_mm + 2.0
            sy_min = min(float(seg["y1"]), float(seg["y2"])) - float(seg.get("width", 0.0)) / 2.0 - min_clearance_mm - 2.0
            sy_max = max(float(seg["y1"]), float(seg["y2"])) + float(seg.get("width", 0.0)) / 2.0 + min_clearance_mm + 2.0

            for pad in all_pads:
                p_net = int(pad.get("net_number", 0) or 0)
                if p_net == s_net and p_net > 0:
                    continue
                if not _pad_on_copper_layer(pad, s_layer):
                    continue
                px, py = float(pad["abs_x"]), float(pad["abs_y"])
                if not (sx_min <= px <= sx_max and sy_min <= py <= sy_max):
                    continue
                dist = _pad_to_segment_edge_dist(pad, seg)
                if dist < min_clearance_mm - 1e-4:
                    p_net_name = board.net_names.get(p_net, f"net_{p_net}") if p_net > 0 else "unconnected"
                    nets = sorted({n for n in (s_net_name, p_net_name) if n})
                    ref = pad["ref"]
                    pnum = str(pad.get("number", ""))
                    findings.append({
                        "rule_id": "P9-CLR-001",
                        "source": "p9_adapter_geom",
                        "category": "clearance",
                        "severity": "error",
                        "status_tier": "HARD_DEFECT",
                        "summary": (
                            f"Trace-to-pad clearance breach: {dist:.3f}mm < {min_clearance_mm:.3f}mm "
                            f"({s_net_name} vs {ref}.{pnum})"
                        ),
                        "description": (
                            f"Track on net {s_net_name} ({s_layer}) approaches pad {ref}.{pnum} "
                            f"(net {p_net_name}) to {dist:.3f}mm, violating {min_clearance_mm:.3f}mm rule."
                        ),
                        "nets": nets,
                        "components": [ref] if ref else [],
                        "layer": s_layer,
                        "metrics": {
                            "measured_clearance_mm": round(dist, 4),
                            "required_clearance_mm": round(min_clearance_mm, 4),
                            "pad": f"{ref}.{pnum}",
                        },
                    })

    # ------------------------------------------------------------------
    # 3. Starved thermal relief spoke check (P9-THM-001) -> catches D3
    # ------------------------------------------------------------------
    outline_bbox = (board.outline or {}).get("bounding_box")
    for z in board.zones:
        if z.get("is_keepout"):
            continue
        z_net = int(z.get("net", 0) or 0)
        z_net_name = z.get("net_name") or board.net_names.get(z_net, "")
        if z_net <= 0:
            continue
        # Only thermal-relief zones (skip solid/no-connect)
        pad_conn = str(z.get("pad_connection") or "thermal").lower()
        if pad_conn in ("yes", "solid", "no", "none"):
            continue
        z_layers = _expand_zone_copper_layers(z.get("layers") or [], board_copper_layers)
        z_polys = z.get("_outline_polys") or []
        if not z_polys:
            bbox = z.get("outline_bbox")
            if bbox and len(bbox) == 4:
                z_polys = [[(bbox[0], bbox[1]), (bbox[2], bbox[1]), (bbox[2], bbox[3]), (bbox[0], bbox[3])]]
        if not z_polys:
            continue

        z_clr = max(float(z.get("clearance") or 0.0), min_clearance_mm, 0.15)
        t_gap = float(z.get("thermal_gap") or 0.25)
        t_bridge = float(z.get("thermal_bridge_width") or 0.20)
        min_thick = float(z.get("min_thickness") or 0.15)
        spoke_reach = t_gap + min_thick

        for z_layer in z_layers:
            layer_foreign_segs = [
                s for s in segments
                if s.get("layer") == z_layer and int(s.get("net", 0) or 0) != z_net
            ]
            layer_foreign_vias = [
                v for v in vias if int(v.get("net", 0) or 0) != z_net
            ]
            for pad in all_pads:
                if int(pad.get("net_number", 0) or 0) != z_net:
                    continue
                if not _pad_on_copper_layer(pad, z_layer):
                    continue
                if str(pad.get("type", "")).lower() != "thru_hole":
                    continue
                extras = pad.get("extras") or {}
                if extras.get("zone_connect") in ("2", "solid", "0", "none"):
                    continue
                px, py = float(pad["abs_x"]), float(pad["abs_y"])
                if not any(_point_in_poly(px, py, poly) for poly in z_polys):
                    continue
                base_angle = extras.get("thermal_bridge_angle")
                if base_angle is None:
                    base_angle = 45.0 if str(pad.get("type", "")).lower() == "thru_hole" else 0.0
                # Check all 4 spokes at base_angle + {0, 90, 180, 270}
                pw = float(pad.get("width", 0.0) or 0.0)
                ph = float(pad.get("height", 0.0) or 0.0)
                r_pad = max(pw, ph) / 2.0
                surviving = 0
                blocked_angles: List[float] = []
                blockers: List[str] = []
                for k in range(4):
                    ang = (base_angle + 90.0 * k) % 360.0
                    rad = math.radians(ang)
                    ux, uy = math.cos(rad), math.sin(rad)
                    # Spoke centerline from pad edge to landing zone
                    p1 = (px + ux * r_pad, py + uy * r_pad)
                    p2 = (px + ux * (r_pad + spoke_reach), py + uy * (r_pad + spoke_reach))
                    is_blocked = False
                    # Board edge / zone outline check
                    if outline_bbox:
                        if (
                            p2[0] < outline_bbox["min_x"] + copper_edge_clr
                            or p2[0] > outline_bbox["max_x"] - copper_edge_clr
                            or p2[1] < outline_bbox["min_y"] + copper_edge_clr
                            or p2[1] > outline_bbox["max_y"] - copper_edge_clr
                        ):
                            is_blocked = True
                            blockers.append("edge_cuts")
                    if not is_blocked and not any(_point_in_poly(p2[0], p2[1], poly) for poly in z_polys):
                        is_blocked = True
                        blockers.append("zone_outline")
                    # Foreign tracks blocking spoke corridor
                    if not is_blocked:
                        for seg in layer_foreign_segs:
                            d = _segment_to_segment_dist(
                                p1, p2, (float(seg["x1"]), float(seg["y1"])), (float(seg["x2"]), float(seg["y2"]))
                            )
                            req = float(seg.get("width", 0.0)) / 2.0 + z_clr + t_bridge / 2.0
                            if d < req:
                                is_blocked = True
                                bnet = board.net_names.get(int(seg.get("net", 0) or 0), "")
                                if bnet:
                                    blockers.append(bnet)
                                break
                    # Foreign vias blocking spoke corridor
                    if not is_blocked:
                        for v in layer_foreign_vias:
                            d = _point_to_segment_dist(float(v["x"]), float(v["y"]), p1[0], p1[1], p2[0], p2[1])
                            req = float(v.get("size", 0.0) or 0.0) / 2.0 + z_clr + t_bridge / 2.0
                            if d < req:
                                is_blocked = True
                                blockers.append("via")
                                break
                    # Foreign pads blocking spoke corridor
                    if not is_blocked:
                        for op in all_pads:
                            if op is pad or int(op.get("net_number", 0) or 0) == z_net:
                                continue
                            if not _pad_on_copper_layer(op, z_layer):
                                continue
                            d = _point_to_segment_dist(float(op["abs_x"]), float(op["abs_y"]), p1[0], p1[1], p2[0], p2[1])
                            req = max(float(op.get("width", 0.0) or 0.0), float(op.get("height", 0.0) or 0.0)) / 2.0 + z_clr + t_bridge / 2.0
                            if d < req:
                                is_blocked = True
                                blockers.append(f"{op['ref']}.{op.get('number', '')}")
                                break
                    if is_blocked:
                        blocked_angles.append(ang)
                    else:
                        surviving += 1

                if surviving < min_resolved_spokes:
                    ref = pad["ref"]
                    pnum = str(pad.get("number", ""))
                    findings.append({
                        "rule_id": "P9-THM-001",
                        "source": "p9_adapter_geom",
                        "category": "starved_thermal",
                        "severity": "error",
                        "status_tier": "HARD_DEFECT",
                        "summary": (
                            f"Starved thermal relief on {ref}.{pnum} ({z_net_name}, {z_layer}): "
                            f"{surviving}/4 spokes surviving (min {min_resolved_spokes})"
                        ),
                        "description": (
                            f"Pad {ref}.{pnum} on net {z_net_name} ({z_layer}) has only "
                            f"{surviving}/4 thermal relief spokes surviving (< {min_resolved_spokes}); "
                            f"blocked by {', '.join(sorted(set(blockers))) or 'geometry'}."
                        ),
                        "nets": [z_net_name],
                        "components": [ref] if ref else [],
                        "layer": z_layer,
                        "metrics": {
                            "surviving_spokes": surviving,
                            "blocked_spokes": 4 - surviving,
                            "min_resolved_spokes": min_resolved_spokes,
                            "pad": f"{ref}.{pnum}",
                            "blocked_angles_deg": blocked_angles,
                            "blockers": sorted(set(blockers)),
                        },
                    })

    # ------------------------------------------------------------------
    # 4. Keepout track violation (P9-KO-TRACK) -> catches D4 keepout
    # ------------------------------------------------------------------
    keepouts = _extract_keepout_zones(board.zones, board.footprints)
    for kz in keepouts:
        restrictions = kz.get("restrictions") or {}
        if restrictions.get("tracks") != "not_allowed":
            continue
        kz_layers = _expand_zone_copper_layers(kz.get("layers") or [], board_copper_layers)
        polys = kz.get("_outline_polys") or []
        if not polys:
            bbox = kz.get("bounding_box")
            if bbox and len(bbox) == 4:
                polys = [[(bbox[0], bbox[1]), (bbox[2], bbox[1]), (bbox[2], bbox[3]), (bbox[0], bbox[3])]]
        kz_name = kz.get("name") or "unnamed"
        for seg in segments:
            sl = str(seg.get("layer", ""))
            if sl not in kz_layers:
                continue
            p1 = (float(seg["x1"]), float(seg["y1"]))
            p2 = (float(seg["x2"]), float(seg["y2"]))
            hit = False
            for poly in polys:
                if _point_in_poly(p1[0], p1[1], poly) or _point_in_poly(p2[0], p2[1], poly):
                    hit = True
                    break
                n = len(poly)
                for i in range(n):
                    if _segments_intersect(p1, p2, poly[i], poly[(i + 1) % n]):
                        hit = True
                        break
                if hit:
                    break
            if hit:
                s_net = int(seg.get("net", 0) or 0)
                s_net_name = board.net_names.get(s_net, f"net_{s_net}") if s_net > 0 else "unconnected"
                findings.append({
                    "rule_id": "P9-KO-TRACK",
                    "source": "p9_adapter_geom",
                    "category": "keepout",
                    "severity": "error",
                    "status_tier": "HARD_DEFECT",
                    "summary": f"Track on net {s_net_name} enters keepout zone {kz_name} ({sl})",
                    "description": (
                        f"Copper track on net {s_net_name} ({sl}) crosses rule area '{kz_name}' "
                        f"where tracks are not_allowed."
                    ),
                    "nets": [s_net_name] if s_net_name else [],
                    "components": [],
                    "layer": sl,
                    "metrics": {"keepout_name": kz_name},
                })

    # ------------------------------------------------------------------
    # 5. Solder mask bridge check (P9-MASK-BRIDGE) -> catches D4 mask
    # ------------------------------------------------------------------
    # (a) Explicit F.Mask / B.Mask graphic aperture exposing >=2 distinct nets
    for ap in mask_apertures:
        mlayer = ap["layer"]
        cu_layer = "F.Cu" if mlayer == "F.Mask" else "B.Cu"
        poly = ap["pts"]
        exposed_nets: set[str] = set()
        exposed_comps: set[str] = set()
        for pad in all_pads:
            if not _pad_on_copper_layer(pad, cu_layer):
                continue
            px, py = float(pad["abs_x"]), float(pad["abs_y"])
            if _point_in_poly(px, py, poly):
                nid = int(pad.get("net_number", 0) or 0)
                if nid > 0:
                    exposed_nets.add(board.net_names.get(nid, f"net_{nid}"))
                    if pad["ref"]:
                        exposed_comps.add(pad["ref"])
        for seg in segments:
            if seg.get("layer") != cu_layer:
                continue
            p1 = (float(seg["x1"]), float(seg["y1"]))
            p2 = (float(seg["x2"]), float(seg["y2"]))
            hit = _point_in_poly(p1[0], p1[1], poly) or _point_in_poly(p2[0], p2[1], poly)
            if not hit:
                for i in range(len(poly)):
                    if _segments_intersect(p1, p2, poly[i], poly[(i + 1) % len(poly)]):
                        hit = True
                        break
            if hit:
                nid = int(seg.get("net", 0) or 0)
                if nid > 0:
                    exposed_nets.add(board.net_names.get(nid, f"net_{nid}"))
        if len(exposed_nets) >= 2:
            findings.append({
                "rule_id": "P9-MASK-BRIDGE",
                "source": "p9_adapter_geom",
                "category": "solder_mask_bridge",
                "severity": "error",
                "status_tier": "HARD_DEFECT",
                "summary": f"Solder mask aperture on {mlayer} bridges nets {', '.join(sorted(exposed_nets))}",
                "description": (
                    f"Graphic opening on {mlayer} exposes copper belonging to multiple nets "
                    f"({', '.join(sorted(exposed_nets))}), creating a solder_mask_bridge hazard."
                ),
                "nets": sorted(exposed_nets),
                "components": sorted(exposed_comps),
                "layer": mlayer,
                "metrics": {"aperture_kind": ap["kind"]},
            })

    # (b) Pad-to-pad solder mask opening bridge on same mask layer (exact OBB SAT)
    def _obb_mask_gap(pa: Dict[str, Any], m_a: float, pb: Dict[str, Any], m_b: float) -> float:
        ax, ay = float(pa["abs_x"]), float(pa["abs_y"])
        bx, by = float(pb["abs_x"]), float(pb["abs_y"])
        ang_a = math.radians(float(pa.get("angle", 0.0) or 0.0))
        ang_b = math.radians(float(pb.get("angle", 0.0) or 0.0))
        ahx = float(pa.get("width", 0.0) or 0.0) / 2.0 + m_a
        ahy = float(pa.get("height", 0.0) or 0.0) / 2.0 + m_a
        bhx = float(pb.get("width", 0.0) or 0.0) / 2.0 + m_b
        bhy = float(pb.get("height", 0.0) or 0.0) / 2.0 + m_b
        ux_a, uy_a = math.cos(ang_a), math.sin(ang_a)
        vx_a, vy_a = -uy_a, ux_a
        ux_b, uy_b = math.cos(ang_b), math.sin(ang_b)
        vx_b, vy_b = -uy_b, ux_b
        dx, dy = bx - ax, by - ay
        max_sep = -1e9
        for lx, ly in ((ux_a, uy_a), (vx_a, vy_a), (ux_b, uy_b), (vx_b, vy_b)):
            dist_c = abs(dx * lx + dy * ly)
            ra = ahx * abs(ux_a * lx + uy_a * ly) + ahy * abs(vx_a * lx + vy_a * ly)
            rb = bhx * abs(ux_b * lx + uy_b * ly) + bhy * abs(vx_b * lx + vy_b * ly)
            sep = dist_c - (ra + rb)
            if sep > max_sep:
                max_sep = sep
        return max_sep

    for mlayer in ("F.Mask", "B.Mask"):
        mpads = [p for p in all_pads if _pad_on_mask_layer(p, mlayer) and int(p.get("net_number", 0) or 0) > 0]
        for i in range(len(mpads)):
            pa = mpads[i]
            na = int(pa["net_number"])
            ma = pa["extras"].get("solder_mask_margin")
            m_a = float(ma) if ma is not None else pad_to_mask_clearance
            for j in range(i + 1, len(mpads)):
                pb = mpads[j]
                nb = int(pb["net_number"])
                if na == nb:
                    continue
                mb = pb["extras"].get("solder_mask_margin")
                m_b = float(mb) if mb is not None else pad_to_mask_clearance
                mask_web = _obb_mask_gap(pa, m_a, pb, m_b)
                min_req_web = solder_mask_min_width if solder_mask_min_width > 0.0 else 0.0
                if mask_web < min_req_web - 1e-4:
                    net_a = board.net_names.get(na, f"net_{na}")
                    net_b = board.net_names.get(nb, f"net_{nb}")
                    findings.append({
                        "rule_id": "P9-MASK-BRIDGE",
                        "source": "p9_adapter_geom",
                        "category": "solder_mask_bridge",
                        "severity": "error",
                        "status_tier": "HARD_DEFECT",
                        "summary": (
                            f"Solder mask bridge on {mlayer} between {pa['ref']}.{pa.get('number')} "
                            f"and {pb['ref']}.{pb.get('number')} (web={mask_web:.3f}mm)"
                        ),
                        "description": (
                            f"Solder mask openings for {pa['ref']}.{pa.get('number')} ({net_a}) and "
                            f"{pb['ref']}.{pb.get('number')} ({net_b}) on {mlayer} have web "
                            f"{mask_web:.3f}mm (< min {min_req_web:.3f}mm)."
                        ),
                        "nets": sorted({net_a, net_b}),
                        "components": sorted({c for c in (pa["ref"], pb["ref"]) if c}),
                        "layer": mlayer,
                        "metrics": {
                            "mask_web_mm": round(mask_web, 4),
                            "solder_mask_min_width_mm": round(min_req_web, 4),
                        },
                    })

    return findings


# ---------------------------------------------------------------------------
# Normalization & Fail-Closed Applicability / UNKNOWN Ledger
# ---------------------------------------------------------------------------


def _normalize_severity(raw: Any) -> str:
    s = str(raw or "info").lower()
    if s in ("critical", "high", "error", "fail"):
        return "error"
    if s in ("medium", "warning", "warn"):
        return "warning"
    return "info"


def _collect_kh_findings(
    sch_json: Optional[Dict[str, Any]],
    pcb_json: Optional[Dict[str, Any]],
    emc_json: Optional[Dict[str, Any]],
    cross_json: Optional[Dict[str, Any]],
    cv_json: Optional[Dict[str, Any]],
) -> List[Dict[str, Any]]:
    """Normalize findings emitted by the 5 pinned kicad-happy-ref analyzers."""
    out: List[Dict[str, Any]] = []

    _DEFERRED_BOM_RULES = frozenset({"DS-001", "DS-002", "DS-003", "SS-001", "SS-002", "SS-003"})

    def _emit_envelope_findings(src: str, payload: Optional[Dict[str, Any]]) -> None:
        if not isinstance(payload, dict):
            return
        for f in payload.get("findings") or []:
            if not isinstance(f, dict):
                continue
            rule_id = str(f.get("rule_id") or f.get("detector") or "KH-UNKNOWN")
            raw_sev = _normalize_severity(f.get("severity"))
            # G4-A: Never blindly trust upstream heuristic EMC / diff-pair / impedance / stackup
            # rules as HARD_DEFECT when USB speed, stackup, or signal conditions are not explicitly
            # authorized. Separate official-rule defects from model-derived diagnostic estimates.
            _UPSTREAM_MODEL_ONLY_SOURCES = frozenset({"emc"})
            _UPSTREAM_MODEL_RULE_PREFIXES = ("EMC-", "DP-", "IMP-", "SK-", "SI-", "PI-", "PDN-", "RET-", "XT-")
            if rule_id in _DEFERRED_BOM_RULES:
                sev = "info"
                tier = "DEFERRED_BOM_AUDIT"
            elif src in _UPSTREAM_MODEL_ONLY_SOURCES or any(rule_id.upper().startswith(p) for p in _UPSTREAM_MODEL_RULE_PREFIXES):
                sev = "warning" if raw_sev == "error" else raw_sev
                tier = "DIAGNOSTIC_MODEL_PROXY"
            else:
                sev = raw_sev
                tier = "HARD_DEFECT" if sev == "error" else ("MODEL_WARNING" if sev == "warning" else "INFO")
            entry = {
                "rule_id": rule_id,
                "source": f"kicad_happy_{src}",
                "category": str(f.get("category") or "general"),
                "severity": sev,
                "status_tier": tier,
                "summary": str(f.get("summary") or f.get("title") or ""),
                "description": str(f.get("description") or ""),
                "nets": sorted({str(n) for n in (f.get("nets") or []) if n}),
                "components": sorted({str(c) for c in (f.get("components") or []) if c}),
                "layer": f.get("layer"),
            }
            if rule_id in _DEFERRED_BOM_RULES:
                entry["raw_severity"] = raw_sev
            out.append(entry)

    _emit_envelope_findings("schematic", sch_json)
    _emit_envelope_findings("pcb", pcb_json)
    _emit_envelope_findings("emc", emc_json)
    _emit_envelope_findings("cross_analysis", cross_json)

    # Surface schematic ERC warnings & cross-domain voltage mismatches explicitly
    if isinstance(sch_json, dict):
        da = sch_json.get("design_analysis") or {}
        for erc in da.get("erc_warnings") or []:
            if not isinstance(erc, dict):
                continue
            etype = str(erc.get("type") or "erc_warning")
            net = str(erc.get("net") or "")
            sev = _normalize_severity(erc.get("severity") or "error")
            comps = sorted({
                str(p.get("component"))
                for p in (erc.get("pins") or [])
                if isinstance(p, dict) and p.get("component")
            })
            rid = "ERC-PWR-001" if etype == "power_pin_not_driven" else f"ERC-{etype.upper()}"
            out.append({
                "rule_id": rid,
                "source": "kicad_happy_schematic_erc",
                "category": "schematic_erc",
                "severity": sev,
                "status_tier": "HARD_DEFECT" if sev == "error" else "MODEL_WARNING",
                "summary": str(erc.get("message") or f"{etype} on net {net}"),
                "description": str(erc.get("message") or ""),
                "nets": [net] if net else [],
                "components": comps,
                "erc_type": etype,
            })

        for xd in da.get("cross_domain_signals") or []:
            if not isinstance(xd, dict) or not xd.get("needs_level_shifter"):
                continue
            net = str(xd.get("net") or "")
            ics = sorted(str(c) for c in (xd.get("ics") or []) if c)
            domains = sorted(str(d) for d in (xd.get("power_domains") or []) if d)
            out.append({
                "rule_id": "XD-001",
                "source": "kicad_happy_schematic_xd",
                "category": "voltage_domain",
                "severity": "error",
                "status_tier": "HARD_DEFECT",
                "summary": f"Cross-domain signal {net} ({'/'.join(domains)}) lacks level shifter / verified tolerance",
                "description": (
                    f"Signal net {net} spans ICs {', '.join(ics)} on incompatible power domains "
                    f"({', '.join(domains)}) with needs_level_shifter=True."
                ),
                "nets": [net] if net else [],
                "components": ics,
                "metrics": {"power_domains": domains},
            })

    # Shared diff-pair authority helpers so CV-DP-001 and P9-DP-SKEW obey one exact contract (R4 G2-A)
    _EXPLICIT_SPEED_BUDGETS_PS: Dict[str, float] = {
        "USB_LS": 10000.0,
        "USB_FS": 1000.0,
        "USB_HS": 25.0,
        "USB_SS": 15.0,
        "ETH_100BASE_TX": 50.0,
        "ETH_1000BASE_T": 25.0,
        "LVDS": 50.0,
        "HDMI": 20.0,
        "CAN": 500.0,
    }
    _setup_blk_shared = (pcb_json or {}).get("setup") or {} if isinstance(pcb_json, dict) else {}
    _stackup_list_shared = _setup_blk_shared.get("stackup") or []
    _stackup_explicit_shared = bool(_stackup_list_shared) and _setup_blk_shared.get("stackup_source") != "inferred"
    _er_explicit_shared: Optional[float] = None
    if _stackup_explicit_shared:
        for _lay in _stackup_list_shared:
            if isinstance(_lay, dict) and _lay.get("epsilon_r") is not None:
                try:
                    _v = float(_lay["epsilon_r"])
                    if math.isfinite(_v) and _v > 1.0:
                        _er_explicit_shared = _v
                        break
                except (ValueError, TypeError):
                    pass

    def _resolve_dp_skew_budget(primary: Dict[str, Any], secondary: Optional[Dict[str, Any]] = None) -> Tuple[Optional[float], str]:
        sec = secondary or {}
        raw_ps = primary.get("max_skew_ps")
        if raw_ps is None:
            raw_ps = sec.get("max_skew_ps")
        if raw_ps is not None and not isinstance(raw_ps, bool):
            try:
                cand_ps = float(raw_ps)
                if math.isfinite(cand_ps) and cand_ps > 0.0:
                    return cand_ps, str(primary.get("speed_grade") or sec.get("speed_grade") or "").strip().upper()
            except (ValueError, TypeError):
                pass
        sp = str(primary.get("speed_grade") or sec.get("speed_grade") or "").strip().upper()
        if sp in _EXPLICIT_SPEED_BUDGETS_PS:
            return _EXPLICIT_SPEED_BUDGETS_PS[sp], sp
        return None, sp

    # Surface cross_verify failures/warnings
    if isinstance(cv_json, dict):
        cm = cv_json.get("component_matching") or {}
        for key, rid in (
            ("orphans", "CV-ORPHAN"),
            ("missing", "CV-MISSING"),
            ("value_mismatches", "CV-VALUE"),
            ("reference_mismatches", "CV-REF"),
            ("dnp_conflicts", "CV-DNP"),
        ):
            for item in cm.get(key) or []:
                sev = _normalize_severity(item.get("status") if item.get("status") is not None else item.get("severity"))
                out.append({
                    "rule_id": rid,
                    "source": "kicad_happy_cross_verify",
                    "category": "cross_verify",
                    "severity": sev,
                    "status_tier": "HARD_DEFECT" if sev == "error" else "MODEL_WARNING",
                    "summary": str(item.get("message") or rid),
                    "description": str(item.get("message") or ""),
                    "nets": [],
                    "components": [str(item["ref"])] if item.get("ref") else [],
                })
        _sch_dp_auth: Dict[Tuple[str, ...], Dict[str, Any]] = {}
        if isinstance(sch_json, dict):
            for _sdp in (sch_json.get("design_analysis") or {}).get("differential_pairs") or []:
                _pk = tuple(sorted(n for n in (_sdp.get("positive"), _sdp.get("negative")) if n))
                if _pk:
                    _sch_dp_auth[_pk] = _sdp

        for dp in cv_json.get("diff_pair_routing") or []:
            raw_st = dp.get("status") if dp.get("status") is not None else dp.get("severity")
            st_norm = _normalize_severity(raw_st)
            if st_norm in ("error", "warning"):
                nets = sorted(n for n in (dp.get("positive"), dp.get("negative")) if n)
                sdp = _sch_dp_auth.get(tuple(nets)) or {}
                exp_skew_ps, _sp_grade = _resolve_dp_skew_budget(sdp, dp)
                has_human_tol = bool(dp.get("tolerance_authority") == "human_rule" or sdp.get("tolerance_authority") == "human_rule")
                missing_auth: List[str] = []
                if _er_explicit_shared is None and not has_human_tol:
                    missing_auth.append("explicit_pcb_stackup_er")
                if exp_skew_ps is None and not has_human_tol:
                    missing_auth.append("explicit_protocol_speed_grade_or_skew_budget")
                if missing_auth:
                    tier = "UNKNOWN"
                    auth_st = "UNKNOWN"
                    sev = "warning"
                elif has_human_tol:
                    sev = st_norm
                    tier = "HARD_DEFECT" if sev == "error" else "MODEL_WARNING"
                    auth_st = "HUMAN_RULE"
                else:
                    sev = "warning"
                    tier = "DIAGNOSTIC_MODEL_PROXY"
                    auth_st = "DIAGNOSTIC_MODEL_PROXY"
                out.append({
                    "rule_id": "CV-DP-001",
                    "source": "kicad_happy_cross_verify",
                    "category": "diff_pair",
                    "severity": sev,
                    "status_tier": tier,
                    "authority_status": auth_st,
                    "missing_authority": missing_auth,
                    "summary": str(dp.get("message") or f"Diff pair mismatch on {'/'.join(nets)}"),
                    "description": str(dp.get("message") or ""),
                    "nets": nets,
                    "components": [],
                    "metrics": {
                        "delta_mm": dp.get("delta_mm"),
                        "tolerance_mm": dp.get("tolerance_mm"),
                    },
                })
        for dec in cv_json.get("decoupling_placement") or []:
            raw_dec_st = dec.get("status") if dec.get("status") is not None else dec.get("severity")
            dec_norm = _normalize_severity(raw_dec_st)
            if dec_norm in ("error", "warning"):
                out.append({
                    "rule_id": "CV-DEC-001",
                    "source": "kicad_happy_cross_verify",
                    "category": "decoupling",
                    "severity": "warning",
                    "status_tier": "DIAGNOSTIC_MODEL_PROXY",
                    "authority_status": "DIAGNOSTIC_MODEL_PROXY",
                    "summary": str(dec.get("message") or f"Decoupling placement issue on {dec.get('ic', '')}"),
                    "description": str(dec.get("message") or ""),
                    "nets": [],
                    "components": [str(dec["ic"])] if dec.get("ic") else [],
                })

    # Epistemic diff-pair skew check (G4 / R4 G2-A): runs independently of cv_json!
    # NEVER assume USB is HS 25 ps or Er=4.5 when protocol speed or explicit stackup Er are unspecified.
    if isinstance(sch_json, dict) and isinstance(pcb_json, dict):
        existing_dp_nets = {
            tuple(sorted(f.get("nets") or []))
            for f in out
            if f.get("rule_id") == "DP-001" and f.get("severity") in ("error", "warning")
        }
        nl_map = {
            nl.get("net"): float(nl.get("total_length_mm") or nl.get("total_length") or 0.0)
            for nl in (pcb_json.get("net_lengths") or [])
            if isinstance(nl, dict) and nl.get("net")
        }
        er_explicit = _er_explicit_shared

        for dp in (sch_json.get("design_analysis") or {}).get("differential_pairs") or []:
            pnet = str(dp.get("positive") or "")
            nnet = str(dp.get("negative") or "")
            if not pnet or not nnet:
                continue
            pair_key = tuple(sorted((pnet, nnet)))
            if pair_key in existing_dp_nets:
                continue
            lp = nl_map.get(pnet, 0.0)
            ln = nl_map.get(nnet, 0.0)
            if lp <= 0.0 or ln <= 0.0:
                continue
            delta_mm = abs(lp - ln)
            if delta_mm <= 1e-3:
                continue

            proto = str(dp.get("type") or "differential")
            explicit_max_skew_ps, explicit_speed = _resolve_dp_skew_budget(dp)

            missing_auth: List[str] = []
            if er_explicit is None:
                missing_auth.append("explicit_pcb_stackup_er")
            if explicit_max_skew_ps is None:
                missing_auth.append("explicit_protocol_speed_grade_or_skew_budget")

            if missing_auth:
                est_skew_ps: Optional[float] = None
                if er_explicit is not None:
                    delay_ps_per_mm = math.sqrt((er_explicit + 1.0) / 2.0) / 0.299792458
                    est_skew_ps = round(delta_mm * delay_ps_per_mm, 2)
                out.append({
                    "rule_id": "P9-DP-SKEW",
                    "source": "p9_adapter_model",
                    "category": "diff_pair",
                    "severity": "warning",
                    "status_tier": "UNKNOWN",
                    "authority_status": "UNKNOWN",
                    "missing_authority": missing_auth,
                    "assumptions": [],
                    "summary": (
                        f"UNKNOWN diff-pair skew authority for {proto} pair {pnet}/{nnet} "
                        f"(delta={delta_mm:.2f} mm; missing {', '.join(missing_auth)})"
                    ),
                    "description": (
                        f"Intra-pair length delta is {delta_mm:.2f} mm, but protocol speed/skew budget "
                        f"and/or explicit stackup epsilon_r are unspecified; refusing to assume USB-HS 25 ps "
                        f"or Er=4.5 or emit HARD_DEFECT."
                    ),
                    "nets": list(pair_key),
                    "components": sorted(str(c) for c in (dp.get("shared_ics") or []) if c),
                    "metrics": {
                        "delta_mm": round(delta_mm, 3),
                        "skew_ps": est_skew_ps,
                        "max_skew_ps": explicit_max_skew_ps,
                        "epsilon_r": er_explicit,
                    },
                })
            else:
                assert er_explicit is not None and explicit_max_skew_ps is not None
                delay_ps_per_mm = math.sqrt((er_explicit + 1.0) / 2.0) / 0.299792458
                skew_ps = delta_mm * delay_ps_per_mm
                if skew_ps > explicit_max_skew_ps:
                    out.append({
                        "rule_id": "P9-DP-SKEW",
                        "source": "p9_adapter_model",
                        "category": "diff_pair",
                        "severity": "warning",
                        "status_tier": "MODEL_PROXY",
                        "authority_status": "MODEL_PROXY",
                        "missing_authority": [],
                        "assumptions": ["microstrip_effective_er_proxy=(er+1)/2"],
                        "summary": (
                            f"{proto} ({explicit_speed or 'explicit'}) diff pair {pnet}/{nnet} "
                            f"model-proxy skew {skew_ps:.1f} ps ({delta_mm:.2f} mm) exceeds "
                            f"{explicit_max_skew_ps:.1f} ps budget"
                        ),
                        "description": (
                            f"Intra-pair length delta {delta_mm:.2f} mm yields {skew_ps:.1f} ps "
                            f"under microstrip proxy (explicit er={er_explicit})."
                        ),
                        "nets": list(pair_key),
                        "components": sorted(str(c) for c in (dp.get("shared_ics") or []) if c),
                        "metrics": {
                            "delta_mm": round(delta_mm, 3),
                            "skew_ps": round(skew_ps, 2),
                            "max_skew_ps": explicit_max_skew_ps,
                            "epsilon_r": er_explicit,
                        },
                    })

    return out


def _build_applicability_and_unknowns(
    *,
    pcb_path: Optional[pathlib.Path],
    sch_path: Optional[pathlib.Path],
    pcb_json: Optional[Dict[str, Any]],
    sch_json: Optional[Dict[str, Any]],
    emc_json: Optional[Dict[str, Any]],
    cross_json: Optional[Dict[str, Any]],
    cv_json: Optional[Dict[str, Any]],
    analyzer_runs: Dict[str, Dict[str, Any]],
) -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]], List[Dict[str, Any]]]:
    """Construct explicit per-domain applicability table and fail-closed UNKNOWN findings.

    NEVER converts missing stackup, missing schematic, missing footprints, missing
    filled zones, or missing KiCad 10 DRC JSON into PASS.
    """
    applicability: List[Dict[str, Any]] = []
    unknowns: List[Dict[str, Any]] = []
    unknown_findings: List[Dict[str, Any]] = []

    def _add_domain(
        domain: str,
        status: str,
        missing_authority: List[str],
        impact: str,
        reason: str,
        emit_finding_rule: Optional[str] = None,
    ) -> None:
        rec = {
            "domain": domain,
            "status": status,
            "missing_authority": missing_authority,
            "impact": impact,
            "reason": reason,
        }
        applicability.append(rec)
        if status in ("UNKNOWN", "BLOCKED"):
            unknowns.append(rec)
            if emit_finding_rule:
                unknown_findings.append({
                    "rule_id": emit_finding_rule,
                    "source": "p9_adapter_applicability",
                    "category": "unknown_authority",
                    "severity": "error" if impact == "SIGN_OFF_BLOCKING" else "warning",
                    "status_tier": "UNKNOWN_BLOCKER" if impact == "SIGN_OFF_BLOCKING" else "UNKNOWN_ADVISORY",
                    "summary": f"UNKNOWN ({domain}): {reason}",
                    "description": (
                        f"Domain '{domain}' cannot pass fail-closed verification because "
                        f"required authority is missing: {', '.join(missing_authority)}."
                    ),
                    "nets": [],
                    "components": [],
                    "missing_authority": missing_authority,
                    "impact": impact,
                })

    # 1. PCB input & footprint/component coverage
    if pcb_path is None:
        _add_domain(
            "pcb_layout",
            "UNKNOWN",
            ["kicad_pcb_file"],
            "SIGN_OFF_BLOCKING",
            "No .kicad_pcb input provided; PCB physical checks not executed.",
            emit_finding_rule="P9-UNK-PCB",
        )
    elif not isinstance(pcb_json, dict) or analyzer_runs["pcb"]["returncode"] != 0:
        _add_domain(
            "pcb_layout",
            "BLOCKED",
            ["valid_pcb_analysis_json"],
            "SIGN_OFF_BLOCKING",
            "analyze_pcb.py failed or produced invalid JSON.",
            emit_finding_rule="P9-BLK-PCB",
        )
    else:
        fp_count = int((pcb_json.get("statistics") or {}).get("footprint_count", 0) or 0)
        if fp_count == 0:
            _add_domain(
                "pcb_components",
                "UNKNOWN",
                ["pcb_footprints"],
                "SIGN_OFF_BLOCKING",
                "PCB contains 0 footprints; component/decoupling/placement checks are non-vacuous UNKNOWN.",
                emit_finding_rule="P9-UNK-COMPONENTS",
            )
        else:
            _add_domain(
                "pcb_layout",
                "APPLICABLE",
                [],
                "SIGN_OFF_BLOCKING",
                f"PCB parsed with {fp_count} footprints and --full trace segments.",
            )

    # 2. Explicit stackup (fail-closed: never treat inferred FR4 stackup as PASS!)
    if isinstance(pcb_json, dict):
        setup = pcb_json.get("setup") or {}
        stackup = setup.get("stackup") or []
        stackup_source = setup.get("stackup_source")
        if not stackup or stackup_source == "inferred":
            _add_domain(
                "stackup_and_impedance",
                "UNKNOWN",
                ["explicit_pcb_stackup"],
                "SIGN_OFF_BLOCKING",
                (
                    "PCB file omits explicit (stackup ...); kicad-happy inferred default FR4 "
                    "parameters, so impedance/skew/PDN plane-capacitance cannot be marked PASS."
                ),
                emit_finding_rule="P9-UNK-STACKUP",
            )
        else:
            _add_domain(
                "stackup_and_impedance",
                "APPLICABLE",
                [],
                "SIGN_OFF_BLOCKING",
                f"Explicit PCB stackup present ({len(stackup)} layers).",
            )
    else:
        _add_domain(
            "stackup_and_impedance",
            "UNKNOWN",
            ["kicad_pcb_file", "explicit_pcb_stackup"],
            "SIGN_OFF_BLOCKING",
            "No PCB available to verify stackup.",
        )

    # 3. Return-path continuity (GP-001)
    if isinstance(pcb_json, dict):
        rpc = pcb_json.get("return_path_continuity")
        zones = pcb_json.get("zones") or []
        has_filled_zones = any(isinstance(z, dict) and (z.get("fill_region_count") or 0) > 0 for z in zones)
        if rpc is None:
            missing = ["filled_reference_zones"] if not has_filled_zones else ["return_path_continuity_data"]
            _add_domain(
                "return_path_gp001",
                "UNKNOWN",
                missing,
                "ADVISORY",
                (
                    "Return-path continuity (GP-001) was not evaluated because the PCB lacks "
                    "filled copper zone polygons (or --full segment data)."
                ),
                emit_finding_rule="P9-UNK-RETURN-PATH",
            )
        else:
            _add_domain(
                "return_path_gp001",
                "APPLICABLE",
                [],
                "ADVISORY",
                f"GP-001 evaluated across {len(rpc)} signal nets against filled reference zones.",
            )
    else:
        _add_domain(
            "return_path_gp001",
            "UNKNOWN",
            ["kicad_pcb_file"],
            "ADVISORY",
            "No PCB available for GP-001 return-path check.",
        )

    # 4. Schematic & ERC & Cross-domain & Cross-verify
    if sch_path is None:
        _add_domain(
            "schematic_erc",
            "UNKNOWN",
            ["kicad_sch_file"],
            "SIGN_OFF_BLOCKING",
            "No .kicad_sch input provided; ERC, power-driver, voltage-domain, and schematic-driven EMC checks are UNKNOWN.",
            emit_finding_rule="P9-UNK-SCHEMATIC",
        )
        _add_domain(
            "cross_verification",
            "UNKNOWN",
            ["kicad_sch_file"],
            "SIGN_OFF_BLOCKING",
            "Schematic<->PCB cross_analysis and cross_verify skipped due to missing .kicad_sch.",
        )
    elif not isinstance(sch_json, dict) or analyzer_runs["schematic"]["returncode"] != 0:
        _add_domain(
            "schematic_erc",
            "BLOCKED",
            ["valid_schematic_analysis_json"],
            "SIGN_OFF_BLOCKING",
            "analyze_schematic.py failed or produced invalid JSON.",
            emit_finding_rule="P9-BLK-SCHEMATIC",
        )
    else:
        comp_count = int((sch_json.get("statistics") or {}).get("total_components", 0) or 0)
        if comp_count == 0:
            _add_domain(
                "schematic_erc",
                "UNKNOWN",
                ["schematic_components"],
                "SIGN_OFF_BLOCKING",
                "Schematic contains 0 components; ERC/domain analysis is non-vacuous UNKNOWN.",
                emit_finding_rule="P9-UNK-SCH-COMPONENTS",
            )
        else:
            erc_warnings = (sch_json.get("design_analysis") or {}).get("erc_warnings") or []
            undriven_pwr = [e for e in erc_warnings if e.get("type") == "power_pin_not_driven"]
            if undriven_pwr:
                nets = sorted({str(e.get("net") or "") for e in undriven_pwr if e.get("net")})
                _add_domain(
                    "power_pin_drive_authority",
                    "UNKNOWN",
                    [f"power_out_or_pwr_flag_for:{','.join(nets)}"],
                    "SIGN_OFF_BLOCKING",
                    f"Undriven power_in rail(s): {', '.join(nets)} (no power_out driver or PWR_FLAG).",
                    emit_finding_rule="P9-UNK-POWER-IN",
                )
            else:
                _add_domain(
                    "schematic_erc",
                    "APPLICABLE",
                    [],
                    "SIGN_OFF_BLOCKING",
                    f"Schematic parsed with {comp_count} components; all power_in pins driven.",
                )

        if pcb_path is not None and isinstance(cv_json, dict) and isinstance(cross_json, dict):
            _add_domain(
                "cross_verification",
                "APPLICABLE",
                [],
                "SIGN_OFF_BLOCKING",
                "Both cross_analysis.py and cross_verify.py executed on schematic + PCB.",
            )
        else:
            _add_domain(
                "cross_verification",
                "UNKNOWN",
                ["kicad_pcb_file" if pcb_path is None else "cross_verify_output"],
                "SIGN_OFF_BLOCKING",
                "Cross-verification requires both valid schematic and PCB analyses.",
            )

    # 5. EMC & PDN applicability
    if isinstance(emc_json, dict):
        if sch_json is None:
            _add_domain(
                "emc_schematic_coupled_rules",
                "UNKNOWN",
                ["kicad_sch_file"],
                "ADVISORY",
                (
                    "analyze_emc.py ran in PCB-only mode; schematic-coupled rules "
                    "(DP-001 skew, PD-001/002 PDN, SW-003 hot-loop) could not be evaluated."
                ),
            )
        else:
            _add_domain(
                "emc_model_proxy",
                "APPLICABLE",
                [],
                "ADVISORY",
                "analyze_emc.py executed with both schematic and --full PCB inputs (MODEL proxy only).",
            )
    else:
        _add_domain(
            "emc_model_proxy",
            "BLOCKED",
            ["valid_emc_analysis_json"],
            "ADVISORY",
            "analyze_emc.py did not produce a valid JSON report.",
        )

    # 6. Official KiCad 10 DRC is ALWAYS external to this static adapter
    _add_domain(
        "official_kicad10_drc",
        "UNKNOWN",
        ["official_kicad_cli_10_drc_json"],
        "ADVISORY",
        (
            "Static adapter + kicad-happy checks do not replace official `kicad-cli 10.x pcb drc "
            "--refill-zones`; run Colab KiCad 10 DRC for production/benchmark closure."
        ),
    )

    return applicability, unknowns, unknown_findings


# ---------------------------------------------------------------------------
# Main Adapter Entrypoint
# ---------------------------------------------------------------------------


def analyze_design(
    *,
    pcb_path: Optional[str | pathlib.Path] = None,
    schematic_path: Optional[str | pathlib.Path] = None,
    kicad_happy_dir: str | pathlib.Path = DEFAULT_KICAD_HAPPY_DIR,
    standard: str = "fcc-class-b",
    proximity: bool = False,
    timeout_s: float = 90.0,
) -> Dict[str, Any]:
    """Run pinned zero-LLM `kicad-happy-ref` analyzers + fail-closed applicability wrapper."""
    if pcb_path is None and schematic_path is None:
        raise ValueError("At least one of pcb_path or schematic_path must be provided.")

    kh_dir = pathlib.Path(kicad_happy_dir).resolve()
    upstream = verify_upstream_pin(kh_dir)

    pcb_p = pathlib.Path(pcb_path).resolve() if pcb_path is not None else None
    sch_p = pathlib.Path(schematic_path).resolve() if schematic_path is not None else None
    if pcb_p is not None and not pcb_p.is_file():
        raise FileNotFoundError(f"PCB file not found: {pcb_p}")
    if sch_p is not None and not sch_p.is_file():
        raise FileNotFoundError(f"Schematic file not found: {sch_p}")

    pro_p: Optional[pathlib.Path] = None
    for candidate in (pcb_p, sch_p):
        if candidate is not None:
            cand_pro = candidate.with_suffix(".kicad_pro")
            if cand_pro.is_file():
                pro_p = cand_pro
                break

    inputs_meta: Dict[str, Any] = {
        "pcb": str(pcb_p) if pcb_p else None,
        "pcb_sha256": sha256_file(pcb_p) if pcb_p else None,
        "schematic": str(sch_p) if sch_p else None,
        "schematic_sha256": sha256_file(sch_p) if sch_p else None,
        "pro": str(pro_p) if pro_p else None,
        "pro_sha256": sha256_file(pro_p) if pro_p else None,
        "standard": standard,
        "proximity": bool(proximity),
    }

    analyzer_runs: Dict[str, Dict[str, Any]] = {
        k: {"ran": False, "returncode": None, "elapsed_ms": 0.0, "parse_error": None, "stderr_tail": []}
        for k in ANALYZER_RELPATHS
    }

    sch_json: Optional[Dict[str, Any]] = None
    pcb_json: Optional[Dict[str, Any]] = None
    emc_json: Optional[Dict[str, Any]] = None
    cross_json: Optional[Dict[str, Any]] = None
    cv_json: Optional[Dict[str, Any]] = None

    with tempfile.TemporaryDirectory(prefix="p9_kh_adapter_") as tmp:
        tmp_dir = pathlib.Path(tmp)
        adir = tmp_dir / "analysis_cache"
        adir.mkdir(parents=True, exist_ok=True)

        sch_out = tmp_dir / "schematic.json"
        pcb_out = tmp_dir / "pcb.json"
        emc_out = tmp_dir / "emc.json"
        cross_out = tmp_dir / "cross_analysis.json"
        cv_out = tmp_dir / "cross_verify.json"

        # 1. analyze_schematic.py
        if sch_p is not None:
            cmd = [
                sys.executable,
                str(kh_dir / ANALYZER_RELPATHS["schematic"]),
                str(sch_p),
                "--output",
                str(sch_out),
                "--analysis-dir",
                str(adir),
                "--only-deterministic",
            ]
            res = _run_cli_json(cmd, sch_out, timeout_s=timeout_s)
            sch_json = res.pop("payload")
            analyzer_runs["schematic"] = res

        # 2. analyze_pcb.py (--full always enabled for return-path & pad-to-pad analysis)
        if pcb_p is not None:
            cmd = [
                sys.executable,
                str(kh_dir / ANALYZER_RELPATHS["pcb"]),
                str(pcb_p),
                "--full",
                "--output",
                str(pcb_out),
                "--analysis-dir",
                str(adir),
                "--only-deterministic",
            ]
            if proximity:
                cmd.append("--proximity")
            if sch_json is not None and sch_out.is_file():
                cmd.extend(["--schematic", str(sch_out)])
            res = _run_cli_json(cmd, pcb_out, timeout_s=timeout_s)
            pcb_json = res.pop("payload")
            analyzer_runs["pcb"] = res

        # 3. analyze_emc.py
        if (pcb_json is not None and pcb_out.is_file()) or (sch_json is not None and sch_out.is_file()):
            cmd = [
                sys.executable,
                str(kh_dir / ANALYZER_RELPATHS["emc"]),
                "--output",
                str(emc_out),
                "--analysis-dir",
                str(adir),
                "--standard",
                standard,
                "--only-deterministic",
            ]
            if sch_json is not None and sch_out.is_file():
                cmd.extend(["--schematic", str(sch_out)])
            if pcb_json is not None and pcb_out.is_file():
                cmd.extend(["--pcb", str(pcb_out)])
            res = _run_cli_json(cmd, emc_out, timeout_s=timeout_s)
            emc_json = res.pop("payload")
            analyzer_runs["emc"] = res

        # 4. cross_analysis.py (requires schematic)
        if sch_json is not None and sch_out.is_file():
            cmd = [
                sys.executable,
                str(kh_dir / ANALYZER_RELPATHS["cross_analysis"]),
                "--schematic",
                str(sch_out),
                "--output",
                str(cross_out),
                "--analysis-dir",
                str(adir),
                "--only-deterministic",
            ]
            if pcb_json is not None and pcb_out.is_file():
                cmd.extend(["--pcb", str(pcb_out)])
            res = _run_cli_json(cmd, cross_out, timeout_s=timeout_s)
            cross_json = res.pop("payload")
            analyzer_runs["cross_analysis"] = res

        # 5. cross_verify.py (requires both schematic and PCB)
        if sch_json is not None and sch_out.is_file() and pcb_json is not None and pcb_out.is_file():
            cmd = [
                sys.executable,
                str(kh_dir / ANALYZER_RELPATHS["cross_verify"]),
                "--schematic",
                str(sch_out),
                "--pcb",
                str(pcb_out),
                "--output",
                str(cv_out),
            ]
            res = _run_cli_json(cmd, cv_out, timeout_s=timeout_s)
            cv_json = res.pop("payload")
            analyzer_runs["cross_verify"] = res

    # Normalize kicad-happy findings + adapter geometric checks + applicability/UNKNOWN ledger
    findings = _collect_kh_findings(sch_json, pcb_json, emc_json, cross_json, cv_json)
    if pcb_p is not None and pcb_json is not None:
        findings.extend(_run_adapter_geometry_checks(pcb_p, pcb_json, kh_dir))

    applicability, unknowns, unknown_findings = _build_applicability_and_unknowns(
        pcb_path=pcb_p,
        sch_path=sch_p,
        pcb_json=pcb_json,
        sch_json=sch_json,
        emc_json=emc_json,
        cross_json=cross_json,
        cv_json=cv_json,
        analyzer_runs=analyzer_runs,
    )
    findings.extend(unknown_findings)

    # Deterministic sort of findings
    findings.sort(
        key=lambda f: (
            str(f.get("rule_id", "")),
            str(f.get("source", "")),
            str(f.get("severity", "")),
            ",".join(f.get("nets") or []),
            ",".join(f.get("components") or []),
            str(f.get("summary", "")),
        )
    )

    by_sev: Dict[str, int] = {"error": 0, "warning": 0, "info": 0}
    by_src: Dict[str, int] = {}
    for f in findings:
        sv = f.get("severity", "info")
        by_sev[sv] = by_sev.get(sv, 0) + 1
        src = f.get("source", "unknown")
        by_src[src] = by_src.get(src, 0) + 1

    has_signoff_unknown = any(
        u.get("impact") == "SIGN_OFF_BLOCKING" for u in unknowns
    )
    has_blocked = any(a.get("status") == "BLOCKED" for a in applicability)
    has_non_unknown_errors = any(
        f.get("severity") == "error" and f.get("source") != "p9_adapter_applicability"
        for f in findings
    )

    if has_blocked:
        overall_status = "BLOCKED"
    elif has_non_unknown_errors:
        overall_status = "FAIL"
    elif has_signoff_unknown:
        overall_status = "UNKNOWN"
    elif by_sev["warning"] > 0:
        overall_status = "WARN"
    else:
        overall_status = "PASS"

    raw_summaries: Dict[str, Any] = {}
    if isinstance(sch_json, dict):
        raw_summaries["schematic"] = {
            "statistics": sch_json.get("statistics"),
            "erc_warning_count": len((sch_json.get("design_analysis") or {}).get("erc_warnings") or []),
            "diff_pair_count": len((sch_json.get("design_analysis") or {}).get("differential_pairs") or []),
            "cross_domain_count": len((sch_json.get("design_analysis") or {}).get("cross_domain_signals") or []),
        }
    if isinstance(pcb_json, dict):
        raw_summaries["pcb"] = {
            "statistics": pcb_json.get("statistics"),
            "connectivity": pcb_json.get("connectivity"),
            "stackup_source": (pcb_json.get("setup") or {}).get("stackup_source", "explicit" if (pcb_json.get("setup") or {}).get("stackup") else "inferred"),
            "stackup_layer_count": len((pcb_json.get("setup") or {}).get("stackup") or []),
            "return_path_net_count": len(pcb_json.get("return_path_continuity") or []) if pcb_json.get("return_path_continuity") is not None else None,
        }
    if isinstance(emc_json, dict):
        raw_summaries["emc"] = {
            "target_standard": emc_json.get("target_standard"),
            "summary": emc_json.get("summary"),
            "board_info": emc_json.get("board_info"),
        }
    if isinstance(cross_json, dict):
        raw_summaries["cross_analysis"] = {
            "summary": cross_json.get("summary"),
            "checks_run": cross_json.get("checks_run"),
        }
    if isinstance(cv_json, dict):
        raw_summaries["cross_verify"] = {
            "summary": cv_json.get("summary"),
            "component_matching": cv_json.get("component_matching"),
            "diff_pair_routing": cv_json.get("diff_pair_routing"),
            "decoupling_placement": cv_json.get("decoupling_placement"),
        }

    # Deterministic content digest (excludes volatile elapsed_ms)
    canonical_core = {
        "schema_version": SCHEMA_VERSION,
        "pinned_commit": upstream["pinned_commit"],
        "inputs": inputs_meta,
        "applicability": applicability,
        "findings": findings,
        "overall_status": overall_status,
    }
    deterministic_sha256 = hashlib.sha256(
        json.dumps(canonical_core, sort_keys=True, separators=(",", ":")).encode("utf-8")
    ).hexdigest()

    return {
        "schema_version": SCHEMA_VERSION,
        "adapter_version": ADAPTER_VERSION,
        "verification_tier": VERIFICATION_TIER,
        "zero_llm": True,
        "deterministic_sha256": deterministic_sha256,
        "upstream": upstream,
        "inputs": inputs_meta,
        "disposition_table": get_disposition_table(),
        "analyzers": analyzer_runs,
        "applicability": applicability,
        "unknowns": unknowns,
        "findings": findings,
        "summary": {
            "overall_status": overall_status,
            "has_errors": by_sev["error"] > 0,
            "has_non_unknown_errors": has_non_unknown_errors,
            "has_warnings": by_sev["warning"] > 0,
            "has_signoff_unknown": has_signoff_unknown,
            "unknown_count": len(unknowns),
            "finding_counts_by_severity": by_sev,
            "finding_counts_by_source": dict(sorted(by_src.items())),
            "rule_ids": sorted({f["rule_id"] for f in findings}),
        },
        "raw_summaries": raw_summaries,
    }


def _atomic_write_json(path: pathlib.Path, data: Dict[str, Any], compact: bool = False) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(data, indent=None if compact else 2, sort_keys=False) + "\n"
    tmp_path = path.with_suffix(path.suffix + ".tmp")
    tmp_path.write_text(text, encoding="utf-8")
    os.replace(tmp_path, path)


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Phase 9 zero-LLM deterministic adapter over pinned ../kicad-happy-ref."
    )
    parser.add_argument("--pcb", default=None, help="Path to .kicad_pcb file")
    parser.add_argument("--schematic", default=None, help="Path to .kicad_sch file")
    parser.add_argument("--output", "-o", default=None, help="Write structured JSON report to path")
    parser.add_argument(
        "--kicad-happy-dir",
        default=str(DEFAULT_KICAD_HAPPY_DIR),
        help="Path to read-only pinned kicad-happy-ref checkout",
    )
    parser.add_argument(
        "--standard",
        default="fcc-class-b",
        choices=["fcc-class-b", "fcc-class-a", "cispr-class-b", "cispr-class-a", "cispr-25", "mil-std-461"],
        help="EMC standard passed to analyze_emc.py",
    )
    parser.add_argument("--proximity", action="store_true", help="Enable trace proximity check in analyze_pcb.py")
    parser.add_argument("--show-disposition", action="store_true", help="Print disposition matrix JSON and exit")
    parser.add_argument("--compact", action="store_true", help="Write compact JSON")
    parser.add_argument(
        "--strict",
        action="store_true",
        help="Return rc=1 on FAIL, rc=2 on BLOCKED or SIGN_OFF_BLOCKING UNKNOWN",
    )
    args = parser.parse_args(argv)

    if args.show_disposition:
        payload = {
            "schema_version": SCHEMA_VERSION,
            "pinned_commit": PINNED_COMMIT,
            "disposition_table": get_disposition_table(),
        }
        if args.output:
            _atomic_write_json(pathlib.Path(args.output), payload, compact=args.compact)
        else:
            print(json.dumps(payload, indent=None if args.compact else 2))
        return 0

    if not args.pcb and not args.schematic:
        parser.error("Provide at least one of --pcb or --schematic (or --show-disposition).")

    try:
        report = analyze_design(
            pcb_path=args.pcb,
            schematic_path=args.schematic,
            kicad_happy_dir=args.kicad_happy_dir,
            standard=args.standard,
            proximity=args.proximity,
        )
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    if args.output:
        _atomic_write_json(pathlib.Path(args.output), report, compact=args.compact)
    else:
        print(json.dumps(report, indent=None if args.compact else 2))

    if args.strict:
        st = report["summary"]["overall_status"]
        if st in ("BLOCKED", "UNKNOWN"):
            return 2
        if st == "FAIL":
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
