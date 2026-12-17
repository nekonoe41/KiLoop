#!/usr/bin/env python3
"""Phase 11 deterministic Schematic -> Electrical Constraint Compiler.

Compiles KiCad schematics (`.kicad_sch`), project/custom rules (`.kicad_pro` /
`.kicad_dru`), optional PCB stackup (`.kicad_pcb`), offline SHA-verified
datasheet cache (`datasheets/extracted/`), locked MCU pin tables, and explicit
human-rule overrides into a byte-deterministic `constraints.json`
(`schema_version = 1`).

Design & epistemic invariants (fail-closed constraint generation):
  - Read-only upstream invocation over pinned `../kicad-happy-ref`
    (`analyze_schematic.py --only-deterministic`, `kicad_core.{sexp,project,netnames}`,
    `datasheet_types.{cache_reader,trust_gating}`) and locked MCU table in
    `../pcb-wave3-ref`. Never mutates upstream dirs or copies trees.
  - Strictly zero-LLM, offline-only, no distributor/fab APIs, no wall-clock
    timestamps or volatile fields in output -> 100% byte-identical determinism.
  - 8-class deterministic net & component taxonomy:
      1. `power_gnd`             (Power / GND)
      2. `clock_high_speed`      (Clock / High-speed digital)
      3. `differential_pair`     (Differential pair)
      4. `analog_sensitive`      (Analog sensitive)
      5. `switching_power`       (Switching power)
      6. `reset_debug`           (Reset / Debug)
      7. `communication_bus`     (Communication bus)
      8. `decoupling_protection` (Decoupling / Protection)
  - Disjoint 3-tier constraint partition with 100% provenance tags:
      * `HARD`: authoritative provenance ONLY (`.kicad_pro`, `.kicad_dru`,
        KiCad schematic directive, locked MCU table, offline verified datasheet
        cache with `quality >= 75` and `stale == False`, or explicit human rule).
        ZERO heuristic rules are permitted in `HARD` (enforced by fail-closed guard).
      * `SOFT`: topology-backed bounded layout preferences (decoupling loop,
        buck hot-loop, crystal trace length, clock return-path continuity,
        analog guard separation). Never overrides `HARD`.
      * `UNKNOWN`: explicit fail-closed quarantine carrying `missing_authority`
        and `impact` (`"ADVISORY"` | `"SIGN_OFF_BLOCKING"`). Never silently
        promoted to `HARD` or `PASS`. Any `SIGN_OFF_BLOCKING` entry forces
        `gate.sign_off_status == "BLOCKED"` and `feasibility_claims_allowed == False`.
  - Human-rule precedence: explicit human/user rules override derived rules and
    can authoritatively resolve quarantined `UNKNOWN` constraints.
"""
from __future__ import annotations

import argparse
import ast
import fnmatch
import hashlib
import importlib
import json
import math
import os
import pathlib
import re
import sys
import tempfile
from typing import Any, Dict, Iterable, List, Optional, Sequence, Set, Tuple

ENGINE_DIR = pathlib.Path(__file__).resolve().parent
LAB_ROOT = ENGINE_DIR.parent.parent
if str(ENGINE_DIR) not in sys.path:
    sys.path.insert(0, str(ENGINE_DIR))

import p9_kicad_happy_adapter as p9_adapter  # noqa: E402
import p12_device_dspic33ak512mps506 as dspic_dev  # noqa: E402

SCHEMA_VERSION = 1
COMPILER_VERSION = "0.11.1"
DATASHEET_MIN_QUALITY = 75
DEFAULT_KICAD_HAPPY_DIR = p9_adapter.DEFAULT_KICAD_HAPPY_DIR
DEFAULT_WAVE3_REF_DIR = (LAB_ROOT.parent / "pcb-wave3-ref").resolve()
N36_RELPATH = "contrib/gemini/issue33/n50/cluster_cpsat_opt/n36_pin_pps_reassign.py"

TAXONOMY_CLASSES: Tuple[str, ...] = (
    "power_gnd",
    "clock_high_speed",
    "differential_pair",
    "analog_sensitive",
    "switching_power",
    "reset_debug",
    "communication_bus",
    "decoupling_protection",
)

TAXONOMY_DESCRIPTIONS: Dict[str, str] = {
    "power_gnd": "Power supply rails, ground domains, and return planes",
    "clock_high_speed": "Clock nets, crystal/oscillator networks, and high-speed digital signals",
    "differential_pair": "Coupled differential pairs (USB, CAN, Ethernet, LVDS, HDMI, RS485)",
    "analog_sensitive": "Analog inputs/outputs, references, sense lines, op-amp/filter/ADC nodes",
    "switching_power": "Switching regulator nodes (SW/LX/BST), inductors, and switching hot-loop nets",
    "reset_debug": "Reset supervisors, MCLR/NRST, and debug/programming interfaces (SWD/JTAG/ICSP)",
    "communication_bus": "Serial and parallel communication buses (I2C, SPI, UART, CAN, USB, RS485)",
    "decoupling_protection": "Decoupling/bulk capacitors, TVS/ESD clamps, fuses, and EMI ferrites",
}

HARD_AUTHORITY_KINDS: frozenset[str] = frozenset(
    {
        "human_rule",
        "kicad_pro",
        "kicad_dru",
        "schematic_directive",
        "locked_mcu_table",
        "verified_datasheet_cache",
    }
)

VALID_TIERS: frozenset[str] = frozenset({"HARD", "SOFT", "UNKNOWN"})
VALID_UNKNOWN_IMPACTS: frozenset[str] = frozenset({"ADVISORY", "SIGN_OFF_BLOCKING"})

# Authoritative USB/Ethernet speed grade -> max intra-pair skew (ps) and diff Z0 (Ohm)
_SPEED_GRADE_SPECS: Dict[str, Dict[str, Any]] = {
    "USB_LS": {"max_skew_ps": 10000.0, "target_diff_z_ohm": 90.0, "standard": "USB 2.0 Low-Speed"},
    "USB_FS": {"max_skew_ps": 1000.0, "target_diff_z_ohm": 90.0, "standard": "USB 2.0 Full-Speed"},
    "USB_HS": {"max_skew_ps": 25.0, "target_diff_z_ohm": 90.0, "standard": "USB 2.0 High-Speed"},
    "USB_SS": {"max_skew_ps": 15.0, "target_diff_z_ohm": 90.0, "standard": "USB 3.x SuperSpeed"},
    "ETH_100BASE_TX": {"max_skew_ps": 50.0, "target_diff_z_ohm": 100.0, "standard": "IEEE 802.3 100BASE-TX"},
    "ETH_1000BASE_T": {"max_skew_ps": 25.0, "target_diff_z_ohm": 100.0, "standard": "IEEE 802.3 1000BASE-T"},
    "LVDS": {"max_skew_ps": 50.0, "target_diff_z_ohm": 100.0, "standard": "TIA/EIA-644 LVDS"},
    "HDMI": {"max_skew_ps": 20.0, "target_diff_z_ohm": 100.0, "standard": "HDMI TMDS"},
    "CAN": {"max_skew_ps": 500.0, "target_diff_z_ohm": 120.0, "standard": "ISO 11898 CAN"},
}

# ---------------------------------------------------------------------------
# Read-only kicad-happy-ref & locked MCU table loaders
# ---------------------------------------------------------------------------

_P11_KH_CACHE: Dict[str, Dict[str, Any]] = {}


def _load_p11_kh_modules(kh_dir: pathlib.Path) -> Dict[str, Any]:
    """Import read-only `kicad-happy-ref` helper modules without colliding with repo `pcb`."""
    kh_resolved = kh_dir.resolve()
    key = str(kh_resolved)
    cached = _P11_KH_CACHE.get(key)
    if cached is not None:
        return cached

    scripts_dir = str((kh_resolved / "skills" / "kicad" / "scripts").resolve())
    ds_dir = str((kh_resolved / "skills" / "datasheets").resolve())

    saved_pcb = {
        k: v
        for k, v in list(sys.modules.items())
        if k == "pcb" or k.startswith("pcb.")
    }
    for k in saved_pcb:
        sys.modules.pop(k, None)

    added: List[str] = []
    for d in (scripts_dir, ds_dir):
        if d not in sys.path:
            sys.path.insert(0, d)
            added.append(d)

    try:
        sexp_mod = importlib.import_module("kicad_core.sexp")
        proj_mod = importlib.import_module("kicad_core.project")
        netnames_mod = importlib.import_module("kicad_core.netnames")
        cache_mod = importlib.import_module("datasheet_types.cache_reader")
        trust_mod = importlib.import_module("datasheet_types.trust_gating")

        bundle = {
            "parse_file": sexp_mod.parse_file,
            "find_all": sexp_mod.find_all,
            "find_first": sexp_mod.find_first,
            "get_value": sexp_mod.get_value,
            "find_project_settings_file": proj_mod.find_project_settings_file,
            "load_kicad_pro": proj_mod.load_kicad_pro,
            "load_jsonc": proj_mod.load_jsonc,
            "load_kicad_dru_checked": proj_mod.load_kicad_dru_checked,
            "extract_pro_net_classes": proj_mod.extract_pro_net_classes,
            "extract_pro_design_rules": proj_mod.extract_pro_design_rules,
            "is_ground_name": netnames_mod.is_ground_name,
            "is_power_net_name": netnames_mod.is_power_net_name,
            "parse_voltage_from_net_name": netnames_mod.parse_voltage_from_net_name,
            "net_leaf": netnames_mod.net_leaf,
            "ds_lookup": cache_mod.lookup,
            "ds_cache_path_for": cache_mod.cache_path_for,
            "ds_best": trust_mod.best,
            "ds_trusted": trust_mod.trusted,
            "ds_has_data": trust_mod.has_data,
            "ds_finite_score": trust_mod.finite_score,
        }
        _P11_KH_CACHE[key] = bundle
        return bundle
    finally:
        for k in [k for k in list(sys.modules.keys()) if k == "pcb" or k.startswith("pcb.")]:
            sys.modules.pop(k, None)
        sys.modules.update(saved_pcb)
        for d in added:
            if d in sys.path:
                sys.path.remove(d)


def _parse_n36_dspic_pin_table(n36_path: pathlib.Path) -> Optional[Dict[str, Any]]:
    """Parse locked `dsPIC33AK512MPS506` pin table from read-only `n36_pin_pps_reassign.py` via AST."""
    if not n36_path.is_file():
        return None
    src = n36_path.read_text(encoding="utf-8")
    tree = ast.parse(src, filename=str(n36_path))
    pins: List[Dict[str, Any]] = []
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name == "build_dspic33ak_pin_table":
            for stmt in node.body:
                if isinstance(stmt, ast.Return) and isinstance(stmt.value, ast.List):
                    for elt in stmt.value.elts:
                        if (
                            isinstance(elt, ast.Call)
                            and isinstance(elt.func, ast.Name)
                            and elt.func.id == "PackagePin"
                            and len(elt.args) == 6
                        ):
                            vals = [ast.literal_eval(a) for a in elt.args]
                            pins.append(
                                {
                                    "pkg_pin": str(vals[0]),
                                    "name": str(vals[1]),
                                    "connector": str(vals[2]),
                                    "rp_num": vals[3],
                                    "category": str(vals[4]),
                                    "five_v_tolerant": bool(vals[5]),
                                }
                            )
    if not pins:
        return None
    return {
        "part_number": "dsPIC33AK512MPS506",
        "source": f"pcb-wave3-ref/{N36_RELPATH}",
        "source_sha256": p9_adapter.sha256_file(n36_path),
        "vdd_nominal_v": 3.3,
        "pins": pins,
    }


def load_locked_mcu_tables(
    *,
    wave3_ref_dir: pathlib.Path = DEFAULT_WAVE3_REF_DIR,
    extra_mcu_tables: Optional[Dict[str, Any] | str | pathlib.Path] = None,
) -> Dict[str, Dict[str, Any]]:
    """Load authoritative locked MCU DFP/pin tables keyed by uppercase part number.

    Uses the authoritative 64-pin Lab device model (`p12_device_dspic33ak512mps506.py`,
    DFP v1.6.273 + DS70005591C Table 5) rather than the incorrect upstream N36 table.
    """
    del wave3_ref_dir  # Retained in signature for backward compatibility; never auto-trusts N36
    tables: Dict[str, Dict[str, Any]] = {}
    dspic = dspic_dev.export_p11_locked_mcu_table()
    tables[dspic["part_number"].upper()] = dspic

    if extra_mcu_tables is not None:
        extra_sha: Optional[str] = None
        if isinstance(extra_mcu_tables, (str, pathlib.Path)):
            p = pathlib.Path(extra_mcu_tables).resolve()
            if not p.is_file():
                raise FileNotFoundError(f"MCU table JSON not found: {p}")
            extra_sha = p9_adapter.sha256_file(p)
            raw = json.loads(p.read_text(encoding="utf-8"))
            src_label = p.name
        elif isinstance(extra_mcu_tables, dict):
            raw = extra_mcu_tables
            extra_sha = hashlib.sha256(
                json.dumps(raw, sort_keys=True, separators=(",", ":")).encode("utf-8")
            ).hexdigest()
            src_label = "inline_mcu_table"
        else:
            raise TypeError("extra_mcu_tables must be a dict or path to JSON")

        entries = raw.get("devices") if isinstance(raw, dict) and "devices" in raw else raw
        if isinstance(entries, dict):
            for k, v in sorted(entries.items()):
                if isinstance(v, dict) and isinstance(v.get("pins"), list):
                    entry = dict(v)
                    entry.setdefault("part_number", str(k))
                    entry.setdefault("source", src_label)
                    entry.setdefault("source_sha256", extra_sha)
                    tables[str(entry["part_number"]).upper()] = entry
        elif isinstance(entries, list):
            for v in entries:
                if isinstance(v, dict) and v.get("part_number") and isinstance(v.get("pins"), list):
                    entry = dict(v)
                    entry.setdefault("source", src_label)
                    entry.setdefault("source_sha256", extra_sha)
                    tables[str(entry["part_number"]).upper()] = entry

    return tables


# ---------------------------------------------------------------------------
# Pure deterministic math & provenance helpers
# ---------------------------------------------------------------------------


def ipc2152_min_trace_width_mm(
    current_a: float,
    copper_oz: float = 1.0,
    delta_t_c: float = 10.0,
    *,
    internal_layer: bool = False,
) -> float:
    """Conservative IPC-2152 / IPC-2221 analytical trace width (mm) for a given current."""
    if current_a <= 0.0 or copper_oz <= 0.0 or delta_t_c <= 0.0:
        raise ValueError("current_a, copper_oz, and delta_t_c must be > 0")
    k = 0.024 if internal_layer else 0.048
    area_mil2 = (current_a / (k * (delta_t_c ** 0.44))) ** (1.0 / 0.725)
    thickness_mil = copper_oz * 1.378
    width_mil = area_mil2 / thickness_mil
    return round(width_mil * 0.0254, 4)


def _make_provenance(
    *,
    authority_kind: str,
    source: str,
    detail: str,
    source_sha256: Optional[str] = None,
    is_heuristic: Optional[bool] = None,
    input_authority: Optional[str] = None,
    formula_source: Optional[str] = None,
    assumptions: Optional[Sequence[str]] = None,
    applicability_scope: str = "board_global",
) -> Dict[str, Any]:
    is_auth = authority_kind in HARD_AUTHORITY_KINDS
    heur = (not is_auth) if is_heuristic is None else bool(is_heuristic)
    if is_auth and heur:
        raise ValueError(f"Authoritative provenance {authority_kind!r} cannot be marked heuristic")
    assump_list = [str(a) for a in (assumptions or []) if str(a)]
    return {
        "authority_kind": str(authority_kind),
        "input_authority": str(input_authority or authority_kind),
        "formula_source": str(formula_source) if formula_source is not None else None,
        "assumptions": assump_list,
        "applicability_scope": str(applicability_scope),
        "is_authoritative": bool(is_auth),
        "is_heuristic": bool(heur),
        "source": str(source),
        "source_sha256": source_sha256,
        "detail": str(detail),
    }


def _parse_fuse_rating_amps(value: str) -> Optional[float]:
    """Parse explicit fuse current rating from component value (e.g. '500mA', '2A', '1.5A')."""
    if not value:
        return None
    m = re.search(r"(?<![A-Za-z0-9])(\d+(?:\.\d+)?)\s*(mA|A)(?![A-Za-z])", value.strip(), re.IGNORECASE)
    if not m:
        return None
    val = float(m.group(1))
    unit = m.group(2).lower()
    amps = val / 1000.0 if unit == "ma" else val
    return round(amps, 6) if amps > 0.0 else None


def _norm_nets(nets: Iterable[str]) -> List[str]:
    return sorted({str(n) for n in nets if n})


def _norm_comps(comps: Iterable[str]) -> List[str]:
    return sorted({str(c) for c in comps if c})


def _normalize_speed_grade(raw: str) -> Optional[str]:
    if not raw:
        return None
    token = re.sub(r"[^A-Za-z0-9]+", "_", str(raw).strip().upper()).strip("_")
    aliases = {
        "FS": "USB_FS",
        "FULL_SPEED": "USB_FS",
        "USB_FULL_SPEED": "USB_FS",
        "USB_2_0_FS": "USB_FS",
        "HS": "USB_HS",
        "HIGH_SPEED": "USB_HS",
        "USB_HIGH_SPEED": "USB_HS",
        "USB_2_0_HS": "USB_HS",
        "LS": "USB_LS",
        "LOW_SPEED": "USB_LS",
        "SS": "USB_SS",
        "SUPER_SPEED": "USB_SS",
        "100BASE_TX": "ETH_100BASE_TX",
        "100BASETX": "ETH_100BASE_TX",
        "100M": "ETH_100BASE_TX",
        "1000BASE_T": "ETH_1000BASE_T",
        "1000BASET": "ETH_1000BASE_T",
        "1G": "ETH_1000BASE_T",
        "GBE": "ETH_1000BASE_T",
        "CAN_FD": "CAN",
    }
    key = aliases.get(token, token)
    return key if key in _SPEED_GRADE_SPECS else None


# ---------------------------------------------------------------------------
# Input parsers: Schematic directives, .kicad_pro, .kicad_dru, PCB stackup,
# offline datasheet cache
# ---------------------------------------------------------------------------


def _extract_schematic_directives(
    sch_path: pathlib.Path,
    sch_sha256: str,
    sch_json: Dict[str, Any],
    kh: Dict[str, Any],
) -> List[Dict[str, Any]]:
    """Extract authoritative KiCad schematic directives (`directive_label` & explicit `CONSTRAINT:`/`RULE:` text)."""
    parse_file = kh["parse_file"]
    find_all = kh["find_all"]
    find_first = kh["find_first"]

    try:
        root = parse_file(str(sch_path))
    except Exception:
        return []

    # Build coordinate -> net_name map from schematic labels & wire endpoints where available
    label_pos_to_net: Dict[Tuple[int, int], str] = {}
    for lbl in sch_json.get("labels") or []:
        if not isinstance(lbl, dict):
            continue
        lname = str(lbl.get("name") or "")
        if not lname or lbl.get("type") == "directive_label":
            continue
        x = round(float(lbl.get("x", 0.0)) * 100)
        y = round(float(lbl.get("y", 0.0)) * 100)
        label_pos_to_net[(x, y)] = lname

    # Map directive_label text -> net name via sch_json["nets"] labels list
    directive_name_to_nets: Dict[str, List[str]] = {}
    for net_name, net_entry in (sch_json.get("nets") or {}).items():
        if not isinstance(net_entry, dict):
            continue
        for lbl in net_entry.get("labels") or []:
            if isinstance(lbl, dict) and lbl.get("type") == "directive_label" and lbl.get("name"):
                directive_name_to_nets.setdefault(str(lbl["name"]), []).append(str(net_name))

    directives: List[Dict[str, Any]] = []

    # 1. KiCad 8/9/10 (directive_label "NAME" (at x y a) (property "Netclass" "Power") ...)
    for dnode in find_all(root, "directive_label"):
        dname = str(dnode[1]) if len(dnode) > 1 and isinstance(dnode[1], str) else ""
        props: Dict[str, str] = {}
        for pnode in find_all(dnode, "property"):
            if len(pnode) >= 3 and isinstance(pnode[1], str) and isinstance(pnode[2], str):
                props[pnode[1].strip()] = pnode[2].strip()

        target_nets: Set[str] = set(directive_name_to_nets.get(dname, []))
        at_node = find_first(dnode, "at")
        if at_node and len(at_node) >= 3:
            try:
                key = (round(float(at_node[1]) * 100), round(float(at_node[2]) * 100))
                if key in label_pos_to_net:
                    target_nets.add(label_pos_to_net[key])
            except (ValueError, TypeError):
                pass
        if "Net" in props:
            for n in props["Net"].split(","):
                if n.strip():
                    target_nets.add(n.strip())
        if "Nets" in props:
            for n in props["Nets"].split(","):
                if n.strip():
                    target_nets.add(n.strip())
        if not target_nets and dname in (sch_json.get("nets") or {}):
            target_nets.add(dname)

        directives.append(
            {
                "kind": "directive_label",
                "name": dname,
                "nets": sorted(target_nets),
                "properties": dict(sorted(props.items())),
                "source": f"{sch_path.name}:directive_label:{dname or 'unnamed'}",
                "source_sha256": sch_sha256,
            }
        )

    # 2. Explicit structured schematic text directives:
    #    (text "CONSTRAINT: net=USB_DP,USB_DM speed=USB_HS max_skew_ps=25" ...)
    #    or (text "RULE: net=+3V3 min_width_mm=0.40 current_max_a=2.0" ...)
    for tnode in find_all(root, "text"):
        if len(tnode) < 2 or not isinstance(tnode[1], str):
            continue
        raw_txt = tnode[1].strip()
        m = re.match(r"^(?:CONSTRAINT|RULE)\s*:\s*(.+)$", raw_txt, re.IGNORECASE | re.DOTALL)
        if not m:
            continue
        body = m.group(1).strip()
        props: Dict[str, str] = {}
        target_nets_txt: Set[str] = set()
        if body.startswith("{"):
            try:
                parsed = json.loads(body)
                if isinstance(parsed, dict):
                    for k, v in parsed.items():
                        if k.lower() in ("net", "nets"):
                            if isinstance(v, list):
                                target_nets_txt.update(str(x).strip() for x in v if str(x).strip())
                            elif isinstance(v, str):
                                target_nets_txt.update(x.strip() for x in v.split(",") if x.strip())
                        else:
                            props[str(k)] = str(v)
            except ValueError:
                continue
        else:
            for tok in re.findall(r"([A-Za-z0-9_.\-]+)\s*=\s*([^\s;]+)", body):
                k, v = tok[0].strip(), tok[1].strip().strip('"').strip("'")
                if k.lower() in ("net", "nets"):
                    target_nets_txt.update(x.strip() for x in v.split(",") if x.strip())
                else:
                    props[k] = v

        if props or target_nets_txt:
            directives.append(
                {
                    "kind": "text_directive",
                    "name": raw_txt[:64],
                    "nets": sorted(target_nets_txt),
                    "properties": dict(sorted(props.items())),
                    "source": f"{sch_path.name}:text_directive",
                    "source_sha256": sch_sha256,
                }
            )

    directives.sort(key=lambda d: (d["kind"], d["name"], tuple(d["nets"]), json.dumps(d["properties"], sort_keys=True)))
    return directives


def _inspect_pcb_stackup(
    pcb_path: Optional[pathlib.Path],
    kh: Dict[str, Any],
) -> Dict[str, Any]:
    """Read-only inspection of explicit `(stackup ...)` inside `.kicad_pcb`.

    Never infers or fabricates dielectric constants or thicknesses.
    """
    if pcb_path is None or not pcb_path.is_file():
        return {
            "present": False,
            "explicit": False,
            "pcb_path": None,
            "pcb_sha256": None,
            "copper_layer_count": 0,
            "dielectric_er": None,
            "dielectric_thickness_mm": None,
            "outer_copper_oz": None,
            "inner_copper_oz": None,
            "layers": [],
        }

    parse_file = kh["parse_file"]
    find_all = kh["find_all"]
    find_first = kh["find_first"]
    get_value = kh["get_value"]
    pcb_sha = p9_adapter.sha256_file(pcb_path)

    try:
        root = parse_file(str(pcb_path))
    except Exception:
        return {
            "present": True,
            "explicit": False,
            "pcb_path": str(pcb_path),
            "pcb_sha256": pcb_sha,
            "copper_layer_count": 0,
            "dielectric_er": None,
            "dielectric_thickness_mm": None,
            "outer_copper_oz": None,
            "inner_copper_oz": None,
            "layers": [],
        }

    setup = find_first(root, "setup")
    stackup_node = find_first(setup, "stackup") if setup else None
    if not stackup_node:
        return {
            "present": True,
            "explicit": False,
            "pcb_path": str(pcb_path),
            "pcb_sha256": pcb_sha,
            "copper_layer_count": 0,
            "dielectric_er": None,
            "dielectric_thickness_mm": None,
            "outer_copper_oz": None,
            "inner_copper_oz": None,
            "layers": [],
        }

    layers: List[Dict[str, Any]] = []
    copper_thicknesses: Dict[str, float] = {}
    dielectric_ers: List[float] = []
    dielectric_thks: List[float] = []

    for lnode in find_all(stackup_node, "layer"):
        lname = str(lnode[1]) if len(lnode) > 1 and isinstance(lnode[1], str) else ""
        ltype = str(get_value(lnode, "type") or "")
        thk_raw = get_value(lnode, "thickness")
        er_raw = get_value(lnode, "epsilon_r")
        thk: Optional[float] = None
        er: Optional[float] = None
        if thk_raw is not None:
            try:
                thk = float(thk_raw)
            except (ValueError, TypeError):
                thk = None
        if er_raw is not None:
            try:
                er = float(er_raw)
            except (ValueError, TypeError):
                er = None
        layers.append({"name": lname, "type": ltype, "thickness_mm": thk, "epsilon_r": er})
        if ltype == "copper" or lname.endswith(".Cu"):
            if thk is not None and thk > 0.0:
                copper_thicknesses[lname] = thk
        if ltype in ("core", "prepreg") or "dielectric" in lname.lower():
            if er is not None and er > 1.0:
                dielectric_ers.append(er)
            if thk is not None and thk > 0.0:
                dielectric_thks.append(thk)

    outer_thk = copper_thicknesses.get("F.Cu") or copper_thicknesses.get("B.Cu")
    inner_thks = [v for k, v in copper_thicknesses.items() if k not in ("F.Cu", "B.Cu")]
    outer_oz = round(outer_thk / 0.035, 3) if outer_thk else None
    inner_oz = round(min(inner_thks) / 0.035, 3) if inner_thks else None
    copper_count = sum(1 for l in layers if l["type"] == "copper" or str(l["name"]).endswith(".Cu"))

    explicit_complete = bool(dielectric_ers) and bool(dielectric_thks) and copper_count >= 2
    return {
        "present": True,
        "explicit": explicit_complete,
        "pcb_path": str(pcb_path),
        "pcb_sha256": pcb_sha,
        "copper_layer_count": copper_count,
        "dielectric_er": round(dielectric_ers[0], 4) if dielectric_ers else None,
        "dielectric_thickness_mm": round(min(dielectric_thks), 4) if dielectric_thks else None,
        "outer_copper_oz": outer_oz,
        "inner_copper_oz": inner_oz,
        "layers": layers,
    }


def _lookup_offline_datasheets(
    components: Sequence[Dict[str, Any]],
    cache_dir: Optional[pathlib.Path],
    kh: Dict[str, Any],
) -> Tuple[Dict[str, Dict[str, Any]], List[Dict[str, Any]]]:
    """Read-only offline datasheet lookup with strict `quality >= 75` & `not stale` gate.

    Returns:
        (verified_by_ref, untrusted_records)
    """
    verified: Dict[str, Dict[str, Any]] = {}
    untrusted: List[Dict[str, Any]] = []
    if cache_dir is None or not cache_dir.is_dir():
        return verified, untrusted

    ds_lookup = kh["ds_lookup"]
    ds_cache_path_for = kh["ds_cache_path_for"]
    ds_best = kh["ds_best"]
    ds_finite_score = kh["ds_finite_score"]

    for comp in sorted(components, key=lambda c: str(c.get("reference") or "")):
        ref = str(comp.get("reference") or "")
        if not ref or ref.startswith("#"):
            continue
        mpn = str(comp.get("mpn") or "").strip()
        val = str(comp.get("value") or "").strip()
        query_key = mpn or val
        if not query_key:
            continue

        cpath = ds_cache_path_for(query_key, cache_dir)
        if not cpath.is_file() and mpn and val and val != mpn:
            alt = ds_cache_path_for(val, cache_dir)
            if alt.is_file():
                query_key = val
                cpath = alt

        if not cpath.is_file():
            continue

        ds = ds_lookup(query_key, cache_dir=cache_dir)
        if ds is None:
            untrusted.append(
                {
                    "component": ref,
                    "mpn": query_key,
                    "cache_file": cpath.name,
                    "quality": None,
                    "stale": True,
                    "reason": "malformed_or_unreadable_cache_entry",
                }
            )
            continue

        quality = ds_finite_score(ds.quality)
        is_stale = bool(ds.stale)
        ctx = getattr(ds, "_cache_context", None)
        stale_reason = getattr(ctx, "stale_reason", None) if ctx else None

        if is_stale or quality is None or quality < DATASHEET_MIN_QUALITY:
            reasons: List[str] = []
            if is_stale:
                reasons.append(f"stale({stale_reason or 'pdf_changed_or_missing'})")
            if quality is None:
                reasons.append("quality_missing")
            elif quality < DATASHEET_MIN_QUALITY:
                reasons.append(f"quality={quality}<{DATASHEET_MIN_QUALITY}")
            untrusted.append(
                {
                    "component": ref,
                    "mpn": ds.source.mpn or query_key,
                    "cache_file": cpath.name,
                    "quality": quality,
                    "stale": is_stale,
                    "stale_reason": stale_reason,
                    "reason": "; ".join(reasons),
                }
            )
            continue

        # Verified authoritative datasheet entry (quality >= 75 and not stale)
        pin_info: Dict[str, Dict[str, Any]] = {}
        for p in ds.base.pinout:
            for pnum in p.numbers:
                pin_info[str(pnum)] = {
                    "name": p.name,
                    "type": p.type,
                    "power_domain": p.power_domain,
                    "is_5v_tolerant": p.is_5v_tolerant,
                    "has_alt_functions": bool(p.alt_functions),
                    "evidence_page": p.evidence.page if p.evidence else None,
                }

        iout_max_a: Optional[float] = None
        iout_page: Optional[int] = None
        reg_topology: Optional[str] = None
        if ds.regulator is not None:
            reg_topology = ds.regulator.topology
            best_iout = ds_best(ds.regulator.iout_max, min_confidence="medium")
            if best_iout is not None:
                cand = best_iout.max if best_iout.max is not None else best_iout.typ
                if cand is not None and cand > 0.0:
                    iout_max_a = float(cand)
                    iout_page = best_iout.evidence.page if best_iout.evidence else None

        verified[ref] = {
            "component": ref,
            "mpn": ds.source.mpn,
            "manufacturer": ds.source.manufacturer,
            "pdf_sha256": ds.source.sha256,
            "quality": quality,
            "stale": False,
            "cache_file": cpath.name,
            "family": ds.base.family,
            "regulator_topology": reg_topology,
            "iout_max_a": iout_max_a,
            "iout_page": iout_page,
            "pins": pin_info,
        }

    return verified, untrusted


# ---------------------------------------------------------------------------
# 8-Class Deterministic Net & Component Taxonomy Classifier
# ---------------------------------------------------------------------------

_CLK_TOKENS = ("CLK", "SCK", "SCLK", "MCLK", "BCLK", "LRCK", "XTAL", "OSC", "OSCI", "OSCO", "XI", "XO", "REFCLK")
_HS_TOKENS = ("USB", "ETH", "RMII", "RGMII", "MDIO", "LVDS", "HDMI", "TMDS", "QSPI", "SDIO", "DDR", "PCIE", "MIPI")
_ANALOG_TOKENS = ("ADC", "AIN", "AN0", "AN1", "AN2", "AN3", "VREF", "AREF", "AVDD", "AVSS", "AGND", "VSENSE", "ISENSE", "DAC", "MIC", "VOUT_ANA", "COMP", "FB")
_SW_TOKENS = ("SW", "LX", "PH", "PHASE", "BST", "BOOT_SW", "SWNODE")
_RST_DBG_TOKENS = ("MCLR", "NRST", "RESET", "RST", "SWD", "SWCLK", "SWDIO", "SWO", "JTAG", "TCK", "TMS", "TDI", "TDO", "PGC", "PGD", "ICSP", "BOOT0")
_COMM_TOKENS = ("SDA", "SCL", "MOSI", "MISO", "SCK", "SCLK", "CS", "NSS", "SS", "TX", "RX", "TXD", "RXD", "UART", "SPI", "I2C", "CAN", "CANH", "CANL", "USB", "RS485", "LIN")

_PRIMARY_CLASS_PRIORITY: Tuple[str, ...] = (
    "power_gnd",
    "switching_power",
    "differential_pair",
    "clock_high_speed",
    "analog_sensitive",
    "reset_debug",
    "communication_bus",
    "decoupling_protection",
)


def _split_upper_tokens(name: str) -> List[str]:
    clean = re.sub(r"[^A-Za-z0-9]+", "_", name.upper()).strip("_")
    return [t for t in clean.split("_") if t]


def _token_matches(tokens: Sequence[str], vocab: Sequence[str]) -> bool:
    for t in tokens:
        for v in vocab:
            if t == v or (len(v) >= 3 and (t.startswith(v) or t.endswith(v))):
                return True
    return False


def _classify_nets_and_components(
    sch_json: Dict[str, Any],
    kh: Dict[str, Any],
    human_net_class_overrides: Dict[str, List[str]],
) -> Dict[str, Any]:
    """Deterministically classify every net and component into the 8 canonical classes."""
    is_ground_name = kh["is_ground_name"]
    is_power_net_name = kh["is_power_net_name"]
    net_leaf = kh["net_leaf"]

    nets_map = sch_json.get("nets") or {}
    components = [
        c for c in (sch_json.get("components") or [])
        if isinstance(c, dict) and c.get("reference") and not str(c.get("reference")).startswith("#")
    ]
    comp_by_ref = {str(c["reference"]): c for c in components}
    da = sch_json.get("design_analysis") or {}
    da_net_cls = da.get("net_classification") or {}
    diff_pairs = da.get("differential_pairs") or []
    bus_analysis = da.get("bus_analysis") or {}
    power_symbols = sch_json.get("power_symbols") or []
    power_sym_nets = {str(ps.get("net_name")) for ps in power_symbols if isinstance(ps, dict) and ps.get("net_name")}
    ground_nets = set((sch_json.get("ground_domains") or {}).get("ground_nets") or [])
    rail_voltages = sch_json.get("rail_voltages") or {}
    findings = sch_json.get("findings") or []

    # Collect topology detector evidence per net & component
    sw_reg_nets: Set[str] = set()
    sw_reg_comps: Set[str] = set()
    crystal_nets: Set[str] = set()
    crystal_comps: Set[str] = set()
    decap_comps: Set[str] = set()
    decap_rails: Set[str] = set()
    prot_comps: Set[str] = set()
    prot_nets: Set[str] = set()
    analog_comps: Set[str] = set()
    analog_nets: Set[str] = set()
    reset_comps: Set[str] = set()
    reset_nets: Set[str] = set()

    for f in findings:
        if not isinstance(f, dict):
            continue
        det = str(f.get("detector") or "")
        if det == "detect_power_regulators":
            topo = str(f.get("topology") or "").lower()
            ref = str(f.get("ref") or "")
            if topo in ("switching", "buck", "boost", "buck_boost", "sepic", "flyback", "inverting") or f.get("sw_net"):
                if ref:
                    sw_reg_comps.add(ref)
                if f.get("inductor"):
                    sw_reg_comps.add(str(f["inductor"]))
                if f.get("sw_net"):
                    sw_reg_nets.add(str(f["sw_net"]))
                for c in (f.get("input_capacitors") or []) + (f.get("output_capacitors") or []):
                    if isinstance(c, dict) and c.get("ref"):
                        decap_comps.add(str(c["ref"]))
        elif det == "detect_crystal_circuits":
            if f.get("reference"):
                crystal_comps.add(str(f["reference"]))
            for c in f.get("components") or []:
                crystal_comps.add(str(c))
            for n in f.get("nets") or []:
                crystal_nets.add(str(n))
            for lc in f.get("load_caps") or []:
                if isinstance(lc, dict):
                    if lc.get("ref"):
                        crystal_comps.add(str(lc["ref"]))
                    if lc.get("net"):
                        crystal_nets.add(str(lc["net"]))
        elif det == "detect_decoupling":
            if f.get("rail"):
                decap_rails.add(str(f["rail"]))
            for cap in f.get("capacitors") or []:
                if isinstance(cap, dict) and cap.get("ref"):
                    decap_comps.add(str(cap["ref"]))
            for c in f.get("components") or []:
                decap_comps.add(str(c))
        elif det == "detect_protection_devices":
            for c in f.get("components") or []:
                prot_comps.add(str(c))
            if f.get("ref"):
                prot_comps.add(str(f["ref"]))
            for n in f.get("nets") or []:
                prot_nets.add(str(n))
        elif det in (
            "detect_opamp_circuits",
            "detect_rc_filters",
            "detect_voltage_dividers",
            "detect_thermocouple_rtd",
            "detect_adc_circuits",
        ):
            for c in f.get("components") or []:
                analog_comps.add(str(c))
            for n in f.get("nets") or []:
                analog_nets.add(str(n))
        elif det == "detect_reset_supervisors":
            for c in f.get("components") or []:
                reset_comps.add(str(c))
            for n in f.get("nets") or []:
                reset_nets.add(str(n))

    # Also gather decoupling caps from ic_pin_analysis
    for ic in sch_json.get("ic_pin_analysis") or []:
        if not isinstance(ic, dict):
            continue
        for rail, caps in (ic.get("decoupling_caps_by_rail") or {}).items():
            decap_rails.add(str(rail))
            for cap in caps or []:
                if isinstance(cap, dict) and cap.get("ref"):
                    decap_comps.add(str(cap["ref"]))

    # Diff pair nets & components
    dp_nets: Set[str] = set()
    dp_comps: Set[str] = set()
    for dp in diff_pairs:
        if not isinstance(dp, dict):
            continue
        for k in ("positive", "negative"):
            if dp.get(k):
                dp_nets.add(str(dp[k]))
        for c in dp.get("shared_ics") or []:
            dp_comps.add(str(c))

    # Bus analysis nets & components
    bus_nets: Set[str] = set()
    bus_comps: Set[str] = set()
    for bus_kind, entries in bus_analysis.items():
        if not isinstance(entries, list):
            continue
        for ent in entries:
            if not isinstance(ent, dict):
                continue
            for nk in ("net", "sda", "scl", "sck", "mosi", "miso", "cs", "tx", "rx", "canh", "canl"):
                if ent.get(nk):
                    bus_nets.add(str(ent[nk]))
            for n in ent.get("nets") or []:
                bus_nets.add(str(n))
            for d in ent.get("devices") or []:
                if isinstance(d, dict) and d.get("ref"):
                    bus_comps.add(str(d["ref"]))

    # Classify each net
    net_classifications: Dict[str, Dict[str, Any]] = {}
    for net_name in sorted(nets_map.keys()):
        net_entry = nets_map.get(net_name) or {}
        pins = net_entry.get("pins") or []
        leaf = net_leaf(net_name)
        tokens = _split_upper_tokens(leaf)
        kh_cls = str(da_net_cls.get(net_name) or "")

        classes: Set[str] = set()
        basis_list: List[str] = []

        # Human override takes absolute precedence
        if net_name in human_net_class_overrides:
            ov = [c for c in human_net_class_overrides[net_name] if c in TAXONOMY_CLASSES]
            if ov:
                net_classifications[net_name] = {
                    "primary_class": ov[0],
                    "classes": sorted(set(ov)),
                    "provenance": _make_provenance(
                        authority_kind="human_rule",
                        source="human_rules.net_class_overrides",
                        detail=f"Explicit user net class override for {net_name}",
                    ),
                }
                continue

        # 1. Power / GND
        has_power_pin = any(str(p.get("pin_type") or "") in ("power_in", "power_out") for p in pins)
        if (
            net_name in power_sym_nets
            or net_name in ground_nets
            or net_name in rail_voltages
            or kh_cls in ("power", "ground")
            or has_power_pin
            or is_ground_name(leaf)
            or is_power_net_name(leaf)
        ):
            classes.add("power_gnd")
            if net_name in power_sym_nets or has_power_pin:
                basis_list.append("power_symbol_or_power_pin")
            else:
                basis_list.append("name_heuristic")

        # 2. Switching power
        if net_name in sw_reg_nets or (
            "power_gnd" not in classes
            and (_token_matches(tokens, _SW_TOKENS) or any(str(p.get("pin_name") or "").upper() in ("SW", "LX", "BST") for p in pins))
        ):
            classes.add("switching_power")
            basis_list.append("switching_regulator_topology" if net_name in sw_reg_nets else "pin_or_name_token")

        # 3. Differential pair
        if net_name in dp_nets:
            classes.add("differential_pair")
            basis_list.append("diff_pair_detector")

        # 4. Clock / High-speed digital
        if (
            net_name in crystal_nets
            or kh_cls in ("clock", "high_speed")
            or _token_matches(tokens, _CLK_TOKENS)
            or _token_matches(tokens, _HS_TOKENS)
            or net_name in dp_nets
        ):
            if "power_gnd" not in classes:
                classes.add("clock_high_speed")
                basis_list.append("clock_or_high_speed_detector" if (net_name in crystal_nets or kh_cls in ("clock", "high_speed")) else "name_token")

        # 5. Analog sensitive
        if (
            net_name in analog_nets
            or kh_cls == "analog"
            or _token_matches(tokens, _ANALOG_TOKENS)
        ):
            classes.add("analog_sensitive")
            basis_list.append("analog_topology" if net_name in analog_nets else "name_token")

        # 6. Reset / Debug
        if (
            net_name in reset_nets
            or kh_cls in ("debug",)
            or _token_matches(tokens, _RST_DBG_TOKENS)
        ):
            if "power_gnd" not in classes:
                classes.add("reset_debug")
                basis_list.append("reset_debug_detector" if net_name in reset_nets else "name_token")

        # 7. Communication bus
        if (
            net_name in bus_nets
            or (net_name in dp_nets)
            or ("power_gnd" not in classes and _token_matches(tokens, _COMM_TOKENS))
        ):
            classes.add("communication_bus")
            basis_list.append("bus_detector" if net_name in bus_nets else "name_token")

        # 8. Decoupling / Protection (nets directly carrying protection devices or decoupled power rails)
        if net_name in prot_nets or net_name in decap_rails:
            classes.add("decoupling_protection")
            basis_list.append("decoupling_or_protection_topology")

        ordered_classes = [c for c in _PRIMARY_CLASS_PRIORITY if c in classes]
        primary = ordered_classes[0] if ordered_classes else "general_signal"
        is_only_name = all(b in ("name_heuristic", "name_token") for b in basis_list) if basis_list else True
        net_classifications[net_name] = {
            "primary_class": primary,
            "classes": sorted(classes),
            "provenance": _make_provenance(
                authority_kind="name_heuristic" if is_only_name else "topology_detector",
                source="kicad_happy:analyze_schematic",
                detail=", ".join(sorted(set(basis_list))) if basis_list else "unclassified_signal_net",
                is_heuristic=is_only_name,
            ),
        }

    # Classify each real component
    comp_classifications: Dict[str, Dict[str, Any]] = {}
    for ref in sorted(comp_by_ref.keys()):
        comp = comp_by_ref[ref]
        ctype = str(comp.get("type") or "").lower()
        val = str(comp.get("value") or "")
        lib_id = str(comp.get("lib_id") or "")
        mpn = str(comp.get("mpn") or "")
        pin_nets = comp.get("pin_nets") or {}
        connected_nets = {str(n) for n in pin_nets.values() if n}
        # Fallback: scan nets_map if pin_nets absent
        if not connected_nets:
            for nname, nent in nets_map.items():
                if any(str(p.get("component") or "") == ref for p in (nent.get("pins") or [])):
                    connected_nets.add(nname)

        c_classes: Set[str] = set()
        basis_list: List[str] = []

        if ref in sw_reg_comps or "regulator_switching" in lib_id.lower():
            c_classes.add("switching_power")
            basis_list.append("switching_regulator_topology")
        if ref in decap_comps or ref in prot_comps:
            c_classes.add("decoupling_protection")
            basis_list.append("decoupling_or_protection_detector")
        if ctype in ("fuse", "varistor", "ferrite_bead") or ref.startswith(("F", "FB", "TVS", "ESD")) or any(
            k in lib_id.lower() for k in ("tvs", "esd", "fuse", "ferrite", "polyfuse")
        ):
            c_classes.add("decoupling_protection")
            basis_list.append("protection_component_type")
        if ctype == "capacitor" and len(connected_nets) == 2:
            c_net_types = [net_classifications.get(n, {}).get("primary_class") for n in connected_nets]
            if c_net_types.count("power_gnd") == 2:
                c_classes.add("decoupling_protection")
                basis_list.append("rail_to_gnd_capacitor_topology")
        if ref in crystal_comps or ctype in ("crystal", "oscillator") or ref.startswith("Y"):
            c_classes.add("clock_high_speed")
            basis_list.append("crystal_or_oscillator_topology")
        if ref in dp_comps:
            c_classes.add("differential_pair")
            basis_list.append("diff_pair_endpoint")
        if ref in analog_comps or any(k in lib_id.lower() for k in ("amplifier", "opamp", "adc", "dac", "reference_voltage")):
            c_classes.add("analog_sensitive")
            basis_list.append("analog_component_topology")
        if ref in reset_comps or any(k in lib_id.lower() for k in ("supervisor", "reset")):
            c_classes.add("reset_debug")
            basis_list.append("reset_supervisor_topology")
        if ref in bus_comps:
            c_classes.add("communication_bus")
            basis_list.append("bus_endpoint")

        # Propagate non-power net classes onto ICs/connectors
        for n in connected_nets:
            nc = net_classifications.get(n, {})
            for cls_tag in nc.get("classes") or []:
                if cls_tag == "power_gnd":
                    if "regulator" in lib_id.lower() or ctype in ("ic", "connector"):
                        c_classes.add("power_gnd")
                        basis_list.append("connected_power_rail")
                elif cls_tag in ("clock_high_speed", "differential_pair", "analog_sensitive", "reset_debug", "communication_bus"):
                    if ctype in ("ic", "connector"):
                        c_classes.add(cls_tag)
                        basis_list.append(f"connected_{cls_tag}_net")

        ordered_c = [c for c in _PRIMARY_CLASS_PRIORITY if c in c_classes]
        primary_c = ordered_c[0] if ordered_c else "general_component"
        comp_classifications[ref] = {
            "primary_class": primary_c,
            "classes": sorted(c_classes),
            "type": ctype,
            "value": val,
            "mpn": mpn or None,
            "provenance": _make_provenance(
                authority_kind="topology_detector",
                source="kicad_happy:analyze_schematic",
                detail=", ".join(sorted(set(basis_list))) if basis_list else "component_record",
                is_heuristic=not bool(basis_list),
            ),
        }

    # Build 8-bucket index
    by_class: Dict[str, Dict[str, List[str]]] = {
        cls_name: {
            "nets": sorted(n for n, info in net_classifications.items() if cls_name in info["classes"]),
            "components": sorted(r for r, info in comp_classifications.items() if cls_name in info["classes"]),
        }
        for cls_name in TAXONOMY_CLASSES
    }

    return {
        "taxonomy": [{"class": c, "description": TAXONOMY_DESCRIPTIONS[c]} for c in TAXONOMY_CLASSES],
        "nets": net_classifications,
        "components": comp_classifications,
        "by_class": by_class,
    }


# ---------------------------------------------------------------------------
# DRU condition matching helper (conservative, deterministic)
# ---------------------------------------------------------------------------


def _match_dru_condition_to_nets(
    condition: Optional[str],
    all_nets: Sequence[str],
    netclass_to_nets: Dict[str, Set[str]],
    diff_pair_nets: Set[str],
) -> List[str]:
    """Conservatively resolve a `.kicad_dru` rule condition to matching schematic nets."""
    if not condition:
        return []
    matched: Set[str] = set()
    # A.NetName == 'NET' or A.NetName == "NET"
    for m in re.finditer(r"NetName\s*==\s*['\"]([^'\"]+)['\"]", condition):
        target = m.group(1)
        for n in all_nets:
            if n == target or fnmatch.fnmatchcase(n, target):
                matched.add(n)
    # A.NetClass == 'CLASS'
    for m in re.finditer(r"NetClass\s*==\s*['\"]([^'\"]+)['\"]", condition):
        cls = m.group(1)
        matched.update(netclass_to_nets.get(cls, set()))
    # A.inDiffPair('USB*') or A.isCoupledDiffPair()
    for m in re.finditer(r"inDiffPair\(\s*['\"]([^'\"]+)['\"]\s*\)", condition):
        pat = m.group(1)
        for n in diff_pair_nets:
            if fnmatch.fnmatchcase(n, pat) or n.startswith(pat.rstrip("*")):
                matched.add(n)
    if "isCoupledDiffPair" in condition:
        matched.update(diff_pair_nets)
    return sorted(matched)


# ---------------------------------------------------------------------------
# Human-rule loader & precedence engine
# ---------------------------------------------------------------------------


def _load_human_rules(
    human_rules: Optional[Dict[str, Any] | str | pathlib.Path],
) -> Tuple[Dict[str, Any], Optional[str], Optional[str]]:
    """Return `(rules_dict, source_label, source_sha256)`."""
    if human_rules is None:
        return {}, None, None
    if isinstance(human_rules, (str, pathlib.Path)):
        p = pathlib.Path(human_rules).resolve()
        if not p.is_file():
            raise FileNotFoundError(f"Human rules JSON not found: {p}")
        data = json.loads(p.read_text(encoding="utf-8"))
        if not isinstance(data, dict):
            raise ValueError("Human rules file must contain a JSON object")
        return data, p.name, p9_adapter.sha256_file(p)
    if isinstance(human_rules, dict):
        sha = hashlib.sha256(
            json.dumps(human_rules, sort_keys=True, separators=(",", ":")).encode("utf-8")
        ).hexdigest()
        return dict(human_rules), "inline_human_rules", sha
    raise TypeError("human_rules must be a dict or path to JSON")


def _rule_override_matches(
    override_ctype: str,
    override_nets: Sequence[str],
    override_comps: Sequence[str],
    candidate: Dict[str, Any],
) -> bool:
    """True if a human rule overrides a derived rule of the same constraint_type & scope."""
    if candidate.get("constraint_type") != override_ctype:
        return False
    o_nets = set(override_nets)
    c_nets = set(candidate.get("nets") or [])
    o_comps = set(override_comps)
    c_comps = set(candidate.get("components") or [])

    # Exact or covering net scope match
    if o_nets and c_nets:
        if not (c_nets <= o_nets or o_nets == c_nets):
            return False
    elif bool(o_nets) != bool(c_nets):
        return False

    if o_comps and c_comps:
        if not (c_comps <= o_comps or o_comps == c_comps):
            return False
    elif o_comps and not c_comps:
        return False
    return True


# ---------------------------------------------------------------------------
# Epistemic invariant validator & sign-off gate evaluator
# ---------------------------------------------------------------------------


def validate_constraints_document(doc: Dict[str, Any]) -> None:
    """Fail-closed invariant check on compiled `constraints.json`.

    Raises `AssertionError` / `ValueError` if any epistemic invariant is violated:
      - `schema_version == 1`
      - Disjoint IDs across HARD / SOFT / UNKNOWN
      - 100% provenance tags on every constraint in every tier
      - 0 heuristic rules in HARD (only `HARD_AUTHORITY_KINDS` allowed)
      - SOFT rules have bounded weight in (0, 1] and `never_overrides_hard == True`
      - UNKNOWN rules carry non-empty `missing_authority` and valid `impact`
      - Gate is `BLOCKED` whenever any `SIGN_OFF_BLOCKING` UNKNOWN exists
    """
    if doc.get("schema_version") != SCHEMA_VERSION:
        raise ValueError(f"Expected schema_version={SCHEMA_VERSION}, got {doc.get('schema_version')!r}")

    tiers = doc.get("constraints")
    if not isinstance(tiers, dict) or set(tiers.keys()) != {"hard", "soft", "unknown"}:
        raise ValueError("constraints must have exact keys {'hard', 'soft', 'unknown'}")

    seen_ids: Set[str] = set()
    for list_key, expected_tier in (("hard", "HARD"), ("soft", "SOFT"), ("unknown", "UNKNOWN")):
        items = tiers[list_key]
        if not isinstance(items, list):
            raise ValueError(f"constraints.{list_key} must be a list")
        for idx, item in enumerate(items):
            if not isinstance(item, dict):
                raise ValueError(f"constraints.{list_key}[{idx}] must be a dict")
            cid = item.get("id")
            if not isinstance(cid, str) or not cid:
                raise ValueError(f"Missing constraint id at {list_key}[{idx}]")
            if cid in seen_ids:
                raise ValueError(f"Duplicate constraint id across tiers: {cid}")
            seen_ids.add(cid)

            if item.get("tier") != expected_tier:
                raise ValueError(f"Constraint {cid} tier mismatch: {item.get('tier')!r} != {expected_tier!r}")
            if not item.get("constraint_type"):
                raise ValueError(f"Constraint {cid} missing constraint_type")

            prov = item.get("provenance")
            if not isinstance(prov, dict):
                raise ValueError(f"Constraint {cid} missing provenance dict")
            for req_k in (
                "authority_kind",
                "input_authority",
                "applicability_scope",
                "is_authoritative",
                "is_heuristic",
                "source",
                "detail",
            ):
                if req_k not in prov or prov[req_k] is None or prov[req_k] == "":
                    raise ValueError(f"Constraint {cid} missing provenance.{req_k}")
            if "formula_source" not in prov:
                raise ValueError(f"Constraint {cid} missing provenance.formula_source")
            if not isinstance(prov.get("assumptions"), list):
                raise ValueError(f"Constraint {cid} missing provenance.assumptions list")

            if expected_tier == "HARD":
                if prov["authority_kind"] not in HARD_AUTHORITY_KINDS:
                    raise ValueError(
                        f"HARD constraint {cid} has non-authoritative provenance {prov['authority_kind']!r}"
                    )
                if prov["input_authority"] not in HARD_AUTHORITY_KINDS:
                    raise ValueError(
                        f"HARD constraint {cid} has non-authoritative input_authority {prov['input_authority']!r}"
                    )
                if prov["assumptions"]:
                    raise ValueError(
                        f"HARD constraint {cid} cannot rely on unverified assumptions: {prov['assumptions']}"
                    )
                if prov["is_authoritative"] is not True or prov["is_heuristic"] is not False:
                    raise ValueError(f"HARD constraint {cid} violated non-heuristic invariant: {prov}")
                if item.get("enforcement") != "DRC_MANDATORY_FAIL_ON_VIOLATION":
                    raise ValueError(f"HARD constraint {cid} missing DRC_MANDATORY_FAIL_ON_VIOLATION enforcement")

            elif expected_tier == "SOFT":
                w = item.get("weight")
                if not isinstance(w, (int, float)) or isinstance(w, bool) or not (0.0 < float(w) <= 1.0):
                    raise ValueError(f"SOFT constraint {cid} has invalid bounded weight: {w!r}")
                if item.get("never_overrides_hard") is not True:
                    raise ValueError(f"SOFT constraint {cid} must set never_overrides_hard=True")

            elif expected_tier == "UNKNOWN":
                ma = item.get("missing_authority")
                if not isinstance(ma, list) or not ma or not all(isinstance(x, str) and x for x in ma):
                    raise ValueError(f"UNKNOWN constraint {cid} must carry non-empty missing_authority list")
                imp = item.get("impact")
                if imp not in VALID_UNKNOWN_IMPACTS:
                    raise ValueError(f"UNKNOWN constraint {cid} has invalid impact: {imp!r}")

    blocking = [u for u in tiers["unknown"] if u["impact"] == "SIGN_OFF_BLOCKING"]
    gate = doc.get("gate") or {}
    if blocking:
        if gate.get("sign_off_status") != "BLOCKED":
            raise ValueError("Fail-closed invariant violated: SIGN_OFF_BLOCKING UNKNOWN present but gate != BLOCKED")
        if gate.get("feasibility_claims_allowed") is not False:
            raise ValueError("Fail-closed invariant violated: feasibility_claims_allowed must be False while BLOCKED")
    else:
        if gate.get("sign_off_status") != "READY":
            raise ValueError("Gate status mismatch when 0 SIGN_OFF_BLOCKING UNKNOWNs exist")


def evaluate_signoff_gate(
    constraints_doc: Dict[str, Any],
    *,
    claim_scope: str = "general",
) -> Dict[str, Any]:
    """Fail-closed sign-off gate over a compiled `constraints.json` document.

    `claim_scope`: `"general"` | `"high_speed"` | `"ethernet"` | `"layer_reduction"` | `"impedance"`.
    Any `SIGN_OFF_BLOCKING` UNKNOWN blocks ALL feasibility/sign-off claims (`status == "BLOCKED"`).
    """
    validate_constraints_document(constraints_doc)
    unknowns = constraints_doc["constraints"]["unknown"]
    blocking = [u for u in unknowns if u["impact"] == "SIGN_OFF_BLOCKING"]
    advisory = [u for u in unknowns if u["impact"] == "ADVISORY"]

    # High-speed / Ethernet / impedance / layer-reduction scopes also fail closed on
    # stackup, speed-grade, or impedance ADVISORY items if any were ever downgraded.
    scope_extra_blockers: List[Dict[str, Any]] = []
    if claim_scope in ("high_speed", "ethernet", "layer_reduction", "impedance"):
        for u in advisory:
            if u.get("constraint_type") in (
                "stackup_dielectric_authority",
                "high_speed_interface_grade",
                "impedance_control_authority",
            ):
                scope_extra_blockers.append(u)

    all_blockers = blocking + scope_extra_blockers
    blocked = len(all_blockers) > 0
    return {
        "claim_scope": claim_scope,
        "status": "BLOCKED" if blocked else "READY",
        "allowed": not blocked,
        "blocking_count": len(all_blockers),
        "advisory_count": len(advisory),
        "blocking_unknowns": [
            {
                "id": u["id"],
                "constraint_type": u["constraint_type"],
                "nets": u["nets"],
                "missing_authority": u["missing_authority"],
                "impact": u["impact"],
            }
            for u in all_blockers
        ],
    }


# ---------------------------------------------------------------------------
# Main Constraint Compiler
# ---------------------------------------------------------------------------


def compile_constraints(
    *,
    schematic_path: str | pathlib.Path,
    pcb_path: Optional[str | pathlib.Path] = None,
    pro_path: Optional[str | pathlib.Path] = None,
    dru_path: Optional[str | pathlib.Path] = None,
    datasheet_cache_dir: Optional[str | pathlib.Path] = None,
    human_rules: Optional[Dict[str, Any] | str | pathlib.Path] = None,
    mcu_tables: Optional[Dict[str, Any] | str | pathlib.Path] = None,
    kicad_happy_dir: str | pathlib.Path = DEFAULT_KICAD_HAPPY_DIR,
    wave3_ref_dir: str | pathlib.Path = DEFAULT_WAVE3_REF_DIR,
    timeout_s: float = 90.0,
) -> Dict[str, Any]:
    """Deterministically compile schematic + project/DRU + offline datasheet cache -> `constraints.json`."""
    sch_p = pathlib.Path(schematic_path).resolve()
    if not sch_p.is_file():
        raise FileNotFoundError(f"Schematic file not found: {sch_p}")
    pcb_p = pathlib.Path(pcb_path).resolve() if pcb_path is not None else None
    if pcb_p is not None and not pcb_p.is_file():
        raise FileNotFoundError(f"PCB file not found: {pcb_p}")

    kh_dir = pathlib.Path(kicad_happy_dir).resolve()
    upstream_pin = p9_adapter.verify_upstream_pin(kh_dir)
    kh = _load_p11_kh_modules(kh_dir)

    # 1. Run pinned read-only `analyze_schematic.py --only-deterministic`
    with tempfile.TemporaryDirectory(prefix="p11_sch_") as tmp:
        tmp_dir = pathlib.Path(tmp)
        sch_out = tmp_dir / "schematic.json"
        adir = tmp_dir / "analysis_cache"
        adir.mkdir(parents=True, exist_ok=True)
        cmd = [
            sys.executable,
            str(kh_dir / p9_adapter.ANALYZER_RELPATHS["schematic"]),
            str(sch_p),
            "--output",
            str(sch_out),
            "--analysis-dir",
            str(adir),
            "--only-deterministic",
        ]
        res = p9_adapter._run_cli_json(cmd, sch_out, timeout_s=timeout_s)
        sch_json = res.get("payload")
        if res.get("returncode") != 0 or not isinstance(sch_json, dict):
            raise RuntimeError(
                f"analyze_schematic.py failed (rc={res.get('returncode')}): "
                f"{res.get('parse_error') or ' | '.join(res.get('stderr_tail') or [])}"
            )

    sch_sha = p9_adapter.sha256_file(sch_p)

    # 2. Discover & load .kicad_pro and .kicad_dru
    resolved_pro: Optional[pathlib.Path] = None
    if pro_path is not None:
        resolved_pro = pathlib.Path(pro_path).resolve()
        if not resolved_pro.is_file():
            raise FileNotFoundError(f".kicad_pro file not found: {resolved_pro}")
    else:
        for cand in (sch_p, pcb_p):
            if cand is not None:
                found = kh["find_project_settings_file"](str(cand), ".kicad_pro", exact=False)
                if found:
                    resolved_pro = pathlib.Path(found).resolve()
                    break

    pro_dict: Dict[str, Any] = {}
    pro_sha: Optional[str] = None
    if resolved_pro is not None:
        try:
            loaded = kh["load_jsonc"](str(resolved_pro))
            if isinstance(loaded, dict):
                pro_dict = loaded
                pro_sha = p9_adapter.sha256_file(resolved_pro)
        except Exception:
            pro_dict = {}

    resolved_dru: Optional[pathlib.Path] = None
    if dru_path is not None:
        resolved_dru = pathlib.Path(dru_path).resolve()
        if not resolved_dru.is_file():
            raise FileNotFoundError(f".kicad_dru file not found: {resolved_dru}")
    else:
        for cand in (pcb_p, sch_p):
            if cand is not None:
                found = kh["find_project_settings_file"](str(cand), ".kicad_dru", exact=True)
                if found:
                    resolved_dru = pathlib.Path(found).resolve()
                    break

    dru_rules: List[Dict[str, Any]] = []
    dru_parse_error: Optional[str] = None
    dru_sha: Optional[str] = None
    if resolved_dru is not None:
        dru_sha = p9_adapter.sha256_file(resolved_dru)
        # load_kicad_dru_checked searches exact-stem adjacent to file_path; pass resolved_dru itself
        rlist, perr = kh["load_kicad_dru_checked"](str(resolved_dru))
        dru_rules = rlist or []
        dru_parse_error = perr

    # 3. Inspect explicit PCB stackup, offline datasheet cache, schematic directives, locked MCU tables, human rules
    stackup_info = _inspect_pcb_stackup(pcb_p, kh)

    resolved_cache_dir: Optional[pathlib.Path] = None
    if datasheet_cache_dir is not None:
        resolved_cache_dir = pathlib.Path(datasheet_cache_dir).resolve()
    else:
        auto_cache = sch_p.parent / "datasheets" / "extracted"
        if auto_cache.is_dir():
            resolved_cache_dir = auto_cache

    components = [
        c for c in (sch_json.get("components") or [])
        if isinstance(c, dict) and c.get("reference") and not str(c.get("reference")).startswith("#")
    ]
    verified_ds, untrusted_ds = _lookup_offline_datasheets(components, resolved_cache_dir, kh)
    directives = _extract_schematic_directives(sch_p, sch_sha, sch_json, kh)
    locked_mcus = load_locked_mcu_tables(
        wave3_ref_dir=pathlib.Path(wave3_ref_dir),
        extra_mcu_tables=mcu_tables,
    )
    human_dict, human_src, human_sha = _load_human_rules(human_rules)
    human_net_class_overrides: Dict[str, List[str]] = {
        str(k): [str(x) for x in (v if isinstance(v, list) else [v])]
        for k, v in (human_dict.get("net_class_overrides") or {}).items()
    }

    # 4. 8-class net & component taxonomy
    classification = _classify_nets_and_components(sch_json, kh, human_net_class_overrides)

    nets_map = sch_json.get("nets") or {}
    all_nets = sorted(nets_map.keys())
    da = sch_json.get("design_analysis") or {}
    diff_pairs = da.get("differential_pairs") or []
    cross_domains = da.get("cross_domain_signals") or []
    erc_warnings = da.get("erc_warnings") or []
    power_symbols = sch_json.get("power_symbols") or []
    power_sym_nets = {str(ps.get("net_name")) for ps in power_symbols if isinstance(ps, dict) and ps.get("net_name")}
    ground_nets = set((sch_json.get("ground_domains") or {}).get("ground_nets") or [])
    findings = sch_json.get("findings") or []

    # Authoritative stackup resolution (explicit PCB stackup OR human stackup override)
    human_stackup = human_dict.get("stackup") if isinstance(human_dict.get("stackup"), dict) else None
    effective_stackup_authoritative = False
    effective_copper_oz: Optional[float] = None
    effective_er: Optional[float] = None
    effective_dielectric_mm: Optional[float] = None

    if human_stackup is not None:
        er_h = human_stackup.get("epsilon_r")
        thk_h = human_stackup.get("dielectric_mm")
        cu_h = human_stackup.get("copper_oz")
        if isinstance(er_h, (int, float)) and isinstance(thk_h, (int, float)) and er_h > 1.0 and thk_h > 0.0:
            effective_stackup_authoritative = True
            effective_er = float(er_h)
            effective_dielectric_mm = float(thk_h)
            effective_copper_oz = float(cu_h) if isinstance(cu_h, (int, float)) and cu_h > 0.0 else None
    elif stackup_info["explicit"]:
        effective_stackup_authoritative = True
        effective_er = stackup_info["dielectric_er"]
        effective_dielectric_mm = stackup_info["dielectric_thickness_mm"]
        effective_copper_oz = stackup_info["outer_copper_oz"]

    # Gather directive-declared properties per net
    directive_currents: Dict[str, Tuple[float, Optional[float], Optional[float], Optional[str], Dict[str, Any]]] = {}
    directive_speeds: Dict[str, Tuple[str, Optional[float], Optional[str], Dict[str, Any]]] = {}
    directive_netclass_binds: Dict[str, Tuple[str, Dict[str, Any]]] = {}

    hard_constraints: List[Dict[str, Any]] = []
    soft_constraints: List[Dict[str, Any]] = []
    unknown_constraints: List[Dict[str, Any]] = []

    def _add_hard(
        constraint_type: str,
        nets: Iterable[str],
        components_in: Iterable[str],
        parameters: Dict[str, Any],
        provenance: Dict[str, Any],
        *,
        overrides: Optional[List[str]] = None,
    ) -> None:
        # Strict fail-closed guard against heuristic or assumption-backed leakage into HARD
        if (
            provenance.get("authority_kind") not in HARD_AUTHORITY_KINDS
            or provenance.get("input_authority") not in HARD_AUTHORITY_KINDS
            or provenance.get("is_authoritative") is not True
            or provenance.get("is_heuristic") is not False
            or bool(provenance.get("assumptions"))
        ):
            raise AssertionError(
                f"Refusing to emit non-authoritative/heuristic/assumed rule into HARD: {constraint_type} ({provenance})"
            )
        rec: Dict[str, Any] = {
            "tier": "HARD",
            "enforcement": "DRC_MANDATORY_FAIL_ON_VIOLATION",
            "constraint_type": constraint_type,
            "nets": _norm_nets(nets),
            "components": _norm_comps(components_in),
            "parameters": parameters,
            "provenance": provenance,
        }
        if overrides:
            rec["overrides"] = sorted(set(overrides))
        hard_constraints.append(rec)

    def _add_soft(
        constraint_type: str,
        nets: Iterable[str],
        components_in: Iterable[str],
        parameters: Dict[str, Any],
        weight: float,
        provenance: Dict[str, Any],
    ) -> None:
        bounded_w = round(max(0.01, min(1.0, float(weight))), 4)
        soft_constraints.append(
            {
                "tier": "SOFT",
                "never_overrides_hard": True,
                "weight": bounded_w,
                "constraint_type": constraint_type,
                "nets": _norm_nets(nets),
                "components": _norm_comps(components_in),
                "parameters": parameters,
                "provenance": provenance,
            }
        )

    def _add_unknown(
        constraint_type: str,
        nets: Iterable[str],
        components_in: Iterable[str],
        missing_authority: Sequence[str],
        impact: str,
        reason: str,
        provenance: Dict[str, Any],
        *,
        blocks_claims: Optional[Sequence[str]] = None,
    ) -> None:
        if impact not in VALID_UNKNOWN_IMPACTS:
            raise ValueError(f"Invalid UNKNOWN impact: {impact!r}")
        ma = sorted({str(x) for x in missing_authority if x})
        if not ma:
            raise ValueError("UNKNOWN constraint must specify non-empty missing_authority")
        default_blocks = (
            ["high_speed_signoff", "ethernet_signoff", "impedance_control", "layer_reduction_feasibility"]
            if impact == "SIGN_OFF_BLOCKING"
            else []
        )
        unknown_constraints.append(
            {
                "tier": "UNKNOWN",
                "constraint_type": constraint_type,
                "nets": _norm_nets(nets),
                "components": _norm_comps(components_in),
                "missing_authority": ma,
                "impact": impact,
                "reason": str(reason),
                "blocks_claims": sorted(set(blocks_claims if blocks_claims is not None else default_blocks)),
                "provenance": provenance,
            }
        )

    # ------------------------------------------------------------------
    # STAGE A: HARD Constraints from Authoritative Sources ONLY
    # ------------------------------------------------------------------

    # A.1 `.kicad_pro` board design rules & netclasses
    netclass_to_nets: Dict[str, Set[str]] = {}
    pro_min_track_width: Optional[float] = None
    if pro_dict and resolved_pro is not None:
        pro_name = resolved_pro.name
        design_rules = kh["extract_pro_design_rules"](pro_dict)
        raw_rules = (pro_dict.get("board") or {}).get("design_settings", {}).get("rules") or {}

        if isinstance(design_rules.get("min_track_width"), (int, float)):
            pro_min_track_width = float(design_rules["min_track_width"])
            _add_hard(
                "board_min_track_width",
                [],
                [],
                {"min_track_width_mm": round(pro_min_track_width, 4)},
                _make_provenance(
                    authority_kind="kicad_pro",
                    source=pro_name,
                    source_sha256=pro_sha,
                    detail="board.design_settings.rules.min_track_width",
                ),
            )
        if isinstance(design_rules.get("min_clearance"), (int, float)):
            _add_hard(
                "board_min_clearance",
                [],
                [],
                {"min_clearance_mm": round(float(design_rules["min_clearance"]), 4)},
                _make_provenance(
                    authority_kind="kicad_pro",
                    source=pro_name,
                    source_sha256=pro_sha,
                    detail="board.design_settings.rules.min_clearance",
                ),
            )
        if isinstance(design_rules.get("min_via_diameter"), (int, float)):
            params_via: Dict[str, Any] = {
                "min_via_diameter_mm": round(float(design_rules["min_via_diameter"]), 4),
            }
            if isinstance(design_rules.get("min_via_annular_width"), (int, float)):
                params_via["min_via_annular_width_mm"] = round(float(design_rules["min_via_annular_width"]), 4)
            if isinstance(design_rules.get("min_through_hole_diameter"), (int, float)):
                params_via["min_via_drill_mm"] = round(float(design_rules["min_through_hole_diameter"]), 4)
            _add_hard(
                "board_min_via_geometry",
                [],
                [],
                params_via,
                _make_provenance(
                    authority_kind="kicad_pro",
                    source=pro_name,
                    source_sha256=pro_sha,
                    detail="board.design_settings.rules.min_via_*",
                ),
            )
        if isinstance(design_rules.get("min_copper_edge_clearance"), (int, float)):
            _add_hard(
                "board_copper_edge_clearance",
                [],
                [],
                {"min_copper_edge_clearance_mm": round(float(design_rules["min_copper_edge_clearance"]), 4)},
                _make_provenance(
                    authority_kind="kicad_pro",
                    source=pro_name,
                    source_sha256=pro_sha,
                    detail="board.design_settings.rules.min_copper_edge_clearance",
                ),
            )
        if isinstance(raw_rules.get("min_resolved_spokes"), (int, float)):
            _add_hard(
                "board_thermal_spokes_min",
                [],
                [],
                {"min_resolved_spokes": int(raw_rules["min_resolved_spokes"])},
                _make_provenance(
                    authority_kind="kicad_pro",
                    source=pro_name,
                    source_sha256=pro_sha,
                    detail="board.design_settings.rules.min_resolved_spokes",
                ),
            )
        if isinstance(raw_rules.get("solder_mask_min_width"), (int, float)) and float(raw_rules["solder_mask_min_width"]) > 0.0:
            _add_hard(
                "board_solder_mask_min_web",
                [],
                [],
                {"solder_mask_min_width_mm": round(float(raw_rules["solder_mask_min_width"]), 4)},
                _make_provenance(
                    authority_kind="kicad_pro",
                    source=pro_name,
                    source_sha256=pro_sha,
                    detail="board.design_settings.rules.solder_mask_min_width",
                ),
            )

        # Extract `.kicad_pro` netclasses and map to schematic nets
        pro_classes = kh["extract_pro_net_classes"](pro_dict)
        pro_class_by_name = {str(c.get("name")): c for c in pro_classes if c.get("name")}
        assigned_nets_explicit: Set[str] = set()

        # First bind explicit schematic directive_label Netclass properties
        for d in directives:
            nc_prop = d["properties"].get("Netclass") or d["properties"].get("netclass")
            if nc_prop and d["nets"]:
                for n in d["nets"]:
                    directive_netclass_binds[n] = (nc_prop, d)

        for nc in sorted(pro_classes, key=lambda x: str(x.get("name", ""))):
            nc_name = str(nc.get("name") or "")
            if not nc_name or nc_name == "Default":
                continue
            matched_nets: Set[str] = set()
            for pat in nc.get("nets") or []:
                for n in all_nets:
                    if n == pat or fnmatch.fnmatchcase(n, pat):
                        matched_nets.add(n)
            for n, (bound_cls, _d) in directive_netclass_binds.items():
                if bound_cls == nc_name:
                    matched_nets.add(n)
            netclass_to_nets[nc_name] = matched_nets
            assigned_nets_explicit.update(matched_nets)
            if not matched_nets:
                continue

            prov_nc = _make_provenance(
                authority_kind="kicad_pro",
                source=pro_name,
                source_sha256=pro_sha,
                detail=f"net_settings.classes[{nc_name}]",
            )
            if isinstance(nc.get("track_width"), (int, float)):
                _add_hard(
                    "net_track_width_min",
                    matched_nets,
                    [],
                    {"min_width_mm": round(float(nc["track_width"]), 4), "netclass": nc_name},
                    prov_nc,
                )
            if isinstance(nc.get("clearance"), (int, float)):
                _add_hard(
                    "net_clearance_min",
                    matched_nets,
                    [],
                    {"min_clearance_mm": round(float(nc["clearance"]), 4), "netclass": nc_name},
                    prov_nc,
                )
            if isinstance(nc.get("via_diameter"), (int, float)) or isinstance(nc.get("via_drill"), (int, float)):
                vparams: Dict[str, Any] = {"netclass": nc_name}
                if isinstance(nc.get("via_diameter"), (int, float)):
                    vparams["via_diameter_mm"] = round(float(nc["via_diameter"]), 4)
                if isinstance(nc.get("via_drill"), (int, float)):
                    vparams["via_drill_mm"] = round(float(nc["via_drill"]), 4)
                _add_hard("net_via_geometry", matched_nets, [], vparams, prov_nc)
            if isinstance(nc.get("diff_pair_width"), (int, float)) and isinstance(nc.get("diff_pair_gap"), (int, float)):
                _add_hard(
                    "diff_pair_geometry",
                    matched_nets,
                    [],
                    {
                        "diff_pair_width_mm": round(float(nc["diff_pair_width"]), 4),
                        "diff_pair_gap_mm": round(float(nc["diff_pair_gap"]), 4),
                        "netclass": nc_name,
                    },
                    prov_nc,
                )

        # Default netclass applies to remaining nets
        default_nc = pro_class_by_name.get("Default")
        if default_nc is not None:
            default_nets = sorted(set(all_nets) - assigned_nets_explicit)
            netclass_to_nets["Default"] = set(default_nets)
            if default_nets:
                prov_def = _make_provenance(
                    authority_kind="kicad_pro",
                    source=pro_name,
                    source_sha256=pro_sha,
                    detail="net_settings.classes[Default]",
                )
                if isinstance(default_nc.get("track_width"), (int, float)):
                    _add_hard(
                        "net_track_width_min",
                        default_nets,
                        [],
                        {"min_width_mm": round(float(default_nc["track_width"]), 4), "netclass": "Default"},
                        prov_def,
                    )
                if isinstance(default_nc.get("clearance"), (int, float)):
                    _add_hard(
                        "net_clearance_min",
                        default_nets,
                        [],
                        {"min_clearance_mm": round(float(default_nc["clearance"]), 4), "netclass": "Default"},
                        prov_def,
                    )
                if isinstance(default_nc.get("via_diameter"), (int, float)) or isinstance(default_nc.get("via_drill"), (int, float)):
                    vparams = {"netclass": "Default"}
                    if isinstance(default_nc.get("via_diameter"), (int, float)):
                        vparams["via_diameter_mm"] = round(float(default_nc["via_diameter"]), 4)
                    if isinstance(default_nc.get("via_drill"), (int, float)):
                        vparams["via_drill_mm"] = round(float(default_nc["via_drill"]), 4)
                    _add_hard("net_via_geometry", default_nets, [], vparams, prov_def)

    # A.2 `.kicad_dru` custom DRC rules (fail-closed if syntax error!)
    diff_pair_net_set: Set[str] = set()
    for dp in diff_pairs:
        if isinstance(dp, dict):
            if dp.get("positive"):
                diff_pair_net_set.add(str(dp["positive"]))
            if dp.get("negative"):
                diff_pair_net_set.add(str(dp["negative"]))

    dru_skew_covered_nets: Set[str] = set()
    if resolved_dru is not None:
        if dru_parse_error is not None:
            _add_unknown(
                "dru_parse_error",
                [],
                [],
                ["valid_kicad_dru_syntax"],
                "SIGN_OFF_BLOCKING",
                f"Custom rules file {resolved_dru.name} has KiCad parse error ({dru_parse_error}); custom rules quarantined.",
                _make_provenance(
                    authority_kind="missing_authority",
                    source=resolved_dru.name,
                    source_sha256=dru_sha,
                    detail=f"kicad_dru parse error: {dru_parse_error}",
                    is_heuristic=False,
                ),
            )
        else:
            dru_type_map = {
                "track_width": "net_track_width_min",
                "clearance": "net_clearance_min",
                "diff_pair_gap": "diff_pair_geometry",
                "skew": "diff_pair_skew_max",
                "length": "net_length_bound",
                "via_diameter": "net_via_geometry",
                "min_resolved_spokes": "board_thermal_spokes_min",
                "disallow": "keepout_disallow",
            }
            for r in dru_rules:
                rname = str(r.get("name") or "unnamed_rule")
                cond = r.get("condition")
                layer = r.get("layer")
                matched_nets = _match_dru_condition_to_nets(cond, all_nets, netclass_to_nets, diff_pair_net_set)
                for c in r.get("constraints") or []:
                    raw_ctype = str(c.get("type") or "")
                    mapped_ctype = dru_type_map.get(raw_ctype, f"dru_{raw_ctype}")
                    params: Dict[str, Any] = {"dru_rule_name": rname, "dru_constraint_type": raw_ctype}
                    for bk in ("min", "max", "opt"):
                        if bk in c:
                            params[f"{bk}_mm" if isinstance(c[bk], (int, float)) else bk] = c[bk]
                    if layer:
                        params["layer"] = layer
                    if cond:
                        params["condition"] = cond
                    if raw_ctype == "skew":
                        dru_skew_covered_nets.update(matched_nets or diff_pair_net_set)
                    _add_hard(
                        mapped_ctype,
                        matched_nets,
                        [],
                        params,
                        _make_provenance(
                            authority_kind="kicad_dru",
                            source=resolved_dru.name,
                            source_sha256=dru_sha,
                            detail=f"rule '{rname}' ({raw_ctype})",
                        ),
                    )

    # A.3 KiCad schematic directives (`directive_label` / `CONSTRAINT:` / `RULE:`)
    directive_skew_covered_nets: Set[str] = set()
    for d in directives:
        props = d["properties"]
        dnets = d["nets"]
        prov_dir = _make_provenance(
            authority_kind="schematic_directive",
            source=d["source"],
            source_sha256=d["source_sha256"],
            detail=f"{d['kind']} {d['name']}",
        )
        # Numeric dimensional directives
        for key_alias, ctype, pkey in (
            ("TrackWidth", "net_track_width_min", "min_width_mm"),
            ("min_width_mm", "net_track_width_min", "min_width_mm"),
            ("Clearance", "net_clearance_min", "min_clearance_mm"),
            ("min_clearance_mm", "net_clearance_min", "min_clearance_mm"),
            ("MaxSkewPs", "diff_pair_skew_max", "max_skew_ps"),
            ("max_skew_ps", "diff_pair_skew_max", "max_skew_ps"),
            ("MaxSkewMm", "diff_pair_skew_max", "max_skew_mm"),
            ("max_skew_mm", "diff_pair_skew_max", "max_skew_mm"),
            ("ImpedanceOhm", "diff_pair_impedance", "target_ohm"),
            ("impedance_ohm", "diff_pair_impedance", "target_ohm"),
        ):
            if key_alias in props:
                try:
                    val_f = float(re.sub(r"[A-Za-z_]+$", "", props[key_alias]).strip())
                except ValueError:
                    continue
                _add_hard(ctype, dnets, [], {pkey: round(val_f, 4)}, prov_dir)
                if ctype == "diff_pair_skew_max":
                    directive_skew_covered_nets.update(dnets)

        if ("DiffPairWidth" in props or "diff_pair_width_mm" in props) and (
            "DiffPairGap" in props or "diff_pair_gap_mm" in props
        ):
            try:
                dw = float(re.sub(r"[A-Za-z_]+$", "", props.get("DiffPairWidth") or props["diff_pair_width_mm"]).strip())
                dg = float(re.sub(r"[A-Za-z_]+$", "", props.get("DiffPairGap") or props["diff_pair_gap_mm"]).strip())
                _add_hard(
                    "diff_pair_geometry",
                    dnets,
                    [],
                    {"diff_pair_width_mm": round(dw, 4), "diff_pair_gap_mm": round(dg, 4)},
                    prov_dir,
                )
            except ValueError:
                pass

        # Current directive -> IPC-2152 power trace width (only HARD if copper_oz, delta_t_c, and layer are explicit!)
        cur_raw = props.get("CurrentMaxA") or props.get("current_max_a")
        if cur_raw is not None:
            try:
                cur_a = float(re.sub(r"[A-Za-z_]+$", "", cur_raw).strip())
                cu_oz_raw = props.get("CopperOz") or props.get("copper_oz")
                cu_oz = float(cu_oz_raw) if cu_oz_raw is not None else None
                dt_raw = props.get("DeltaTC") or props.get("delta_t_c")
                dt_c = float(re.sub(r"[A-Za-z_]+$", "", dt_raw).strip()) if dt_raw is not None else None
                lyr_raw = props.get("Layer") or props.get("layer_type") or props.get("layer")
                lyr_norm = str(lyr_raw).strip().lower() if lyr_raw is not None else None
                if lyr_norm not in ("external", "internal", "outer", "inner"):
                    lyr_norm = None
                elif lyr_norm == "outer":
                    lyr_norm = "external"
                elif lyr_norm == "inner":
                    lyr_norm = "internal"
                for n in dnets:
                    directive_currents[n] = (cur_a, cu_oz, dt_c, lyr_norm, prov_dir)
            except ValueError:
                pass

        # Interface speed directive (speed name alone is NOT sufficient for HARD without explicit numeric skew & conditions)
        spd_raw = props.get("Speed") or props.get("speed")
        if spd_raw is not None:
            norm_spd = _normalize_speed_grade(spd_raw)
            if norm_spd is not None:
                cond_raw = props.get("ApplicableConditions") or props.get("applicable_conditions")
                for n in dnets:
                    directive_speeds[n] = (norm_spd, None, cond_raw, prov_dir)

    # A.4 Locked MCU Pin Table constraints (fixed/non-PPS pin locks + 5V tolerance table)
    matched_mcu_by_ref: Dict[str, Dict[str, Any]] = {}
    for comp in sorted(components, key=lambda c: str(c.get("reference") or "")):
        ref = str(comp.get("reference") or "")
        candidates = [
            str(comp.get("mpn") or "").upper(),
            str(comp.get("value") or "").upper(),
            str(comp.get("lib_id") or "").split(":")[-1].upper(),
        ]
        matched_table = None
        for cand in candidates:
            if cand and cand in locked_mcus:
                matched_table = locked_mcus[cand]
                break
        if matched_table is None:
            continue
        matched_mcu_by_ref[ref] = matched_table

        # Build pin_num -> connected net map for this component
        pin_to_net: Dict[str, str] = {}
        for nname, nent in nets_map.items():
            for p in nent.get("pins") or []:
                if str(p.get("component") or "") == ref:
                    pin_to_net[str(p.get("pin_number") or "")] = nname

        fixed_pins = [p for p in matched_table["pins"] if str(p.get("category") or "") != "PPS"]
        if fixed_pins:
            locked_entries = [
                {
                    "pin": str(p["pkg_pin"]),
                    "pin_name": str(p["name"]),
                    "category": str(p["category"]),
                    "net": pin_to_net.get(str(p["pkg_pin"])),
                }
                for p in fixed_pins
            ]
            locked_nets = sorted({e["net"] for e in locked_entries if e["net"]})
            _add_hard(
                "fixed_pin_lock",
                locked_nets,
                [ref],
                {
                    "part_number": matched_table["part_number"],
                    "non_pps_locked_pins": locked_entries,
                    "locked_pin_count": len(locked_entries),
                },
                _make_provenance(
                    authority_kind="locked_mcu_table",
                    source=matched_table["source"],
                    source_sha256=matched_table.get("source_sha256"),
                    detail=f"Locked non-PPS pins on {matched_table['part_number']} ({ref})",
                ),
            )

    # A.5 Offline Datasheet Cache: quarantine untrusted/stale/<75 entries, promote verified >=75 entries
    for urec in untrusted_ds:
        _add_unknown(
            "datasheet_cache_untrusted",
            [],
            [urec["component"]],
            ["verified_non_stale_datasheet_quality_ge_75"],
            "SIGN_OFF_BLOCKING",
            f"Cached datasheet for {urec['component']} ({urec['mpn']}) failed epistemic gate: {urec['reason']}.",
            _make_provenance(
                authority_kind="untrusted_datasheet_cache",
                source=urec["cache_file"],
                detail=f"Datasheet rejected ({urec['reason']})",
                is_heuristic=False,
            ),
        )

    # A.6 Cross-domain voltage-tolerance checks (HARD when backed by verified datasheet/locked MCU;
    #     UNKNOWN SIGN_OFF_BLOCKING when unverified!)
    rail_voltages_map = sch_json.get("rail_voltages") or {}
    for xd in cross_domains:
        if not isinstance(xd, dict) or not xd.get("needs_level_shifter"):
            continue
        net = str(xd.get("net") or "")
        ics = sorted(str(c) for c in (xd.get("ics") or []) if c)
        domains = sorted(str(d) for d in (xd.get("power_domains") or []) if d)
        if not net:
            continue

        # Determine highest driving voltage & check lower-voltage receiver pins against
        # verified datasheet cache or locked MCU table
        domain_volts = {
            d: float(rail_voltages_map[d])
            for d in domains
            if isinstance(rail_voltages_map.get(d), (int, float))
        }
        max_v = max(domain_volts.values()) if domain_volts else None
        min_v = min(domain_volts.values()) if domain_volts else None

        net_pins = (nets_map.get(net) or {}).get("pins") or []
        authoritative_checked = False
        for pin in net_pins:
            pref = str(pin.get("component") or "")
            pnum = str(pin.get("pin_number") or "")
            ptype = str(pin.get("pin_type") or "")
            if pref not in ics or ptype not in ("input", "bidirectional", "tri_state", "passive"):
                continue

            # Check verified datasheet cache first
            vds = verified_ds.get(pref)
            if vds is not None and pnum in vds["pins"]:
                ds_pin = vds["pins"][pnum]
                tol_5v = ds_pin.get("is_5v_tolerant")
                if tol_5v is False and (max_v is None or max_v >= 4.5):
                    authoritative_checked = True
                    _add_hard(
                        "voltage_domain_exclusion",
                        [net],
                        ics,
                        {
                            "prohibited_direct_connection": True,
                            "receiver": f"{pref}.{pnum}",
                            "receiver_pin_name": ds_pin.get("name"),
                            "five_v_tolerant": False,
                            "power_domains": domains,
                            "max_domain_v": max_v,
                            "min_domain_v": min_v,
                        },
                        _make_provenance(
                            authority_kind="verified_datasheet_cache",
                            source=f"{vds['mpn']} ({vds['cache_file']})",
                            source_sha256=vds["pdf_sha256"],
                            detail=(
                                f"Verified datasheet (quality={vds['quality']}, stale=False, "
                                f"page={ds_pin.get('evidence_page')}): {pref}.{pnum} is NOT 5V-tolerant"
                            ),
                        ),
                    )
                elif tol_5v is True:
                    authoritative_checked = True
                    _add_hard(
                        "voltage_domain_verified_tolerant",
                        [net],
                        ics,
                        {
                            "prohibited_direct_connection": False,
                            "receiver": f"{pref}.{pnum}",
                            "receiver_pin_name": ds_pin.get("name"),
                            "five_v_tolerant": True,
                            "power_domains": domains,
                        },
                        _make_provenance(
                            authority_kind="verified_datasheet_cache",
                            source=f"{vds['mpn']} ({vds['cache_file']})",
                            source_sha256=vds["pdf_sha256"],
                            detail=(
                                f"Verified datasheet (quality={vds['quality']}, stale=False, "
                                f"page={ds_pin.get('evidence_page')}): {pref}.{pnum} is 5V-tolerant"
                            ),
                        ),
                    )
                continue

            # Check locked MCU table
            mcu_tbl = matched_mcu_by_ref.get(pref)
            if mcu_tbl is not None:
                mpin = next((mp for mp in mcu_tbl["pins"] if str(mp["pkg_pin"]) == pnum), None)
                if mpin is not None:
                    authoritative_checked = True
                    if not mpin["five_v_tolerant"] and (max_v is None or max_v >= 4.5):
                        _add_hard(
                            "voltage_domain_exclusion",
                            [net],
                            ics,
                            {
                                "prohibited_direct_connection": True,
                                "receiver": f"{pref}.{pnum}",
                                "receiver_pin_name": mpin["name"],
                                "five_v_tolerant": False,
                                "power_domains": domains,
                                "max_domain_v": max_v,
                                "min_domain_v": min_v,
                            },
                            _make_provenance(
                                authority_kind="locked_mcu_table",
                                source=mcu_tbl["source"],
                                source_sha256=mcu_tbl.get("source_sha256"),
                                detail=f"{mcu_tbl['part_number']} pin {pnum} ({mpin['name']}) five_v_tolerant=False",
                            ),
                        )

        if not authoritative_checked:
            _add_unknown(
                "voltage_domain_tolerance",
                [net],
                ics,
                ["verified_datasheet_or_locked_mcu_pin_5v_tolerance"],
                "SIGN_OFF_BLOCKING",
                (
                    f"Cross-domain signal {net} spans {', '.join(domains)} across {', '.join(ics)} "
                    "without verified datasheet (quality>=75, non-stale) or locked MCU pin 5V-tolerance authority."
                ),
                _make_provenance(
                    authority_kind="missing_authority",
                    source="kicad_happy:cross_domain_signals",
                    detail=f"Unverified cross-domain signal {net} ({'/'.join(domains)})",
                    is_heuristic=True,
                ),
            )

    # A.7 Fuse / Verified-Regulator / Directive / Human-bounded IPC-2152 min power trace width
    #     G4 invariant: NEVER promote assumed 1oz / 10C / external IPC-2152 width to HARD!
    #     Only promote to HARD when current_a, copper_oz, delta_t_c, and layer are ALL explicitly authoritative;
    #     otherwise emit SOFT model_proxy with explicit assumptions (+ UNKNOWN for missing copper weight).
    human_rail_currents = human_dict.get("rail_currents_a") if isinstance(human_dict.get("rail_currents_a"), dict) else {}
    human_thermal_specs = human_dict.get("rail_thermal_specs") if isinstance(human_dict.get("rail_thermal_specs"), dict) else {}

    # Map regulator output rails & switching status from PR-DET findings
    reg_by_output_rail: Dict[str, List[Dict[str, Any]]] = {}
    switching_output_rails: Set[str] = set()
    for f in findings:
        if isinstance(f, dict) and f.get("detector") == "detect_power_regulators":
            out_r = str(f.get("output_rail") or "")
            if out_r:
                reg_by_output_rail.setdefault(out_r, []).append(f)
                topo = str(f.get("topology") or "").lower()
                if topo in ("switching", "buck", "boost", "buck_boost", "sepic", "flyback") or f.get("sw_net"):
                    switching_output_rails.add(out_r)

    # Map fuses on power rails (only when component is a fuse AND has verified datasheet)
    fuse_by_rail: Dict[str, List[Tuple[str, float]]] = {}
    for comp in components:
        ref = str(comp.get("reference") or "")
        ctype = str(comp.get("type") or "").lower()
        lib_id = str(comp.get("lib_id") or "").lower()
        if ctype == "fuse" or "fuse" in lib_id or re.match(r"^F\d+$", ref):
            amps = _parse_fuse_rating_amps(str(comp.get("value") or ""))
            if amps is not None:
                for nname, nent in nets_map.items():
                    if any(str(p.get("component") or "") == ref for p in (nent.get("pins") or [])):
                        if "power_gnd" in classification["nets"].get(nname, {}).get("classes", []):
                            fuse_by_rail.setdefault(nname, []).append((ref, amps))

    non_gnd_power_rails = sorted(
        n
        for n in classification["by_class"]["power_gnd"]["nets"]
        if n not in ground_nets and not kh["is_ground_name"](kh["net_leaf"](n))
    )

    for rail in non_gnd_power_rails:
        cur_a: Optional[float] = None
        cu_oz: Optional[float] = effective_copper_oz
        delta_t_c: Optional[float] = None
        layer_type: Optional[str] = None
        cur_prov: Optional[Dict[str, Any]] = None
        cur_comps: List[str] = []

        # Priority 1a: Explicit human rail_thermal_specs (can specify current_a, copper_oz, delta_t_c, layer)
        tspec = human_thermal_specs.get(rail) if isinstance(human_thermal_specs.get(rail), dict) else None
        if tspec is not None and isinstance(tspec.get("current_a"), (int, float)) and float(tspec["current_a"]) > 0.0:
            cur_a = float(tspec["current_a"])
            if isinstance(tspec.get("copper_oz"), (int, float)) and float(tspec["copper_oz"]) > 0.0:
                cu_oz = float(tspec["copper_oz"])
            if isinstance(tspec.get("delta_t_c"), (int, float)) and float(tspec["delta_t_c"]) > 0.0:
                delta_t_c = float(tspec["delta_t_c"])
            lyr_raw = str(tspec.get("layer") or tspec.get("layer_type") or "").strip().lower()
            if lyr_raw in ("external", "outer"):
                layer_type = "external"
            elif lyr_raw in ("internal", "inner"):
                layer_type = "internal"
            cur_prov = _make_provenance(
                authority_kind="human_rule",
                input_authority="human_rule",
                formula_source="IPC-2152/IPC-2221",
                applicability_scope=f"net:{rail}",
                source=f"{human_src}:rail_thermal_specs",
                source_sha256=human_sha,
                detail=f"Human-declared thermal spec {cur_a}A on rail {rail}",
            )
        # Priority 1b: Human rail_currents_a (current ONLY -> do NOT silently default copper_oz/delta_t_c/layer into HARD!)
        elif rail in human_rail_currents and isinstance(human_rail_currents[rail], (int, float)) and float(human_rail_currents[rail]) > 0.0:
            cur_a = float(human_rail_currents[rail])
            cur_prov = _make_provenance(
                authority_kind="human_rule",
                input_authority="human_rule",
                formula_source="IPC-2152/IPC-2221",
                applicability_scope=f"net:{rail}",
                source=f"{human_src}:rail_currents_a",
                source_sha256=human_sha,
                detail=f"Human-declared max current {cur_a}A on rail {rail}",
            )
        # Priority 2: Schematic directive CurrentMaxA (plus optional CopperOz, DeltaTC, Layer)
        elif rail in directive_currents:
            cur_a, dir_cu_oz, dir_dt, dir_lyr, cur_prov = directive_currents[rail]
            if dir_cu_oz is not None:
                cu_oz = dir_cu_oz
            if dir_dt is not None:
                delta_t_c = dir_dt
            if dir_lyr is not None:
                layer_type = dir_lyr
        # Priority 3: Verified regulator datasheet `iout_max`
        elif rail in reg_by_output_rail:
            for reg in reg_by_output_rail[rail]:
                rref = str(reg.get("ref") or "")
                vds = verified_ds.get(rref)
                if vds is not None and vds.get("iout_max_a") is not None:
                    cur_a = float(vds["iout_max_a"])
                    cur_comps = [rref]
                    cur_prov = _make_provenance(
                        authority_kind="verified_datasheet_cache",
                        input_authority="verified_datasheet_cache",
                        formula_source="IPC-2152/IPC-2221",
                        applicability_scope=f"net:{rail}",
                        source=f"{vds['mpn']} ({vds['cache_file']})",
                        source_sha256=vds["pdf_sha256"],
                        detail=(
                            f"Verified regulator datasheet (quality={vds['quality']}, stale=False, "
                            f"page={vds.get('iout_page')}): Iout_max={cur_a}A"
                        ),
                    )
                    break
        # Priority 4: Fuse bounded rail (when fuse has verified datasheet)
        if cur_a is None and rail in fuse_by_rail:
            for fref, f_amps in sorted(fuse_by_rail[rail]):
                vds = verified_ds.get(fref)
                if vds is not None:
                    cur_a = f_amps
                    cur_comps = [fref]
                    cur_prov = _make_provenance(
                        authority_kind="verified_datasheet_cache",
                        input_authority="verified_datasheet_cache",
                        formula_source="IPC-2152/IPC-2221",
                        applicability_scope=f"net:{rail}",
                        source=f"{vds['mpn']} ({vds['cache_file']})",
                        source_sha256=vds["pdf_sha256"],
                        detail=f"Fuse {fref} bounded at {cur_a}A (verified datasheet quality={vds['quality']})",
                    )
                    break

        if cur_a is not None and cur_prov is not None:
            assumptions_ipc: List[str] = []
            if cu_oz is None or cu_oz <= 0.0:
                assumptions_ipc.append("copper_oz=1.0_assumed_missing_stackup_or_rule")
            if delta_t_c is None or delta_t_c <= 0.0:
                assumptions_ipc.append("delta_t_c=10.0_assumed_unspecified")
            if layer_type is None:
                assumptions_ipc.append("layer=external_assumed_unspecified")

            if not assumptions_ipc:
                assert cu_oz is not None and delta_t_c is not None and layer_type is not None
                ipc_w = ipc2152_min_trace_width_mm(
                    cur_a,
                    copper_oz=cu_oz,
                    delta_t_c=delta_t_c,
                    internal_layer=(layer_type == "internal"),
                )
                if pro_min_track_width is not None:
                    ipc_w = max(ipc_w, pro_min_track_width)
                hard_ipc_prov = _make_provenance(
                    authority_kind=cur_prov["authority_kind"],
                    input_authority=cur_prov["input_authority"],
                    formula_source="IPC-2152/IPC-2221",
                    assumptions=[],
                    applicability_scope=f"net:{rail}:{layer_type}_{cu_oz}oz_dT{delta_t_c}C",
                    source=cur_prov["source"],
                    source_sha256=cur_prov.get("source_sha256"),
                    detail=cur_prov["detail"],
                )
                _add_hard(
                    "power_trace_width_ipc2152",
                    [rail],
                    cur_comps,
                    {
                        "min_width_mm": round(ipc_w, 4),
                        "current_max_a": round(cur_a, 4),
                        "copper_oz": round(cu_oz, 3),
                        "delta_t_c": round(delta_t_c, 3),
                        "layer_type": layer_type,
                    },
                    hard_ipc_prov,
                )
            else:
                # G4: Current is known, but copper weight / delta_T / layer were NOT all specified ->
                # emit SOFT model proxy (NEVER HARD!) with explicit assumptions.
                model_cu_oz = cu_oz if (cu_oz is not None and cu_oz > 0.0) else 1.0
                model_dt = delta_t_c if (delta_t_c is not None and delta_t_c > 0.0) else 10.0
                model_lyr = layer_type or "external"
                ipc_w = ipc2152_min_trace_width_mm(
                    cur_a,
                    copper_oz=model_cu_oz,
                    delta_t_c=model_dt,
                    internal_layer=(model_lyr == "internal"),
                )
                if pro_min_track_width is not None:
                    ipc_w = max(ipc_w, pro_min_track_width)
                _add_soft(
                    "power_trace_width_ipc2152_model",
                    [rail],
                    cur_comps,
                    {
                        "recommended_width_mm": round(ipc_w, 4),
                        "current_max_a": round(cur_a, 4),
                        "copper_oz_used": round(model_cu_oz, 3),
                        "delta_t_c_used": round(model_dt, 3),
                        "layer_used": model_lyr,
                        "is_model_proxy": True,
                    },
                    0.80,
                    _make_provenance(
                        authority_kind="model_proxy",
                        input_authority=cur_prov["authority_kind"],
                        formula_source="IPC-2152/IPC-2221",
                        assumptions=assumptions_ipc,
                        applicability_scope="model_proxy_only",
                        source=cur_prov["source"],
                        source_sha256=cur_prov.get("source_sha256"),
                        detail=f"IPC-2152 model proxy for {rail} ({cur_prov['detail']}); assumptions prevent HARD promotion",
                        is_heuristic=False,
                    ),
                )
                if cu_oz is None or cu_oz <= 0.0:
                    _add_unknown(
                        "power_trace_width_copper_weight",
                        [rail],
                        cur_comps,
                        ["explicit_pcb_stackup_copper_thickness_or_human_rule"],
                        "ADVISORY",
                        f"Current bound {cur_a}A is known for {rail}, but copper weight (oz) is missing from stackup/rules.",
                        _make_provenance(
                            authority_kind="missing_authority",
                            input_authority="missing_authority",
                            formula_source="IPC-2152/IPC-2221",
                            assumptions=[],
                            applicability_scope="unverified_quarantine",
                            source="ipc2152_power_width",
                            detail=f"Missing copper weight for IPC-2152 width on {rail}",
                            is_heuristic=False,
                        ),
                    )
        else:
            impact = "SIGN_OFF_BLOCKING" if rail in switching_output_rails else "ADVISORY"
            _add_unknown(
                "power_rail_current_budget",
                [rail],
                sorted({str(r.get("ref")) for r in reg_by_output_rail.get(rail, []) if r.get("ref")}),
                ["rail_load_current_or_verified_regulator_datasheet_or_fuse"],
                impact,
                f"No authoritative I_load / I_out_max bound for power rail {rail}; IPC-2152 minimum power trace width cannot be promoted to HARD.",
                _make_provenance(
                    authority_kind="missing_authority",
                    input_authority="missing_authority",
                    formula_source="IPC-2152/IPC-2221",
                    assumptions=[],
                    applicability_scope="unverified_quarantine",
                    source="ipc2152_power_width",
                    detail=f"Unknown load current on power rail {rail}",
                    is_heuristic=False,
                ),
            )

    # A.8 Differential pair speed-grade authority (USB / Ethernet / LVDS / HDMI)
    #     G4 invariant: NEVER promote speed-name-only skew tables to HARD without explicit
    #     numeric human/datasheet rule & applicable conditions!
    human_speeds = human_dict.get("interface_speeds") if isinstance(human_dict.get("interface_speeds"), dict) else {}
    for dp in diff_pairs:
        if not isinstance(dp, dict):
            continue
        pnet = str(dp.get("positive") or "")
        nnet = str(dp.get("negative") or "")
        if not pnet or not nnet:
            continue
        pair_nets = sorted([pnet, nnet])
        pair_key_slash = f"{pnet}/{nnet}"
        pair_key_sorted = f"{pair_nets[0]}/{pair_nets[1]}"
        proto = str(dp.get("type") or "differential").upper()
        shared_ics = sorted(str(c) for c in (dp.get("shared_ics") or []) if c)

        # Already explicitly bounded by DRU or schematic directive numeric skew rule?
        if set(pair_nets) <= (dru_skew_covered_nets | directive_skew_covered_nets):
            continue

        resolved_speed: Optional[str] = None
        explicit_max_skew_ps: Optional[float] = None
        explicit_conditions: Optional[str] = None
        speed_prov: Optional[Dict[str, Any]] = None

        # Priority 1: Human interface_speeds (string = speed-name-only -> SOFT model proxy;
        #             dict with explicit max_skew_ps + applicable_conditions -> HARD!)
        for hkey in (pair_key_slash, pair_key_sorted, pnet, nnet):
            if hkey in human_speeds:
                raw_val = human_speeds[hkey]
                if isinstance(raw_val, dict):
                    ns = _normalize_speed_grade(str(raw_val.get("speed_grade") or raw_val.get("speed") or ""))
                    if ns is not None:
                        resolved_speed = ns
                        if isinstance(raw_val.get("max_skew_ps"), (int, float)) and float(raw_val["max_skew_ps"]) > 0.0:
                            explicit_max_skew_ps = float(raw_val["max_skew_ps"])
                        cond_str = str(raw_val.get("applicable_conditions") or "").strip()
                        explicit_conditions = cond_str or None
                        speed_prov = _make_provenance(
                            authority_kind="human_rule",
                            input_authority="human_rule",
                            formula_source=None if explicit_max_skew_ps is not None else "internal_speed_grade_table",
                            applicability_scope=explicit_conditions or f"diff_pair:{pair_key_sorted}",
                            source=f"{human_src}:interface_speeds",
                            source_sha256=human_sha,
                            detail=f"Human-declared interface spec {ns} for {pair_key_slash}",
                        )
                        break
                else:
                    ns = _normalize_speed_grade(str(raw_val))
                    if ns is not None:
                        resolved_speed = ns
                        speed_prov = _make_provenance(
                            authority_kind="human_rule",
                            input_authority="human_rule",
                            formula_source="internal_speed_grade_table",
                            applicability_scope=f"diff_pair:{pair_key_sorted}",
                            source=f"{human_src}:interface_speeds",
                            source_sha256=human_sha,
                            detail=f"Human-declared speed grade name {ns} for {pair_key_slash}",
                        )
                        break

        # Priority 2: Schematic directive Speed=...
        if resolved_speed is None:
            for n in pair_nets:
                if n in directive_speeds:
                    resolved_speed, explicit_max_skew_ps, explicit_conditions, speed_prov = directive_speeds[n]
                    break

        if resolved_speed is not None and speed_prov is not None:
            spec = _SPEED_GRADE_SPECS[resolved_speed]
            if explicit_max_skew_ps is not None and explicit_conditions:
                # G4-B: Keep ONLY the explicitly specified numeric skew (e.g. 25 ps) in HARD!
                # NEVER promote internal-table impedance (e.g. 90 Ohm) or microstrip-approximated
                # distance (max_skew_mm) into human_rule/HARD. Attach per-value provenance!
                params_dp: Dict[str, Any] = {
                    "speed_grade": resolved_speed,
                    "standard": spec["standard"],
                    "max_skew_ps": round(explicit_max_skew_ps, 4),
                    "applicable_conditions": explicit_conditions,
                    "value_provenance": {
                        "max_skew_ps": {
                            "source": speed_prov["source"],
                            "authority": speed_prov["input_authority"],
                            "unit": "ps",
                            "assumptions": [],
                            "applicability": explicit_conditions,
                            "model_limits": None,
                            "tier": "HARD",
                        },
                    },
                }
                hard_dp_prov = _make_provenance(
                    authority_kind=speed_prov["authority_kind"],
                    input_authority=speed_prov["input_authority"],
                    formula_source=None,
                    assumptions=[],
                    applicability_scope=explicit_conditions,
                    source=speed_prov["source"],
                    source_sha256=speed_prov.get("source_sha256"),
                    detail=speed_prov["detail"],
                )
                _add_hard("diff_pair_skew_max", pair_nets, shared_ics, params_dp, hard_dp_prov)

                # Emit internal-table impedance (90/100 Ohm) and approximated distance separately as SOFT model_proxy
                derived_params: Dict[str, Any] = {
                    "speed_grade": resolved_speed,
                    "standard": spec["standard"],
                    "target_diff_impedance_ohm": spec["target_diff_z_ohm"],
                    "is_model_proxy": True,
                    "value_provenance": {
                        "target_diff_impedance_ohm": {
                            "source": "internal_speed_grade_table",
                            "authority": "model_proxy",
                            "unit": "ohm",
                            "assumptions": ["standard_nominal_differential_impedance"],
                            "applicability": explicit_conditions,
                            "model_limits": "nominal_table_lookup_not_field_solver",
                            "tier": "SOFT",
                        },
                    },
                }
                if effective_stackup_authoritative and effective_er is not None:
                    delay_ps_per_mm = math.sqrt((effective_er + 1.0) / 2.0) / 0.299792458
                    derived_params["max_skew_mm"] = round(explicit_max_skew_ps / delay_ps_per_mm, 4)
                    derived_params["epsilon_r"] = effective_er
                    derived_params["value_provenance"]["max_skew_mm"] = {
                        "source": "microstrip_delay_model",
                        "authority": "model_proxy",
                        "unit": "mm",
                        "assumptions": [f"homogeneous_microstrip_effective_er=(er+1)/2 with er={effective_er}"],
                        "applicability": explicit_conditions,
                        "model_limits": "1D_effective_permittivity_approximation_ignores_stripline_and_dispersion",
                        "tier": "SOFT",
                    }
                _add_soft(
                    "diff_pair_derived_model",
                    pair_nets,
                    shared_ics,
                    derived_params,
                    0.85,
                    _make_provenance(
                        authority_kind="model_proxy",
                        input_authority=speed_prov["authority_kind"],
                        formula_source="internal_speed_grade_table+microstrip_delay_model",
                        assumptions=["derived_from_internal_table_and_microstrip_approximation"],
                        applicability_scope="model_proxy_only",
                        source=speed_prov["source"],
                        source_sha256=speed_prov.get("source_sha256"),
                        detail=f"Derived model-proxy impedance/length for {pair_key_slash} ({resolved_speed}); separated from HARD max_skew_ps",
                        is_heuristic=False,
                    ),
                )
            else:
                # G4: Speed-grade name only (without explicit numeric rule & applicable conditions) ->
                # NEVER promote internal lookup table to HARD! Emit SOFT model_proxy + ADVISORY UNKNOWN.
                assumps = ["speed_name_only_table_lookup_without_explicit_numeric_skew_rule"]
                if not explicit_conditions:
                    assumps.append("applicable_conditions_unspecified")
                params_dp_model: Dict[str, Any] = {
                    "speed_grade": resolved_speed,
                    "standard": spec["standard"],
                    "table_max_skew_ps": spec["max_skew_ps"],
                    "table_target_diff_impedance_ohm": spec["target_diff_z_ohm"],
                    "is_model_proxy": True,
                }
                if effective_stackup_authoritative and effective_er is not None:
                    delay_ps_per_mm = math.sqrt((effective_er + 1.0) / 2.0) / 0.299792458
                    params_dp_model["table_max_skew_mm"] = round(spec["max_skew_ps"] / delay_ps_per_mm, 4)
                    params_dp_model["epsilon_r"] = effective_er
                _add_soft(
                    "diff_pair_skew_model",
                    pair_nets,
                    shared_ics,
                    params_dp_model,
                    0.85,
                    _make_provenance(
                        authority_kind="model_proxy",
                        input_authority=speed_prov["authority_kind"],
                        formula_source="internal_speed_grade_table",
                        assumptions=assumps,
                        applicability_scope="model_proxy_only",
                        source=speed_prov["source"],
                        source_sha256=speed_prov.get("source_sha256"),
                        detail=f"Speed-grade table model proxy for {pair_key_slash} ({resolved_speed}); explicit numeric rule + conditions required for HARD",
                        is_heuristic=False,
                    ),
                )
                _add_unknown(
                    "diff_pair_skew_rule_authority",
                    pair_nets,
                    shared_ics,
                    ["explicit_numeric_skew_rule_and_applicable_conditions"],
                    "ADVISORY",
                    (
                        f"Speed grade name {resolved_speed} was provided for {pair_nets[0]}/{pair_nets[1]}, "
                        "but no explicit numeric skew rule and applicable conditions were supplied; "
                        "table lookup kept as SOFT model proxy rather than HARD."
                    ),
                    _make_provenance(
                        authority_kind="missing_authority",
                        input_authority="missing_authority",
                        formula_source="internal_speed_grade_table",
                        assumptions=[],
                        applicability_scope="unverified_quarantine",
                        source=speed_prov["source"],
                        source_sha256=speed_prov.get("source_sha256"),
                        detail=f"Missing explicit numeric skew rule & conditions for {pair_key_slash} ({resolved_speed})",
                        is_heuristic=False,
                    ),
                )
        else:
            # Fail closed: never guess USB-FS vs USB-HS or Ethernet speed into HARD!
            _add_unknown(
                "high_speed_interface_grade",
                pair_nets,
                shared_ics,
                ["interface_speed_grade_authority", "verified_datasheet_or_directive_or_human_rule"],
                "SIGN_OFF_BLOCKING",
                (
                    f"Differential pair {pair_nets[0]}/{pair_nets[1]} ({proto}) has unresolved speed grade "
                    "(e.g. USB FS vs HS, or Ethernet 100M vs 1G); skew/impedance limits quarantined in UNKNOWN."
                ),
                _make_provenance(
                    authority_kind="missing_authority",
                    input_authority="missing_authority",
                    formula_source=None,
                    assumptions=[],
                    applicability_scope="unverified_quarantine",
                    source="kicad_happy:differential_pairs",
                    detail=f"Unresolved {proto} interface speed grade on {'/'.join(pair_nets)}",
                    is_heuristic=False,
                ),
                blocks_claims=["high_speed_signoff", "ethernet_signoff", "impedance_control", "layer_reduction_feasibility"],
            )

    # ------------------------------------------------------------------
    # STAGE B: SOFT Constraints (Topology-backed layout preferences; NEVER override HARD)
    # ------------------------------------------------------------------

    # B.1 Decoupling loop length preference (<= 3.0 mm for HF MLCC, <= 5.0 mm for bulk)
    seen_decap_pairs: Set[Tuple[str, str, str]] = set()
    for ic in sorted(sch_json.get("ic_pin_analysis") or [], key=lambda x: str(x.get("reference") or "")):
        if not isinstance(ic, dict):
            continue
        ic_ref = str(ic.get("reference") or "")
        if not ic_ref:
            continue
        for rail, caps in sorted((ic.get("decoupling_caps_by_rail") or {}).items()):
            for cap in sorted(caps or [], key=lambda c: str(c.get("ref") or "")):
                if not isinstance(cap, dict) or not cap.get("ref"):
                    continue
                cref = str(cap["ref"])
                key = (ic_ref, cref, str(rail))
                if key in seen_decap_pairs:
                    continue
                seen_decap_pairs.add(key)
                cval = str(cap.get("value") or "")
                is_hf = bool(re.search(r"(?:pF|nF|0\.1uF|100n)", cval, re.IGNORECASE))
                target_mm = 3.0 if is_hf else 5.0
                _add_soft(
                    "decoupling_loop_length",
                    [str(rail), "GND"] if "GND" in nets_map else [str(rail)],
                    [ic_ref, cref],
                    {
                        "ic": ic_ref,
                        "capacitor": cref,
                        "capacitor_value": cval,
                        "rail": str(rail),
                        "target_max_routed_mm": target_mm,
                    },
                    0.85 if is_hf else 0.65,
                    _make_provenance(
                        authority_kind="topology_detector",
                        source="kicad_happy:ic_pin_analysis.decoupling_caps_by_rail",
                        detail=f"Decoupling cap {cref} ({cval}) on {rail} serving {ic_ref}",
                        is_heuristic=False,
                    ),
                )

    # B.2 Switching regulator hot-loop perimeter minimization (`C_in` - `U_sw` - `SW` - `L`)
    for f in findings:
        if not isinstance(f, dict) or f.get("detector") != "detect_power_regulators":
            continue
        topo = str(f.get("topology") or "").lower()
        sw_net = str(f.get("sw_net") or "")
        if topo not in ("switching", "buck", "boost", "buck_boost", "sepic", "flyback") and not sw_net:
            continue
        reg_ref = str(f.get("ref") or "")
        ind_ref = str(f.get("inductor") or "")
        in_caps = [str(c["ref"]) for c in (f.get("input_capacitors") or []) if isinstance(c, dict) and c.get("ref")]
        loop_comps = [x for x in [reg_ref, ind_ref] + in_caps if x]
        loop_nets = [x for x in [sw_net, str(f.get("input_rail") or ""), "GND" if "GND" in nets_map else ""] if x]
        _add_soft(
            "buck_hot_loop_perimeter",
            loop_nets,
            loop_comps,
            {
                "regulator": reg_ref,
                "inductor": ind_ref or None,
                "input_capacitors": sorted(in_caps),
                "switch_net": sw_net or None,
                "input_rail": f.get("input_rail"),
                "output_rail": f.get("output_rail"),
                "target_max_perimeter_mm": 15.0,
            },
            0.95,
            _make_provenance(
                authority_kind="topology_detector",
                source="kicad_happy:detect_power_regulators",
                detail=f"Switching regulator {reg_ref} hot-loop ({', '.join(sorted(loop_comps))})",
                is_heuristic=False,
            ),
        )

    # B.3 Crystal `XI`/`XO` trace length minimization
    emitted_crystal_refs: Set[str] = set()
    for f in findings:
        if not isinstance(f, dict) or f.get("detector") != "detect_crystal_circuits":
            continue
        xref = str(f.get("reference") or (f.get("components") or [""])[0])
        if not xref or xref in emitted_crystal_refs:
            continue
        emitted_crystal_refs.add(xref)
        xnets = [str(n) for n in (f.get("nets") or []) if n]
        load_caps = [str(lc.get("ref")) for lc in (f.get("load_caps") or []) if isinstance(lc, dict) and lc.get("ref")]
        for lc in f.get("load_caps") or []:
            if isinstance(lc, dict) and lc.get("net"):
                xnets.append(str(lc["net"]))
        _add_soft(
            "crystal_trace_length",
            xnets,
            [xref] + load_caps,
            {
                "crystal": xref,
                "load_capacitors": sorted(load_caps),
                "frequency_hz": f.get("frequency"),
                "target_max_length_mm": 10.0,
            },
            0.90,
            _make_provenance(
                authority_kind="topology_detector",
                source="kicad_happy:detect_crystal_circuits",
                detail=f"Crystal circuit {xref} with load caps {sorted(load_caps)}",
                is_heuristic=False,
            ),
        )
    # Fallback topology detection for crystal symbols (`Y*` / `type == crystal`) not emitted by detector
    for comp in sorted(components, key=lambda c: str(c.get("reference") or "")):
        ref = str(comp.get("reference") or "")
        if ref in emitted_crystal_refs:
            continue
        ctype = str(comp.get("type") or "").lower()
        if ctype in ("crystal", "oscillator") or re.match(r"^Y\d+$", ref):
            xnets = sorted(
                n for n, nent in nets_map.items()
                if any(str(p.get("component") or "") == ref for p in (nent.get("pins") or []))
                and n not in ground_nets
            )
            if xnets:
                emitted_crystal_refs.add(ref)
                _add_soft(
                    "crystal_trace_length",
                    xnets,
                    [ref],
                    {"crystal": ref, "load_capacitors": [], "target_max_length_mm": 10.0},
                    0.90,
                    _make_provenance(
                        authority_kind="topology_detector",
                        source="schematic:crystal_component_topology",
                        detail=f"Crystal/oscillator component {ref} connected to {', '.join(xnets)}",
                        is_heuristic=False,
                    ),
                )

    # B.4 Clock / SPI / high-speed reference-plane continuity (`GP-001`) & layer-change penalty
    clk_hs_nets = sorted(
        set(classification["by_class"]["clock_high_speed"]["nets"])
        | set(classification["by_class"]["differential_pair"]["nets"])
    )
    for net in clk_hs_nets:
        is_dp = net in diff_pair_net_set
        _add_soft(
            "clock_return_path_continuity",
            [net],
            [],
            {
                "net": net,
                "prefer_unbroken_reference_plane": "GND",
                "avoid_plane_slot_crossing": True,
                "max_preferred_layer_transitions": 0 if is_dp else 1,
                "layer_change_penalty_weight": 0.85 if is_dp else 0.75,
            },
            0.85 if is_dp else 0.75,
            _make_provenance(
                authority_kind="topology_detector",
                source="p11:clock_high_speed_return_path",
                detail=f"Reference-plane continuity preference (GP-001) for {net}",
                is_heuristic=False,
            ),
        )

    # B.5 Analog guard separation preference when both analog and switching/clock nets exist
    analog_net_list = [
        n for n in classification["by_class"]["analog_sensitive"]["nets"]
        if n not in ground_nets and n not in power_sym_nets
    ]
    aggressor_nets = sorted(
        set(classification["by_class"]["switching_power"]["nets"])
        | set(classification["by_class"]["clock_high_speed"]["nets"])
    )
    if analog_net_list and aggressor_nets:
        _add_soft(
            "analog_aggressor_separation",
            analog_net_list,
            [],
            {
                "sensitive_nets": sorted(analog_net_list),
                "aggressor_nets": aggressor_nets,
                "preferred_min_separation_mm": 1.0,
            },
            0.70,
            _make_provenance(
                authority_kind="topology_detector",
                source="p11:analog_switching_coexistence",
                detail="Prefer physical separation between analog-sensitive nets and switching/clock aggressors",
                is_heuristic=False,
            ),
        )

    # ------------------------------------------------------------------
    # STAGE C: Additional Fail-Closed UNKNOWN Quarantines
    # ------------------------------------------------------------------

    # C.1 Missing or inferred PCB stackup (epsilon_r / dielectric thickness)
    if not effective_stackup_authoritative:
        impact_stk = "SIGN_OFF_BLOCKING"
        reason_stk = (
            "No .kicad_pcb with explicit (stackup ...) or human stackup authority provided; "
            "dielectric er/thickness and copper weight are unknown, blocking impedance/skew/4->2-layer feasibility claims."
            if pcb_p is None
            else (
                f"{pcb_p.name} lacks an explicit (stackup ...) definition; default FR4 values are NOT inferred "
                "into HARD or PASS."
            )
        )
        _add_unknown(
            "stackup_dielectric_authority",
            sorted(diff_pair_net_set | set(clk_hs_nets)),
            [],
            ["explicit_pcb_stackup_er_and_thickness"],
            impact_stk,
            reason_stk,
            _make_provenance(
                authority_kind="missing_authority",
                source=pcb_p.name if pcb_p is not None else "no_pcb_input",
                source_sha256=stackup_info.get("pcb_sha256"),
                detail="Explicit PCB stackup (epsilon_r, dielectric thickness, copper weight) missing",
                is_heuristic=False,
            ),
            blocks_claims=["high_speed_signoff", "ethernet_signoff", "impedance_control", "layer_reduction_feasibility"],
        )

    # C.2 Name-only power rail heuristic (no KiCad power: symbol, no power_out, no verified datasheet)
    for rail in non_gnd_power_rails:
        net_entry = nets_map.get(rail) or {}
        pins = net_entry.get("pins") or []
        has_power_sym = rail in power_sym_nets
        has_pwr_out = any(str(p.get("pin_type") or "") == "power_out" for p in pins)
        has_pwr_flag = bool(net_entry.get("has_pwr_flag"))
        has_verified_reg = any(str(r.get("ref") or "") in verified_ds for r in reg_by_output_rail.get(rail, []))
        if not has_power_sym and not has_pwr_out and not has_pwr_flag and not has_verified_reg:
            _add_unknown(
                "rail_voltage_authority",
                [rail],
                [],
                ["power_symbol_or_verified_regulator_datasheet"],
                "ADVISORY",
                f"Rail {rail} was recognized by name heuristic only (no power symbol, power_out, PWR_FLAG, or verified datasheet).",
                _make_provenance(
                    authority_kind="name_heuristic",
                    source="kicad_core.netnames:is_power_net_name",
                    detail=f"Name-only rail heuristic for {rail}",
                    is_heuristic=True,
                ),
            )

    # C.3 Undriven power_in rails (`RS-001` / `ERC power_pin_not_driven`)
    undriven_rails: Set[str] = set()
    for erc in erc_warnings:
        if isinstance(erc, dict) and erc.get("type") == "power_pin_not_driven" and erc.get("net"):
            undriven_rails.add(str(erc["net"]))
    for f in findings:
        if isinstance(f, dict) and f.get("rule_id") == "RS-001":
            for n in f.get("nets") or []:
                if n:
                    undriven_rails.add(str(n))
    for urail in sorted(undriven_rails):
        _add_unknown(
            "power_pin_drive_authority",
            [urail],
            [],
            ["power_out_driver_or_pwr_flag"],
            "SIGN_OFF_BLOCKING",
            f"Power rail {urail} feeds power_in pins with no power_out driver, regulator output, or PWR_FLAG (RS-001/ERC).",
            _make_provenance(
                authority_kind="missing_authority",
                source="kicad_happy:RS-001",
                detail=f"Undriven power_in rail {urail}",
                is_heuristic=False,
            ),
            blocks_claims=["power_tree_signoff", "high_speed_signoff", "layer_reduction_feasibility"],
        )

    # ------------------------------------------------------------------
    # STAGE D: Human-Rule Precedence (User rules override derived rules)
    # ------------------------------------------------------------------
    override_audit: List[Dict[str, Any]] = []

    if human_dict:
        human_author = str(human_dict.get("author") or "user")
        # D.1 Apply explicit human `rules`
        for idx, hrule in enumerate(human_dict.get("rules") or []):
            if not isinstance(hrule, dict):
                continue
            htier = str(hrule.get("tier") or "HARD").upper()
            if htier not in ("HARD", "SOFT"):
                raise ValueError(f"Human rule[{idx}] tier must be HARD or SOFT, got {htier!r}")
            hctype = str(hrule.get("constraint_type") or "").strip()
            if not hctype:
                raise ValueError(f"Human rule[{idx}] missing constraint_type")
            hnets = _norm_nets(hrule.get("nets") or [])
            hcomps = _norm_comps(hrule.get("components") or [])
            hparams = dict(hrule.get("parameters") or {})
            hreason = str(hrule.get("reason") or f"Human rule {hrule.get('id') or idx}")
            hrule_id = str(hrule.get("id") or f"HUMAN-{idx + 1}")

            hprov = _make_provenance(
                authority_kind="human_rule",
                source=f"{human_src}:{hrule_id}",
                source_sha256=human_sha,
                detail=f"{hreason} (author={human_author})",
            )

            if htier == "HARD":
                # Override matching derived HARD rules (exact/superset replaces whole rule;
                # strict subset narrows the derived rule so no conflicting active rule stays on hnets)
                overridden_details: List[str] = []
                kept_hard: List[Dict[str, Any]] = []
                hnets_set = set(hnets)
                for cand in hard_constraints:
                    cand_nets_set = set(cand.get("nets") or [])
                    if _rule_override_matches(hctype, hnets, hcomps, cand):
                        overridden_details.append(
                            f"{cand['constraint_type']}:{cand['provenance']['authority_kind']}:{cand['provenance']['source']}"
                        )
                    elif (
                        cand.get("constraint_type") == hctype
                        and hnets_set
                        and cand_nets_set
                        and (hnets_set < cand_nets_set)
                        and (not hcomps or set(cand.get("components") or []) <= set(hcomps))
                    ):
                        narrowed = dict(cand)
                        narrowed["nets"] = sorted(cand_nets_set - hnets_set)
                        kept_hard.append(narrowed)
                        overridden_details.append(
                            f"{cand['constraint_type']}:{cand['provenance']['authority_kind']}:{cand['provenance']['source']}[narrowed]"
                        )
                    else:
                        kept_hard.append(cand)
                hard_constraints[:] = kept_hard

                # Also resolve matching UNKNOWN quarantines if this human HARD rule supplies the missing authority
                resolved_unks: List[str] = []
                kept_unk: List[Dict[str, Any]] = []
                for unk in unknown_constraints:
                    if _rule_override_matches(hctype, hnets, hcomps, unk):
                        resolved_unks.append(f"{unk['constraint_type']}:{','.join(unk['nets'])}")
                    else:
                        kept_unk.append(unk)
                unknown_constraints[:] = kept_unk

                hparams_with_meta = dict(hparams)
                hparams_with_meta["human_rule_id"] = hrule_id
                _add_hard(
                    hctype,
                    hnets,
                    hcomps,
                    hparams_with_meta,
                    hprov,
                    overrides=overridden_details + resolved_unks,
                )
                override_audit.append(
                    {
                        "human_rule_id": hrule_id,
                        "tier": "HARD",
                        "constraint_type": hctype,
                        "nets": hnets,
                        "components": hcomps,
                        "overridden_derived_rules": sorted(set(overridden_details)),
                        "resolved_unknowns": sorted(set(resolved_unks)),
                    }
                )
            else:
                # SOFT human rule: overrides derived SOFT rules ONLY, NEVER overrides HARD
                overridden_soft: List[str] = []
                kept_soft: List[Dict[str, Any]] = []
                for cand in soft_constraints:
                    if _rule_override_matches(hctype, hnets, hcomps, cand):
                        overridden_soft.append(
                            f"{cand['constraint_type']}:{cand['provenance']['source']}"
                        )
                    else:
                        kept_soft.append(cand)
                soft_constraints[:] = kept_soft
                weight = float(hrule.get("weight", 0.9))
                _add_soft(hctype, hnets, hcomps, hparams, weight, hprov)
                override_audit.append(
                    {
                        "human_rule_id": hrule_id,
                        "tier": "SOFT",
                        "constraint_type": hctype,
                        "nets": hnets,
                        "components": hcomps,
                        "overridden_derived_rules": sorted(set(overridden_soft)),
                        "resolved_unknowns": [],
                    }
                )

        # D.2 Apply explicit `resolve_unknowns` entries
        for idx, rspec in enumerate(human_dict.get("resolve_unknowns") or []):
            if not isinstance(rspec, dict):
                continue
            rctype = str(rspec.get("constraint_type") or "").strip()
            rnets = _norm_nets(rspec.get("nets") or [])
            rcomps = _norm_comps(rspec.get("components") or [])
            resolution = str(rspec.get("resolution") or "").upper()
            rparams = dict(rspec.get("parameters") or {})
            rreason = str(rspec.get("reason") or f"Human resolution {idx + 1}")
            if not rctype or resolution not in ("HARD_ALLOW", "HARD_EXCLUDE", "WAIVE_ADVISORY"):
                raise ValueError(f"Invalid resolve_unknowns[{idx}]: {rspec}")

            matched_unks: List[Dict[str, Any]] = []
            remaining_unks: List[Dict[str, Any]] = []
            for unk in unknown_constraints:
                if _rule_override_matches(rctype, rnets, rcomps, unk):
                    if resolution == "WAIVE_ADVISORY" and unk["impact"] == "SIGN_OFF_BLOCKING":
                        # Fail-closed: cannot waive a SIGN_OFF_BLOCKING unknown as advisory!
                        remaining_unks.append(unk)
                        continue
                    matched_unks.append(unk)
                else:
                    remaining_unks.append(unk)

            unknown_constraints[:] = remaining_unks
            if matched_unks and resolution in ("HARD_ALLOW", "HARD_EXCLUDE"):
                rprov = _make_provenance(
                    authority_kind="human_rule",
                    source=f"{human_src}:resolve_unknowns[{idx}]",
                    source_sha256=human_sha,
                    detail=f"{rreason} (resolution={resolution}, author={human_author})",
                )
                target_ctype = (
                    "voltage_domain_exclusion"
                    if (rctype == "voltage_domain_tolerance" and resolution == "HARD_EXCLUDE")
                    else (
                        "voltage_domain_verified_tolerant"
                        if (rctype == "voltage_domain_tolerance" and resolution == "HARD_ALLOW")
                        else rctype
                    )
                )
                rparams["resolution"] = resolution
                _add_hard(
                    target_ctype,
                    rnets or sorted({n for u in matched_unks for n in u["nets"]}),
                    rcomps or sorted({c for u in matched_unks for c in u["components"]}),
                    rparams,
                    rprov,
                    overrides=[f"UNKNOWN:{u['constraint_type']}" for u in matched_unks],
                )
            if matched_unks:
                override_audit.append(
                    {
                        "human_rule_id": f"RESOLVE-{idx + 1}",
                        "tier": "HARD" if resolution != "WAIVE_ADVISORY" else "WAIVE",
                        "constraint_type": rctype,
                        "nets": rnets,
                        "components": rcomps,
                        "overridden_derived_rules": [],
                        "resolved_unknowns": sorted({f"{u['constraint_type']}:{','.join(u['nets'])}" for u in matched_unks}),
                    }
                )

    # ------------------------------------------------------------------
    # STAGE E: Canonical Deterministic Sort, Stable IDs, Gate & Digest
    # ------------------------------------------------------------------

    def _sort_key(item: Dict[str, Any]) -> Tuple[Any, ...]:
        prov = item.get("provenance") or {}
        return (
            str(item.get("constraint_type") or ""),
            tuple(item.get("nets") or ()),
            tuple(item.get("components") or ()),
            str(prov.get("authority_kind") or ""),
            str(prov.get("source") or ""),
            str(prov.get("detail") or ""),
            json.dumps(item.get("parameters") or item.get("missing_authority") or {}, sort_keys=True),
        )

    hard_constraints.sort(key=_sort_key)
    soft_constraints.sort(key=_sort_key)
    unknown_constraints.sort(key=_sort_key)
    override_audit.sort(key=lambda o: (o["human_rule_id"], o["constraint_type"], tuple(o["nets"])))

    for idx, item in enumerate(hard_constraints, start=1):
        item["id"] = f"HARD-{idx:04d}"
    for idx, item in enumerate(soft_constraints, start=1):
        item["id"] = f"SOFT-{idx:04d}"
    for idx, item in enumerate(unknown_constraints, start=1):
        item["id"] = f"UNK-{idx:04d}"

    blocking_unknowns = [u for u in unknown_constraints if u["impact"] == "SIGN_OFF_BLOCKING"]
    advisory_unknowns = [u for u in unknown_constraints if u["impact"] == "ADVISORY"]
    sign_off_blocked = len(blocking_unknowns) > 0

    gate = {
        "sign_off_status": "BLOCKED" if sign_off_blocked else "READY",
        "feasibility_claims_allowed": not sign_off_blocked,
        "sign_off_blocking_unknown_count": len(blocking_unknowns),
        "advisory_unknown_count": len(advisory_unknowns),
        "blocking_reasons": [
            {
                "id": u["id"],
                "constraint_type": u["constraint_type"],
                "nets": u["nets"],
                "missing_authority": u["missing_authority"],
            }
            for u in blocking_unknowns
        ],
    }

    all_items = hard_constraints + soft_constraints + unknown_constraints
    hard_heuristic_count = sum(1 for h in hard_constraints if h["provenance"]["is_heuristic"])
    provenance_tagged_count = sum(1 for x in all_items if isinstance(x.get("provenance"), dict) and x["provenance"].get("authority_kind"))

    summary = {
        "total_nets": len(all_nets),
        "total_components": len(components),
        "hard_count": len(hard_constraints),
        "soft_count": len(soft_constraints),
        "unknown_count": len(unknown_constraints),
        "sign_off_blocking_unknown_count": len(blocking_unknowns),
        "advisory_unknown_count": len(advisory_unknowns),
        "heuristic_rules_in_hard": hard_heuristic_count,
        "provenance_coverage_pct": round(100.0 * provenance_tagged_count / len(all_items), 2) if all_items else 100.0,
        "verified_datasheet_count": len(verified_ds),
        "untrusted_datasheet_count": len(untrusted_ds),
        "matched_locked_mcu_count": len(matched_mcu_by_ref),
        "human_override_count": len(override_audit),
        "class_net_counts": {c: len(classification["by_class"][c]["nets"]) for c in TAXONOMY_CLASSES},
        "class_component_counts": {c: len(classification["by_class"][c]["components"]) for c in TAXONOMY_CLASSES},
    }

    inputs_meta = {
        "schematic": sch_p.name,
        "schematic_sha256": sch_sha,
        "pcb": pcb_p.name if pcb_p is not None else None,
        "pcb_sha256": stackup_info.get("pcb_sha256"),
        "pro": resolved_pro.name if resolved_pro is not None else None,
        "pro_sha256": pro_sha,
        "dru": resolved_dru.name if resolved_dru is not None else None,
        "dru_sha256": dru_sha,
        "datasheet_cache_present": bool(resolved_cache_dir is not None and resolved_cache_dir.is_dir()),
        "human_rules_source": human_src,
        "human_rules_sha256": human_sha,
        "locked_mcu_parts_available": sorted(locked_mcus.keys()),
    }

    upstream_meta = {
        "repo": upstream_pin["repo"],
        "license": upstream_pin["license"],
        "version": upstream_pin["version"],
        "pinned_commit": upstream_pin["pinned_commit"],
        "commit_verified": upstream_pin["commit_verified"],
        "schematic_analyzer_sha256": upstream_pin["script_sha256s"][p9_adapter.ANALYZER_RELPATHS["schematic"]],
    }

    doc_without_digest: Dict[str, Any] = {
        "schema_version": SCHEMA_VERSION,
        "compiler_version": COMPILER_VERSION,
        "zero_llm": True,
        "datasheet_min_quality": DATASHEET_MIN_QUALITY,
        "upstream": upstream_meta,
        "inputs": inputs_meta,
        "stackup": {
            "authoritative": effective_stackup_authoritative,
            "source": (
                "human_rule"
                if human_stackup is not None and effective_stackup_authoritative
                else ("pcb_explicit_stackup" if stackup_info["explicit"] else "missing")
            ),
            "copper_layer_count": (
                int(human_stackup.get("layers", 0))
                if human_stackup is not None and effective_stackup_authoritative
                else stackup_info["copper_layer_count"]
            ),
            "dielectric_er": effective_er,
            "dielectric_thickness_mm": effective_dielectric_mm,
            "outer_copper_oz": effective_copper_oz,
        },
        "classification": classification,
        "constraints": {
            "hard": hard_constraints,
            "soft": soft_constraints,
            "unknown": unknown_constraints,
        },
        "override_audit": override_audit,
        "gate": gate,
        "summary": summary,
    }

    # Fail-closed self-validation before digesting & returning
    validate_constraints_document(doc_without_digest)

    canonical_bytes = json.dumps(doc_without_digest, sort_keys=True, separators=(",", ":")).encode("utf-8")
    digest = hashlib.sha256(canonical_bytes).hexdigest()

    doc: Dict[str, Any] = {"deterministic_sha256": digest, **doc_without_digest}
    return doc


def serialize_constraints_json(doc: Dict[str, Any], *, compact: bool = False) -> str:
    """Serialize `constraints.json` with deterministic key ordering for byte-identical output."""
    return json.dumps(doc, indent=None if compact else 2, sort_keys=True) + "\n"


def _atomic_write_text(path: pathlib.Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = path.with_suffix(path.suffix + ".tmp")
    tmp_path.write_text(text, encoding="utf-8")
    os.replace(tmp_path, path)


# ---------------------------------------------------------------------------
# CLI Entrypoint
# ---------------------------------------------------------------------------


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Phase 11 deterministic Schematic -> Electrical Constraint Compiler (HARD/SOFT/UNKNOWN)."
    )
    parser.add_argument("--schematic", required=True, help="Path to KiCad .kicad_sch file")
    parser.add_argument("--pcb", default=None, help="Optional path to .kicad_pcb (for explicit stackup check)")
    parser.add_argument("--pro", default=None, help="Optional path to .kicad_pro (auto-discovered if omitted)")
    parser.add_argument("--dru", default=None, help="Optional path to .kicad_dru (auto-discovered if omitted)")
    parser.add_argument(
        "--datasheet-cache",
        default=None,
        help="Optional offline datasheet extracted cache directory (defaults to <sch_dir>/datasheets/extracted)",
    )
    parser.add_argument(
        "--human-rules",
        default=None,
        help="Optional JSON file with human constraint overrides (highest precedence)",
    )
    parser.add_argument(
        "--mcu-table",
        default=None,
        help="Optional JSON file with additional locked MCU pin tables",
    )
    parser.add_argument(
        "--kicad-happy-dir",
        default=str(DEFAULT_KICAD_HAPPY_DIR),
        help="Path to read-only pinned kicad-happy-ref checkout",
    )
    parser.add_argument(
        "--wave3-ref-dir",
        default=str(DEFAULT_WAVE3_REF_DIR),
        help="Path to read-only pinned pcb-wave3-ref checkout",
    )
    parser.add_argument("--output", "-o", default=None, help="Write deterministic constraints.json to path")
    parser.add_argument("--compact", action="store_true", help="Write compact JSON")
    parser.add_argument(
        "--strict",
        action="store_true",
        help="Return rc=2 if any SIGN_OFF_BLOCKING UNKNOWN remains (fail-closed)",
    )
    args = parser.parse_args(argv)

    try:
        doc = compile_constraints(
            schematic_path=args.schematic,
            pcb_path=args.pcb,
            pro_path=args.pro,
            dru_path=args.dru,
            datasheet_cache_dir=args.datasheet_cache,
            human_rules=args.human_rules,
            mcu_tables=args.mcu_table,
            kicad_happy_dir=args.kicad_happy_dir,
            wave3_ref_dir=args.wave3_ref_dir,
        )
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    text = serialize_constraints_json(doc, compact=args.compact)
    if args.output:
        _atomic_write_text(pathlib.Path(args.output), text)
    else:
        sys.stdout.write(text)

    if args.strict and doc["gate"]["sign_off_status"] != "READY":
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
