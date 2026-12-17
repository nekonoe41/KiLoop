#!/usr/bin/env python3
"""Phase 9 intentional-defect & live-board validation suite for p9_kicad_happy_adapter.py.

Verifies:
  1. Pinned `../kicad-happy-ref` commit integrity, disposition matrix, zero-LLM
     determinism, and CLI JSON report generation.
  2. Live execution on `../pcb-phase7-ref/.../public_boards/` LIS3DH, DPad, and
     NAV orig PCBs (with explicit UNKNOWN tracking for missing schematic/DRC).
  3. 8 deterministic clean-vs-defect KiCad fixture pairs (D1-D8):
       - D1: open ratline (`unconnected_items` / `RT-001`)
       - D2: 0.12 mm trace-to-pad clearance breach vs 0.20 mm rule (`P9-CLR-001`)
       - D3: PTH GND pad with 3/4 thermal spokes blocked (`P9-THM-001` / `starved_thermal`)
       - D4: `tracks not_allowed` keepout + `F.Mask` `solder_mask_bridge` (`P9-KO-TRACK`, `P9-MASK-BRIDGE`)
       - D5: `SPI_SCK` crossing 3 mm GND zone slot (`GP-001`)
       - D6: `USB_DP`/`USB_DM` +8.5 mm diff-pair skew (`DP-001`, `CV-DP-001`)
       - D7: buck hot-loop + decoupling / PDN degradation (`SW-003`, `DC-001`/`DC-002`, `PD-001`/`PD-002`)
       - D8: missing stackup + undriven `power_in` UNKNOWN fail-closed + 5V->3.3V cross-domain (`P9-UNK-STACKUP`, `ERC-PWR-001`, `P9-UNK-POWER-IN`, `XD-001`)
  4. 0 false positives on every clean control for its targeted rule class (and 0
     hard defect errors across D1-D8 clean controls).
  5. Deterministic export of D1-D4 KiCad PCB + project fixtures under
     `runs/phase9_15/p9_defects/` for Colab KiCad 10 DRC cross-check.
"""
from __future__ import annotations

import json
import pathlib
import subprocess
import sys
import tempfile
import unittest
import uuid
from typing import Any, Dict, List, Optional, Sequence, Tuple

ENGINE_DIR = pathlib.Path(__file__).resolve().parent
LAB_ROOT = ENGINE_DIR.parent.parent
if str(ENGINE_DIR) not in sys.path:
    sys.path.insert(0, str(ENGINE_DIR))

import p9_kicad_happy_adapter as adapter  # noqa: E402

PHASE7_PUBLIC_BOARDS = (
    LAB_ROOT.parent
    / "pcb-phase7-ref"
    / "contrib"
    / "gemini"
    / "issue33"
    / "G75"
    / "p5_circuit_mechanics"
    / "public_boards"
).resolve()

P9_DEFECTS_DIR = LAB_ROOT / "runs" / "phase9_15" / "p9_defects"


# ---------------------------------------------------------------------------
# Deterministic KiCad 9/10 S-expr & .kicad_pro fixture builders
# ---------------------------------------------------------------------------


def _det_uuid(tag: str) -> str:
    return str(uuid.uuid5(uuid.NAMESPACE_DNS, f"peripheralcore-lab.p9.{tag}"))


def _build_kicad_pro(
    *,
    clearance_mm: float = 0.20,
    min_track_width_mm: float = 0.15,
    min_resolved_spokes: int = 2,
    solder_mask_min_width_mm: float = 0.10,
) -> str:
    pro = {
        "board": {
            "design_settings": {
                "defaults": {
                    "board_outline_line_width": 0.1,
                    "copper_line_width": 0.2,
                    "courtyard_line_width": 0.05,
                    "zones": {"min_clearance": clearance_mm},
                },
                "drc_exclusions": [],
                "meta": {"version": 2},
                "rule_severities": {
                    "clearance": "error",
                    "copper_edge_clearance": "error",
                    "courtyards_overlap": "error",
                    "disallow": "error",
                    "extra_footprint": "ignore",
                    "footprint": "ignore",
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
                    "min_clearance": clearance_mm,
                    "min_connection": 0.0,
                    "min_copper_edge_clearance": 0.3,
                    "min_hole_clearance": 0.25,
                    "min_hole_to_hole": 0.25,
                    "min_microvia_diameter": 0.2,
                    "min_microvia_drill": 0.1,
                    "min_resolved_spokes": min_resolved_spokes,
                    "min_silk_clearance": 0.0,
                    "min_text_height": 0.8,
                    "min_text_thickness": 0.08,
                    "min_through_hole_diameter": 0.3,
                    "min_track_width": min_track_width_mm,
                    "min_via_annular_width": 0.1,
                    "min_via_diameter": 0.5,
                    "solder_mask_clearance": 0.0,
                    "solder_mask_min_width": solder_mask_min_width_mm,
                    "solder_mask_to_copper_clearance": 0.05,
                    "use_height_for_length_calcs": True,
                },
            },
            "layer_presets": [],
        },
        "meta": {"filename": "fixture.kicad_pro", "version": 1},
        "net_settings": {
            "classes": [
                {
                    "bus_width": 12,
                    "clearance": clearance_mm,
                    "diff_pair_gap": 0.20,
                    "diff_pair_via_gap": 0.25,
                    "diff_pair_width": 0.20,
                    "line_style": 0,
                    "microvia_diameter": 0.30,
                    "microvia_drill": 0.15,
                    "name": "Default",
                    "priority": 2147483647,
                    "track_width": 0.25,
                    "via_diameter": 0.60,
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


def _fmt_pad(
    tag: str,
    num: str,
    ptype: str,
    shape: str,
    rx: float,
    ry: float,
    w: float,
    h: float,
    net_id: int,
    net_name: str,
    *,
    drill: Optional[float] = None,
    layers: Sequence[str] = ("F.Cu", "F.Paste", "F.Mask"),
    thermal_bridge_angle: Optional[float] = None,
    solder_mask_margin: Optional[float] = None,
) -> str:
    lstr = " ".join(f'"{l}"' for l in layers)
    extra = []
    if drill is not None:
        extra.append(f"\t\t\t(drill {drill:.4f})")
    if thermal_bridge_angle is not None:
        extra.append(f"\t\t\t(thermal_bridge_angle {thermal_bridge_angle:g})")
    if solder_mask_margin is not None:
        extra.append(f"\t\t\t(solder_mask_margin {solder_mask_margin:.4f})")
    extra_block = ("\n" + "\n".join(extra)) if extra else ""
    return (
        f'\t\t(pad "{num}" {ptype} {shape}\n'
        f"\t\t\t(at {rx:.4f} {ry:.4f})\n"
        f"\t\t\t(size {w:.4f} {h:.4f}){extra_block}\n"
        f"\t\t\t(layers {lstr})\n"
        f'\t\t\t(net {net_id} "{net_name}")\n'
        f'\t\t\t(uuid "{_det_uuid(tag)}")\n'
        f"\t\t)"
    )


def _fmt_footprint(
    tag: str,
    lib_fp: str,
    ref: str,
    val: str,
    x: float,
    y: float,
    pads: Sequence[str],
    *,
    crtyd_half: Tuple[float, float] = (1.5, 1.0),
    sch_uuid: Optional[str] = None,
) -> str:
    hx, hy = crtyd_half
    path_block = (
        f'\t\t(path "/{sch_uuid}")\n' if sch_uuid else ""
    )
    pads_block = "\n".join(pads)
    return (
        f'\t(footprint "{lib_fp}"\n'
        f'\t\t(layer "F.Cu")\n'
        f'\t\t(uuid "{_det_uuid(tag + ".fp")}")\n'
        f"\t\t(at {x:.4f} {y:.4f})\n"
        f"{path_block}"
        f'\t\t(property "Reference" "{ref}"\n'
        f"\t\t\t(at 0 {-hy - 0.8:.4f} 0)\n"
        f'\t\t\t(layer "F.SilkS")\n'
        f'\t\t\t(uuid "{_det_uuid(tag + ".ref")}")\n'
        f"\t\t\t(effects (font (size 0.8 0.8) (thickness 0.12)))\n"
        f"\t\t)\n"
        f'\t\t(property "Value" "{val}"\n'
        f"\t\t\t(at 0 {hy + 0.8:.4f} 0)\n"
        f'\t\t\t(layer "F.Fab")\n'
        f'\t\t\t(uuid "{_det_uuid(tag + ".val")}")\n'
        f"\t\t\t(effects (font (size 0.8 0.8) (thickness 0.12)))\n"
        f"\t\t)\n"
        f"\t\t(fp_rect\n"
        f"\t\t\t(start {-hx:.4f} {-hy:.4f})\n"
        f"\t\t\t(end {hx:.4f} {hy:.4f})\n"
        f"\t\t\t(stroke (width 0.05) (type solid))\n"
        f"\t\t\t(fill none)\n"
        f'\t\t\t(layer "F.CrtYd")\n'
        f'\t\t\t(uuid "{_det_uuid(tag + ".crtyd")}")\n'
        f"\t\t)\n"
        f"{pads_block}\n"
        f"\t)"
    )


def _fmt_segment(
    tag: str,
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    width: float,
    layer: str,
    net_id: int,
) -> str:
    return (
        f"\t(segment\n"
        f"\t\t(start {x1:.4f} {y1:.4f})\n"
        f"\t\t(end {x2:.4f} {y2:.4f})\n"
        f"\t\t(width {width:.4f})\n"
        f'\t\t(layer "{layer}")\n'
        f"\t\t(net {net_id})\n"
        f'\t\t(uuid "{_det_uuid(tag)}")\n'
        f"\t)"
    )


def _fmt_via(
    tag: str,
    x: float,
    y: float,
    size: float,
    drill: float,
    net_id: int,
) -> str:
    return (
        f"\t(via\n"
        f"\t\t(at {x:.4f} {y:.4f})\n"
        f"\t\t(size {size:.4f})\n"
        f"\t\t(drill {drill:.4f})\n"
        f'\t\t(layers "F.Cu" "B.Cu")\n'
        f"\t\t(net {net_id})\n"
        f'\t\t(uuid "{_det_uuid(tag)}")\n'
        f"\t)"
    )


def _fmt_zone_copper(
    tag: str,
    net_id: int,
    net_name: str,
    layer: str,
    outline_pts: Sequence[Tuple[float, float]],
    *,
    filled_polys: Optional[Sequence[Sequence[Tuple[float, float]]]] = None,
    clearance: float = 0.20,
    min_thickness: float = 0.20,
    thermal_gap: float = 0.25,
    thermal_bridge_width: float = 0.25,
) -> str:
    opts = " ".join(f"(xy {x:.4f} {y:.4f})" for x, y in outline_pts)
    fill_blocks = []
    for idx, fpoly in enumerate(filled_polys or []):
        fpts = " ".join(f"(xy {x:.4f} {y:.4f})" for x, y in fpoly)
        fill_blocks.append(
            f'\t\t(filled_polygon\n\t\t\t(layer "{layer}")\n\t\t\t(pts {fpts})\n\t\t)'
        )
    fb_str = ("\n" + "\n".join(fill_blocks)) if fill_blocks else ""
    return (
        f"\t(zone\n"
        f"\t\t(net {net_id})\n"
        f'\t\t(net_name "{net_name}")\n'
        f'\t\t(layer "{layer}")\n'
        f'\t\t(uuid "{_det_uuid(tag)}")\n'
        f"\t\t(hatch edge 0.5)\n"
        f"\t\t(connect_pads\n"
        f"\t\t\t(clearance {clearance:.4f})\n"
        f"\t\t)\n"
        f"\t\t(min_thickness {min_thickness:.4f})\n"
        f"\t\t(filled_areas_thickness no)\n"
        f"\t\t(fill yes\n"
        f"\t\t\t(thermal_gap {thermal_gap:.4f})\n"
        f"\t\t\t(thermal_bridge_width {thermal_bridge_width:.4f})\n"
        f"\t\t)\n"
        f"\t\t(polygon\n"
        f"\t\t\t(pts {opts})\n"
        f"\t\t){fb_str}\n"
        f"\t)"
    )


def _fmt_zone_keepout(
    tag: str,
    name: str,
    layer: str,
    outline_pts: Sequence[Tuple[float, float]],
    *,
    tracks: str = "not_allowed",
    vias: str = "not_allowed",
    copperpour: str = "not_allowed",
    pads: str = "allowed",
    footprints: str = "allowed",
) -> str:
    opts = " ".join(f"(xy {x:.4f} {y:.4f})" for x, y in outline_pts)
    return (
        f"\t(zone\n"
        f"\t\t(net 0)\n"
        f'\t\t(net_name "")\n'
        f'\t\t(layer "{layer}")\n'
        f'\t\t(name "{name}")\n'
        f'\t\t(uuid "{_det_uuid(tag)}")\n'
        f"\t\t(hatch edge 0.5)\n"
        f"\t\t(connect_pads (clearance 0))\n"
        f"\t\t(min_thickness 0.25)\n"
        f"\t\t(filled_areas_thickness no)\n"
        f"\t\t(keepout\n"
        f"\t\t\t(tracks {tracks})\n"
        f"\t\t\t(vias {vias})\n"
        f"\t\t\t(pads {pads})\n"
        f"\t\t\t(copperpour {copperpour})\n"
        f"\t\t\t(footprints {footprints})\n"
        f"\t\t)\n"
        f"\t\t(fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n"
        f"\t\t(polygon\n"
        f"\t\t\t(pts {opts})\n"
        f"\t\t)\n"
        f"\t)"
    )


def _build_kicad_pcb(
    *,
    tag: str,
    nets: Sequence[Tuple[int, str]],
    footprints: Sequence[str],
    segments: Sequence[str],
    vias: Sequence[str] = (),
    zones: Sequence[str] = (),
    graphics: Sequence[str] = (),
    board_rect: Tuple[float, float, float, float] = (100.0, 100.0, 140.0, 130.0),
    include_stackup: bool = True,
) -> str:
    x1, y1, x2, y2 = board_rect
    stackup_block = ""
    if include_stackup:
        stackup_block = (
            "\t\t(stackup\n"
            '\t\t\t(layer "F.SilkS" (type "Top Silk Screen"))\n'
            '\t\t\t(layer "F.Paste" (type "Top Solder Paste"))\n'
            '\t\t\t(layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))\n'
            '\t\t\t(layer "F.Cu" (type "copper") (thickness 0.035))\n'
            '\t\t\t(layer "dielectric 1" (type "core") (thickness 1.51) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))\n'
            '\t\t\t(layer "B.Cu" (type "copper") (thickness 0.035))\n'
            '\t\t\t(layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))\n'
            '\t\t\t(layer "B.Paste" (type "Bottom Solder Paste"))\n'
            '\t\t\t(layer "B.SilkS" (type "Bottom Silk Screen"))\n'
            '\t\t\t(copper_finish "HAL lead-free")\n'
            "\t\t\t(dielectric_constraints no)\n"
            "\t\t)\n"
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
        stackup_block.rstrip("\n") if stackup_block else "\t\t(pad_to_mask_clearance 0.05)",
        *(["\t\t(pad_to_mask_clearance 0.05)"] if stackup_block else []),
        "\t\t(allow_soldermask_bridges_in_footprints no)",
        "\t)",
        *net_lines,
        outline,
        *graphics,
        *footprints,
        *segments,
        *vias,
        *zones,
        ")",
    ]
    return "\n".join(s for s in sections if s != "") + "\n"


# ---------------------------------------------------------------------------
# Minimal deterministic KiCad 9/10 `.kicad_sch` builder (for D5-D8)
# ---------------------------------------------------------------------------


def _fmt_lib_symbol(
    lib_id: str,
    pins: Sequence[Tuple[str, str, str, float, float, float]],
    *,
    ref_prefix: str = "U",
    is_power: bool = False,
) -> str:
    """Build a minimal KiCad 9/10 lib_symbol entry.

    Each pin tuple is `(pin_num, pin_name, pin_type, x, y, angle)`.
    """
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
    pins_str = "\n".join(pin_lines)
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
        f"{pins_str}\n"
        f"\t\t\t)\n"
        f"\t\t)"
    )


def _fmt_sch_symbol(
    tag: str,
    lib_id: str,
    ref: str,
    val: str,
    footprint: str,
    x: float,
    y: float,
    pin_nums: Sequence[str],
    *,
    is_power: bool = False,
) -> Tuple[str, str]:
    suuid = _det_uuid(tag)
    pin_uuids = "\n".join(
        f'\t\t(pin "{pn}" (uuid "{_det_uuid(tag + ".p" + pn)}"))' for pn in pin_nums
    )
    txt = (
        f'\t(symbol\n'
        f'\t\t(lib_id "{lib_id}")\n'
        f"\t\t(at {x:.2f} {y:.2f} 0)\n"
        f"\t\t(unit 1)\n"
        f"\t\t(in_bom {'no' if is_power else 'yes'})\n"
        f"\t\t(on_board {'no' if is_power else 'yes'})\n"
        f'\t\t(uuid "{suuid}")\n'
        f'\t\t(property "Reference" "{ref}" (at {x:.2f} {y - 2.54:.2f} 0) (effects (font (size 1.27 1.27))))\n'
        f'\t\t(property "Value" "{val}" (at {x:.2f} {y + 2.54:.2f} 0) (effects (font (size 1.27 1.27))))\n'
        f'\t\t(property "Footprint" "{footprint}" (at {x:.2f} {y:.2f} 0) (effects (font (size 1.27 1.27)) (hide yes)))\n'
        f'\t\t(property "Datasheet" "~" (at {x:.2f} {y:.2f} 0) (effects (font (size 1.27 1.27)) (hide yes)))\n'
        f"{pin_uuids}\n"
        f"\t)"
    )
    return txt, suuid


def _fmt_wire(tag: str, x1: float, y1: float, x2: float, y2: float) -> str:
    return (
        f"\t(wire (pts (xy {x1:.2f} {y1:.2f}) (xy {x2:.2f} {y2:.2f}))\n"
        f"\t\t(stroke (width 0) (type default))\n"
        f'\t\t(uuid "{_det_uuid(tag)}")\n'
        f"\t)"
    )


def _fmt_label(tag: str, text: str, x: float, y: float) -> str:
    return (
        f'\t(label "{text}" (at {x:.2f} {y:.2f} 0)\n'
        f"\t\t(effects (font (size 1.27 1.27)))\n"
        f'\t\t(uuid "{_det_uuid(tag)}")\n'
        f"\t)"
    )


def _build_kicad_sch(
    tag: str,
    lib_symbols: Sequence[str],
    symbols: Sequence[str],
    wires: Sequence[str],
    labels: Sequence[str],
) -> str:
    return (
        "(kicad_sch\n"
        "\t(version 20250114)\n"
        '\t(generator "eeschema")\n'
        '\t(generator_version "9.0")\n'
        f'\t(uuid "{_det_uuid(tag + ".sch")}")\n'
        '\t(paper "A4")\n'
        "\t(lib_symbols\n"
        + "\n".join(lib_symbols)
        + "\n\t)\n"
        + "\n".join(symbols)
        + "\n"
        + "\n".join(wires)
        + "\n"
        + "\n".join(labels)
        + "\n)\n"
    )


# ---------------------------------------------------------------------------
# D1-D8 Fixture Generators (Clean vs Single-Defect Pairs)
# ---------------------------------------------------------------------------


def make_d1_open_ratline(defect: bool) -> Dict[str, str]:
    """D1: Open ratline on SIG_A (`unconnected_items` / `RT-001`)."""
    tag = f"d1.{'def' if defect else 'cln'}"
    nets = [(1, "GND"), (2, "SIG_A")]
    r1 = _fmt_footprint(
        tag + ".r1",
        "Resistor_SMD:R_0805_2012Metric",
        "R1",
        "10k",
        112.0,
        115.0,
        [
            _fmt_pad(tag + ".r1.1", "1", "smd", "rect", -1.0, 0.0, 1.0, 1.2, 2, "SIG_A"),
            _fmt_pad(tag + ".r1.2", "2", "smd", "rect", 1.0, 0.0, 1.0, 1.2, 1, "GND"),
        ],
        crtyd_half=(1.8, 1.0),
    )
    r2 = _fmt_footprint(
        tag + ".r2",
        "Resistor_SMD:R_0805_2012Metric",
        "R2",
        "10k",
        128.0,
        115.0,
        [
            _fmt_pad(tag + ".r2.1", "1", "smd", "rect", -1.0, 0.0, 1.0, 1.2, 2, "SIG_A"),
            _fmt_pad(tag + ".r2.2", "2", "smd", "rect", 1.0, 0.0, 1.0, 1.2, 1, "GND"),
        ],
        crtyd_half=(1.8, 1.0),
    )
    segs = [
        # GND always cleanly routed along y=118
        _fmt_segment(tag + ".g1", 113.0, 115.0, 113.0, 118.0, 0.25, "F.Cu", 1),
        _fmt_segment(tag + ".g2", 113.0, 118.0, 129.0, 118.0, 0.25, "F.Cu", 1),
        _fmt_segment(tag + ".g3", 129.0, 118.0, 129.0, 115.0, 0.25, "F.Cu", 1),
    ]
    if not defect:
        segs.extend([
            _fmt_segment(tag + ".s1", 111.0, 115.0, 111.0, 112.0, 0.25, "F.Cu", 2),
            _fmt_segment(tag + ".s2", 111.0, 112.0, 127.0, 112.0, 0.25, "F.Cu", 2),
            _fmt_segment(tag + ".s3", 127.0, 112.0, 127.0, 115.0, 0.25, "F.Cu", 2),
        ])
    return {
        "pcb": _build_kicad_pcb(tag=tag, nets=nets, footprints=[r1, r2], segments=segs),
        "pro": _build_kicad_pro(clearance_mm=0.20),
    }


def make_d2_clearance_breach(defect: bool) -> Dict[str, str]:
    """D2: 0.12 mm trace-to-pad clearance breach vs 0.20 mm rule."""
    tag = f"d2.{'def' if defect else 'cln'}"
    nets = [(1, "SIG_A"), (2, "SIG_B")]
    # R1/R2 carry SIG_A; R3/R4 carry SIG_B. R3.1 sits at (120, 112.0) size 1.0x1.0 -> bottom edge y=112.50
    r1 = _fmt_footprint(
        tag + ".r1",
        "Resistor_SMD:R_0805_2012Metric",
        "R1",
        "1k",
        110.0,
        116.0,
        [_fmt_pad(tag + ".r1.1", "1", "smd", "rect", 0.0, 0.0, 1.0, 1.0, 1, "SIG_A")],
        crtyd_half=(0.8, 0.8),
    )
    r2 = _fmt_footprint(
        tag + ".r2",
        "Resistor_SMD:R_0805_2012Metric",
        "R2",
        "1k",
        130.0,
        116.0,
        [_fmt_pad(tag + ".r2.1", "1", "smd", "rect", 0.0, 0.0, 1.0, 1.0, 1, "SIG_A")],
        crtyd_half=(0.8, 0.8),
    )
    r3 = _fmt_footprint(
        tag + ".r3",
        "Resistor_SMD:R_0805_2012Metric",
        "R3",
        "1k",
        120.0,
        112.0,
        [_fmt_pad(tag + ".r3.1", "1", "smd", "rect", 0.0, 0.0, 1.0, 1.0, 2, "SIG_B")],
        crtyd_half=(0.8, 0.8),
    )
    r4 = _fmt_footprint(
        tag + ".r4",
        "Resistor_SMD:R_0805_2012Metric",
        "R4",
        "1k",
        130.0,
        112.0,
        [_fmt_pad(tag + ".r4.1", "1", "smd", "rect", 0.0, 0.0, 1.0, 1.0, 2, "SIG_B")],
        crtyd_half=(0.8, 0.8),
    )
    segs = [_fmt_segment(tag + ".b1", 120.0, 112.0, 130.0, 112.0, 0.24, "F.Cu", 2)]
    if not defect:
        # Straight along y=116.0 -> gap to R3.1 bottom (112.50) is 116.0 - 0.12 - 112.50 = 3.38 mm
        segs.append(_fmt_segment(tag + ".a1", 110.0, 116.0, 130.0, 116.0, 0.24, "F.Cu", 1))
    else:
        # Jog up to y=112.74 under R3.1 (bottom edge 112.50, track half-width 0.12 -> gap = 0.12 mm < 0.20 mm)
        segs.extend([
            _fmt_segment(tag + ".a1", 110.0, 116.0, 117.0, 116.0, 0.24, "F.Cu", 1),
            _fmt_segment(tag + ".a2", 117.0, 116.0, 117.0, 112.74, 0.24, "F.Cu", 1),
            _fmt_segment(tag + ".a3", 117.0, 112.74, 123.0, 112.74, 0.24, "F.Cu", 1),
            _fmt_segment(tag + ".a4", 123.0, 112.74, 123.0, 116.0, 0.24, "F.Cu", 1),
            _fmt_segment(tag + ".a5", 123.0, 116.0, 130.0, 116.0, 0.24, "F.Cu", 1),
        ])
    return {
        "pcb": _build_kicad_pcb(tag=tag, nets=nets, footprints=[r1, r2, r3, r4], segments=segs),
        "pro": _build_kicad_pro(clearance_mm=0.20),
    }


def make_d3_starved_thermal(defect: bool) -> Dict[str, str]:
    """D3: PTH GND pad J1.1 with 3/4 thermal spokes blocked (`starved_thermal`).

    Pad clearance stays > 0.20 mm (0.275 mm) so ONLY `starved_thermal` is triggered.
    """
    tag = f"d3.{'def' if defect else 'cln'}"
    nets = [(1, "GND"), (2, "SIG_A"), (3, "SIG_B"), (4, "SIG_C")]
    # J1.1: PTH circle at (120, 115), diameter 1.8 mm (r=0.90), drill 1.0 mm, spokes at 0/90/180/270 deg
    j1 = _fmt_footprint(
        tag + ".j1",
        "Connector_PinHeader_2.54mm:PinHeader_1x01_P2.54mm_Vertical",
        "J1",
        "GND_TH",
        120.0,
        115.0,
        [
            _fmt_pad(
                tag + ".j1.1",
                "1",
                "thru_hole",
                "circle",
                0.0,
                0.0,
                1.8,
                1.8,
                1,
                "GND",
                drill=1.0,
                layers=("*.Cu", "*.Mask"),
                thermal_bridge_angle=0.0,
            )
        ],
        crtyd_half=(1.2, 1.2),
    )
    j2 = _fmt_footprint(
        tag + ".j2",
        "Connector_PinHeader_2.54mm:PinHeader_1x01_P2.54mm_Vertical",
        "J2",
        "GND_REF",
        132.0,
        115.0,
        [
            _fmt_pad(
                tag + ".j2.1",
                "1",
                "thru_hole",
                "circle",
                0.0,
                0.0,
                1.8,
                1.8,
                1,
                "GND",
                drill=1.0,
                layers=("*.Cu", "*.Mask"),
                thermal_bridge_angle=0.0,
            )
        ],
        crtyd_half=(1.2, 1.2),
    )
    # Signal endpoints well outside J1's neighborhood
    r1 = _fmt_footprint(
        tag + ".r1",
        "Resistor_SMD:R_0805_2012Metric",
        "R1",
        "0R",
        108.0,
        108.0,
        [
            _fmt_pad(tag + ".r1.1", "1", "smd", "rect", 0.0, 0.0, 0.8, 0.8, 2, "SIG_A"),
            _fmt_pad(tag + ".r1.2", "2", "smd", "rect", 0.0, 3.0, 0.8, 0.8, 3, "SIG_B"),
            _fmt_pad(tag + ".r1.3", "3", "smd", "rect", 0.0, 6.0, 0.8, 0.8, 4, "SIG_C"),
        ],
        crtyd_half=(0.8, 3.8),
    )
    r2 = _fmt_footprint(
        tag + ".r2",
        "Resistor_SMD:R_0805_2012Metric",
        "R2",
        "0R",
        128.0,
        108.0,
        [
            _fmt_pad(tag + ".r2.1", "1", "smd", "rect", 0.0, 0.0, 0.8, 0.8, 2, "SIG_A"),
            _fmt_pad(tag + ".r2.2", "2", "smd", "rect", 0.0, 14.0, 0.8, 0.8, 3, "SIG_B"),
            _fmt_pad(tag + ".r2.3", "3", "smd", "rect", 0.0, 16.0, 0.8, 0.8, 4, "SIG_C"),
        ],
        crtyd_half=(0.8, 8.8),
    )
    if not defect:
        # All 3 signal traces route far from J1.1 -> 4/4 thermal spokes open
        segs = [
            _fmt_segment(tag + ".sa1", 108.0, 108.0, 128.0, 108.0, 0.25, "F.Cu", 2),
            _fmt_segment(tag + ".sb1", 108.0, 111.0, 112.0, 111.0, 0.25, "F.Cu", 3),
            _fmt_segment(tag + ".sb2", 112.0, 111.0, 112.0, 122.0, 0.25, "F.Cu", 3),
            _fmt_segment(tag + ".sb3", 112.0, 122.0, 128.0, 122.0, 0.25, "F.Cu", 3),
            _fmt_segment(tag + ".sc1", 108.0, 114.0, 110.0, 114.0, 0.25, "F.Cu", 4),
            _fmt_segment(tag + ".sc2", 110.0, 114.0, 110.0, 124.0, 0.25, "F.Cu", 4),
            _fmt_segment(tag + ".sc3", 110.0, 124.0, 128.0, 124.0, 0.25, "F.Cu", 4),
        ]
    else:
        # Block North (y=113.70), West (x=118.70), and South (y=116.30) spokes of J1.1 at (120, 115)
        # with ZERO tracks_crossing and pad/trace clearance > 0.20 mm everywhere!
        # Pad edge clearance = 1.30 - 0.90 - 0.125 = 0.275 mm (> 0.20 mm rule -> NO clearance breach),
        # while zone clearance around 0.25mm tracks severs 3/4 thermal spokes!
        segs = [
            # SIG_A cuts North spoke at y=113.70
            _fmt_segment(tag + ".sa1", 108.0, 108.0, 117.0, 108.0, 0.25, "F.Cu", 2),
            _fmt_segment(tag + ".sa2", 117.0, 108.0, 117.0, 113.70, 0.25, "F.Cu", 2),
            _fmt_segment(tag + ".sa3", 117.0, 113.70, 123.0, 113.70, 0.25, "F.Cu", 2),
            _fmt_segment(tag + ".sa4", 123.0, 113.70, 123.0, 108.0, 0.25, "F.Cu", 2),
            _fmt_segment(tag + ".sa5", 123.0, 108.0, 128.0, 108.0, 0.25, "F.Cu", 2),
            # SIG_B cuts West spoke (x=118.70) AND South spoke (y=116.30) cleanly with zero crossings
            _fmt_segment(tag + ".sb1", 108.0, 111.0, 116.0, 111.0, 0.25, "F.Cu", 3),
            _fmt_segment(tag + ".sb2", 116.0, 111.0, 116.0, 114.20, 0.25, "F.Cu", 3),
            _fmt_segment(tag + ".sb3", 116.0, 114.20, 118.70, 114.20, 0.25, "F.Cu", 3),
            _fmt_segment(tag + ".sb4", 118.70, 114.20, 118.70, 116.30, 0.25, "F.Cu", 3),
            _fmt_segment(tag + ".sb5", 118.70, 116.30, 123.0, 116.30, 0.25, "F.Cu", 3),
            _fmt_segment(tag + ".sb6", 123.0, 116.30, 123.0, 122.0, 0.25, "F.Cu", 3),
            _fmt_segment(tag + ".sb7", 123.0, 122.0, 128.0, 122.0, 0.25, "F.Cu", 3),
            # SIG_C routes cleanly well below J1.1 and SIG_B (zero crossings, > 2 mm clearance)
            _fmt_segment(tag + ".sc1", 108.0, 114.0, 110.0, 114.0, 0.25, "F.Cu", 4),
            _fmt_segment(tag + ".sc2", 110.0, 114.0, 110.0, 124.0, 0.25, "F.Cu", 4),
            _fmt_segment(tag + ".sc3", 110.0, 124.0, 128.0, 124.0, 0.25, "F.Cu", 4),
        ]

    z_outline = [(102.0, 102.0), (138.0, 102.0), (138.0, 128.0), (102.0, 128.0)]
    gnd_zone = _fmt_zone_copper(
        tag + ".gndz",
        1,
        "GND",
        "F.Cu",
        z_outline,
        filled_polys=[z_outline],
        clearance=0.20,
        min_thickness=0.20,
        thermal_gap=0.25,
        thermal_bridge_width=0.25,
    )
    return {
        "pcb": _build_kicad_pcb(tag=tag, nets=nets, footprints=[j1, j2, r1, r2], segments=segs, zones=[gnd_zone]),
        "pro": _build_kicad_pro(clearance_mm=0.20, min_resolved_spokes=2),
    }


def make_d4_keepout_mask_bridge(defect: bool) -> Dict[str, str]:
    """D4: Track crossing `tracks not_allowed` keepout + `F.Mask` `solder_mask_bridge`."""
    tag = f"d4.{'def' if defect else 'cln'}"
    nets = [(1, "SIG_A"), (2, "SIG_B")]
    # R1.1 (SIG_A at 110, 115) and R3.1 (SIG_B at 110, 116.45): copper gap = 0.45 mm (> 0.20 mm)
    # Clean: default mask margin 0.05 -> mask web = 0.35 mm (>= 0.10 mm).
    # Defect: mask margin 0.25 on both pads -> mask web = -0.05 mm (overlap!) + F.Mask gr_rect + SIG_A crosses KO_RF.
    smm = 0.25 if defect else None
    r1 = _fmt_footprint(
        tag + ".r1",
        "Resistor_SMD:R_0805_2012Metric",
        "R1",
        "1k",
        110.0,
        115.0,
        [_fmt_pad(tag + ".r1.1", "1", "smd", "rect", 0.0, 0.0, 1.0, 1.0, 1, "SIG_A", solder_mask_margin=smm)],
        crtyd_half=(0.6, 0.6),
    )
    r2 = _fmt_footprint(
        tag + ".r2",
        "Resistor_SMD:R_0805_2012Metric",
        "R2",
        "1k",
        130.0,
        115.0,
        [_fmt_pad(tag + ".r2.1", "1", "smd", "rect", 0.0, 0.0, 1.0, 1.0, 1, "SIG_A")],
        crtyd_half=(0.6, 0.6),
    )
    r3 = _fmt_footprint(
        tag + ".r3",
        "Resistor_SMD:R_0805_2012Metric",
        "R3",
        "1k",
        110.0,
        116.45,
        [_fmt_pad(tag + ".r3.1", "1", "smd", "rect", 0.0, 0.0, 1.0, 1.0, 2, "SIG_B", solder_mask_margin=smm)],
        crtyd_half=(0.6, 0.6),
    )
    r4 = _fmt_footprint(
        tag + ".r4",
        "Resistor_SMD:R_0805_2012Metric",
        "R4",
        "1k",
        130.0,
        122.0,
        [_fmt_pad(tag + ".r4.1", "1", "smd", "rect", 0.0, 0.0, 1.0, 1.0, 2, "SIG_B")],
        crtyd_half=(0.6, 0.6),
    )
    ko_zone = _fmt_zone_keepout(
        tag + ".ko",
        "KO_RF",
        "F.Cu",
        [(116.0, 111.0), (124.0, 111.0), (124.0, 119.0), (116.0, 119.0)],
    )
    segs = [
        # SIG_B always routes safely below KO_RF
        _fmt_segment(tag + ".b1", 110.0, 116.45, 110.0, 122.0, 0.25, "F.Cu", 2),
        _fmt_segment(tag + ".b2", 110.0, 122.0, 130.0, 122.0, 0.25, "F.Cu", 2),
    ]
    graphics: List[str] = []
    if not defect:
        # SIG_A detours above KO_RF (y=108.0)
        segs.extend([
            _fmt_segment(tag + ".a1", 110.0, 115.0, 110.0, 108.0, 0.25, "F.Cu", 1),
            _fmt_segment(tag + ".a2", 110.0, 108.0, 130.0, 108.0, 0.25, "F.Cu", 1),
            _fmt_segment(tag + ".a3", 130.0, 108.0, 130.0, 115.0, 0.25, "F.Cu", 1),
        ])
    else:
        # SIG_A cuts straight through KO_RF at y=115.0
        segs.append(_fmt_segment(tag + ".a1", 110.0, 115.0, 130.0, 115.0, 0.25, "F.Cu", 1))
        # Explicit F.Mask aperture bridging R1.1 (SIG_A) and R3.1 (SIG_B)
        graphics.append(
            f"\t(gr_rect\n"
            f"\t\t(start 109.4000 114.4000)\n"
            f"\t\t(end 110.6000 117.0500)\n"
            f"\t\t(stroke (width 0.05) (type solid))\n"
            f"\t\t(fill solid)\n"
            f'\t\t(layer "F.Mask")\n'
            f'\t\t(uuid "{_det_uuid(tag + ".maskbridge")}")\n'
            f"\t)"
        )
    return {
        "pcb": _build_kicad_pcb(
            tag=tag,
            nets=nets,
            footprints=[r1, r2, r3, r4],
            segments=segs,
            zones=[ko_zone],
            graphics=graphics,
        ),
        "pro": _build_kicad_pro(clearance_mm=0.20, solder_mask_min_width_mm=0.10),
    }


def make_d5_spi_gnd_slot(defect: bool) -> Dict[str, str]:
    """D5: `SPI_SCK` on F.Cu crossing a 3.0 mm GND zone slot on B.Cu (`GP-001`)."""
    tag = f"d5.{'def' if defect else 'cln'}"
    nets = [(1, "GND"), (2, "+3V3"), (3, "SPI_SCK")]

    # Schematic with U1 (MCU) driving SPI_SCK to U2 (Sensor), both on +3V3/GND with PWR_FLAG
    lib_mcu = _fmt_lib_symbol(
        "MCU:GenericMCU",
        [
            ("1", "VDD", "power_in", -7.62, 2.54, 0),
            ("2", "GND", "power_in", -7.62, -2.54, 0),
            ("3", "SPI_SCK", "output", 7.62, 0.0, 180),
        ],
        ref_prefix="U",
    )
    lib_sens = _fmt_lib_symbol(
        "Sensor:GenericSPI",
        [
            ("1", "VDD", "power_in", -7.62, 2.54, 0),
            ("2", "GND", "power_in", -7.62, -2.54, 0),
            ("3", "SCK", "input", -7.62, 0.0, 0),
        ],
        ref_prefix="U",
    )
    lib_cap = _fmt_lib_symbol(
        "Device:C",
        [("1", "~", "passive", 0.0, 2.54, 270), ("2", "~", "passive", 0.0, -2.54, 90)],
        ref_prefix="C",
    )
    lib_p3v3 = _fmt_lib_symbol("power:+3V3", [("1", "+3V3", "power_in", 0.0, 0.0, 90)], ref_prefix="#PWR", is_power=True)
    lib_gnd = _fmt_lib_symbol("power:GND", [("1", "GND", "power_in", 0.0, 0.0, 90)], ref_prefix="#PWR", is_power=True)
    lib_pflag = _fmt_lib_symbol("power:PWR_FLAG", [("1", "pwr", "power_out", 0.0, 0.0, 90)], ref_prefix="#FLG", is_power=True)

    u1_s, u1_u = _fmt_sch_symbol(tag + ".su1", "MCU:GenericMCU", "U1", "MCU_3V3", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", 50.8, 50.8, ["1", "2", "3"])
    u2_s, u2_u = _fmt_sch_symbol(tag + ".su2", "Sensor:GenericSPI", "U2", "SPI_SENS", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", 101.6, 50.8, ["1", "2", "3"])
    c1_s, c1_u = _fmt_sch_symbol(tag + ".sc1", "Device:C", "C1", "100nF", "Capacitor_SMD:C_0402_1005Metric", 35.56, 50.8, ["1", "2"])
    c2_s, c2_u = _fmt_sch_symbol(tag + ".sc2", "Device:C", "C2", "100nF", "Capacitor_SMD:C_0402_1005Metric", 116.84, 50.8, ["1", "2"])
    p1_s, _ = _fmt_sch_symbol(tag + ".sp1", "power:+3V3", "#PWR01", "+3V3", "", 35.56, 43.18, ["1"], is_power=True)
    p2_s, _ = _fmt_sch_symbol(tag + ".sp2", "power:GND", "#PWR02", "GND", "", 35.56, 58.42, ["1"], is_power=True)
    f1_s, _ = _fmt_sch_symbol(tag + ".sf1", "power:PWR_FLAG", "#FLG01", "PWR_FLAG", "", 30.48, 43.18, ["1"], is_power=True)
    f2_s, _ = _fmt_sch_symbol(tag + ".sf2", "power:PWR_FLAG", "#FLG02", "PWR_FLAG", "", 30.48, 58.42, ["1"], is_power=True)

    wires = [
        # +3V3 rail: pin coords for U1.1=(43.18,48.26), U2.1=(93.98,48.26), C1.1=(35.56,48.26), C2.1=(116.84,48.26)
        _fmt_wire(tag + ".w1", 30.48, 43.18, 35.56, 43.18),
        _fmt_wire(tag + ".w2", 35.56, 43.18, 35.56, 48.26),
        _fmt_wire(tag + ".w3", 35.56, 48.26, 43.18, 48.26),
        _fmt_wire(tag + ".w4", 43.18, 48.26, 43.18, 43.18),
        _fmt_wire(tag + ".w5", 43.18, 43.18, 93.98, 43.18),
        _fmt_wire(tag + ".w6", 93.98, 43.18, 93.98, 48.26),
        _fmt_wire(tag + ".w7", 93.98, 43.18, 116.84, 43.18),
        _fmt_wire(tag + ".w8", 116.84, 43.18, 116.84, 48.26),
        # GND rail: U1.2=(43.18,53.34), U2.2=(93.98,53.34), C1.2=(35.56,53.34), C2.2=(116.84,53.34)
        _fmt_wire(tag + ".wg1", 30.48, 58.42, 35.56, 58.42),
        _fmt_wire(tag + ".wg2", 35.56, 58.42, 35.56, 53.34),
        _fmt_wire(tag + ".wg3", 35.56, 53.34, 43.18, 53.34),
        _fmt_wire(tag + ".wg4", 43.18, 53.34, 43.18, 58.42),
        _fmt_wire(tag + ".wg5", 43.18, 58.42, 93.98, 58.42),
        _fmt_wire(tag + ".wg6", 93.98, 58.42, 93.98, 53.34),
        _fmt_wire(tag + ".wg7", 93.98, 58.42, 116.84, 58.42),
        _fmt_wire(tag + ".wg8", 116.84, 58.42, 116.84, 53.34),
        # SPI_SCK: U1.3=(58.42, 50.80) -> U2.3=(93.98, 50.80)
        _fmt_wire(tag + ".wsck", 58.42, 50.80, 93.98, 50.80),
    ]
    labels = [_fmt_label(tag + ".lsck", "SPI_SCK", 76.20, 50.80)]
    sch = _build_kicad_sch(
        tag,
        [lib_mcu, lib_sens, lib_cap, lib_p3v3, lib_gnd, lib_pflag],
        [u1_s, u2_s, c1_s, c2_s, p1_s, p2_s, f1_s, f2_s],
        wires,
        labels,
    )

    # PCB: U1 at (108, 115), U2 at (132, 115), local caps C1/C2 within 2 mm
    u1_fp = _fmt_footprint(
        tag + ".u1", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", "U1", "MCU_3V3", 108.0, 115.0,
        [
            _fmt_pad(tag + ".u1.1", "1", "smd", "rect", -1.5, -1.5, 0.8, 0.6, 2, "+3V3"),
            _fmt_pad(tag + ".u1.2", "2", "smd", "rect", -1.5, 1.5, 0.8, 0.6, 1, "GND"),
            _fmt_pad(tag + ".u1.3", "3", "smd", "rect", 1.5, 0.0, 0.8, 0.6, 3, "SPI_SCK"),
        ],
        crtyd_half=(2.2, 2.2), sch_uuid=u1_u,
    )
    u2_fp = _fmt_footprint(
        tag + ".u2", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", "U2", "SPI_SENS", 132.0, 115.0,
        [
            _fmt_pad(tag + ".u2.1", "1", "smd", "rect", 1.5, -1.5, 0.8, 0.6, 2, "+3V3"),
            _fmt_pad(tag + ".u2.2", "2", "smd", "rect", 1.5, 1.5, 0.8, 0.6, 1, "GND"),
            _fmt_pad(tag + ".u2.3", "3", "smd", "rect", -1.5, 0.0, 0.8, 0.6, 3, "SPI_SCK"),
        ],
        crtyd_half=(2.2, 2.2), sch_uuid=u2_u,
    )
    c1_fp = _fmt_footprint(
        tag + ".c1", "Capacitor_SMD:C_0402_1005Metric", "C1", "100nF", 105.0, 115.0,
        [
            _fmt_pad(tag + ".c1.1", "1", "smd", "rect", 0.0, -1.0, 0.6, 0.6, 2, "+3V3"),
            _fmt_pad(tag + ".c1.2", "2", "smd", "rect", 0.0, 1.0, 0.6, 0.6, 1, "GND"),
        ],
        crtyd_half=(0.6, 1.5), sch_uuid=c1_u,
    )
    c2_fp = _fmt_footprint(
        tag + ".c2", "Capacitor_SMD:C_0402_1005Metric", "C2", "100nF", 135.0, 115.0,
        [
            _fmt_pad(tag + ".c2.1", "1", "smd", "rect", 0.0, -1.0, 0.6, 0.6, 2, "+3V3"),
            _fmt_pad(tag + ".c2.2", "2", "smd", "rect", 0.0, 1.0, 0.6, 0.6, 1, "GND"),
        ],
        crtyd_half=(0.6, 1.5), sch_uuid=c2_u,
    )

    segs = [
        # SPI_SCK from x=109.5 to x=130.5 along y=115.0 on F.Cu (21 mm trace)
        _fmt_segment(tag + ".sck", 109.5, 115.0, 130.5, 115.0, 0.20, "F.Cu", 3),
        # +3V3 along top y=111.0
        _fmt_segment(tag + ".p1", 105.0, 114.0, 106.5, 113.5, 0.30, "F.Cu", 2),
        _fmt_segment(tag + ".p2", 106.5, 113.5, 106.5, 110.0, 0.30, "F.Cu", 2),
        _fmt_segment(tag + ".p3", 106.5, 110.0, 133.5, 110.0, 0.30, "F.Cu", 2),
        _fmt_segment(tag + ".p4", 133.5, 110.0, 133.5, 113.5, 0.30, "F.Cu", 2),
        _fmt_segment(tag + ".p5", 133.5, 113.5, 135.0, 114.0, 0.30, "F.Cu", 2),
        # Local GND fanout to B.Cu vias
        _fmt_segment(tag + ".g1", 105.0, 116.0, 106.5, 116.5, 0.30, "F.Cu", 1),
        _fmt_segment(tag + ".g2", 106.5, 116.5, 106.5, 119.0, 0.30, "F.Cu", 1),
        _fmt_segment(tag + ".g3", 135.0, 116.0, 133.5, 116.5, 0.30, "F.Cu", 1),
        _fmt_segment(tag + ".g4", 133.5, 116.5, 133.5, 119.0, 0.30, "F.Cu", 1),
    ]
    vias = [
        _fmt_via(tag + ".vg1", 106.5, 119.0, 0.6, 0.3, 1),
        _fmt_via(tag + ".vg2", 133.5, 119.0, 0.6, 0.3, 1),
    ]

    z_full = [(102.0, 102.0), (138.0, 102.0), (138.0, 128.0), (102.0, 128.0)]
    if not defect:
        gnd_zone = _fmt_zone_copper(tag + ".gndb", 1, "GND", "B.Cu", z_full, filled_polys=[z_full])
    else:
        # 3.0 mm slot (x in [118.5, 121.5], y in [109.0, 121.0]) directly beneath SPI_SCK (y=115.0)
        # while a bottom GND bridge keeps the GND plane electrically continuous (0 RT-001).
        slotted_poly = [
            (102.0, 102.0), (138.0, 102.0), (138.0, 128.0), (102.0, 128.0),
            (102.0, 121.0), (118.5, 121.0), (118.5, 109.0), (121.5, 109.0),
            (121.5, 121.0), (102.0, 121.0),
        ]
        # Clean non-self-intersecting C-shaped fill leaving a 3 mm x 16 mm slot from top edge down past y=115
        c_shape_fill = [
            (102.0, 102.0), (118.5, 102.0), (118.5, 120.0), (121.5, 120.0),
            (121.5, 102.0), (138.0, 102.0), (138.0, 128.0), (102.0, 128.0),
        ]
        del slotted_poly
        gnd_zone = _fmt_zone_copper(
            tag + ".gndb", 1, "GND", "B.Cu", z_full, filled_polys=[c_shape_fill]
        )

    return {
        "pcb": _build_kicad_pcb(
            tag=tag,
            nets=nets,
            footprints=[u1_fp, u2_fp, c1_fp, c2_fp],
            segments=segs,
            vias=vias,
            zones=[gnd_zone],
        ),
        "sch": sch,
        "pro": _build_kicad_pro(clearance_mm=0.20),
    }


def make_d6_diff_pair_skew(defect: bool) -> Dict[str, str]:
    """D6: `USB_DP`/`USB_DM` +8.5 mm intra-pair length skew (`DP-001` & `CV-DP-001`)."""
    tag = f"d6.{'def' if defect else 'cln'}"
    nets = [(1, "GND"), (2, "+3V3"), (3, "USB_DP"), (4, "USB_DM")]

    lib_usb_ic = _fmt_lib_symbol(
        "MCU:USBHost",
        [
            ("1", "VDD", "power_in", -7.62, 5.08, 0),
            ("2", "GND", "power_in", -7.62, -5.08, 0),
            ("3", "USB_DP", "bidirectional", 7.62, 2.54, 180),
            ("4", "USB_DM", "bidirectional", 7.62, -2.54, 180),
        ],
        ref_prefix="U",
    )
    lib_phy = _fmt_lib_symbol(
        "Interface_USB:USBDev",
        [
            ("1", "VDD", "power_in", 7.62, 5.08, 180),
            ("2", "GND", "power_in", 7.62, -5.08, 180),
            ("3", "DP", "bidirectional", -7.62, 2.54, 0),
            ("4", "DM", "bidirectional", -7.62, -2.54, 0),
        ],
        ref_prefix="U",
    )
    lib_cap = _fmt_lib_symbol(
        "Device:C",
        [("1", "~", "passive", 0.0, 2.54, 270), ("2", "~", "passive", 0.0, -2.54, 90)],
        ref_prefix="C",
    )
    lib_p3v3 = _fmt_lib_symbol("power:+3V3", [("1", "+3V3", "power_in", 0.0, 0.0, 90)], ref_prefix="#PWR", is_power=True)
    lib_gnd = _fmt_lib_symbol("power:GND", [("1", "GND", "power_in", 0.0, 0.0, 90)], ref_prefix="#PWR", is_power=True)
    lib_pflag = _fmt_lib_symbol("power:PWR_FLAG", [("1", "pwr", "power_out", 0.0, 0.0, 90)], ref_prefix="#FLG", is_power=True)

    u1_s, u1_u = _fmt_sch_symbol(tag + ".su1", "MCU:USBHost", "U1", "USB_HS_MCU", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", 50.8, 50.8, ["1", "2", "3", "4"])
    u2_s, u2_u = _fmt_sch_symbol(tag + ".su2", "Interface_USB:USBDev", "U2", "USB_HS_PHY", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", 101.6, 50.8, ["1", "2", "3", "4"])
    c1_s, c1_u = _fmt_sch_symbol(tag + ".sc1", "Device:C", "C1", "100nF", "Capacitor_SMD:C_0402_1005Metric", 35.56, 50.8, ["1", "2"])
    c2_s, c2_u = _fmt_sch_symbol(tag + ".sc2", "Device:C", "C2", "100nF", "Capacitor_SMD:C_0402_1005Metric", 116.84, 50.8, ["1", "2"])
    p1_s, _ = _fmt_sch_symbol(tag + ".sp1", "power:+3V3", "#PWR01", "+3V3", "", 35.56, 40.64, ["1"], is_power=True)
    p2_s, _ = _fmt_sch_symbol(tag + ".sp2", "power:GND", "#PWR02", "GND", "", 35.56, 60.96, ["1"], is_power=True)
    f1_s, _ = _fmt_sch_symbol(tag + ".sf1", "power:PWR_FLAG", "#FLG01", "PWR_FLAG", "", 30.48, 40.64, ["1"], is_power=True)
    f2_s, _ = _fmt_sch_symbol(tag + ".sf2", "power:PWR_FLAG", "#FLG02", "PWR_FLAG", "", 30.48, 60.96, ["1"], is_power=True)

    wires = [
        # +3V3 rail (split at every tap vertex so KiCad joins without explicit junctions):
        # U1.1=(43.18,45.72), C1.1=(35.56,48.26), U2.1=(109.22,45.72), C2.1=(116.84,48.26)
        _fmt_wire(tag + ".w1", 30.48, 40.64, 35.56, 40.64),
        _fmt_wire(tag + ".w2", 35.56, 40.64, 35.56, 45.72),
        _fmt_wire(tag + ".w2b", 35.56, 45.72, 35.56, 48.26),
        _fmt_wire(tag + ".w3", 35.56, 45.72, 43.18, 45.72),
        _fmt_wire(tag + ".w4", 35.56, 40.64, 109.22, 40.64),
        _fmt_wire(tag + ".w5", 109.22, 40.64, 109.22, 45.72),
        _fmt_wire(tag + ".w6", 109.22, 40.64, 116.84, 40.64),
        _fmt_wire(tag + ".w7", 116.84, 40.64, 116.84, 48.26),
        # GND rail: U1.2=(43.18,55.88), C1.2=(35.56,53.34), U2.2=(109.22,55.88), C2.2=(116.84,53.34)
        _fmt_wire(tag + ".wg1", 30.48, 60.96, 35.56, 60.96),
        _fmt_wire(tag + ".wg2", 35.56, 60.96, 35.56, 55.88),
        _fmt_wire(tag + ".wg2b", 35.56, 55.88, 35.56, 53.34),
        _fmt_wire(tag + ".wg3", 35.56, 55.88, 43.18, 55.88),
        _fmt_wire(tag + ".wg4", 35.56, 60.96, 109.22, 60.96),
        _fmt_wire(tag + ".wg5", 109.22, 60.96, 109.22, 55.88),
        _fmt_wire(tag + ".wg6", 109.22, 60.96, 116.84, 60.96),
        _fmt_wire(tag + ".wg7", 116.84, 60.96, 116.84, 53.34),
        # USB_DP / USB_DM
        _fmt_wire(tag + ".wdp", 58.42, 48.26, 93.98, 48.26),
        _fmt_wire(tag + ".wdm", 58.42, 53.34, 93.98, 53.34),
    ]
    labels = [
        _fmt_label(tag + ".ldp", "USB_DP", 76.20, 48.26),
        _fmt_label(tag + ".ldm", "USB_DM", 76.20, 53.34),
    ]
    sch = _build_kicad_sch(
        tag,
        [lib_usb_ic, lib_phy, lib_cap, lib_p3v3, lib_gnd, lib_pflag],
        [u1_s, u2_s, c1_s, c2_s, p1_s, p2_s, f1_s, f2_s],
        wires,
        labels,
    )

    u1_fp = _fmt_footprint(
        tag + ".u1", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", "U1", "USB_HS_MCU", 108.0, 115.0,
        [
            _fmt_pad(tag + ".u1.1", "1", "smd", "rect", -1.5, -1.5, 0.8, 0.6, 2, "+3V3"),
            _fmt_pad(tag + ".u1.2", "2", "smd", "rect", -1.5, 1.5, 0.8, 0.6, 1, "GND"),
            _fmt_pad(tag + ".u1.3", "3", "smd", "rect", 1.5, -0.5, 0.8, 0.6, 3, "USB_DP"),
            _fmt_pad(tag + ".u1.4", "4", "smd", "rect", 1.5, 0.5, 0.8, 0.6, 4, "USB_DM"),
        ],
        crtyd_half=(2.2, 2.2), sch_uuid=u1_u,
    )
    u2_fp = _fmt_footprint(
        tag + ".u2", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", "U2", "USB_HS_PHY", 132.0, 115.0,
        [
            _fmt_pad(tag + ".u2.1", "1", "smd", "rect", 1.5, -1.5, 0.8, 0.6, 2, "+3V3"),
            _fmt_pad(tag + ".u2.2", "2", "smd", "rect", 1.5, 1.5, 0.8, 0.6, 1, "GND"),
            _fmt_pad(tag + ".u2.3", "3", "smd", "rect", -1.5, -0.5, 0.8, 0.6, 3, "USB_DP"),
            _fmt_pad(tag + ".u2.4", "4", "smd", "rect", -1.5, 0.5, 0.8, 0.6, 4, "USB_DM"),
        ],
        crtyd_half=(2.2, 2.2), sch_uuid=u2_u,
    )
    c1_fp = _fmt_footprint(
        tag + ".c1", "Capacitor_SMD:C_0402_1005Metric", "C1", "100nF", 105.0, 115.0,
        [
            _fmt_pad(tag + ".c1.1", "1", "smd", "rect", 0.0, -1.0, 0.6, 0.6, 2, "+3V3"),
            _fmt_pad(tag + ".c1.2", "2", "smd", "rect", 0.0, 1.0, 0.6, 0.6, 1, "GND"),
        ],
        crtyd_half=(0.6, 1.5), sch_uuid=c1_u,
    )
    c2_fp = _fmt_footprint(
        tag + ".c2", "Capacitor_SMD:C_0402_1005Metric", "C2", "100nF", 135.0, 115.0,
        [
            _fmt_pad(tag + ".c2.1", "1", "smd", "rect", 0.0, -1.0, 0.6, 0.6, 2, "+3V3"),
            _fmt_pad(tag + ".c2.2", "2", "smd", "rect", 0.0, 1.0, 0.6, 0.6, 1, "GND"),
        ],
        crtyd_half=(0.6, 1.5), sch_uuid=c2_u,
    )
    segs = [
        # USB_DM straight: 21.0 mm
        _fmt_segment(tag + ".dm", 109.5, 115.5, 130.5, 115.5, 0.20, "F.Cu", 4),
        # +3V3 & GND
        _fmt_segment(tag + ".p1", 105.0, 114.0, 106.5, 113.5, 0.30, "F.Cu", 2),
        _fmt_segment(tag + ".p2", 106.5, 113.5, 106.5, 107.0, 0.30, "F.Cu", 2),
        _fmt_segment(tag + ".p3", 106.5, 107.0, 133.5, 107.0, 0.30, "F.Cu", 2),
        _fmt_segment(tag + ".p4", 133.5, 107.0, 133.5, 113.5, 0.30, "F.Cu", 2),
        _fmt_segment(tag + ".p5", 133.5, 113.5, 135.0, 114.0, 0.30, "F.Cu", 2),
        _fmt_segment(tag + ".g1", 105.0, 116.0, 106.5, 116.5, 0.30, "F.Cu", 1),
        _fmt_segment(tag + ".g2", 106.5, 116.5, 106.5, 119.5, 0.30, "F.Cu", 1),
        _fmt_segment(tag + ".g3", 135.0, 116.0, 133.5, 116.5, 0.30, "F.Cu", 1),
        _fmt_segment(tag + ".g4", 133.5, 116.5, 133.5, 119.5, 0.30, "F.Cu", 1),
    ]
    if not defect:
        # USB_DP matched: 21.0 mm (delta = 0.0 mm)
        segs.append(_fmt_segment(tag + ".dp", 109.5, 114.5, 130.5, 114.5, 0.20, "F.Cu", 3))
    else:
        # USB_DP detours up by 4.25 mm and back -> +8.50 mm extra length (29.50 mm vs 21.00 mm)
        segs.extend([
            _fmt_segment(tag + ".dp1", 109.5, 114.5, 116.0, 114.5, 0.20, "F.Cu", 3),
            _fmt_segment(tag + ".dp2", 116.0, 114.5, 116.0, 110.25, 0.20, "F.Cu", 3),
            _fmt_segment(tag + ".dp3", 116.0, 110.25, 124.0, 110.25, 0.20, "F.Cu", 3),
            _fmt_segment(tag + ".dp4", 124.0, 110.25, 124.0, 114.5, 0.20, "F.Cu", 3),
            _fmt_segment(tag + ".dp5", 124.0, 114.5, 130.5, 114.5, 0.20, "F.Cu", 3),
        ])
    vias = [
        _fmt_via(tag + ".vg1", 106.5, 119.5, 0.6, 0.3, 1),
        _fmt_via(tag + ".vg2", 133.5, 119.5, 0.6, 0.3, 1),
    ]
    z_full = [(102.0, 102.0), (138.0, 102.0), (138.0, 128.0), (102.0, 128.0)]
    gnd_zone = _fmt_zone_copper(tag + ".gndb", 1, "GND", "B.Cu", z_full, filled_polys=[z_full])

    return {
        "pcb": _build_kicad_pcb(
            tag=tag,
            nets=nets,
            footprints=[u1_fp, u2_fp, c1_fp, c2_fp],
            segments=segs,
            vias=vias,
            zones=[gnd_zone],
        ),
        "sch": sch,
        "pro": _build_kicad_pro(clearance_mm=0.20),
    }


def make_d7_decoupling_pdn(defect: bool) -> Dict[str, str]:
    """D7: Buck hot-loop expansion + missing HF MLCC / decoupling degradation."""
    tag = f"d7.{'def' if defect else 'cln'}"
    nets = [(1, "GND"), (2, "+12V"), (3, "SW"), (4, "+3V3")]

    lib_buck = _fmt_lib_symbol(
        "Regulator_Switching:TPS54302",
        [
            ("1", "GND", "power_in", -7.62, -2.54, 0),
            ("2", "SW", "output", 7.62, 2.54, 180),
            ("3", "VIN", "power_in", -7.62, 2.54, 0),
            ("4", "FB", "input", 7.62, -2.54, 180),
        ],
        ref_prefix="U",
    )
    lib_mcu = _fmt_lib_symbol(
        "MCU:GenericMCU",
        [
            ("1", "VDD", "power_in", -7.62, 2.54, 0),
            ("2", "GND", "power_in", -7.62, -2.54, 0),
        ],
        ref_prefix="U",
    )
    lib_l = _fmt_lib_symbol(
        "Device:L",
        [("1", "1", "passive", -2.54, 0.0, 0), ("2", "2", "passive", 2.54, 0.0, 180)],
        ref_prefix="L",
    )
    lib_c = _fmt_lib_symbol(
        "Device:C",
        [("1", "~", "passive", 0.0, 2.54, 270), ("2", "~", "passive", 0.0, -2.54, 90)],
        ref_prefix="C",
    )
    lib_p12 = _fmt_lib_symbol("power:+12V", [("1", "+12V", "power_in", 0.0, 0.0, 90)], ref_prefix="#PWR", is_power=True)
    lib_p3v3 = _fmt_lib_symbol("power:+3V3", [("1", "+3V3", "power_in", 0.0, 0.0, 90)], ref_prefix="#PWR", is_power=True)
    lib_gnd = _fmt_lib_symbol("power:GND", [("1", "GND", "power_in", 0.0, 0.0, 90)], ref_prefix="#PWR", is_power=True)
    lib_pflag = _fmt_lib_symbol("power:PWR_FLAG", [("1", "pwr", "power_out", 0.0, 0.0, 90)], ref_prefix="#FLG", is_power=True)

    u1_s, u1_u = _fmt_sch_symbol(tag + ".su1", "Regulator_Switching:TPS54302", "U1", "TPS54302", "Package_TO_SOT_SMD:SOT-23-6", 50.8, 50.8, ["1", "2", "3", "4"])
    l1_s, l1_u = _fmt_sch_symbol(tag + ".sl1", "Device:L", "L1", "4.7uH", "Inductor_SMD:L_0805_2012Metric", 68.58, 48.26, ["1", "2"])
    c1_s, c1_u = _fmt_sch_symbol(tag + ".sc1", "Device:C", "C1", "10uF", "Capacitor_SMD:C_0805_2012Metric", 35.56, 50.8, ["1", "2"])
    # Output decoupling on +3V3: clean has 22uF+100nF+10nF; defect drops HF MLCCs and uses bulky 100uF 1210 + distant C5
    c2_val, c2_fp_name = ("100uF", "Capacitor_SMD:C_1210_3225Metric") if defect else ("10uF", "Capacitor_SMD:C_0603_1608Metric")
    c2_s, c2_u = _fmt_sch_symbol(tag + ".sc2", "Device:C", "C2", c2_val, c2_fp_name, 81.28, 50.8, ["1", "2"])
    u2_s, u2_u = _fmt_sch_symbol(tag + ".su2", "MCU:GenericMCU", "U2", "MCU_LOAD", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", 111.76, 50.8, ["1", "2"])

    syms = [u1_s, l1_s, c1_s, c2_s, u2_s]
    # Split every horizontal rail at every tap vertex so KiCad joins without explicit junctions:
    # +12V: PWR_FLAG(30.48,43.18), #PWR01(35.56,43.18), C1.1(35.56,48.26), U1.3(43.18,48.26)
    # SW:   U1.2(58.42,48.26) -> L1.1(66.04,48.26)
    # +3V3: L1.2(71.12,48.26) -> FB tap(73.66,48.26) -> #PWR02 tap(76.20,48.26) -> C2.1(81.28,48.26)
    #       [-> C3.1(88.90,48.26) -> C4.1(96.52,48.26)] -> U2.1(104.14,48.26)
    # GND:  y=58.42 with taps at 30.48, 35.56, 43.18, 81.28, [88.90, 96.52,] 104.14
    wires = [
        _fmt_wire(tag + ".w12a", 30.48, 43.18, 35.56, 43.18),
        _fmt_wire(tag + ".w12b", 35.56, 43.18, 35.56, 48.26),
        _fmt_wire(tag + ".w12c", 35.56, 48.26, 43.18, 48.26),
        _fmt_wire(tag + ".wsw", 58.42, 48.26, 66.04, 48.26),
        _fmt_wire(tag + ".w3_1", 71.12, 48.26, 73.66, 48.26),
        _fmt_wire(tag + ".w3_2", 73.66, 48.26, 76.20, 48.26),
        _fmt_wire(tag + ".w3_3", 76.20, 48.26, 81.28, 48.26),
        _fmt_wire(tag + ".w3_p1", 76.20, 48.26, 76.20, 43.18),
        _fmt_wire(tag + ".w3_p2", 76.20, 43.18, 81.28, 43.18),
        _fmt_wire(tag + ".wfb1", 58.42, 53.34, 73.66, 53.34),
        _fmt_wire(tag + ".wfb2", 73.66, 53.34, 73.66, 48.26),
        _fmt_wire(tag + ".wg_0", 30.48, 58.42, 35.56, 58.42),
        _fmt_wire(tag + ".wg_1", 35.56, 58.42, 43.18, 58.42),
        _fmt_wire(tag + ".wg_2", 43.18, 58.42, 81.28, 58.42),
        _fmt_wire(tag + ".wgd1", 35.56, 53.34, 35.56, 58.42),
        _fmt_wire(tag + ".wgd2", 43.18, 53.34, 43.18, 58.42),
        _fmt_wire(tag + ".wgd3", 81.28, 53.34, 81.28, 58.42),
        _fmt_wire(tag + ".wgd4", 104.14, 53.34, 104.14, 58.42),
    ]
    c3_u = c4_u = None
    if not defect:
        c3_s, c3_u = _fmt_sch_symbol(tag + ".sc3", "Device:C", "C3", "100nF", "Capacitor_SMD:C_0402_1005Metric", 88.90, 50.8, ["1", "2"])
        c4_s, c4_u = _fmt_sch_symbol(tag + ".sc4", "Device:C", "C4", "10nF", "Capacitor_SMD:C_0402_1005Metric", 96.52, 50.8, ["1", "2"])
        syms.extend([c3_s, c4_s])
        wires.extend([
            _fmt_wire(tag + ".w3_4", 81.28, 48.26, 88.90, 48.26),
            _fmt_wire(tag + ".w3_5", 88.90, 48.26, 96.52, 48.26),
            _fmt_wire(tag + ".w3_6", 96.52, 48.26, 104.14, 48.26),
            _fmt_wire(tag + ".wg_3", 81.28, 58.42, 88.90, 58.42),
            _fmt_wire(tag + ".wg_4", 88.90, 58.42, 96.52, 58.42),
            _fmt_wire(tag + ".wg_5", 96.52, 58.42, 104.14, 58.42),
            _fmt_wire(tag + ".wgd5", 88.90, 53.34, 88.90, 58.42),
            _fmt_wire(tag + ".wgd6", 96.52, 53.34, 96.52, 58.42),
        ])
    else:
        wires.extend([
            _fmt_wire(tag + ".w3_4", 81.28, 48.26, 104.14, 48.26),
            _fmt_wire(tag + ".wg_3", 81.28, 58.42, 104.14, 58.42),
        ])

    p12_s, _ = _fmt_sch_symbol(tag + ".sp12", "power:+12V", "#PWR01", "+12V", "", 35.56, 43.18, ["1"], is_power=True)
    p3_s, _ = _fmt_sch_symbol(tag + ".sp3", "power:+3V3", "#PWR02", "+3V3", "", 76.20, 43.18, ["1"], is_power=True)
    pg_s, _ = _fmt_sch_symbol(tag + ".spg", "power:GND", "#PWR03", "GND", "", 35.56, 58.42, ["1"], is_power=True)
    f12_s, _ = _fmt_sch_symbol(tag + ".sf12", "power:PWR_FLAG", "#FLG01", "PWR_FLAG", "", 30.48, 43.18, ["1"], is_power=True)
    f3_s, _ = _fmt_sch_symbol(tag + ".sf3", "power:PWR_FLAG", "#FLG02", "PWR_FLAG", "", 81.28, 43.18, ["1"], is_power=True)
    fg_s, _ = _fmt_sch_symbol(tag + ".sfg", "power:PWR_FLAG", "#FLG03", "PWR_FLAG", "", 30.48, 58.42, ["1"], is_power=True)
    syms.extend([p12_s, p3_s, pg_s, f12_s, f3_s, fg_s])
    labels = [_fmt_label(tag + ".lsw", "SW", 62.23, 48.26)]

    sch = _build_kicad_sch(
        tag,
        [lib_buck, lib_mcu, lib_l, lib_c, lib_p12, lib_p3v3, lib_gnd, lib_pflag],
        syms,
        wires,
        labels,
    )

    # PCB layout (non-overlapping courtyards, via fanout away from pads, clean clearance):
    # Clean: U1(112,115), C1(108.5,115), L1(116,115) -> compact hot loop (< 10 mm^2);
    #        C2(120,115), C3(128.5,115), C4(130.5,115) right next to U2(134,115)
    # Defect: C1 moved to (104,104), L1 moved to (125,125) -> huge hot loop (> 150 mm^2 -> SW-003!);
    #         C2 at (104,125) > 25 mm from U2(134,115) and NO C3/C4 -> DC-002 + PDN degradation!
    c1_xy = (104.0, 104.0) if defect else (108.5, 115.0)
    l1_xy = (125.0, 125.0) if defect else (116.0, 115.0)
    c2_xy = (104.0, 125.0) if defect else (120.0, 115.0)
    u2_xy = (134.0, 115.0)

    u1_fp = _fmt_footprint(
        tag + ".u1", "Package_TO_SOT_SMD:SOT-23-6", "U1", "TPS54302", 112.0, 115.0,
        [
            _fmt_pad(tag + ".u1.1", "1", "smd", "rect", -1.0, 1.0, 0.7, 0.6, 1, "GND"),
            _fmt_pad(tag + ".u1.2", "2", "smd", "rect", 1.0, -1.0, 0.7, 0.6, 3, "SW"),
            _fmt_pad(tag + ".u1.3", "3", "smd", "rect", -1.0, -1.0, 0.7, 0.6, 2, "+12V"),
            _fmt_pad(tag + ".u1.4", "4", "smd", "rect", 1.0, 1.0, 0.7, 0.6, 4, "+3V3"),
        ],
        crtyd_half=(1.6, 1.6), sch_uuid=u1_u,
    )
    c1_fp = _fmt_footprint(
        tag + ".c1", "Capacitor_SMD:C_0805_2012Metric", "C1", "10uF", c1_xy[0], c1_xy[1],
        [
            _fmt_pad(tag + ".c1.1", "1", "smd", "rect", 0.0, -0.9, 0.8, 0.7, 2, "+12V"),
            _fmt_pad(tag + ".c1.2", "2", "smd", "rect", 0.0, 0.9, 0.8, 0.7, 1, "GND"),
        ],
        crtyd_half=(0.8, 1.6), sch_uuid=c1_u,
    )
    l1_fp = _fmt_footprint(
        tag + ".l1", "Inductor_SMD:L_0805_2012Metric", "L1", "4.7uH", l1_xy[0], l1_xy[1],
        [
            _fmt_pad(tag + ".l1.1", "1", "smd", "rect", -0.9, 0.0, 0.8, 0.8, 3, "SW"),
            _fmt_pad(tag + ".l1.2", "2", "smd", "rect", 0.9, 0.0, 0.8, 0.8, 4, "+3V3"),
        ],
        crtyd_half=(1.6, 0.8), sch_uuid=l1_u,
    )
    c2_fp = _fmt_footprint(
        tag + ".c2", c2_fp_name, "C2", c2_val, c2_xy[0], c2_xy[1],
        [
            _fmt_pad(tag + ".c2.1", "1", "smd", "rect", 0.0, -0.9, 0.8, 0.7, 4, "+3V3"),
            _fmt_pad(tag + ".c2.2", "2", "smd", "rect", 0.0, 0.9, 0.8, 0.7, 1, "GND"),
        ],
        crtyd_half=(0.8, 1.6), sch_uuid=c2_u,
    )
    u2_fp = _fmt_footprint(
        tag + ".u2", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", "U2", "MCU_LOAD", u2_xy[0], u2_xy[1],
        [
            _fmt_pad(tag + ".u2.1", "1", "smd", "rect", -1.2, -0.9, 0.8, 0.6, 4, "+3V3"),
            _fmt_pad(tag + ".u2.2", "2", "smd", "rect", -1.2, 0.9, 0.8, 0.6, 1, "GND"),
        ],
        crtyd_half=(1.6, 1.6), sch_uuid=u2_u,
    )

    fps = [u1_fp, c1_fp, l1_fp, c2_fp, u2_fp]
    segs = [
        # +12V: C1.1 -> U1.3 (cleanly along top)
        _fmt_segment(tag + ".v1", c1_xy[0], c1_xy[1] - 0.9, 111.0, c1_xy[1] - 0.9, 0.35, "F.Cu", 2),
        _fmt_segment(tag + ".v2", 111.0, c1_xy[1] - 0.9, 111.0, 114.0, 0.35, "F.Cu", 2),
        # SW: U1.2 -> L1.1
        _fmt_segment(tag + ".sw1", 113.0, 114.0, l1_xy[0] - 0.9, 114.0, 0.35, "F.Cu", 3),
        _fmt_segment(tag + ".sw2", l1_xy[0] - 0.9, 114.0, l1_xy[0] - 0.9, l1_xy[1], 0.35, "F.Cu", 3),
        # +3V3: routed cleanly along y=111.0 (well clear of all pads!)
        _fmt_segment(tag + ".p3_l1", l1_xy[0] + 0.9, l1_xy[1], l1_xy[0] + 0.9, 111.0, 0.35, "F.Cu", 4),
        _fmt_segment(tag + ".p3_bus", min(c2_xy[0], 113.0), 111.0, u2_xy[0] - 1.2, 111.0, 0.35, "F.Cu", 4),
        _fmt_segment(tag + ".p3_c2a", c2_xy[0], c2_xy[1] - 0.9, c2_xy[0], 111.0, 0.35, "F.Cu", 4),
        _fmt_segment(tag + ".p3_u2", u2_xy[0] - 1.2, 111.0, u2_xy[0] - 1.2, u2_xy[1] - 0.9, 0.35, "F.Cu", 4),
        _fmt_segment(tag + ".p3_fb1", 113.0, 116.0, 113.0, 118.2, 0.25, "F.Cu", 4),
        _fmt_segment(tag + ".p3_fb2", 113.0, 118.2, 117.5, 118.2, 0.25, "F.Cu", 4),
        _fmt_segment(tag + ".p3_fb3", 117.5, 118.2, 117.5, 111.0, 0.25, "F.Cu", 4),
        # GND fanouts to offset vias (1.4 mm from pad center -> 0 VP-001)
        _fmt_segment(tag + ".gf1", 111.0, 116.0, 111.0, 117.6, 0.30, "F.Cu", 1),
        _fmt_segment(tag + ".gf2", c1_xy[0], c1_xy[1] + 0.9, c1_xy[0], c1_xy[1] + 2.3, 0.30, "F.Cu", 1),
        _fmt_segment(tag + ".gf3", c2_xy[0], c2_xy[1] + 0.9, c2_xy[0], c2_xy[1] + 2.3, 0.30, "F.Cu", 1),
        _fmt_segment(tag + ".gf4", u2_xy[0] - 1.2, u2_xy[1] + 0.9, u2_xy[0] - 1.2, u2_xy[1] + 2.4, 0.30, "F.Cu", 1),
    ]
    vias = [
        _fmt_via(tag + ".vg1", 111.0, 117.6, 0.6, 0.3, 1),
        _fmt_via(tag + ".vg2", c1_xy[0], c1_xy[1] + 2.3, 0.6, 0.3, 1),
        _fmt_via(tag + ".vg3", c2_xy[0], c2_xy[1] + 2.3, 0.6, 0.3, 1),
        _fmt_via(tag + ".vg4", u2_xy[0] - 1.2, u2_xy[1] + 2.4, 0.6, 0.3, 1),
    ]
    if not defect:
        c3_fp = _fmt_footprint(
            tag + ".c3", "Capacitor_SMD:C_0402_1005Metric", "C3", "100nF", 128.5, 115.0,
            [
                _fmt_pad(tag + ".c3.1", "1", "smd", "rect", 0.0, -0.9, 0.6, 0.6, 4, "+3V3"),
                _fmt_pad(tag + ".c3.2", "2", "smd", "rect", 0.0, 0.9, 0.6, 0.6, 1, "GND"),
            ],
            crtyd_half=(0.6, 1.4), sch_uuid=c3_u,
        )
        c4_fp = _fmt_footprint(
            tag + ".c4", "Capacitor_SMD:C_0402_1005Metric", "C4", "10nF", 130.5, 115.0,
            [
                _fmt_pad(tag + ".c4.1", "1", "smd", "rect", 0.0, -0.9, 0.6, 0.6, 4, "+3V3"),
                _fmt_pad(tag + ".c4.2", "2", "smd", "rect", 0.0, 0.9, 0.6, 0.6, 1, "GND"),
            ],
            crtyd_half=(0.6, 1.4), sch_uuid=c4_u,
        )
        fps.extend([c3_fp, c4_fp])
        segs.extend([
            _fmt_segment(tag + ".pc3", 128.5, 114.1, 128.5, 111.0, 0.30, "F.Cu", 4),
            _fmt_segment(tag + ".pc4", 130.5, 114.1, 130.5, 111.0, 0.30, "F.Cu", 4),
            _fmt_segment(tag + ".gf5", 128.5, 115.9, 128.5, 117.5, 0.30, "F.Cu", 1),
            _fmt_segment(tag + ".gf6", 130.5, 115.9, 130.5, 117.5, 0.30, "F.Cu", 1),
        ])
        vias.extend([
            _fmt_via(tag + ".vg5", 128.5, 117.5, 0.6, 0.3, 1),
            _fmt_via(tag + ".vg6", 130.5, 117.5, 0.6, 0.3, 1),
        ])

    z_full = [(102.0, 102.0), (138.0, 102.0), (138.0, 128.0), (102.0, 128.0)]
    gnd_zone = _fmt_zone_copper(tag + ".gndb", 1, "GND", "B.Cu", z_full, filled_polys=[z_full])

    return {
        "pcb": _build_kicad_pcb(
            tag=tag,
            nets=nets,
            footprints=fps,
            segments=segs,
            vias=vias,
            zones=[gnd_zone],
        ),
        "sch": sch,
        "pro": _build_kicad_pro(clearance_mm=0.20),
    }


def make_d8_unknown_fail_closed(defect: bool, *, stackup_only_defect: bool = False) -> Dict[str, str]:
    """D8: Missing stackup + undriven `power_in` UNKNOWN fail-closed + 5V->3.3V domain mismatch."""
    tag = f"d8.{'stk' if stackup_only_defect else ('def' if defect else 'cln')}"
    u1_rail = "+5V" if (defect and not stackup_only_defect) else "+3V3"
    nets = [(1, "GND"), (2, "+3V3"), (3, "TX_SIG")] + ([(4, "+5V")] if u1_rail == "+5V" else [])

    lib_drv = _fmt_lib_symbol(
        "Logic:DriverIC",
        [
            ("1", "VDD", "power_in", -7.62, 2.54, 0),
            ("2", "GND", "power_in", -7.62, -2.54, 0),
            ("3", "OUT", "output", 7.62, 0.0, 180),
        ],
        ref_prefix="U",
    )
    lib_mcu = _fmt_lib_symbol(
        "MCU:MCU3V3",
        [
            ("1", "VDD", "power_in", -7.62, 2.54, 0),
            ("2", "GND", "power_in", -7.62, -2.54, 0),
            ("3", "IN", "input", -7.62, 0.0, 0),
        ],
        ref_prefix="U",
    )
    lib_c = _fmt_lib_symbol(
        "Device:C",
        [("1", "~", "passive", 0.0, 2.54, 270), ("2", "~", "passive", 0.0, -2.54, 90)],
        ref_prefix="C",
    )
    lib_p3v3 = _fmt_lib_symbol("power:+3V3", [("1", "+3V3", "power_in", 0.0, 0.0, 90)], ref_prefix="#PWR", is_power=True)
    lib_p5v = _fmt_lib_symbol("power:+5V", [("1", "+5V", "power_in", 0.0, 0.0, 90)], ref_prefix="#PWR", is_power=True)
    lib_gnd = _fmt_lib_symbol("power:GND", [("1", "GND", "power_in", 0.0, 0.0, 90)], ref_prefix="#PWR", is_power=True)
    lib_pflag = _fmt_lib_symbol("power:PWR_FLAG", [("1", "pwr", "power_out", 0.0, 0.0, 90)], ref_prefix="#FLG", is_power=True)

    u1_s, u1_u = _fmt_sch_symbol(tag + ".su1", "Logic:DriverIC", "U1", "DRV_IC", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", 50.8, 50.8, ["1", "2", "3"])
    u2_s, u2_u = _fmt_sch_symbol(tag + ".su2", "MCU:MCU3V3", "U2", "STM32_3V3", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", 101.6, 50.8, ["1", "2", "3"])
    c1_s, c1_u = _fmt_sch_symbol(tag + ".sc1", "Device:C", "C1", "100nF", "Capacitor_SMD:C_0402_1005Metric", 35.56, 50.8, ["1", "2"])
    c2_s, c2_u = _fmt_sch_symbol(tag + ".sc2", "Device:C", "C2", "100nF", "Capacitor_SMD:C_0402_1005Metric", 116.84, 50.8, ["1", "2"])

    syms = [u1_s, u2_s, c1_s, c2_s]
    wires = [
        # Signal U1.3(58.42,50.80) -> U2.3(93.98,50.80)
        _fmt_wire(tag + ".wsig", 58.42, 50.80, 93.98, 50.80),
        # GND common rail (split cleanly at every tap vertex: 35.56, 43.18, 93.98, 116.84)
        _fmt_wire(tag + ".wg0a", 30.48, 58.42, 35.56, 58.42),
        _fmt_wire(tag + ".wg0b", 35.56, 58.42, 43.18, 58.42),
        _fmt_wire(tag + ".wg0c", 43.18, 58.42, 93.98, 58.42),
        _fmt_wire(tag + ".wg0d", 93.98, 58.42, 116.84, 58.42),
        _fmt_wire(tag + ".wg1", 35.56, 53.34, 35.56, 58.42),
        _fmt_wire(tag + ".wg2", 43.18, 53.34, 43.18, 58.42),
        _fmt_wire(tag + ".wg3", 93.98, 53.34, 93.98, 58.42),
        _fmt_wire(tag + ".wg4", 116.84, 53.34, 116.84, 58.42),
    ]
    pg_s, _ = _fmt_sch_symbol(tag + ".spg", "power:GND", "#PWR01", "GND", "", 35.56, 58.42, ["1"], is_power=True)
    fg_s, _ = _fmt_sch_symbol(tag + ".sfg", "power:PWR_FLAG", "#FLG01", "PWR_FLAG", "", 30.48, 58.42, ["1"], is_power=True)
    syms.extend([pg_s, fg_s])

    if u1_rail == "+3V3":
        # Both U1 and U2 on +3V3, driven by PWR_FLAG (split cleanly at every tap vertex)
        p3_s, _ = _fmt_sch_symbol(tag + ".sp3", "power:+3V3", "#PWR02", "+3V3", "", 35.56, 43.18, ["1"], is_power=True)
        f3_s, _ = _fmt_sch_symbol(tag + ".sf3", "power:PWR_FLAG", "#FLG02", "PWR_FLAG", "", 30.48, 43.18, ["1"], is_power=True)
        syms.extend([p3_s, f3_s])
        wires.extend([
            _fmt_wire(tag + ".w30a", 30.48, 43.18, 35.56, 43.18),
            _fmt_wire(tag + ".w30b", 35.56, 43.18, 43.18, 43.18),
            _fmt_wire(tag + ".w30c", 43.18, 43.18, 93.98, 43.18),
            _fmt_wire(tag + ".w30d", 93.98, 43.18, 116.84, 43.18),
            _fmt_wire(tag + ".w31", 35.56, 43.18, 35.56, 48.26),
            _fmt_wire(tag + ".w32", 43.18, 43.18, 43.18, 48.26),
            _fmt_wire(tag + ".w33", 93.98, 43.18, 93.98, 48.26),
            _fmt_wire(tag + ".w34", 116.84, 43.18, 116.84, 48.26),
        ])
    else:
        # Defect: U1 on +5V (with PWR_FLAG) driving U2 on +3V3 (NO PWR_FLAG -> undriven power_in!)
        p5_s, _ = _fmt_sch_symbol(tag + ".sp5", "power:+5V", "#PWR02", "+5V", "", 35.56, 43.18, ["1"], is_power=True)
        f5_s, _ = _fmt_sch_symbol(tag + ".sf5", "power:PWR_FLAG", "#FLG02", "PWR_FLAG", "", 30.48, 43.18, ["1"], is_power=True)
        p3_s, _ = _fmt_sch_symbol(tag + ".sp3", "power:+3V3", "#PWR03", "+3V3", "", 93.98, 43.18, ["1"], is_power=True)
        syms.extend([p5_s, f5_s, p3_s])
        wires.extend([
            _fmt_wire(tag + ".w50a", 30.48, 43.18, 35.56, 43.18),
            _fmt_wire(tag + ".w50b", 35.56, 43.18, 43.18, 43.18),
            _fmt_wire(tag + ".w51", 35.56, 43.18, 35.56, 48.26),
            _fmt_wire(tag + ".w52", 43.18, 43.18, 43.18, 48.26),
            _fmt_wire(tag + ".w30", 93.98, 43.18, 116.84, 43.18),
            _fmt_wire(tag + ".w31", 93.98, 43.18, 93.98, 48.26),
            _fmt_wire(tag + ".w32", 116.84, 43.18, 116.84, 48.26),
        ])

    labels = [_fmt_label(tag + ".lsig", "TX_SIG", 76.20, 50.80)]
    sch = _build_kicad_sch(
        tag,
        [lib_drv, lib_mcu, lib_c, lib_p3v3, lib_p5v, lib_gnd, lib_pflag],
        syms,
        wires,
        labels,
    )

    u1_pwr_id = 4 if u1_rail == "+5V" else 2
    u1_fp = _fmt_footprint(
        tag + ".u1", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", "U1", "DRV_IC", 108.0, 115.0,
        [
            _fmt_pad(tag + ".u1.1", "1", "smd", "rect", -1.5, -1.5, 0.8, 0.6, u1_pwr_id, u1_rail),
            _fmt_pad(tag + ".u1.2", "2", "smd", "rect", -1.5, 1.5, 0.8, 0.6, 1, "GND"),
            _fmt_pad(tag + ".u1.3", "3", "smd", "rect", 1.5, 0.0, 0.8, 0.6, 3, "TX_SIG"),
        ],
        crtyd_half=(2.2, 2.2), sch_uuid=u1_u,
    )
    u2_fp = _fmt_footprint(
        tag + ".u2", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", "U2", "STM32_3V3", 132.0, 115.0,
        [
            _fmt_pad(tag + ".u2.1", "1", "smd", "rect", 1.5, -1.5, 0.8, 0.6, 2, "+3V3"),
            _fmt_pad(tag + ".u2.2", "2", "smd", "rect", 1.5, 1.5, 0.8, 0.6, 1, "GND"),
            _fmt_pad(tag + ".u2.3", "3", "smd", "rect", -1.5, 0.0, 0.8, 0.6, 3, "TX_SIG"),
        ],
        crtyd_half=(2.2, 2.2), sch_uuid=u2_u,
    )
    c1_fp = _fmt_footprint(
        tag + ".c1", "Capacitor_SMD:C_0402_1005Metric", "C1", "100nF", 105.0, 115.0,
        [
            _fmt_pad(tag + ".c1.1", "1", "smd", "rect", 0.0, -1.0, 0.6, 0.6, u1_pwr_id, u1_rail),
            _fmt_pad(tag + ".c1.2", "2", "smd", "rect", 0.0, 1.0, 0.6, 0.6, 1, "GND"),
        ],
        crtyd_half=(0.6, 1.5), sch_uuid=c1_u,
    )
    c2_fp = _fmt_footprint(
        tag + ".c2", "Capacitor_SMD:C_0402_1005Metric", "C2", "100nF", 135.0, 115.0,
        [
            _fmt_pad(tag + ".c2.1", "1", "smd", "rect", 0.0, -1.0, 0.6, 0.6, 2, "+3V3"),
            _fmt_pad(tag + ".c2.2", "2", "smd", "rect", 0.0, 1.0, 0.6, 0.6, 1, "GND"),
        ],
        crtyd_half=(0.6, 1.5), sch_uuid=c2_u,
    )
    segs = [
        _fmt_segment(tag + ".sig", 109.5, 115.0, 130.5, 115.0, 0.25, "F.Cu", 3),
        _fmt_segment(tag + ".p1", 105.0, 114.0, 106.5, 113.5, 0.30, "F.Cu", u1_pwr_id),
        _fmt_segment(tag + ".p2", 133.5, 113.5, 135.0, 114.0, 0.30, "F.Cu", 2),
        _fmt_segment(tag + ".g1", 105.0, 116.0, 106.5, 116.5, 0.30, "F.Cu", 1),
        _fmt_segment(tag + ".g2", 106.5, 116.5, 106.5, 119.0, 0.30, "F.Cu", 1),
        _fmt_segment(tag + ".g3", 135.0, 116.0, 133.5, 116.5, 0.30, "F.Cu", 1),
        _fmt_segment(tag + ".g4", 133.5, 116.5, 133.5, 119.0, 0.30, "F.Cu", 1),
    ]
    if u1_rail == "+3V3":
        segs.extend([
            _fmt_segment(tag + ".p3", 106.5, 113.5, 106.5, 110.0, 0.30, "F.Cu", 2),
            _fmt_segment(tag + ".p4", 106.5, 110.0, 133.5, 110.0, 0.30, "F.Cu", 2),
            _fmt_segment(tag + ".p5", 133.5, 110.0, 133.5, 113.5, 0.30, "F.Cu", 2),
        ])
    vias = [
        _fmt_via(tag + ".vg1", 106.5, 119.0, 0.6, 0.3, 1),
        _fmt_via(tag + ".vg2", 133.5, 119.0, 0.6, 0.3, 1),
    ]
    z_full = [(102.0, 102.0), (138.0, 102.0), (138.0, 128.0), (102.0, 128.0)]
    gnd_zone = _fmt_zone_copper(tag + ".gndb", 1, "GND", "B.Cu", z_full, filled_polys=[z_full])

    return {
        "pcb": _build_kicad_pcb(
            tag=tag,
            nets=nets,
            footprints=[u1_fp, u2_fp, c1_fp, c2_fp],
            segments=segs,
            vias=vias,
            zones=[gnd_zone],
            include_stackup=not defect,
        ),
        "sch": sch,
        "pro": _build_kicad_pro(clearance_mm=0.20),
    }


def _write_fixture_pair(
    out_dir: pathlib.Path, stem: str, files: Dict[str, str]
) -> Tuple[pathlib.Path, Optional[pathlib.Path]]:
    out_dir.mkdir(parents=True, exist_ok=True)
    pcb_p = out_dir / f"{stem}.kicad_pcb"
    pcb_p.write_text(files["pcb"], encoding="utf-8")
    if "pro" in files:
        (out_dir / f"{stem}.kicad_pro").write_text(files["pro"], encoding="utf-8")
    sch_p: Optional[pathlib.Path] = None
    if "sch" in files:
        sch_p = out_dir / f"{stem}.kicad_sch"
        sch_p.write_text(files["sch"], encoding="utf-8")
    return pcb_p, sch_p


def export_d1_d4_fixtures(dest_dir: pathlib.Path = P9_DEFECTS_DIR) -> Dict[str, Any]:
    """Deterministically write D1-D4 clean+defect KiCad PCB/PRO fixtures for Colab KiCad 10 DRC."""
    dest_dir.mkdir(parents=True, exist_ok=True)
    specs = [
        ("d1_open_ratline", make_d1_open_ratline, ["unconnected_items"]),
        ("d2_clearance_breach", make_d2_clearance_breach, ["clearance"]),
        ("d3_starved_thermal", make_d3_starved_thermal, ["starved_thermal"]),
        ("d4_keepout_mask_bridge", make_d4_keepout_mask_bridge, ["disallow", "solder_mask_bridge"]),
    ]
    entries: List[Dict[str, Any]] = []
    for name, builder, expected_kicad_drc in specs:
        cln_pcb, _ = _write_fixture_pair(dest_dir, f"{name}_clean", builder(False))
        def_pcb, _ = _write_fixture_pair(dest_dir, f"{name}_defect", builder(True))
        entries.append({
            "case": name,
            "expected_kicad10_drc_types": expected_kicad_drc,
            "clean_pcb": cln_pcb.name,
            "clean_pcb_sha256": adapter.sha256_file(cln_pcb),
            "clean_pro": f"{name}_clean.kicad_pro",
            "clean_pro_sha256": adapter.sha256_file(cln_pcb.with_suffix(".kicad_pro")),
            "defect_pcb": def_pcb.name,
            "defect_pcb_sha256": adapter.sha256_file(def_pcb),
            "defect_pro": f"{name}_defect.kicad_pro",
            "defect_pro_sha256": adapter.sha256_file(def_pcb.with_suffix(".kicad_pro")),
        })
    manifest = {
        "schema_version": 1,
        "purpose": "Phase 9 D1-D4 KiCad PCB fixtures for Colab kicad-cli 10.x --refill-zones DRC cross-check",
        "kicad_happy_pinned_commit": adapter.PINNED_COMMIT,
        "fixtures": entries,
    }
    (dest_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def _findings_by_rule(report: Dict[str, Any], rule_ids: Sequence[str], *, min_sev: str = "warning") -> List[Dict[str, Any]]:
    allowed = {"error"} if min_sev == "error" else {"error", "warning"}
    rset = set(rule_ids)
    return [
        f for f in report.get("findings", [])
        if f.get("rule_id") in rset and f.get("severity") in allowed
    ]


# ---------------------------------------------------------------------------
# Test Suite
# ---------------------------------------------------------------------------


class TestP9AdapterAndLiveBoards(unittest.TestCase):
    def test_upstream_pin_and_disposition_table(self) -> None:
        pin = adapter.verify_upstream_pin()
        self.assertTrue(pin["commit_verified"])
        self.assertTrue(pin["working_tree_clean"])
        self.assertEqual(pin["dirty_entries"], [])
        self.assertTrue(pin["script_hashes_verified"])
        self.assertEqual(pin["actual_commit"], "6b9767e19979cdef91631573753b1547efdbeab9")
        self.assertEqual(len(pin["script_sha256s"]), 5)

        # Fail closed on wrong expected commit
        with self.assertRaises(RuntimeError):
            adapter.verify_upstream_pin(expected_commit="0" * 40)

        # Fail closed on script SHA-256 mismatch
        bad_hashes = dict(adapter.EXPECTED_SCRIPT_SHA256S)
        bad_hashes["skills/kicad/scripts/analyze_pcb.py"] = "0" * 64
        with self.assertRaises(RuntimeError):
            adapter.verify_upstream_pin(expected_script_sha256s=bad_hashes)

        # Fail closed on dirty upstream repo (simulated in isolated temp git repo, never touching real ref)
        with tempfile.TemporaryDirectory(prefix="p9_dirty_pin_") as td:
            tdp = pathlib.Path(td)
            subprocess.run(["git", "init", str(tdp)], capture_output=True, check=True)
            subprocess.run(["git", "-C", str(tdp), "config", "user.email", "test@example.com"], check=True)
            subprocess.run(["git", "-C", str(tdp), "config", "user.name", "Test"], check=True)
            rel_hashes: Dict[str, str] = {}
            for rel in adapter.ANALYZER_RELPATHS.values():
                fp = tdp / rel
                fp.parent.mkdir(parents=True, exist_ok=True)
                fp.write_text("# stub\n", encoding="utf-8")
                rel_hashes[rel] = adapter.sha256_file(fp)
            subprocess.run(["git", "-C", str(tdp), "add", "."], check=True)
            subprocess.run(["git", "-C", str(tdp), "commit", "-m", "init"], capture_output=True, check=True)
            head = subprocess.run(
                ["git", "-C", str(tdp), "rev-parse", "HEAD"], capture_output=True, text=True, check=True
            ).stdout.strip()
            # Clean repo with matching HEAD & hashes passes
            ok_pin = adapter.verify_upstream_pin(tdp, expected_commit=head, expected_script_sha256s=rel_hashes)
            self.assertTrue(ok_pin["working_tree_clean"])
            self.assertTrue(ok_pin["script_hashes_verified"])
            # Adding an untracked file must fail closed
            (tdp / "untracked_rogue.py").write_text("x = 1\n", encoding="utf-8")
            with self.assertRaises(RuntimeError):
                adapter.verify_upstream_pin(tdp, expected_commit=head, expected_script_sha256s=rel_hashes)

        disp = adapter.get_disposition_table()
        cats = {d["disposition"] for d in disp}
        self.assertEqual(cats, {"REUSE", "ADAPT", "IMPROVE", "DEFER", "NOT_ADOPTED"})
        for row in disp:
            self.assertTrue(row["modules"])
            self.assertTrue(row["rationale"])

    def test_g4_unknown_protocol_and_stackup_never_hard_defect(self) -> None:
        """G4 probe: unknown USB speed + missing stackup MUST emit UNKNOWN (never HARD_DEFECT / Er=4.5 / 25ps)."""
        findings = adapter._collect_kh_findings(
            {"design_analysis": {"differential_pairs": [
                {"positive": "USB_DP", "negative": "USB_DM", "type": "USB"}
            ]}},
            {"net_lengths": [
                {"net": "USB_DP", "total_length_mm": 18.5},
                {"net": "USB_DM", "total_length_mm": 10.0},
            ]},
            None,
            None,
            {},
        )
        self.assertTrue(findings)
        for f in findings:
            self.assertNotEqual(f["status_tier"], "HARD_DEFECT")
            self.assertNotEqual(f["severity"], "error")
        dp_f = [f for f in findings if f["rule_id"] == "P9-DP-SKEW"]
        self.assertEqual(len(dp_f), 1)
        self.assertEqual(dp_f[0]["status_tier"], "UNKNOWN")
        self.assertIsNone(dp_f[0]["metrics"]["epsilon_r"])
        self.assertIsNone(dp_f[0]["metrics"]["max_skew_ps"])
        self.assertIsNone(dp_f[0]["metrics"]["skew_ps"])
        self.assertIn("explicit_pcb_stackup_er", dp_f[0]["missing_authority"])
        self.assertIn("explicit_protocol_speed_grade_or_skew_budget", dp_f[0]["missing_authority"])

        # With explicit stackup Er AND explicit speed_grade -> MODEL_PROXY (still not HARD_DEFECT)
        findings_exp = adapter._collect_kh_findings(
            {"design_analysis": {"differential_pairs": [
                {"positive": "USB_DP", "negative": "USB_DM", "type": "USB", "speed_grade": "USB_HS"}
            ]}},
            {
                "setup": {"stackup": [{"name": "dielectric 1", "type": "core", "epsilon_r": 4.2}], "stackup_source": "explicit"},
                "net_lengths": [
                    {"net": "USB_DP", "total_length_mm": 18.5},
                    {"net": "USB_DM", "total_length_mm": 10.0},
                ],
            },
            None,
            None,
            {},
        )
        dp_exp = [f for f in findings_exp if f["rule_id"] == "P9-DP-SKEW"]
        self.assertEqual(len(dp_exp), 1)
        self.assertEqual(dp_exp[0]["status_tier"], "MODEL_PROXY")
        self.assertNotEqual(dp_exp[0]["status_tier"], "HARD_DEFECT")
        self.assertAlmostEqual(dp_exp[0]["metrics"]["epsilon_r"], 4.2, places=2)
        self.assertAlmostEqual(dp_exp[0]["metrics"]["max_skew_ps"], 25.0, places=2)

    def test_live_public_boards_lis3dh_dpad_nav(self) -> None:
        boards = [
            ("lis3dh", PHASE7_PUBLIC_BOARDS / "sparkfun_lis3dh_micro" / "SparkFun_LIS3DH_Micro_orig.kicad_pcb"),
            ("dpad", PHASE7_PUBLIC_BOARDS / "sparkfun_qwiic_dpad" / "SparkFun_Qwiic_Directional_Pad_orig.kicad_pcb"),
            ("nav", PHASE7_PUBLIC_BOARDS / "sparkfun_qwiic_nav" / "SparkFun_Qwiic_Navigation_orig.kicad_pcb"),
        ]
        for label, pcb_path in boards:
            with self.subTest(board=label):
                self.assertTrue(pcb_path.is_file(), f"Missing live board: {pcb_path}")
                rep = adapter.analyze_design(pcb_path=pcb_path)
                self.assertTrue(rep["zero_llm"])
                self.assertEqual(rep["verification_tier"], "STATIC_ADAPTER_PLUS_MODEL_PROXY")
                self.assertTrue(rep["upstream"]["commit_verified"])
                self.assertEqual(rep["analyzers"]["pcb"]["returncode"], 0)
                self.assertEqual(rep["analyzers"]["emc"]["returncode"], 0)
                self.assertFalse(rep["analyzers"]["schematic"]["ran"])

                # Missing schematic MUST be explicitly tracked as UNKNOWN, never PASS
                app_map = {a["domain"]: a for a in rep["applicability"]}
                self.assertEqual(app_map["pcb_layout"]["status"], "APPLICABLE")
                self.assertEqual(app_map["stackup_and_impedance"]["status"], "APPLICABLE")
                self.assertEqual(app_map["return_path_gp001"]["status"], "APPLICABLE")
                self.assertEqual(app_map["schematic_erc"]["status"], "UNKNOWN")
                self.assertEqual(app_map["official_kicad10_drc"]["status"], "UNKNOWN")
                self.assertNotEqual(rep["summary"]["overall_status"], "PASS")
                self.assertIn("P9-UNK-SCHEMATIC", rep["summary"]["rule_ids"])

                # Adapter geometric checks must produce 0 false positives on real orig boards
                geom_findings = [f for f in rep["findings"] if f["source"] == "p9_adapter_geom"]
                self.assertEqual(geom_findings, [], f"Unexpected geom findings on {label}: {geom_findings}")

    def test_cli_mode_writes_deterministic_json_report(self) -> None:
        lis3dh = PHASE7_PUBLIC_BOARDS / "sparkfun_lis3dh_micro" / "SparkFun_LIS3DH_Micro_orig.kicad_pcb"
        with tempfile.TemporaryDirectory(prefix="p9_cli_test_") as td:
            out1 = pathlib.Path(td) / "report1.json"
            out2 = pathlib.Path(td) / "report2.json"
            disp_out = pathlib.Path(td) / "disposition.json"

            p1 = subprocess.run(
                [sys.executable, str(ENGINE_DIR / "p9_kicad_happy_adapter.py"), "--pcb", str(lis3dh), "--output", str(out1)],
                capture_output=True, text=True, check=False,
            )
            p2 = subprocess.run(
                [sys.executable, str(ENGINE_DIR / "p9_kicad_happy_adapter.py"), "--pcb", str(lis3dh), "--output", str(out2)],
                capture_output=True, text=True, check=False,
            )
            pd = subprocess.run(
                [sys.executable, str(ENGINE_DIR / "p9_kicad_happy_adapter.py"), "--show-disposition", "--output", str(disp_out)],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(p1.returncode, 0, p1.stderr)
            self.assertEqual(p2.returncode, 0, p2.stderr)
            self.assertEqual(pd.returncode, 0, pd.stderr)

            r1 = json.loads(out1.read_text(encoding="utf-8"))
            r2 = json.loads(out2.read_text(encoding="utf-8"))
            rd = json.loads(disp_out.read_text(encoding="utf-8"))
            self.assertEqual(r1["deterministic_sha256"], r2["deterministic_sha256"])
            self.assertEqual(r1["findings"], r2["findings"])
            self.assertEqual(len(rd["disposition_table"]), 5)


class TestP9IntentionalDefectSuite(unittest.TestCase):
    """8 deterministic clean-vs-defect KiCad fixture pairs (D1-D8)."""

    @classmethod
    def setUpClass(cls) -> None:
        # Save D1-D4 KiCad PCB + PRO fixtures deterministically for Colab KiCad 10 DRC cross-check
        cls.d1_d4_manifest = export_d1_d4_fixtures(P9_DEFECTS_DIR)

    def _run_pair(
        self, name: str, clean_files: Dict[str, str], defect_files: Dict[str, str]
    ) -> Tuple[Dict[str, Any], Dict[str, Any]]:
        with tempfile.TemporaryDirectory(prefix=f"p9_{name}_") as td:
            td_p = pathlib.Path(td)
            cln_pcb, cln_sch = _write_fixture_pair(td_p / "clean", f"{name}_clean", clean_files)
            def_pcb, def_sch = _write_fixture_pair(td_p / "defect", f"{name}_defect", defect_files)
            cln_rep = adapter.analyze_design(pcb_path=cln_pcb, schematic_path=cln_sch)
            def_rep = adapter.analyze_design(pcb_path=def_pcb, schematic_path=def_sch)
            return cln_rep, def_rep

    def test_d1_d4_fixtures_saved_for_colab_kicad10_drc(self) -> None:
        self.assertTrue((P9_DEFECTS_DIR / "manifest.json").is_file())
        self.assertEqual(len(self.d1_d4_manifest["fixtures"]), 4)
        for item in self.d1_d4_manifest["fixtures"]:
            for key in ("clean_pcb", "clean_pro", "defect_pcb", "defect_pro"):
                p = P9_DEFECTS_DIR / item[key]
                self.assertTrue(p.is_file(), f"Missing exported fixture: {p}")
                self.assertGreater(p.stat().st_size, 200)

    def test_d1_open_ratline(self) -> None:
        cln_rep = adapter.analyze_design(pcb_path=P9_DEFECTS_DIR / "d1_open_ratline_clean.kicad_pcb")
        def_rep = adapter.analyze_design(pcb_path=P9_DEFECTS_DIR / "d1_open_ratline_defect.kicad_pcb")

        # Clean control: 0 connectivity/geom defects
        self.assertEqual(_findings_by_rule(cln_rep, ["RT-001", "P9-CONN-001"]), [])
        self.assertEqual([f for f in cln_rep["findings"] if f["source"] == "p9_adapter_geom"], [])

        # Defect: RT-001 catches unrouted SIG_A
        hits = _findings_by_rule(def_rep, ["RT-001"], min_sev="error")
        self.assertTrue(hits, f"Expected RT-001 on D1 defect; got {def_rep['summary']['rule_ids']}")
        self.assertIn("SIG_A", hits[0]["nets"])
        self.assertEqual(set(hits[0]["components"]), {"R1", "R2"})

    def test_d2_clearance_breach(self) -> None:
        cln_rep = adapter.analyze_design(pcb_path=P9_DEFECTS_DIR / "d2_clearance_breach_clean.kicad_pcb")
        def_rep = adapter.analyze_design(pcb_path=P9_DEFECTS_DIR / "d2_clearance_breach_defect.kicad_pcb")

        # Clean control: 0 clearance or geom false positives
        self.assertEqual(_findings_by_rule(cln_rep, ["P9-CLR-001"]), [])
        self.assertEqual([f for f in cln_rep["findings"] if f["source"] == "p9_adapter_geom"], [])

        # Defect: 0.12 mm breach against 0.20 mm rule on R3.1 (SIG_A vs SIG_B)
        hits = _findings_by_rule(def_rep, ["P9-CLR-001"], min_sev="error")
        self.assertTrue(hits, f"Expected P9-CLR-001 on D2 defect; got {def_rep['summary']['rule_ids']}")
        self.assertEqual(set(hits[0]["nets"]), {"SIG_A", "SIG_B"})
        self.assertIn("R3", hits[0]["components"])
        self.assertAlmostEqual(hits[0]["metrics"]["measured_clearance_mm"], 0.12, places=2)
        self.assertAlmostEqual(hits[0]["metrics"]["required_clearance_mm"], 0.20, places=2)

    def test_d3_starved_thermal(self) -> None:
        cln_rep = adapter.analyze_design(pcb_path=P9_DEFECTS_DIR / "d3_starved_thermal_clean.kicad_pcb")
        def_rep = adapter.analyze_design(pcb_path=P9_DEFECTS_DIR / "d3_starved_thermal_defect.kicad_pcb")

        # Clean control: 0 thermal or clearance false positives
        self.assertEqual(_findings_by_rule(cln_rep, ["P9-THM-001", "P9-CLR-001"]), [])
        self.assertEqual([f for f in cln_rep["findings"] if f["source"] == "p9_adapter_geom"], [])

        # Defect: J1.1 has 3/4 spokes blocked (1/4 surviving < 2), with ZERO pad clearance or tracks_crossing!
        thm_hits = _findings_by_rule(def_rep, ["P9-THM-001"], min_sev="error")
        self.assertEqual(len(thm_hits), 1, f"Expected 1 P9-THM-001 on D3 defect; got {thm_hits}")
        self.assertEqual(thm_hits[0]["components"], ["J1"])
        self.assertEqual(thm_hits[0]["nets"], ["GND"])
        self.assertEqual(thm_hits[0]["metrics"]["surviving_spokes"], 1)
        self.assertEqual(thm_hits[0]["metrics"]["blocked_spokes"], 3)
        self.assertEqual(_findings_by_rule(def_rep, ["P9-CLR-001"]), [])
        # Explicitly verify ZERO tracks_crossing contamination between different-net segments on F.Cu
        kh = adapter._load_kh_modules(adapter.DEFAULT_KICAD_HAPPY_DIR)
        d3_board = kh["read_board"](str(P9_DEFECTS_DIR / "d3_starved_thermal_defect.kicad_pcb"))
        segs = d3_board.tracks.get("segments", [])
        for i in range(len(segs)):
            for j in range(i + 1, len(segs)):
                sa, sb = segs[i], segs[j]
                if sa["layer"] != sb["layer"] or sa["net"] == sb["net"]:
                    continue
                d_cc = adapter._segment_to_segment_dist(
                    (float(sa["x1"]), float(sa["y1"])),
                    (float(sa["x2"]), float(sa["y2"])),
                    (float(sb["x1"]), float(sb["y1"])),
                    (float(sb["x2"]), float(sb["y2"])),
                )
                edge_gap = d_cc - (float(sa["width"]) + float(sb["width"])) / 2.0
                self.assertGreaterEqual(
                    edge_gap,
                    0.20 - 1e-4,
                    f"Incidental tracks_crossing/clearance breach in D3 fixture: {sa} vs {sb} (gap={edge_gap:.4f}mm)",
                )

    def test_d4_keepout_and_mask_bridge(self) -> None:
        cln_rep = adapter.analyze_design(pcb_path=P9_DEFECTS_DIR / "d4_keepout_mask_bridge_clean.kicad_pcb")
        def_rep = adapter.analyze_design(pcb_path=P9_DEFECTS_DIR / "d4_keepout_mask_bridge_defect.kicad_pcb")

        # Clean control: 0 keepout or mask-bridge false positives
        self.assertEqual(_findings_by_rule(cln_rep, ["P9-KO-TRACK", "P9-MASK-BRIDGE", "KO-001"]), [])
        self.assertEqual([f for f in cln_rep["findings"] if f["source"] == "p9_adapter_geom"], [])

        # Defect: catches BOTH keepout track entry and F.Mask solder_mask_bridge
        ko_hits = _findings_by_rule(def_rep, ["P9-KO-TRACK"], min_sev="error")
        mb_hits = _findings_by_rule(def_rep, ["P9-MASK-BRIDGE"], min_sev="error")
        self.assertTrue(ko_hits, f"Expected P9-KO-TRACK on D4 defect; got {def_rep['summary']['rule_ids']}")
        self.assertEqual(ko_hits[0]["nets"], ["SIG_A"])
        self.assertEqual(ko_hits[0]["metrics"]["keepout_name"], "KO_RF")
        self.assertTrue(mb_hits, f"Expected P9-MASK-BRIDGE on D4 defect; got {def_rep['summary']['rule_ids']}")
        self.assertTrue(any(set(h["nets"]) == {"SIG_A", "SIG_B"} for h in mb_hits))

    def test_d5_spi_sck_gnd_slot_gp001(self) -> None:
        cln_rep, def_rep = self._run_pair("d5", make_d5_spi_gnd_slot(False), make_d5_spi_gnd_slot(True))

        # Both schematic + PCB + EMC + cross_analysis + cross_verify must succeed
        for rep in (cln_rep, def_rep):
            for k in ("schematic", "pcb", "emc", "cross_analysis", "cross_verify"):
                self.assertEqual(rep["analyzers"][k]["returncode"], 0, f"{k} failed: {rep['analyzers'][k]}")

        # Clean control: unbroken B.Cu GND plane -> 0 GP-001 errors/warnings
        self.assertEqual(_findings_by_rule(cln_rep, ["GP-001"]), [])
        self.assertEqual([f for f in cln_rep["findings"] if f["severity"] == "error"], [])

        # Defect: SPI_SCK crossing 3 mm GND slot triggers kicad-happy GP-001!
        gp_hits = _findings_by_rule(def_rep, ["GP-001"])
        self.assertTrue(gp_hits, f"Expected GP-001 on D5 defect; got {def_rep['summary']['rule_ids']}")
        self.assertTrue(any("SPI_SCK" in h["nets"] for h in gp_hits), f"Expected SPI_SCK in GP-001: {gp_hits}")

    def test_d6_diff_pair_skew_8p5mm(self) -> None:
        cln_rep, def_rep = self._run_pair("d6", make_d6_diff_pair_skew(False), make_d6_diff_pair_skew(True))

        # Clean control: matched USB_DP/USB_DM -> 0 DP-001 / P9-DP-SKEW / CV-DP-001 / errors
        self.assertEqual(_findings_by_rule(cln_rep, ["DP-001", "P9-DP-SKEW", "CV-DP-001"]), [])
        self.assertEqual([f for f in cln_rep["findings"] if f["severity"] == "error"], [])

        # Defect: +8.5 mm skew triggers CV-DP-001 (length mismatch) AND UNKNOWN (never HARD_DEFECT) for unspecified USB speed
        dp_hits = _findings_by_rule(def_rep, ["DP-001", "P9-DP-SKEW"])
        cv_hits = _findings_by_rule(def_rep, ["CV-DP-001"])
        self.assertTrue(dp_hits, f"Expected DP-001/P9-DP-SKEW on D6 defect; got {def_rep['summary']['rule_ids']}")
        self.assertEqual(set(dp_hits[0]["nets"]), {"USB_DP", "USB_DM"})
        self.assertEqual(dp_hits[0]["status_tier"], "UNKNOWN")
        self.assertNotEqual(dp_hits[0]["status_tier"], "HARD_DEFECT")
        self.assertGreater(dp_hits[0].get("metrics", {}).get("skew_ps", 0.0), 25.0)
        self.assertTrue(cv_hits, f"Expected CV-DP-001 on D6 defect; got {def_rep['summary']['rule_ids']}")
        self.assertAlmostEqual(cv_hits[0]["metrics"]["delta_mm"], 8.5, places=1)

    def test_d7_decoupling_and_pdn_degradation(self) -> None:
        cln_rep, def_rep = self._run_pair("d7", make_d7_decoupling_pdn(False), make_d7_decoupling_pdn(True))

        # Clean control: compact buck hot-loop + local multi-decade decoupling -> 0 errors & 0 SW-003/DC/PDN findings
        target_rules = ["SW-003", "DC-001", "DC-002", "PD-001", "PD-002", "CV-DEC-001", "DA-001"]
        self.assertEqual(_findings_by_rule(cln_rep, target_rules), [])
        self.assertEqual([f for f in cln_rep["findings"] if f["severity"] == "error"], [])

        # Defect: catches BOTH buck hot-loop degradation (SW-003) AND decoupling/PDN degradation (DC-001/DC-002/PD-001/PD-002)
        sw_hits = _findings_by_rule(def_rep, ["SW-003"])
        dc_pdn_hits = _findings_by_rule(def_rep, ["DC-001", "DC-002", "PD-001", "PD-002", "CV-DEC-001", "DA-001"])
        self.assertTrue(sw_hits, f"Expected SW-003 hot-loop finding on D7 defect; got {def_rep['findings']}")
        self.assertIn("U1", sw_hits[0]["components"])
        self.assertTrue(dc_pdn_hits, f"Expected decoupling/PDN finding on D7 defect; got {def_rep['findings']}")
        self.assertTrue(
            any("U2" in h["components"] or "U1" in h["components"] for h in dc_pdn_hits),
            f"Expected U1/U2 attribution in D7 decoupling/PDN hits: {dc_pdn_hits}",
        )

    def test_d8_missing_stackup_power_in_unknown_fail_closed(self) -> None:
        cln_rep, def_rep = self._run_pair("d8", make_d8_unknown_fail_closed(False), make_d8_unknown_fail_closed(True))

        # Clean control: explicit stackup, driven +3V3/GND power_in, matching 3.3V domain -> 0 errors & PASS/WARN (not FAIL/UNKNOWN)
        cln_app = {a["domain"]: a for a in cln_rep["applicability"]}
        self.assertEqual(cln_app["stackup_and_impedance"]["status"], "APPLICABLE")
        self.assertEqual(cln_app["schematic_erc"]["status"], "APPLICABLE")
        self.assertEqual(_findings_by_rule(cln_rep, ["P9-UNK-STACKUP", "ERC-PWR-001", "P9-UNK-POWER-IN", "XD-001"]), [])
        self.assertEqual([f for f in cln_rep["findings"] if f["severity"] == "error"], [])

        # Defect: missing stackup -> UNKNOWN fail-closed, undriven +3V3 power_in -> ERC-PWR-001 + P9-UNK-POWER-IN, 5V->3.3V -> XD-001
        def_app = {a["domain"]: a for a in def_rep["applicability"]}
        self.assertEqual(def_app["stackup_and_impedance"]["status"], "UNKNOWN")
        self.assertEqual(def_app["stackup_and_impedance"]["impact"], "SIGN_OFF_BLOCKING")
        self.assertEqual(def_app["power_pin_drive_authority"]["status"], "UNKNOWN")
        self.assertNotEqual(def_rep["summary"]["overall_status"], "PASS")

        self.assertTrue(_findings_by_rule(def_rep, ["P9-UNK-STACKUP"], min_sev="error"))
        erc_hits = _findings_by_rule(def_rep, ["ERC-PWR-001"], min_sev="error")
        self.assertTrue(erc_hits, f"Expected ERC-PWR-001 on D8 defect; got {def_rep['summary']['rule_ids']}")
        self.assertIn("+3V3", erc_hits[0]["nets"])
        self.assertTrue(_findings_by_rule(def_rep, ["P9-UNK-POWER-IN"], min_sev="error"))
        xd_hits = _findings_by_rule(def_rep, ["XD-001"], min_sev="error")
        self.assertTrue(xd_hits, f"Expected XD-001 on D8 defect; got {def_rep['summary']['rule_ids']}")
        self.assertIn("TX_SIG", xd_hits[0]["nets"])
        self.assertEqual(set(xd_hits[0]["components"]), {"U1", "U2"})

        # Standalone missing-stackup-only check: 0 hard defects, yet MUST NOT return PASS -> overall_status == "UNKNOWN"
        with tempfile.TemporaryDirectory(prefix="p9_d8_stk_") as td:
            stk_pcb, stk_sch = _write_fixture_pair(
                pathlib.Path(td), "d8_stackup_only", make_d8_unknown_fail_closed(True, stackup_only_defect=True)
            )
            stk_rep = adapter.analyze_design(pcb_path=stk_pcb, schematic_path=stk_sch)
            self.assertEqual(stk_rep["summary"]["overall_status"], "UNKNOWN")
            self.assertTrue(stk_rep["summary"]["has_signoff_unknown"])
            self.assertIn("P9-UNK-STACKUP", stk_rep["summary"]["rule_ids"])


if __name__ == "__main__":
    unittest.main()
