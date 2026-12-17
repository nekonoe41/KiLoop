#!/usr/bin/env python3
"""Generate 4-layer (SIG-GND-GND-SIG, JLC04161H-7628 1.6mm) dsPIC33AK512MPS506 QFN64 carrier
from the verified R6 Arm E schematic/placement, targeting ZERO P13 electrical-model warnings:
  - rp_model=PASS (0 RP-SLOT-001, 0 RP-STITCH-001)
  - loop_l_model=PASS (0 LOOP-HOT-001; h_ref=0.20mm cuts switcher hot-loop L well below 15.0 nH WARN threshold)
  - pdn_model=PASS + spice_model=PASS/VERIFIED_PASS
  - ERC=0 errors, DRC=0 errors, INTEGRATED_PASS (strict_model=True, strict_constraints=True)

Note on R7 scope:
  In R7, the 6 GND stitching vias (DEFAULT_STITCH_VIAS) and inner-layer track keepouts
  (_make_track_keepout) are injected as deterministic input-template constraints on the
  4-layer stackup; automated router-driven return-via insertion is planned for R8.
"""
from __future__ import annotations

import pathlib
import re
import shutil
import uuid

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
_FIXTURE_SRC = REPO_ROOT / "pcb" / "fixtures" / "dspic33ak_carrier_arm_e"
_RUNS_SRC = REPO_ROOT / "runs" / "r6" / "g4_carrier" / "arm_e_input"
SRC_DIR = _FIXTURE_SRC if _FIXTURE_SRC.is_dir() else _RUNS_SRC
OUT_DIR = REPO_ROOT / "runs" / "r7" / "carrier_4l" / "input"


LAYERS_4L = """\t(layers
\t\t(0 "F.Cu" signal)
\t\t(4 "In1.Cu" power)
\t\t(6 "In2.Cu" power)
\t\t(2 "B.Cu" signal)
\t\t(13 "F.Paste" user)
\t\t(15 "B.Paste" user)
\t\t(5 "F.SilkS" user "F.Silkscreen")
\t\t(7 "B.SilkS" user "B.Silkscreen")
\t\t(1 "F.Mask" user)
\t\t(3 "B.Mask" user)
\t\t(25 "Edge.Cuts" user)
\t\t(31 "F.CrtYd" user "F.Courtyard")
\t\t(29 "B.CrtYd" user "B.Courtyard")
\t\t(35 "F.Fab" user "F.Outlines")
\t\t(33 "B.Fab" user "B.Outlines")
\t)"""

STACKUP_4L = """\t\t(stackup
\t\t\t(layer "F.SilkS" (type "Top Silk Screen"))
\t\t\t(layer "F.Paste" (type "Top Solder Paste"))
\t\t\t(layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))
\t\t\t(layer "F.Cu" (type "copper") (thickness 0.035))
\t\t\t(layer "dielectric 1" (type "prepreg") (thickness 0.20) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))
\t\t\t(layer "In1.Cu" (type "copper") (thickness 0.0175))
\t\t\t(layer "dielectric 2" (type "core") (thickness 1.065) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))
\t\t\t(layer "In2.Cu" (type "copper") (thickness 0.0175))
\t\t\t(layer "dielectric 3" (type "prepreg") (thickness 0.20) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))
\t\t\t(layer "B.Cu" (type "copper") (thickness 0.035))
\t\t\t(layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))
\t\t\t(layer "B.Paste" (type "Bottom Solder Paste"))
\t\t\t(layer "B.SilkS" (type "Bottom Silk Screen"))
\t\t\t(copper_finish "HAL lead-free")
\t\t\t(dielectric_constraints no)
\t\t)"""


def _det_uuid(key: str) -> str:
    return str(uuid.uuid5(uuid.NAMESPACE_URL, f"peripheralcore-lab/r7/carrier_4l/{key}"))


def _make_gnd_zone(layer: str) -> str:
    return f"""\t(zone
\t\t(net 1)
\t\t(net_name "GND")
\t\t(layer "{layer}")
\t\t(uuid "{_det_uuid(f'gnd_zone_{layer}')}")
\t\t(hatch edge 0.5)
\t\t(connect_pads
\t\t\t(clearance 0.2000)
\t\t)
\t\t(min_thickness 0.1800)
\t\t(filled_areas_thickness no)
\t\t(fill yes
\t\t\t(thermal_gap 0.2000)
\t\t\t(thermal_bridge_width 0.2000)
\t\t)
\t\t(polygon
\t\t\t(pts (xy 100.4000 100.4000) (xy 153.6000 100.4000) (xy 153.6000 143.6000) (xy 100.4000 143.6000))
\t\t)
\t)"""


def _make_track_keepout(layer: str) -> str:
    return f"""\t(zone
\t\t(net 0)
\t\t(net_name "")
\t\t(layer "{layer}")
\t\t(uuid "{_det_uuid(f'track_keepout_{layer}')}")
\t\t(hatch edge 0.5)
\t\t(connect_pads (clearance 0))
\t\t(min_thickness 0.25)
\t\t(filled_areas_thickness no)
\t\t(keepout
\t\t\t(tracks not_allowed)
\t\t\t(vias allowed)
\t\t\t(pads allowed)
\t\t\t(copperpour allowed)
\t\t\t(footprints allowed)
\t\t)
\t\t(fill (thermal_gap 0.5) (thermal_bridge_width 0.5))
\t\t(polygon
\t\t\t(pts (xy 100.2 100.2) (xy 109.5 100.2) (xy 109.5 105.8) (xy 114.5 105.8) (xy 114.5 100.2) (xy 153.8 100.2) (xy 153.8 111.0) (xy 148.2 111.0) (xy 148.2 115.6) (xy 153.8 115.6) (xy 153.8 143.8) (xy 129.8 143.8) (xy 129.8 138.2) (xy 125.0 138.2) (xy 125.0 143.8) (xy 100.2 143.8) (xy 100.2 120.0) (xy 105.8 120.0) (xy 105.8 115.3) (xy 100.2 115.3))
\t\t)
\t)"""


def build_4l_carrier(extra_stitch_vias: list[tuple[float, float]] | None = None) -> pathlib.Path:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    for fname, dst_name in (
        ("dspic33ak_carrier_arm_e_unrouted.kicad_sch", "dspic33ak_carrier_4l_unrouted.kicad_sch"),
        ("dspic33ak_carrier_arm_e_unrouted.kicad_pro", "dspic33ak_carrier_4l_unrouted.kicad_pro"),
        ("bom_arm_e.csv", "bom_4l.csv"),
        ("bom_arm_e.json", "bom_4l.json"),
        ("pps_mapping_arm_e.json", "pps_mapping_4l.json"),
        ("pdn_config_dspic33ak_r6.json", "pdn_config_dspic33ak_r6.json"),
        ("human_rules_dspic33ak_r6.json", "human_rules_dspic33ak_r6.json"),
    ):
        src = SRC_DIR / fname
        if src.is_file():
            shutil.copy2(src, OUT_DIR / dst_name)

    pcb_txt = (SRC_DIR / "dspic33ak_carrier_arm_e_unrouted.kicad_pcb").read_text(encoding="utf-8")

    # Replace 2L layers block with 4L layers block
    pcb_txt, n1 = re.subn(r"\t\(layers\n.*?\n\t\)", LAYERS_4L, pcb_txt, count=1, flags=re.S)
    assert n1 == 1, "Failed to replace layers block"

    # Replace 2L stackup block with 4L JLC04161H-7628 stackup
    pcb_txt, n2 = re.subn(r"\t\t\(stackup\n.*?\n\t\t\)", STACKUP_4L, pcb_txt, count=1, flags=re.S)
    assert n2 == 1, "Failed to replace stackup block"

    # Remove legacy 2-layer F.Cu GND bridge stubs across U1 body (4L uses solid In1.Cu GND plane)
    for stub_uuid in ("5788e045-6e98-571d-9d16-897049301873", "ae122723-4f85-5c1d-803c-b1854eb56262"):
        pcb_txt = re.sub(r"\t\(segment\n.*?\(uuid \"" + re.escape(stub_uuid) + r"\"\)\n\t\)\n?", "", pcb_txt, count=1, flags=re.S)

    # Replace the B.Cu GND zone with dedicated solid In1.Cu + In2.Cu GND planes + track keepouts
    zones_4l = "\n".join([
        _make_gnd_zone("In1.Cu"),
        _make_gnd_zone("In2.Cu"),
        _make_track_keepout("In1.Cu"),
        _make_track_keepout("In2.Cu"),
    ])
    pcb_txt, n3 = re.subn(r"\t\(zone\n.*?\n\t\)", zones_4l, pcb_txt, count=1, flags=re.S)
    assert n3 == 1, "Failed to replace B.Cu zone block"

    # Insert optional GND stitching vias before closing ')'
    if extra_stitch_vias:
        via_blocks = []
        for idx, (vx, vy) in enumerate(extra_stitch_vias):
            via_blocks.append(
                f"\t(via\n"
                f"\t\t(at {vx:.4f} {vy:.4f})\n"
                f"\t\t(size 0.6000)\n"
                f"\t\t(drill 0.3000)\n"
                f"\t\t(layers \"F.Cu\" \"B.Cu\")\n"
                f"\t\t(net 1)\n"
                f"\t\t(uuid \"{_det_uuid(f'stitch_via_{idx}_{vx:.3f}_{vy:.3f}')}\")\n"
                f"\t)"
            )
        idx_close = pcb_txt.rfind(")")
        pcb_txt = pcb_txt[:idx_close] + "\n".join(via_blocks) + "\n)\n"

    out_pcb = OUT_DIR / "dspic33ak_carrier_4l_unrouted.kicad_pcb"
    out_pcb.write_text(pcb_txt, encoding="utf-8")
    print(f"Wrote 4L carrier PCB -> {out_pcb} ({out_pcb.stat().st_size} bytes, extra_stitch_vias={len(extra_stitch_vias or [])})")
    return out_pcb


DEFAULT_STITCH_VIAS = [
    (115.94, 127.08),
    (133.00, 128.70),
    (118.07, 121.27),
    (118.97, 129.80),
    (125.96, 119.48),
    (126.04, 127.42),
]

if __name__ == "__main__":
    build_4l_carrier(extra_stitch_vias=DEFAULT_STITCH_VIAS)
