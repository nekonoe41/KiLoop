#!/usr/bin/env python3
"""Generate 3 publication-grade SVG + PNG figures from verified r6-freeze-v3 primary evidence."""

from __future__ import annotations

import json
import math
import os
import pathlib
import re
import tarfile
import tempfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.path import Path as MplPath
import numpy as np

REPO = pathlib.Path(__file__).resolve().parents[1]
ASSETS = REPO / "pcb" / "phase9_15" / "assets"
ASSETS.mkdir(parents=True, exist_ok=True)
PREVIEW_DIR = pathlib.Path(os.environ.get("R6_FIG_PREVIEW_DIR", str(REPO / "runs" / "r6" / "fig_previews")))
PREVIEW_DIR.mkdir(parents=True, exist_ok=True)

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 9.5,
    "axes.titlesize": 11,
    "axes.titleweight": "bold",
    "axes.edgecolor": "#334155",
    "axes.linewidth": 0.9,
    "svg.fonttype": "none",
})



def compact_svg(svg_path: pathlib.Path) -> None:
    """Compact matplotlib SVG path coordinates to 1 decimal without touching text labels."""
    s = svg_path.read_text(encoding="utf-8")
    def _compact_d(m):
        d = re.sub(r'\s+', ' ', m.group(1)).strip()
        d = re.sub(r'(\d+\.\d)\d+', r'\1', d)
        d = re.sub(r'(\d+)\.0(?=[ ,]|$)', r'\1', d)
        return f'd="{d}"'
    s = re.sub(r'd="([^"]+)"', _compact_d, s)
    s = re.sub(r'<!--.*?-->', '', s, flags=re.DOTALL)
    s = "\n".join(line.strip() for line in s.splitlines() if line.strip()) + "\n"
    svg_path.write_text(s, encoding="utf-8")


def parse_kicad_pcb_segments_and_outline(pcb_text: str):
    """Extract net names, Edge.Cuts bbox, and (x1,y1,x2,y2,layer,net_name) segments."""
    nets = {}
    for m in re.finditer(r'\(net\s+(\d+)\s+"([^"]*)"\)', pcb_text):
        nets[int(m.group(1))] = m.group(2)

    segs = []
    seg_re = re.compile(
        r'\(segment\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\)'
        r'.*?\(layer\s+"([^"]+)"\).*?\(net\s+(\d+)\)',
        re.DOTALL,
    )
    for m in seg_re.finditer(pcb_text):
        x1, y1, x2, y2 = map(float, m.groups()[:4])
        layer = m.group(5)
        net_id = int(m.group(6))
        segs.append((x1, y1, x2, y2, layer, nets.get(net_id, "")))

    xs, ys = [], []
    for m in re.finditer(r'\(gr_rect\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\).*?\(layer\s+"Edge\.Cuts"\)', pcb_text, re.DOTALL):
        x1, y1, x2, y2 = map(float, m.groups())
        xs.extend([x1, x2])
        ys.extend([y1, y2])
    if not xs:
        for s in segs:
            xs.extend([s[0], s[2]])
            ys.extend([s[1], s[3]])
    bbox = (min(xs), min(ys), max(xs), max(ys)) if xs else (0, 0, 50, 50)
    return bbox, segs


def make_fig1_g4():
    """Fig 1: Arm A (GATE_FAIL) vs Arm E (INTEGRATED_PASS) real copper + PDN impedance curve."""
    tar_p = REPO / "runs" / "r6" / "colab_out" / "r6_g4_out.tar.gz"
    with tarfile.open(tar_p, "r:gz") as tf:
        pcb_a = tf.extractfile("arm_a/pipeline_run/photon/routed_dspic33ak_carrier_arm_a_s42.kicad_pcb").read().decode("utf-8")
        pcb_e = tf.extractfile("arm_e/pipeline_run/photon/routed_dspic33ak_carrier_arm_e_s42.kicad_pcb").read().decode("utf-8")

    bbox_a, segs_a = parse_kicad_pcb_segments_and_outline(pcb_a)
    bbox_e, segs_e = parse_kicad_pcb_segments_and_outline(pcb_e)

    fig, axes = plt.subplots(1, 3, figsize=(14.2, 4.7), dpi=160, gridspec_kw={"width_ratios": [1.0, 1.0, 1.15]})
    fig.patch.set_facecolor("#ffffff")

    def draw_board(ax, bbox, segs, title, badge_text, badge_color):
        ax.set_facecolor("#0f172a")
        x0, y0, x1, y1 = bbox
        rect = patches.Rectangle((x0, y0), x1 - x0, y1 - y0, linewidth=1.4, edgecolor="#94a3b8", facecolor="#1e293b", zorder=1)
        ax.add_patch(rect)
        def add_layer_path(seg_list, color, lw, alpha, zorder):
            if not seg_list:
                return
            # Merge collinear contiguous grid segments into compact polylines
            merged = []
            for sx1, sy1, sx2, sy2 in seg_list:
                p1 = (round(sx1, 1), round(sy1, 1))
                p2 = (round(sx2, 1), round(sy2, 1))
                if p1 == p2:
                    continue
                if merged and merged[-1][1] == p1:
                    a, b = merged[-1]
                    # Check collinearity: (b-a) x (p2-b) == 0
                    dx1, dy1 = b[0] - a[0], b[1] - a[1]
                    dx2, dy2 = p2[0] - b[0], p2[1] - b[1]
                    if abs(dx1 * dy2 - dy1 * dx2) < 1e-3 and (dx1 * dx2 + dy1 * dy2) >= 0:
                        merged[-1] = (a, p2)
                        continue
                merged.append((p1, p2))
            verts, codes = [], []
            prev_end = None
            for p1, p2 in merged:
                if prev_end == p1:
                    verts.append(p2)
                    codes.append(MplPath.LINETO)
                else:
                    verts.append(p1)
                    verts.append(p2)
                    codes.append(MplPath.MOVETO)
                    codes.append(MplPath.LINETO)
                prev_end = p2
            if verts:
                ax.add_patch(patches.PathPatch(MplPath(verts, codes), facecolor="none", edgecolor=color, lw=lw, alpha=alpha, zorder=zorder))

        bcu = [(sx1, sy1, sx2, sy2) for sx1, sy1, sx2, sy2, layer, net in segs if layer == "B.Cu" and "SPI1_SCK" not in net]
        fcu = [(sx1, sy1, sx2, sy2) for sx1, sy1, sx2, sy2, layer, net in segs if layer == "F.Cu" and "SPI1_SCK" not in net]
        clk = [(sx1, sy1, sx2, sy2) for sx1, sy1, sx2, sy2, layer, net in segs if "SPI1_SCK" in net]
        add_layer_path(bcu, "#38bdf8", 0.8, 0.65, 2)
        add_layer_path(fcu, "#f87171", 0.9, 0.82, 3)
        add_layer_path(clk, "#facc15", 2.3, 1.0, 5)

        pad = 2.2
        ax.set_xlim(x0 - pad, x1 + pad)
        ax.set_ylim(y1 + pad, y0 - pad)
        ax.set_aspect("equal", adjustable="box")
        ax.set_title(title, fontsize=10.5, pad=8, color="#0f172a")
        ax.set_xlabel("X (mm)", fontsize=8.5, color="#334155")
        ax.set_ylabel("Y (mm)", fontsize=8.5, color="#334155")
        ax.tick_params(labelsize=8, colors="#475569")
        ax.text(
            0.03, 0.96, badge_text, transform=ax.transAxes, va="top", ha="left",
            fontsize=8.2, fontweight="bold", color="#ffffff",
            bbox=dict(boxstyle="round,pad=0.35", facecolor=badge_color, edgecolor="none", alpha=0.95),
            zorder=10,
        )

    draw_board(
        axes[0], bbox_a, segs_a,
        "Arm A: Baseline Placement\n(rp=FAIL, loop=FAIL)",
        "GATE_FAIL (rc=1)", "#dc2626",
    )
    draw_board(
        axes[1], bbox_e, segs_e,
        "Arm E: Co-Design + 2L Clock RP Guard\n(pdn=PASS, spice=VERIFIED_PASS)",
        "INTEGRATED_PASS (rc=0)", "#15803d",
    )

    # Legend inside Arm E bottom-right
    legend_elems = [
        plt.Line2D([0], [0], color="#f87171", lw=1.4, label="F.Cu"),
        plt.Line2D([0], [0], color="#38bdf8", lw=1.4, label="B.Cu"),
        plt.Line2D([0], [0], color="#facc15", lw=2.4, label="SPI1_SCK"),
    ]
    axes[1].legend(handles=legend_elems, loc="lower right", fontsize=7.5, framealpha=0.88, facecolor="#0f172a", labelcolor="#f8fafc", edgecolor="#475569")

    # Right panel: Real PDN |Z(f)| comparison (100nF single-cap audit counterexample vs 10uF+100nF VDDCORE)
    ax_p = axes[2]
    ax_p.set_facecolor("#f8fafc")
    freqs = np.logspace(5, 8, 85)  # 100 kHz to 100 MHz
    w = 2.0 * np.pi * freqs

    def z_rlc(c_f, esr_ohm, esl_h):
        return esr_ohm + 1j * (w * esl_h - 1.0 / (w * c_f))

    # G2 audit counterexample: single 100nF (ESR=15mOhm, ESL=0.6nH -> |Z| at 1 MHz = 1.588 Ohm)
    z_100n = np.abs(z_rlc(100e-9, 0.015, 0.6e-9))
    # Arm E VDDCORE: 10uF (7.8uF eff @ 1.1V, ESR=10mOhm, ESL=0.8nH) || 100nF (0.098uF, ESR=15mOhm, ESL=0.5nH)
    y_arm_e = 1.0 / z_rlc(7.8e-6, 0.010, 0.8e-9) + 1.0 / z_rlc(98e-9, 0.015, 0.5e-9)
    z_arm_e = np.abs(1.0 / y_arm_e)

    ax_p.loglog(freqs / 1e6, z_100n, color="#dc2626", lw=2.0, label="Single 100 nF (Audit Counterexample)")
    ax_p.loglog(freqs / 1e6, z_arm_e, color="#15803d", lw=2.2, label="Arm E VDDCORE (10 uF + 100 nF)")
    ax_p.axhline(0.10, color="#0f172a", ls="--", lw=1.2, label="Z_target = 0.10 Ohm (Audit Ref)")
    ax_p.axhline(0.55, color="#2563eb", ls=":", lw=1.3, label="Z_target = 0.55 Ohm (VDDCORE 5%/0.1A)")

    ax_p.scatter([1.0], [1.58785], color="#dc2626", s=38, zorder=6)
    ax_p.annotate(
        "1.588 Ohm @ 1 MHz\n(FAIL; inverted band -> BLOCKED)",
        xy=(1.0, 1.588), xytext=(2.0, 3.2),
        fontsize=7.6, color="#991b1b", fontweight="bold",
        arrowprops=dict(arrowstyle="->", color="#dc2626", lw=1.0),
    )

    ax_p.set_title("PDN Impedance Model (MODEL_LUMPED_PROXY)\n100 kHz – 100 MHz Evaluation Band", fontsize=10.5, pad=8, color="#0f172a")
    ax_p.set_xlabel("Frequency (MHz)", fontsize=8.5, color="#334155")
    ax_p.set_ylabel("|Z(f)| (Ohm)", fontsize=8.5, color="#334155")
    ax_p.set_xlim(0.1, 100.0)
    ax_p.set_ylim(0.005, 30.0)
    ax_p.minorticks_off()
    ax_p.grid(True, which="major", ls="-", alpha=0.35, color="#94a3b8")
    ax_p.legend(loc="lower right", fontsize=7.3, framealpha=0.92)
    ax_p.tick_params(labelsize=8)

    fig.suptitle("KiLoop R6 (r6-freeze-v3): dsPIC33AK512MPS506 Carrier Co-Design & PDN Verification (KiCad 10.0.9 + ngspice-42)", fontsize=11.5, fontweight="bold", y=0.99, color="#0f172a")
    fig.tight_layout(rect=[0, 0, 1, 0.94])

    svg_p = ASSETS / "fig1_g4_arm_a_vs_arm_e_pdn.svg"
    png_p = PREVIEW_DIR / "fig1_g4_arm_a_vs_arm_e_pdn.png"
    fig.savefig(svg_p, format="svg")
    compact_svg(svg_p)
    fig.savefig(png_p, format="png", dpi=160)
    plt.close(fig)
    print(f"Saved {svg_p} ({svg_p.stat().st_size} B)")


def make_fig2_g5_g6():
    """Fig 2: G6-Unseen 6 OSS boards + G5 Focus 3 & SparkFun-5 verified KiCad 10.0.9 DRC metrics."""
    g5 = json.loads((REPO / "pcb/phase9_15/r6_evidence/g5_combined_summary.json").read_text())
    g6 = json.loads((REPO / "pcb/phase9_15/r6_evidence/g6_unseen_combined_summary.json").read_text())

    fig, axes = plt.subplots(1, 2, figsize=(13.6, 4.8), dpi=160, gridspec_kw={"width_ratios": [1.35, 1.0]})
    fig.patch.set_facecolor("#ffffff")

    # Left: G6-Unseen per-board mean unconnected (R5 vs R6) across 3 seeds
    boards = [
        ("r6_u1_fader_buddy", "u1 fader_buddy\n(2L)"),
        ("r6_u2_wio_sx1262", "u2 wio_sx1262\n(2L)"),
        ("r6_u3_sf_stc31", "u3 sf_stc31\n(2L, 3/3 PASS)"),
        ("r6_u4_can_bus_analyzer", "u4 can_bus\n(4L)"),
        ("r6_u5_mcu_datalogger", "u5 datalogger\n(4L)"),
        ("r6_u6_stepper_controller", "u6 stepper\n(4L)"),
    ]
    r5_vals, r6_vals = [], []
    for bid, _ in boards:
        r5_u = [r["unconnected"] for r in g6["rows"] if r["board_id"] == bid and r["arm"] == "r5_adaptive"]
        r6_u = [r["unconnected"] for r in g6["rows"] if r["board_id"] == bid and r["arm"] == "r6_improved"]
        r5_vals.append(sum(r5_u) / len(r5_u))
        r6_vals.append(sum(r6_u) / len(r6_u))

    x = np.arange(len(boards))
    w = 0.36
    ax0 = axes[0]
    ax0.set_facecolor("#f8fafc")
    b1 = ax0.bar(x - w / 2, r5_vals, w, color="#94a3b8", edgecolor="#475569", label="r5_adaptive (total: 600 unconn, 3 new DRC)")
    b2 = ax0.bar(x + w / 2, r6_vals, w, color="#2563eb", edgecolor="#1e3a8a", label="r6_improved (total: 176 unconn, 0 new DRC)")

    for rect in b1:
        h = rect.get_height()
        ax0.text(rect.get_x() + rect.get_width() / 2, h + 2.2, f"{h:.0f}", ha="center", va="bottom", fontsize=7.8, color="#475569")
    for rect in b2:
        h = rect.get_height()
        lbl = f"{h:.1f}" if h % 1 else f"{h:.0f}"
        ax0.text(rect.get_x() + rect.get_width() / 2, h + 2.2, lbl, ha="center", va="bottom", fontsize=7.8, fontweight="bold", color="#1e3a8a")

    ax0.set_xticks(x)
    ax0.set_xticklabels([lbl for _, lbl in boards], fontsize=8.2)
    ax0.set_ylabel("Mean Unconnected Items (3 seeds, 60s budget)", fontsize=8.8)
    ax0.set_ylim(0, 158)
    ax0.set_title("G6-Unseen 6 Licensed OSS Boards (18 runs/arm)\n-70.7% Unconnected, 0/18 New DRC Errors, 0 Regressions", fontsize=10.3, pad=8)
    ax0.grid(axis="y", alpha=0.3, color="#94a3b8")
    ax0.legend(loc="upper left", fontsize=8.0, framealpha=0.95)

    # Callout badge
    ax0.text(
        0.52, 0.72,
        "0 / 18 New DRC Errors (-100%)\nfader_buddy custom-pad: 44 -> 0\nClosed Pass: 3/18 (open R7 target)",
        transform=ax0.transAxes, fontsize=7.9, color="#0f172a",
        bbox=dict(boxstyle="round,pad=0.4", facecolor="#dbeafe", edgecolor="#2563eb", lw=1.0),
    )

    # Right: G5 Focus 3 (seed 42) + SparkFun-5 callout
    ax1 = axes[1]
    ax1.set_facecolor("#f8fafc")
    f3_labels = ["r4_u2_stcc4\n(2L, New DRC)", "r4_u5_im19\n(4L, Unconn)", "r4_u6_antmicro_m2\n(4L, Unconn)"]
    f3_r5 = [16, 19, 93]
    f3_r6 = [0, 3, 21]
    xf = np.arange(len(f3_labels))
    bf1 = ax1.bar(xf - w / 2, f3_r5, w, color="#94a3b8", edgecolor="#475569", label="r5_adaptive (0/3 PASS)")
    bf2 = ax1.bar(xf + w / 2, f3_r6, w, color="#15803d", edgecolor="#14532d", label="r6_improved (stcc4 0/0 PASS)")

    for rect in bf1:
        h = rect.get_height()
        ax1.text(rect.get_x() + rect.get_width() / 2, h + 1.8, f"{h:.0f}", ha="center", va="bottom", fontsize=8.2, color="#475569")
    for idx, rect in enumerate(bf2):
        h = rect.get_height()
        txt = "0 (PASS)" if idx == 0 else f"{h:.0f}"
        ax1.text(rect.get_x() + rect.get_width() / 2, h + 1.8, txt, ha="center", va="bottom", fontsize=8.2, fontweight="bold", color="#14532d")

    ax1.set_xticks(xf)
    ax1.set_xticklabels(f3_labels, fontsize=8.3)
    ax1.set_ylabel("Violations / Unconnected Count (seed 42)", fontsize=8.8)
    ax1.set_ylim(0, 112)
    ax1.set_title("G5 Focus 3 & SparkFun-5 (Official KiCad 10.0.9 DRC)\nSparkFun-5: 15/15 CLOSED PASS (incl. qwiic_nav)", fontsize=10.3, pad=8)
    ax1.grid(axis="y", alpha=0.3, color="#94a3b8")
    ax1.legend(loc="upper left", fontsize=8.0, framealpha=0.95)

    ax1.text(
        0.04, 0.66,
        "SparkFun-5 x 3 seeds (7, 42, 73):\n15 / 15 CLOSED PASS (new=0, unconn=0)\n- bmv080, lis3dh, dpad, bmi330, qwiic_nav",
        transform=ax1.transAxes, fontsize=7.9, color="#14532d",
        bbox=dict(boxstyle="round,pad=0.4", facecolor="#dcfce7", edgecolor="#16a34a", lw=1.0),
    )

    fig.suptitle("KiLoop R6 (r6-freeze-v3): Official KiCad 10.0.9 DRC Routing Capability Benchmarks", fontsize=11.5, fontweight="bold", y=0.99, color="#0f172a")
    fig.tight_layout(rect=[0, 0, 1, 0.94])

    svg_p = ASSETS / "fig2_g5_g6_unseen_benchmark.svg"
    png_p = PREVIEW_DIR / "fig2_g5_g6_unseen_benchmark.png"
    fig.savefig(svg_p, format="svg")
    compact_svg(svg_p)
    fig.savefig(png_p, format="png", dpi=160)
    plt.close(fig)
    print(f"Saved {svg_p} ({svg_p.stat().st_size} B)")


def make_fig3_p0_matrix():
    """Fig 3: P0 Anti-False-PASS Counterexample Matrix (R5/Naive vs R6 strict_model=True)."""
    rows = [
        ("G1", "ngspice missing (SKIPPED_NO_SIMULATOR)", "FALSE PASS", "BLOCKED / FAIL", "Separated execution & verification states"),
        ("G2", "VDDCORE missing caps / parasitic model", "FALSE PASS (0 UNKNOWN)", "BLOCKED / UNKNOWN", "Unified rail authority (sch+IC+specs+planes)"),
        ("G2", "PDN inverted or out-of-band freq range", "target_exceeded=False", "ValueError / BLOCKED", "Strict schema, NaN/Inf, band & hash checks"),
        ("G3", "Unconnected same-net THT / NPTH near GND slot", "FALSE PASS (masked)", "RP-SLOT-001 FAIL", "Topology-verified signal-terminating THT only"),
        ("G3", "Incomplete routed path / ambiguous VIN-GND", "Zero-parasitic PASS", "UNKNOWN (fail-closed)", "Device-model pin authority & path completeness"),
    ]

    fig, ax = plt.subplots(figsize=(13.2, 4.3), dpi=160)
    fig.patch.set_facecolor("#ffffff")
    ax.axis("off")
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 100)

    ax.text(50, 95, "KiLoop R6 (G1–G3): Audited P0 Anti-False-PASS Matrix (strict_model=True)", ha="center", va="top", fontsize=12, fontweight="bold", color="#0f172a")
    ax.text(50, 88.5, "Verified by test_p13_electrical_engine.py + test_cli.py (31/31 OK), test_r6_p0_gates.py (9/9 OK), and Independent Read-Only Audit", ha="center", va="top", fontsize=8.8, color="#475569")

    cols = [(1, 6, "Gate"), (7.5, 31, "Audited Counterexample"), (39, 17, "R5 / Naive Behavior"), (56.5, 17, "R6 (strict_model=True)"), (74, 25, "Structural Fix")]
    y_hdr = 74
    for cx, cw, title in cols:
        rect = patches.FancyBboxPatch((cx, y_hdr), cw, 9.5, boxstyle="round,pad=0.3", facecolor="#1e293b", edgecolor="none")
        ax.add_patch(rect)
        ax.text(cx + cw / 2, y_hdr + 4.75, title, ha="center", va="center", fontsize=8.8, fontweight="bold", color="#f8fafc")

    row_h = 11.5
    gap = 1.6
    for i, (gate, scenario, old_v, new_v, fix) in enumerate(rows):
        y = y_hdr - (i + 1) * (row_h + gap)
        bg = "#f8fafc" if i % 2 == 0 else "#f1f5f9"
        vals = [
            (1, 6, gate, bg, "#0f172a", "bold", "center"),
            (7.5, 31, scenario, bg, "#0f172a", "normal", "left"),
            (39, 17, old_v, "#fee2e2", "#991b1b", "bold", "center"),
            (56.5, 17, new_v, "#dcfce7", "#14532d", "bold", "center"),
            (74, 25, fix, bg, "#334155", "normal", "left"),
        ]
        for cx, cw, txt, fc, tc, fw, ha in vals:
            rect = patches.FancyBboxPatch((cx, y), cw, row_h, boxstyle="round,pad=0.25", facecolor=fc, edgecolor="#cbd5e1", lw=0.7)
            ax.add_patch(rect)
            tx = cx + 0.9 if ha == "left" else cx + cw / 2
            ax.text(tx, y + row_h / 2, txt, ha=ha, va="center", fontsize=8.1, fontweight=fw, color=tc)

    ax.text(50, 2.0, "Model Tier Boundary: MODEL_LUMPED_PROXY (analytical/model proxy only; never physical SI/PI/EMI or fabrication sign-off).", ha="center", va="bottom", fontsize=8.2, style="italic", color="#64748b")

    fig.tight_layout(pad=0.4)
    svg_p = ASSETS / "fig3_p0_false_pass_matrix.svg"
    png_p = PREVIEW_DIR / "fig3_p0_false_pass_matrix.png"
    fig.savefig(svg_p, format="svg")
    compact_svg(svg_p)
    fig.savefig(png_p, format="png", dpi=160)
    plt.close(fig)
    print(f"Saved {svg_p} ({svg_p.stat().st_size} B)")


if __name__ == "__main__":
    make_fig1_g4()
    make_fig2_g5_g6()
    make_fig3_p0_matrix()
