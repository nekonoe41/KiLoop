#!/usr/bin/env python3
"""Fast unit tests for Phase 10 PCB Router (`pcb/engine/p10_router.py`).

Verifies:
  1. Step 10.1 thermal guard expands `F&B.Cu` zones on `sparkfun_qwiic_dpad` and
     catches `starved_thermal` on `J5.1` (`GND`) when foreign tracks sever spokes
     (while same-net tracks do not falsely trigger).
  2. Step 10.2a `PadRasterCache` produces bit-identical track and via obstacle masks
     compared against the uncached upstream reference loop on `sparkfun_lis3dh_micro`.
  3. Step 10.2d dominance-safe CP-SAT pruning and conflict clique cover invariants.
  4. Canonical filename stem invariants across all 5 SparkFun boards & modes.
  5. Clean 100% route with `0` Python DRC violations and `0` starved thermals on
     `sparkfun_lis3dh_micro` via `adaptive_photon_none` (input SHA-256 unchanged).
"""
from __future__ import annotations

import json
import pathlib
import shutil
import sys
import tempfile
import unittest
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

ENGINE_DIR = pathlib.Path(__file__).resolve().parent
LAB_ROOT = ENGINE_DIR.parent.parent
if str(LAB_ROOT) not in sys.path:
    sys.path.insert(0, str(LAB_ROOT))

from pcb.engine import cli  # noqa: E402
from pcb.engine import p10_router as p10  # noqa: E402


class TestP10ThermalGuard(unittest.TestCase):
    def test_j5_starved_thermal_caught_on_qwiic_dpad(self) -> None:
        pcb_path, pro_path = p10.resolve_board_inputs("sparkfun_qwiic_dpad")
        board = p10.load_kicad_board("sparkfun_qwiic_dpad", str(pcb_path), str(pro_path))

        tctx = p10.build_thermal_guard_context(board)
        self.assertGreaterEqual(len(tctx.zones), 1)

        j5_groups = [g for g in tctx.groups if g.pad.ref == "J5" and str(g.pad.pad_num) == "1"]
        self.assertEqual(len(j5_groups), 2, "Expected J5.1 GND thermal groups on both F.Cu and B.Cu")
        self.assertEqual({g.layer for g in j5_groups}, {"F.Cu", "B.Cu"})

        # Baseline unrouted board has 0 starved thermals
        clean = p10.check_starved_thermals(board, segments=[], vias=[], ctx=tctx)
        self.assertEqual(clean["py_starved_thermal"], 0)

        # Sever 2 of the 3 statically open spokes on J5.1 F.Cu using foreign-net tracks -> surviving < 2
        f_grp = next(g for g in j5_groups if g.layer == "F.Cu")
        self.assertEqual(len(f_grp.open_spokes), 3)
        foreign_segs = []
        for sp in f_grp.open_spokes[:2]:
            lx, ly = sp.landing_pt
            # Short perpendicular foreign trace right across the spoke landing point
            foreign_segs.append(
                p10.TrackSeg(
                    net_name="SW_Up",
                    layer="F.Cu",
                    x0=lx - 0.15,
                    y0=ly - 0.15,
                    x1=lx + 0.15,
                    y1=ly + 0.15,
                    width=0.254,
                )
            )

        starved = p10.check_starved_thermals(board, segments=foreign_segs, vias=[], ctx=tctx)
        self.assertGreaterEqual(starved["py_starved_thermal"], 1)
        j5_hits = [
            v
            for v in starved["py_starved_thermal_details"]
            if v["pad"] == "J5.1" and v["layer"] == "F.Cu" and v["net"] == "GND"
        ]
        self.assertEqual(len(j5_hits), 1, f"Expected J5.1 F.Cu starved_thermal hit, got: {starved}")
        self.assertEqual(j5_hits[0]["type"], "starved_thermal")
        self.assertLess(j5_hits[0]["surviving_spokes"], j5_hits[0]["min_spokes"])

        # Same-net (GND) segments at identical coordinates must NOT starve thermal spokes
        same_net_segs = [
            p10.TrackSeg(
                net_name="GND",
                layer=s.layer,
                x0=s.x0,
                y0=s.y0,
                x1=s.x1,
                y1=s.y1,
                width=s.width,
            )
            for s in foreign_segs
        ]
        same_net_res = p10.check_starved_thermals(board, segments=same_net_segs, vias=[], ctx=tctx)
        self.assertEqual(same_net_res["py_starved_thermal"], 0)


class TestP10PadRasterCacheAndSpeedupInvariants(unittest.TestCase):
    def test_pad_raster_cache_bit_identical_legality(self) -> None:
        pcb_path, pro_path = p10.resolve_board_inputs("sparkfun_lis3dh_micro")
        board = p10.load_kicad_board("sparkfun_lis3dh_micro", str(pcb_path), str(pro_path))

        ref_masks = p10.compute_net_pad_masks_comparison(board, use_cache=False)
        cached_masks = p10.compute_net_pad_masks_comparison(board, use_cache=True)

        self.assertGreater(len(ref_masks), 0)
        self.assertEqual(set(ref_masks.keys()), set(cached_masks.keys()))
        for net_name in sorted(ref_masks.keys()):
            ref_tr, ref_vi = ref_masks[net_name]
            c_tr, c_vi = cached_masks[net_name]
            self.assertTrue(
                np.array_equal(ref_tr, c_tr),
                f"Track obstacle raster mismatch for net {net_name}",
            )
            self.assertTrue(
                np.array_equal(ref_vi, c_vi),
                f"Via obstacle raster mismatch for net {net_name}",
            )

    def test_dominance_pruning_and_clique_cover_legality(self) -> None:
        # Subnet 0 has 3 candidates:
        #   0: cost=10, conflicts={(1,0)}, spoke_blocks=empty
        #   1: cost=15, conflicts={(1,0),(1,1)}, spoke_blocks=empty -> strictly dominated by 0
        #   2: cost=12, conflicts=empty, spoke_blocks={(0,1)} -> NOT dominated (distinct conflict/spoke set)
        # Candidate tuple layout in p10_router: (segs, vias, cost)
        cand_pool = [
            [([], [], 10.0), ([], [], 15.0), ([], [], 12.0)],
            [([], [], 8.0), ([], [], 9.0)],
        ]
        conflict_adj = {
            (0, 0): {(1, 0)},
            (1, 0): {(0, 0), (0, 1)},
            (0, 1): {(1, 0), (1, 1)},
            (1, 1): {(0, 1)},
            (0, 2): set(),
        }
        spoke_blocks = [
            [frozenset(), frozenset(), frozenset({1})],
            [frozenset(), frozenset()],
        ]
        active_per_sub, dom_map, pruned = p10.dominance_prune_candidates(2, cand_pool, conflict_adj, spoke_blocks)
        self.assertEqual(pruned, 1)
        self.assertEqual(active_per_sub[0], [0, 2])
        self.assertEqual(dom_map[(0, 1)], 0)

        active_nodes = {(si, ci) for si, cis in enumerate(active_per_sub) for ci in cis}
        cliques = p10.cover_conflicts_with_cliques(active_nodes, conflict_adj)
        # Every conflict edge among active nodes must appear in at least one clique
        for u in active_nodes:
            for v in conflict_adj.get(u, ()):
                if v in active_nodes and u < v:
                    self.assertTrue(
                        any(u in cl and v in cl for cl in cliques),
                        f"Conflict edge ({u}, {v}) not covered by cliques",
                    )

    def test_filename_canonicalization_all_boards_and_modes(self) -> None:
        with tempfile.TemporaryDirectory(prefix="p10_stem_") as td:
            out_dir = pathlib.Path(td)
            for bid in p10.ALL_BOARDS:
                upcb, _upro = p10.resolve_board_inputs(bid)
                for mode in p10.SUPPORTED_MODES:
                    rpcb = p10.routed_pcb_path(out_dir, mode, bid, 42)
                    self.assertEqual(rpcb, out_dir / mode / f"routed_{bid}_s42.kicad_pcb")
                    base_cid, out_cid = p10.verify_filename_canonicalization(bid, upcb, rpcb)
                    self.assertEqual(base_cid, out_cid)


class TestP10CleanRouteLis3dh(unittest.TestCase):
    def test_clean_route_on_sparkfun_lis3dh_micro(self) -> None:
        pcb_path, pro_path = p10.resolve_board_inputs("sparkfun_lis3dh_micro")
        sha_before = p10.sha256_file(pcb_path)
        board = p10.load_kicad_board("sparkfun_lis3dh_micro", str(pcb_path), str(pro_path))

        segs, vias, meta = p10.route_board_p10(
            board,
            mode="adaptive_photon_none",
            seed=42,
            config=p10.P10Config(),
            wall_budget_s=120.0,
        )
        self.assertTrue(meta["within_wall_budget"])
        self.assertEqual(meta["signal_subnets_routed"], meta["signal_subnets_total"])

        with tempfile.TemporaryDirectory(prefix="p10_lis3dh_") as td:
            out_pcb = p10.routed_pcb_path(pathlib.Path(td), "adaptive_photon_none", "sparkfun_lis3dh_micro", 42)
            out_pcb.parent.mkdir(parents=True, exist_ok=True)
            out_pro = p10.routed_pro_path(out_pcb)
            p10.write_routed_kicad_pcb(board, segs, vias, str(out_pcb))
            shutil.copyfile(pro_path, out_pro)

            drc = p10.run_independent_drc_p10(str(out_pcb), str(out_pro), "sparkfun_lis3dh_micro", check_thermal=True)
            self.assertEqual(drc["routed_connections"], drc["total_connections"])
            self.assertEqual(drc["independent_python_drc_violations"], 0)
            self.assertEqual(drc["py_starved_thermal"], 0)

        # Input PCB must remain completely immutable
        self.assertEqual(p10.sha256_file(pcb_path), sha_before)


def _write_synthetic_board(
    td: pathlib.Path,
    *,
    name: str = "synth_g3",
    min_clearance: float = 0.127,
    default_clearance: float = 0.127,
    hole_clearance: float = 0.25,
    hole_to_hole: float = 0.25,
    tenting: Tuple[str, ...] = ("front", "back"),
    pad_to_mask_clearance: float = 0.0,
    solder_mask_min_width: float = 0.0,
    extra_classes: Optional[List[Dict[str, Any]]] = None,
    netclass_assignments: Optional[Dict[str, str]] = None,
    pads_sexpr: str = "",
    segs_sexpr: str = "",
    vias_sexpr: str = "",
) -> Tuple[pathlib.Path, pathlib.Path]:
    tent_tok = (" ".join(tenting)) if tenting else ""
    tent_sexpr = f"    (tenting {tent_tok})\n" if tent_tok else ""
    pcb_text = f"""(kicad_pcb (version 20240108) (generator pcbnew)
  (layers
    (0 "F.Cu" signal)
    (31 "B.Cu" signal)
    (44 "Edge.Cuts" user)
  )
  (setup
    (pad_to_mask_clearance {pad_to_mask_clearance})
    (solder_mask_min_width {solder_mask_min_width})
{tent_sexpr}  )
  (net 0 "")
  (net 1 "NET_A")
  (net 2 "NET_B")
  (net 3 "NET_C")
  (gr_rect (start 0 0) (end 20 20) (stroke (width 0.1)) (layer "Edge.Cuts"))
{pads_sexpr}
{segs_sexpr}
{vias_sexpr}
)
"""
    classes: List[Dict[str, Any]] = [
        {
            "name": "Default",
            "clearance": default_clearance,
            "track_width": 0.15,
            "via_diameter": 0.45,
            "via_drill": 0.20,
        }
    ]
    if extra_classes:
        classes.extend(extra_classes)

    pro_obj: Dict[str, Any] = {
        "board": {
            "design_settings": {
                "rules": {
                    "min_clearance": min_clearance,
                    "min_track_width": 0.127,
                    "min_via_diameter": 0.40,
                    "min_through_hole_diameter": 0.20,
                    "min_via_annular_width": 0.075,
                    "min_hole_clearance": hole_clearance,
                    "min_hole_to_hole": hole_to_hole,
                    "min_copper_edge_clearance": 0.25,
                    "solder_mask_min_width": solder_mask_min_width,
                }
            }
        },
        "net_settings": {
            "classes": classes,
            "netclass_assignments": netclass_assignments or {},
        },
    }
    pcb_p = td / f"{name}.kicad_pcb"
    pro_p = td / f"{name}.kicad_pro"
    pcb_p.write_text(pcb_text, encoding="utf-8")
    pro_p.write_text(json.dumps(pro_obj, indent=2), encoding="utf-8")
    return pcb_p, pro_p


class TestP10G3RuleFidelityAndFallback(unittest.TestCase):
    """Mandatory G3 tests: via-via hole_clearance vs hole_to_hole, different-dia vias,
    same/foreign net, via-pad, netclass vs global clearance, HARD constraints, official DRC fallback."""

    def test_g3_via_via_hole_clearance_vs_hole_to_hole_thresholds_and_same_vs_foreign(self) -> None:
        # Equal-size vias: sz=0.45, dr=0.25, clr=0.127, hole_clearance=0.25, hole_to_hole=0.25
        #   d_hh  = 0.5*(0.25+0.25) + 0.25 = 0.500
        #   d_cu  = 0.5*(0.45+0.45) + 0.127 = 0.577
        #   d_hc  = 0.5*0.25 + 0.5*0.45 + 0.25 = 0.600  <-- dominates BOTH d_hh and d_cu!
        ctx = p10.BoardRuleContext(
            min_clearance=0.127,
            min_track_width=0.15,
            min_via_diameter=0.40,
            min_through_hole_diameter=0.20,
            min_via_annular_width=0.075,
            hole_clearance=0.25,
            hole_to_hole=0.25,
            copper_edge_clearance=0.25,
            default_clearance=0.127,
            default_track_width=0.15,
            default_via_diameter=0.45,
            default_via_drill=0.25,
            tenting_front=True,
            tenting_back=True,
        )
        req_foreign = p10.via_via_required_distance("NET_A", 0.45, 0.25, "NET_B", 0.45, 0.25, ctx)
        req_same = p10.via_via_required_distance("NET_A", 0.45, 0.25, "NET_A", 0.45, 0.25, ctx)
        self.assertAlmostEqual(req_foreign, 0.600, places=6)
        self.assertAlmostEqual(req_same, 0.500, places=6)

        with tempfile.TemporaryDirectory(prefix="p10_g3_vv_") as td:
            td_p = pathlib.Path(td)

            # Foreign-net via-via: below (0.590) -> FAIL hole_clearance; equal (0.600) & above (0.610) -> PASS
            for label, dist, expect_hc_fail in (("below", 0.590, True), ("equal", 0.600, False), ("above", 0.610, False)):
                vias_s = (
                    f'  (via (at 5.0 5.0) (size 0.45) (drill 0.25) (layers "F.Cu" "B.Cu") (net 1))\n'
                    f'  (via (at {5.0 + dist:.4f} 5.0) (size 0.45) (drill 0.25) (layers "F.Cu" "B.Cu") (net 2))\n'
                )
                pcb_p, pro_p = _write_synthetic_board(td_p, name=f"vv_foreign_{label}", vias_sexpr=vias_s)
                drc = p10.run_independent_drc_p10(str(pcb_p), str(pro_p), f"vv_foreign_{label}", check_thermal=False)
                if expect_hc_fail:
                    self.assertGreater(drc["hole_clearance_violations"], 0, f"Expected hole_clearance fail at d={dist}")
                    self.assertTrue(any("hole_clearance:via_via" in v for v in drc["independent_python_drc_sample"]))
                else:
                    self.assertEqual(drc["independent_python_drc_violations"], 0, f"Unexpected DRC fail at d={dist}: {drc['independent_python_drc_sample']}")

            # Same-net via-via: at d=0.550 (> d_hh=0.500, < d_hc=0.600) -> PASS; at d=0.490 (< d_hh=0.500) -> FAIL
            vias_same_ok = (
                '  (via (at 5.0 5.0) (size 0.45) (drill 0.25) (layers "F.Cu" "B.Cu") (net 1))\n'
                '  (via (at 5.5500 5.0) (size 0.45) (drill 0.25) (layers "F.Cu" "B.Cu") (net 1))\n'
            )
            pcb_ok, pro_ok = _write_synthetic_board(td_p, name="vv_same_ok", vias_sexpr=vias_same_ok)
            drc_same_ok = p10.run_independent_drc_p10(str(pcb_ok), str(pro_ok), "vv_same_ok", check_thermal=False)
            self.assertEqual(drc_same_ok["independent_python_drc_violations"], 0)

            vias_same_bad = (
                '  (via (at 5.0 5.0) (size 0.45) (drill 0.25) (layers "F.Cu" "B.Cu") (net 1))\n'
                '  (via (at 5.4900 5.0) (size 0.45) (drill 0.25) (layers "F.Cu" "B.Cu") (net 1))\n'
            )
            pcb_bad, pro_bad = _write_synthetic_board(td_p, name="vv_same_bad", vias_sexpr=vias_same_bad)
            drc_same_bad = p10.run_independent_drc_p10(str(pcb_bad), str(pro_bad), "vv_same_bad", check_thermal=False)
            self.assertGreater(drc_same_bad["independent_python_drc_violations"], 0)
            self.assertTrue(any("via_hole_to_hole_samenet" in v for v in drc_same_bad["independent_python_drc_sample"]))

    def test_g3_different_diameter_vias_asymmetric_hole_clearance(self) -> None:
        # v1=(size=0.45, drill=0.20), v2=(size=0.80, drill=0.40), clr=0.127, hc=0.30, h2h=0.25
        #   d_hh  = 0.10 + 0.20 + 0.25 = 0.550
        #   d_cu  = 0.225 + 0.40 + 0.127 = 0.752
        #   d_hc1 (v1 hole -> v2 cu) = 0.10 + 0.40 + 0.30 = 0.800  <-- binding!
        #   d_hc2 (v2 hole -> v1 cu) = 0.20 + 0.225 + 0.30 = 0.725
        ctx = p10.BoardRuleContext(
            min_clearance=0.127,
            min_track_width=0.15,
            min_via_diameter=0.40,
            min_through_hole_diameter=0.20,
            min_via_annular_width=0.075,
            hole_clearance=0.30,
            hole_to_hole=0.25,
            copper_edge_clearance=0.25,
            default_clearance=0.127,
            default_track_width=0.15,
            default_via_diameter=0.45,
            default_via_drill=0.20,
            tenting_front=True,
            tenting_back=True,
        )
        req_ab = p10.via_via_required_distance("NET_A", 0.45, 0.20, "NET_B", 0.80, 0.40, ctx)
        req_ba = p10.via_via_required_distance("NET_B", 0.80, 0.40, "NET_A", 0.45, 0.20, ctx)
        self.assertAlmostEqual(req_ab, 0.800, places=6)
        self.assertAlmostEqual(req_ba, 0.800, places=6)

        with tempfile.TemporaryDirectory(prefix="p10_g3_diffdia_") as td:
            td_p = pathlib.Path(td)
            for order_tag, v_pair in (
                ("small_big", ((0.45, 0.20, 1), (0.80, 0.40, 2))),
                ("big_small", ((0.80, 0.40, 2), (0.45, 0.20, 1))),
            ):
                for dist, expect_fail in ((0.785, True), (0.800, False), (0.815, False)):
                    vias_s = (
                        f'  (via (at 5.0 5.0) (size {v_pair[0][0]}) (drill {v_pair[0][1]}) (layers "F.Cu" "B.Cu") (net {v_pair[0][2]}))\n'
                        f'  (via (at {5.0 + dist:.4f} 5.0) (size {v_pair[1][0]}) (drill {v_pair[1][1]}) (layers "F.Cu" "B.Cu") (net {v_pair[1][2]}))\n'
                    )
                    pcb_p, pro_p = _write_synthetic_board(
                        td_p,
                        name=f"dd_{order_tag}_{int(dist * 1000)}",
                        hole_clearance=0.30,
                        hole_to_hole=0.25,
                        vias_sexpr=vias_s,
                    )
                    drc = p10.run_independent_drc_p10(str(pcb_p), str(pro_p), pcb_p.stem, check_thermal=False)
                    if expect_fail:
                        self.assertGreater(drc["hole_clearance_violations"], 0, f"Expected fail for {order_tag} d={dist}")
                    else:
                        self.assertEqual(drc["independent_python_drc_violations"], 0, f"Unexpected fail for {order_tag} d={dist}: {drc['independent_python_drc_sample']}")

    def test_g3_via_pad_hole_clearance_hole_to_hole_and_mask_bridge(self) -> None:
        # 1. Foreign SMD pad at (5.0, 5.0), size 1.0x1.0 (edge at x=5.5).
        #    Via NET_B: sz=0.45 (r=0.225), dr=0.25 (r=0.125), clr=0.127, hole_clearance=0.30.
        #    req_cu    = 0.225 + 0.127 = 0.352
        #    req_vhole = 0.125 + 0.300 = 0.425  <-- dominates!
        #    So via at x = 5.5 + 0.400 = 5.900 violates hole_clearance:via_hole_to_pad,
        #    while via at x = 5.5 + 0.435 = 5.935 passes!
        with tempfile.TemporaryDirectory(prefix="p10_g3_vp_") as td:
            td_p = pathlib.Path(td)
            smd_pad = (
                '  (footprint "Test:SMD" (layer "F.Cu") (at 5.0 5.0)\n'
                '    (pad "1" smd rect (at 0 0) (size 1.0 1.0) (layers "F.Cu" "F.Mask") (net 1 "NET_A"))\n'
                '  )\n'
            )
            via_bad = '  (via (at 5.9000 5.0) (size 0.45) (drill 0.25) (layers "F.Cu" "B.Cu") (net 2))\n'
            via_ok = '  (via (at 5.9350 5.0) (size 0.45) (drill 0.25) (layers "F.Cu" "B.Cu") (net 2))\n'

            p_bad, pr_bad = _write_synthetic_board(
                td_p, name="vp_smd_bad", hole_clearance=0.30, pads_sexpr=smd_pad, vias_sexpr=via_bad
            )
            d_bad = p10.run_independent_drc_p10(str(p_bad), str(pr_bad), "vp_smd_bad", check_thermal=False)
            self.assertGreater(d_bad["hole_clearance_violations"], 0)
            self.assertTrue(any("hole_clearance:via_hole_to_pad" in v for v in d_bad["independent_python_drc_sample"]))

            p_ok, pr_ok = _write_synthetic_board(
                td_p, name="vp_smd_ok", hole_clearance=0.30, pads_sexpr=smd_pad, vias_sexpr=via_ok
            )
            d_ok = p10.run_independent_drc_p10(str(p_ok), str(pr_ok), "vp_smd_ok", check_thermal=False)
            self.assertEqual(d_ok["independent_python_drc_violations"], 0, f"Unexpected fail: {d_ok['independent_python_drc_sample']}")

            # 2. Same-net PTH pad (drill=0.80) vs via (drill=0.25) with hole_to_hole=0.25 -> req_drill=0.775
            pth_pad = (
                '  (footprint "Test:PTH" (layer "F.Cu") (at 5.0 5.0)\n'
                '    (pad "1" thru_hole circle (at 0 0) (size 1.4 1.4) (drill 0.8) (layers "*.Cu" "*.Mask") (net 1 "NET_A"))\n'
                '  )\n'
            )
            p_pth_bad, pr_pth_bad = _write_synthetic_board(
                td_p,
                name="vp_pth_same_bad",
                pads_sexpr=pth_pad,
                vias_sexpr='  (via (at 5.7500 5.0) (size 0.45) (drill 0.25) (layers "F.Cu" "B.Cu") (net 1))\n',
            )
            d_pth_bad = p10.run_independent_drc_p10(str(p_pth_bad), str(pr_pth_bad), "vp_pth_same_bad", check_thermal=False)
            self.assertTrue(any("via_pad_h2h_samenet" in v for v in d_pth_bad["independent_python_drc_sample"]))

            p_pth_ok, pr_pth_ok = _write_synthetic_board(
                td_p,
                name="vp_pth_same_ok",
                pads_sexpr=pth_pad,
                vias_sexpr='  (via (at 5.7900 5.0) (size 0.45) (drill 0.25) (layers "F.Cu" "B.Cu") (net 1))\n',
            )
            d_pth_ok = p10.run_independent_drc_p10(str(p_pth_ok), str(pr_pth_ok), "vp_pth_same_ok", check_thermal=False)
            self.assertEqual(d_pth_ok["independent_python_drc_violations"], 0)

            # 3. Untented via near foreign SMD pad triggers solder_mask_bridge when mask web is insufficient
            p_mb, pr_mb = _write_synthetic_board(
                td_p,
                name="vp_mask_bridge",
                hole_clearance=0.25,
                tenting=(),
                pad_to_mask_clearance=0.05,
                solder_mask_min_width=0.15,
                pads_sexpr=smd_pad,
                # via edge dist = 0.435, req_mb = 0.225 + 0.05 + 0.05 + 0.15 = 0.475 -> fails solder_mask_bridge!
                vias_sexpr=via_ok,
            )
            d_mb = p10.run_independent_drc_p10(str(p_mb), str(pr_mb), "vp_mask_bridge", check_thermal=False)
            self.assertGreater(d_mb["solder_mask_bridge_violations"], 0)

    def test_g3_netclass_clearance_01524_vs_global_0127(self) -> None:
        with tempfile.TemporaryDirectory(prefix="p10_g3_nc_") as td:
            td_p = pathlib.Path(td)
            # Case A: Default netclass clearance=0.1524 > global min_clearance=0.127 (must NEVER downgrade to 0.127!)
            # Two segments of width 0.20, center distance 0.340 -> edge gap = 0.140 (between 0.127 and 0.1524)
            segs_gap_014 = (
                '  (segment (start 2.0 5.0) (end 10.0 5.0) (width 0.20) (layer "F.Cu") (net 1))\n'
                '  (segment (start 2.0 5.3400) (end 10.0 5.3400) (width 0.20) (layer "F.Cu") (net 2))\n'
            )
            pcb_def, pro_def = _write_synthetic_board(
                td_p,
                name="nc_default_01524",
                min_clearance=0.127,
                default_clearance=0.1524,
                segs_sexpr=segs_gap_014,
            )
            b_def = p10.load_kicad_board("nc_default_01524", str(pcb_def), str(pro_def))
            ctx_def = p10.get_board_rule_context(b_def)
            self.assertAlmostEqual(ctx_def.base_clearance(), 0.1524, places=6)
            drc_def = p10.run_independent_drc_p10(str(pcb_def), str(pro_def), "nc_default_01524", check_thermal=False)
            self.assertGreater(drc_def["independent_python_drc_violations"], 0)
            self.assertTrue(any("seg_seg_clr" in v for v in drc_def["independent_python_drc_sample"]))

            # Case B: Named netclass "Special" (clearance=0.1524) assigned ONLY to NET_A while Default & global = 0.127
            # NET_A vs NET_B at gap 0.140 -> FAIL; NET_B vs NET_C at gap 0.140 -> PASS
            segs_bc_gap_014 = (
                '  (segment (start 2.0 5.0) (end 10.0 5.0) (width 0.20) (layer "F.Cu") (net 2))\n'
                '  (segment (start 2.0 5.3400) (end 10.0 5.3400) (width 0.20) (layer "F.Cu") (net 3))\n'
            )
            extra_cls = [{"name": "Special", "clearance": 0.1524, "track_width": 0.15, "via_diameter": 0.45, "via_drill": 0.20}]
            assign = {"NET_A": "Special"}

            pcb_ab, pro_ab = _write_synthetic_board(
                td_p,
                name="nc_named_ab",
                min_clearance=0.127,
                default_clearance=0.127,
                extra_classes=extra_cls,
                netclass_assignments=assign,
                segs_sexpr=segs_gap_014,
            )
            b_ab = p10.load_kicad_board("nc_named_ab", str(pcb_ab), str(pro_ab))
            ctx_ab = p10.get_board_rule_context(b_ab)
            self.assertAlmostEqual(ctx_ab.net_clearance("NET_A"), 0.1524, places=6)
            self.assertAlmostEqual(ctx_ab.net_clearance("NET_B"), 0.127, places=6)
            self.assertAlmostEqual(ctx_ab.pair_clearance("NET_A", "NET_B"), 0.1524, places=6)
            self.assertAlmostEqual(ctx_ab.pair_clearance("NET_B", "NET_C"), 0.127, places=6)
            drc_ab = p10.run_independent_drc_p10(str(pcb_ab), str(pro_ab), "nc_named_ab", check_thermal=False)
            self.assertGreater(drc_ab["independent_python_drc_violations"], 0)

            pcb_bc, pro_bc = _write_synthetic_board(
                td_p,
                name="nc_named_bc",
                min_clearance=0.127,
                default_clearance=0.127,
                extra_classes=extra_cls,
                netclass_assignments=assign,
                segs_sexpr=segs_bc_gap_014,
            )
            drc_bc = p10.run_independent_drc_p10(str(pcb_bc), str(pro_bc), "nc_named_bc", check_thermal=False)
            self.assertEqual(drc_bc["independent_python_drc_violations"], 0)

    def test_g3_hard_constraints_change_route_and_block_unsupported(self) -> None:
        pcb_path, pro_path = p10.resolve_board_inputs("sparkfun_lis3dh_micro")
        board = p10.load_kicad_board("sparkfun_lis3dh_micro", str(pcb_path), str(pro_path))

        # 1. Supported HARD constraints (Phase 11 constraints.json schema) actively change routed widths/clearances
        target_net = "SDA"
        hard_doc = {
            "constraints": {
                "hard": [
                    {
                        "constraint_type": "net_track_width_min",
                        "nets": [target_net],
                        "parameters": {"min_width_mm": 0.30},
                    },
                    {
                        "constraint_type": "board_min_clearance",
                        "parameters": {"min_clearance_mm": 0.18},
                    },
                ]
            }
        }
        segs, vias, meta = p10.route_board_p10(
            board,
            mode="photon",
            seed=42,
            config=p10.P10Config(),
            wall_budget_s=60.0,
            hard_constraints=hard_doc,
        )
        self.assertTrue(meta.get("hard_constraints_applied"))
        sda_segs = [s for s in segs if s.net_name == target_net]
        self.assertGreater(len(sda_segs), 0, "Expected routed segments on SDA")
        self.assertTrue(
            all(s.width >= 0.30 - 1e-6 for s in sda_segs),
            f"HARD width constraint not enforced on SDA: {[s.width for s in sda_segs]}",
        )
        with tempfile.TemporaryDirectory(prefix="p10_g3_hard_") as td:
            out_pcb = pathlib.Path(td) / "routed_sparkfun_lis3dh_micro_s42.kicad_pcb"
            out_pro = out_pcb.with_suffix(".kicad_pro")
            p10.write_routed_kicad_pcb(board, segs, vias, str(out_pcb))
            shutil.copyfile(pro_path, out_pro)
            drc = p10.run_independent_drc_p10(
                str(out_pcb), str(out_pro), "sparkfun_lis3dh_micro", check_thermal=True, hard_constraints=hard_doc
            )
            self.assertEqual(drc["independent_python_drc_violations"], 0, f"HARD DRC violations: {drc['independent_python_drc_sample']}")

        # 2. Unsupported HARD constraint MUST fail closed (UnsupportedHardConstraintError in router, RC_BLOCKED in CLI)
        unsupported_doc = {
            "constraints": {
                "hard": [
                    {
                        "constraint_type": "differential_pair_skew_ps",
                        "nets": ["D+", "D-"],
                        "parameters": {"max_skew_ps": 10.0},
                    }
                ]
            }
        }
        with self.assertRaises(p10.UnsupportedHardConstraintError):
            p10.route_board_p10(board, mode="photon", seed=42, hard_constraints=unsupported_doc)

        with self.assertRaises(p10.UnsupportedHardConstraintError):
            p10.compile_router_hard_constraints({"unknown_hard_rule_key": 1.0})

        with tempfile.TemporaryDirectory(prefix="p10_g3_unsup_cli_") as td:
            rc, man, rp_out = cli.run_route(
                out_dir=pathlib.Path(td),
                board_id="sparkfun_lis3dh_micro",
                method="photon",
                seed=42,
                hard_constraints=unsupported_doc,
            )
            self.assertEqual(rc, cli.RC_BLOCKED)
            self.assertIsNone(rp_out)
            self.assertEqual(man["status"], "BLOCKED")
            self.assertTrue(any("unsupported_hard_constraint" in r for r in man["reasons"]))

    def test_g3_official_drc_validator_triggers_fallback_when_pydrc_clean(self) -> None:
        pcb_path, pro_path = p10.resolve_board_inputs("sparkfun_lis3dh_micro")
        board = p10.load_kicad_board("sparkfun_lis3dh_micro", str(pcb_path), str(pro_path))

        calls: List[Tuple[pathlib.Path, float]] = []

        def mock_official_validator(cand_pcb: pathlib.Path, _cand_pro: pathlib.Path, rem_s: float) -> Dict[str, Any]:
            calls.append((cand_pcb, rem_s))
            if len(calls) == 1:
                # Simulate KiCad catching a violation that pyDRC missed on attempt 1 (PHOTON)
                return {
                    "closed_pass": False,
                    "status": "GATE_FAIL",
                    "new_errors": 1,
                    "unconnected": 0,
                    "fail_reasons": ["injected_kicad_only_violation"],
                }
            # Attempt 2 (None fallback) passes official KiCad DRC cleanly with full G1 provenance
            import hashlib, json, shutil
            import cli as _cli
            def _sha(path: pathlib.Path) -> str:
                return hashlib.sha256(path.read_bytes()).hexdigest()
            drc_out = cand_pcb.parent / "mock_official_drc.json"
            drc_out.write_text(json.dumps({"source": str(cand_pcb.parent / "routed_sparkfun_lis3dh_micro_s42_refilled.kicad_pcb"), "kicad_version": "10.0.9", "violations": [], "unconnected_items": [], "schematic_parity": []}), encoding="utf-8")
            ref_pcb = cand_pcb.parent / "routed_sparkfun_lis3dh_micro_s42_refilled.kicad_pcb"
            shutil.copyfile(cand_pcb, ref_pcb)
            ref_pro = ref_pcb.with_suffix(".kicad_pro")
            if _cand_pro.is_file():
                shutil.copyfile(_cand_pro, ref_pro)
            return {
                "closed_pass": True,
                "status": "PASS",
                "new_errors": 0,
                "unconnected": 0,
                "fail_reasons": [],
                "returncode": 0,
                "schema_version": _cli.SCHEMA_VERSION,
                "board_id": "sparkfun_lis3dh_micro",
                "source_lock_sha256": _sha(_cli.DEFAULT_SOURCE_LOCK),
                "input_pcb_sha256": _sha(cand_pcb),
                "input_pro_sha256": _sha(_cand_pro) if _cand_pro.is_file() else None,
                "input_dru_sha256": None,
                "drc_json_path": str(drc_out),
                "drc_json_sha256": _sha(drc_out),
                "refilled_pcb_path": str(ref_pcb),
                "refilled_pcb_sha256": _sha(ref_pcb),
                "refilled_pro_sha256": _sha(ref_pro) if ref_pro.is_file() else None,
                "refilled_dru_sha256": None,
            }

        _segs, _vias, meta = p10.route_board_p10(
            board,
            mode="adaptive_photon_none",
            seed=42,
            config=p10.P10Config(),
            wall_budget_s=60.0,
            official_drc_validator=mock_official_validator,
        )

        self.assertEqual(len(calls), 2, "Expected official_drc_validator to run on both PHOTON and None fallback")
        self.assertTrue(meta["fallback_triggered"])
        self.assertTrue(meta["fallback_used"])
        self.assertTrue(meta["fallback_selected"])
        self.assertEqual(meta["selected_attempt"], "none")
        self.assertTrue(meta["official_closed_pass"])
        self.assertEqual(len(meta["attempts"]), 2)
        self.assertEqual(meta["attempts"][0]["mode"], "photon")
        self.assertEqual(meta["attempts"][0]["py_drc_violations"], 0)
        self.assertFalse(meta["attempts"][0]["official_closed_pass"])
        self.assertEqual(meta["attempts"][1]["mode"], "none")
        self.assertTrue(meta["attempts"][1]["official_closed_pass"])

    def test_g3_real_board_regressions_arm_c_h3_h6_dru_and_deadline(self) -> None:
        # 1. Real Arm C s42 via-via hole_clearance (0.2458 < 0.2500 mm)
        arm_c_pcb = LAB_ROOT / "runs" / "phase9_15" / "p12_boards" / "arm_c" / "routed_dspic33ak_carrier_arm_c_s42.kicad_pcb"
        arm_c_pro = arm_c_pcb.with_suffix(".kicad_pro")
        if arm_c_pcb.is_file() and arm_c_pro.is_file():
            drc_ac = p10.run_independent_drc_p10(str(arm_c_pcb), str(arm_c_pro), "arm_c_s42", check_thermal=False)
            self.assertGreaterEqual(drc_ac["hole_clearance_violations"], 1)
            self.assertTrue(any("0.2458" in m and "0.2500" in m for m in drc_ac["hole_clearance_sample"]))

        # 2. Real H3 s42 (clearance 0.0388, hole_clearance 0.1138 & 0.2306, solder_mask_bridge)
        h3_pcb = LAB_ROOT / "runs" / "phase9_15" / "p15_holdout" / "routed" / "engine_p10" / "h3_ideal_diode" / "h3_ideal_diode_seed42.kicad_pcb"
        h3_pro = h3_pcb.with_suffix(".kicad_pro")
        if h3_pcb.is_file() and h3_pro.is_file():
            drc_h3 = p10.run_independent_drc_p10(str(h3_pcb), str(h3_pro), "h3_s42", check_thermal=False)
            self.assertGreaterEqual(drc_h3["independent_python_drc_violations"], 4)
            self.assertGreaterEqual(drc_h3["hole_clearance_violations"], 2)
            self.assertGreaterEqual(drc_h3["solder_mask_bridge_violations"], 1)
            sample = " | ".join(drc_h3["independent_python_drc_sample"])
            self.assertIn("0.0388", sample)
            self.assertIn("0.1138", sample)
            self.assertIn("0.2306", sample)
            self.assertIn("solder_mask_bridge", sample)

        # 3. Real H6 s42 (Default netclass clearance 0.1289 < 0.1524 mm)
        h6_pcb = LAB_ROOT / "runs" / "phase9_15" / "p15_holdout" / "routed" / "engine_p10" / "h6_soft_power" / "h6_soft_power_seed42.kicad_pcb"
        h6_pro = h6_pcb.with_suffix(".kicad_pro")
        if h6_pcb.is_file() and h6_pro.is_file():
            drc_h6 = p10.run_independent_drc_p10(str(h6_pcb), str(h6_pro), "h6_s42", check_thermal=False)
            self.assertGreaterEqual(drc_h6["independent_python_drc_violations"], 1)
            self.assertTrue(any("0.1289" in m and "0.1524" in m for m in drc_h6["independent_python_drc_sample"]))

        # 4. .kicad_dru custom rules parsed and enforced
        with tempfile.TemporaryDirectory(prefix="p10_dru_test_") as td:
            td_p = pathlib.Path(td)
            segs_s = (
                '  (segment (start 2.0 5.0) (end 10.0 5.0) (width 0.20) (layer "F.Cu") (net 1))\n'
                '  (segment (start 2.0 5.4000) (end 10.0 5.4000) (width 0.20) (layer "F.Cu") (net 2))\n'
            )
            pcb_p, pro_p = _write_synthetic_board(td_p, name="dru_custom", segs_sexpr=segs_s)
            # Without DRU: gap=0.20 >= 0.127 -> clean
            drc_no_dru = p10.run_independent_drc_p10(str(pcb_p), str(pro_p), "dru_custom", check_thermal=False)
            self.assertEqual(drc_no_dru["independent_python_drc_violations"], 0)
            # With DRU requiring 0.30mm clearance on NET_A -> caught!
            pcb_p.with_suffix(".kicad_dru").write_text(
                '(version 1)\n(rule "net_a_hv" (condition "A.NetName == \'NET_A\'") (constraint clearance (min 0.30mm)))\n',
                encoding="utf-8",
            )
            drc_with_dru = p10.run_independent_drc_p10(str(pcb_p), str(pro_p), "dru_custom", check_thermal=False)
            self.assertGreater(drc_with_dru["independent_python_drc_violations"], 0)

        # 5. Common monotonic wall_deadline respected
        import time as _time

        pcb_path, pro_path = p10.resolve_board_inputs("sparkfun_lis3dh_micro")
        board = p10.load_kicad_board("sparkfun_lis3dh_micro", str(pcb_path), str(pro_path))
        t0 = _time.monotonic()
        _s, _v, meta = p10.route_board_p10(
            board,
            mode="adaptive_photon_none",
            seed=42,
            config=p10.P10Config(),
            wall_budget_s=0.01,
            wall_deadline=t0 - 0.01,
        )
        self.assertLess(_time.monotonic() - t0, 5.0)
        self.assertTrue(meta["deadline_exceeded"])
        self.assertFalse(meta["within_wall_budget"])
        self.assertFalse(meta["fallback_triggered"])


if __name__ == "__main__":
    unittest.main()
