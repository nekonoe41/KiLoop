"""Round 6 G5 Gate Test Suite: Edge.Cuts Cutout/Notch Keepout & Dense A* Budget Guard."""

from __future__ import annotations

import pathlib
import sys
import unittest

from shapely.geometry import Point

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
ENGINE_DIR = REPO_ROOT / "pcb" / "engine"
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
if str(ENGINE_DIR) not in sys.path:
    sys.path.insert(0, str(ENGINE_DIR))

from pcb.engine import p10_router as p10


class TestR6G5RouterImprovements(unittest.TestCase):
    """Verify Edge.Cuts polygon cutout / notched outline extraction and P10Config flags."""

    def test_edge_cuts_internal_polygon_cutout_is_extracted(self) -> None:
        raw = """(kicad_pcb (version 20240108)
          (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
          (gr_poly (pts (xy 8 8) (xy 12 8) (xy 12 12) (xy 8 12)) (layer "Edge.Cuts"))
        )"""
        geoms = p10.extract_edge_cuts_keepout_geometries(raw, (0.0, 0.0, 20.0, 20.0), edge_clr_m=0.2)
        self.assertEqual(len(geoms), 1)
        # Center of cutout and 0.1mm outside cutout edge must be blocked
        self.assertTrue(geoms[0].contains(Point(10.0, 10.0)))
        self.assertTrue(geoms[0].contains(Point(7.9, 10.0)))
        # Far from cutout must remain routable
        self.assertFalse(geoms[0].contains(Point(3.0, 3.0)))

    def test_edge_cuts_notched_outer_outline_with_arc_is_extracted(self) -> None:
        # 20x20 board with a 5x5 corner notch cut out of top-right (15..20, 0..5)
        raw = """(kicad_pcb (version 20240108)
          (gr_line (start 0 0) (end 15 0) (layer "Edge.Cuts"))
          (gr_line (start 15 0) (end 15 5) (layer "Edge.Cuts"))
          (gr_line (start 15 5) (end 20 5) (layer "Edge.Cuts"))
          (gr_line (start 20 5) (end 20 20) (layer "Edge.Cuts"))
          (gr_line (start 20 20) (end 0 20) (layer "Edge.Cuts"))
          (gr_line (start 0 20) (end 0 0) (layer "Edge.Cuts"))
        )"""
        geoms = p10.extract_edge_cuts_keepout_geometries(raw, (0.0, 0.0, 20.0, 20.0), edge_clr_m=0.2)
        self.assertGreaterEqual(len(geoms), 1)
        # Point inside the missing notch (17.5, 2.5) must be blocked!
        self.assertTrue(any(g.contains(Point(17.5, 2.5)) for g in geoms))
        # Point inside valid board interior (5.0, 10.0) must NOT be blocked!
        self.assertFalse(any(g.contains(Point(5.0, 10.0)) for g in geoms))

    def test_p10_config_r6_flags_default_true(self) -> None:
        cfg = p10.P10Config()
        self.assertTrue(cfg.enable_edge_cuts_keepout)
        self.assertTrue(cfg.enable_dense_astar_budget_guard)
        self.assertTrue(cfg.enable_astar_noalloc)
        self.assertTrue(cfg.enable_clock_return_path_guard)

    def test_custom_pad_primitives_gr_poly_expands_pad_geom(self) -> None:
        import tempfile
        pcb_txt = '''(kicad_pcb (version 20240108) (generator "test")
          (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
          (net 0 "") (net 1 "SIG_A")
          (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
          (footprint "Test:CustomPad" (layer "B.Cu") (at 10 10 0)
            (property "Reference" "JP1" (at 0 0 0) (layer "B.SilkS"))
            (pad "1" smd custom (at 0 0 0) (size 0.3 0.3) (layers "B.Cu" "B.Mask") (net 1 "SIG_A")
              (primitives
                (gr_poly (pts (xy 1.0 0.0) (xy 0.5 -0.75) (xy -0.5 -0.75) (xy -0.5 0.75) (xy 0.5 0.75)) (width 0) (fill yes))
              )
            )
          )
        )'''
        with tempfile.TemporaryDirectory() as td:
            pcb_p = pathlib.Path(td) / "custom_pad.kicad_pcb"
            pro_p = pathlib.Path(td) / "custom_pad.kicad_pro"
            pcb_p.write_text(pcb_txt, encoding="utf-8")
            pro_p.write_text("{}", encoding="utf-8")
            board = p10.load_kicad_board("custom_pad", str(pcb_p), str(pro_p))
            p10.get_board_rule_context(board)
            self.assertEqual(len(board.pads), 1)
            pad = board.pads[0]
            self.assertGreaterEqual(pad.w, 1.45)
            self.assertGreaterEqual(pad.h, 1.45)
            self.assertTrue(pad.geom.contains(Point(10.8, 10.0)))


if __name__ == "__main__":
    unittest.main()
