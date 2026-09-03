import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from camera import Camera, line_spacing_m, photo_spacing_m
from geo import auto_heading, clip_scanline, grid_transform, load_boundary, polygon_area
from mission import plan_survey
from plan_export import to_qgc_plan


def local_to_lonlat(xy):
    lat0, lon0 = 40.0, -105.0
    kx = 111320.0 * math.cos(math.radians(lat0))
    ky = 110540.0
    return [(lon0 + x / kx, lat0 + y / ky) for x, y in xy]


class SurveyGeometryTests(unittest.TestCase):
    def test_auto_heading_and_clipping(self):
        rectangle = [(-50, -25), (50, -25), (50, 25), (-50, 25)]
        self.assertAlmostEqual(auto_heading(rectangle), 90.0, places=6)
        u_shape = [(-40, 0), (40, 0), (40, 60), (15, 60), (15, 25), (-15, 25), (-15, 60), (-40, 60)]
        self.assertEqual(clip_scanline(u_shape, 35.0), [(-40.0, -15.0), (15.0, 40.0)])
        self.assertEqual(clip_scanline(u_shape, 10.0), [(-40.0, 40.0)])

    def test_camera_formulas(self):
        camera = Camera(6.17, 4.5, 4000, 3000)
        along, across = camera.footprint_m(20.0)
        self.assertAlmostEqual(across, 27.4222222, places=5)
        self.assertAlmostEqual(along, 20.5666667, places=5)
        self.assertAlmostEqual(camera.gsd_cm_px(20.0), 0.6855556, places=6)
        self.assertAlmostEqual(camera.altitude_for_gsd(0.6855556), 20.0, places=4)
        self.assertAlmostEqual(line_spacing_m(across, 60.0), 10.9688889, places=5)
        self.assertAlmostEqual(photo_spacing_m(along, 70.0), 6.17, places=5)

    def test_rectangle_mission_counts(self):
        points = local_to_lonlat([(-30, -50), (30, -50), (30, 50), (-30, 50)])
        camera = Camera(6.17, 4.5, 4000, 3000)
        plan = plan_survey(points, camera, altitude_m=20.0, heading=0.0, front_overlap_pct=70.0, side_overlap_pct=60.0, speed_mps=8.0, battery_min=22.0, reserve_pct=20.0, turn_time_s=4.0)
        summary = plan["summary"]
        self.assertEqual(summary["lines"], 4)
        self.assertEqual(summary["segments"], 4)
        self.assertEqual(len(plan["waypoints"]), 8)
        self.assertEqual(summary["photos_estimated"], 56)
        self.assertAlmostEqual(summary["survey_length_m"], 400.0, places=1)
        self.assertAlmostEqual(summary["total_distance_m"], 537.8, places=1)
        self.assertAlmostEqual(summary["flight_time_min"], 1.32, places=2)
        self.assertEqual(summary["battery_swaps"], 0)


if __name__ == "__main__":
    unittest.main()
