import copy
import io
import json
import math
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from camera import Camera, CameraError, line_spacing_m, photo_spacing_m
from geo import BoundaryError, auto_heading, clip_scanline, grid_transform, load_boundary, polygon_area
from mission import MissionError, plan_survey
from plan_export import to_qgc_plan
from surveyplan import main


def local_to_lonlat(xy):
    lat0, lon0 = 40.0, -105.0
    kx = 111320.0 * math.cos(math.radians(lat0))
    ky = 110540.0
    return [(lon0 + x / kx, lat0 + y / ky) for x, y in xy]


def rectangle_geojson(width_m, height_m, closed=True):
    points = local_to_lonlat([(0, 0), (width_m, 0), (width_m, height_m), (0, height_m)])
    ring = [[round(lon, 7), round(lat, 7)] for lon, lat in points]
    if closed:
        ring.append(ring[0])
    return {"type": "Polygon", "coordinates": [ring]}


class SurveyGeometryTests(unittest.TestCase):
    def test_auto_heading_and_clipping(self):
        rectangle = [(-50, -25), (50, -25), (50, 25), (-50, 25)]
        self.assertAlmostEqual(auto_heading(rectangle), 90.0, places=6)
        tall = [(-25, -50), (25, -50), (25, 50), (-25, 50)]
        self.assertAlmostEqual(auto_heading(tall), 0.0, places=6)
        u_shape = [(-40, 0), (40, 0), (40, 60), (15, 60), (15, 25), (-15, 25), (-15, 60), (-40, 60)]
        self.assertEqual(clip_scanline(u_shape, 35.0), [(-40.0, -15.0), (15.0, 40.0)])
        self.assertEqual(clip_scanline(u_shape, 10.0), [(-40.0, 40.0)])
        self.assertEqual(clip_scanline(u_shape, 70.0), [])

    def test_projection_area_roundtrip(self):
        points = local_to_lonlat([(0, 0), (100, 0), (100, 50), (0, 50)])
        geojson = {"type": "Polygon", "coordinates": [[[lon, lat] for lon, lat in points]]}
        loaded = load_boundary(geojson)
        self.assertEqual(len(loaded), 4)
        from geo import project, projection, unproject
        proj = projection(loaded)
        xy = project(loaded, proj)
        self.assertAlmostEqual(polygon_area(xy), 5000.0, delta=1.0)
        lon, lat = unproject(xy[1][0], xy[1][1], proj)
        self.assertAlmostEqual(lon, points[1][0], places=7)
        self.assertAlmostEqual(lat, points[1][1], places=7)

    def test_boundary_validation(self):
        closed = load_boundary(rectangle_geojson(90, 60))
        self.assertEqual(len(closed), 4)
        unclosed = load_boundary(rectangle_geojson(90, 60, closed=False))
        self.assertEqual(len(unclosed), 4)
        dup = copy.deepcopy(rectangle_geojson(90, 60, closed=False))
        dup["coordinates"][0].insert(2, dup["coordinates"][0][1])
        self.assertEqual(len(load_boundary(dup)), 4)
        feature = {"type": "Feature", "properties": {}, "geometry": rectangle_geojson(90, 60)}
        self.assertEqual(len(load_boundary(feature)), 4)
        collection = {"type": "FeatureCollection", "features": [feature]}
        self.assertEqual(len(load_boundary(collection)), 4)
        bowtie = {"type": "Polygon", "coordinates": [[[-105.0, 40.0], [-104.99, 40.01], [-105.0, 40.01], [-104.99, 40.0], [-105.0, 40.0]]]}
        bad_cases = [
            bowtie,
            {"type": "Polygon", "coordinates": [[[-105.0, 40.0], [-104.99, 40.0], [-104.98, 40.0], [-105.0, 40.0]]]},
            {"type": "Polygon", "coordinates": [[[200.0, 40.0], [-104.99, 40.0], [-104.98, 40.01]]]},
            {"type": "Polygon", "coordinates": [[[-105.0, 40.0], [-104.99, 40.0]]]},
            {"type": "Polygon", "coordinates": [[[-105.0, 40.0], [-104.99, float("nan")], [-104.98, 40.01]]]},
            {"type": "MultiPolygon", "coordinates": []},
            {"type": "FeatureCollection", "features": [feature, feature]},
            {"type": "Point", "coordinates": [-105.0, 40.0]},
            {"type": "Polygon", "coordinates": [[[-105.0, 40.0], [-105.0, 40.0], [-105.0, 40.0], [-105.0, 40.0]]]},
        ]
        for case in bad_cases:
            with self.assertRaises(BoundaryError, msg=str(case)[:80]):
                load_boundary(case)
        with self.assertRaises(BoundaryError):
            load_boundary(ROOT / "samples" / "missing.geojson")
        with tempfile.TemporaryDirectory() as tmp:
            bad = Path(tmp) / "bad.geojson"
            bad.write_text("{not json", encoding="utf-8")
            with self.assertRaises(BoundaryError):
                load_boundary(bad)

    def test_camera_formulas_and_guards(self):
        camera = Camera(6.17, 4.5, 4000, 3000)
        along, across = camera.footprint_m(20.0)
        self.assertAlmostEqual(across, 27.4222222, places=5)
        self.assertAlmostEqual(along, 20.5666667, places=5)
        self.assertAlmostEqual(camera.gsd_cm_px(20.0), 0.6855556, places=6)
        self.assertAlmostEqual(camera.altitude_for_gsd(0.6855556), 20.0, places=4)
        self.assertAlmostEqual(line_spacing_m(across, 60.0), 10.9688889, places=5)
        self.assertAlmostEqual(photo_spacing_m(along, 70.0), 6.17, places=5)
        self.assertAlmostEqual(camera.sensor_height_mm, 6.17 * 0.75, places=6)
        for factory in (
            lambda: Camera(0, 4.5, 4000, 3000), lambda: Camera(6.17, -1, 4000, 3000),
            lambda: Camera(6.17, 4.5, 4000.0, 3000), lambda: Camera(6.17, 4.5, 4000, 0),
            lambda: camera.footprint_m(0), lambda: camera.gsd_cm_px(-1), lambda: camera.altitude_for_gsd(float("nan")),
            lambda: line_spacing_m(across, 95), lambda: line_spacing_m(across, -1), lambda: photo_spacing_m(along, True),
        ):
            with self.assertRaises(CameraError):
                factory()


class SurveyMissionTests(unittest.TestCase):
    def test_rectangle_mission_counts_and_coverage(self):
        points = local_to_lonlat([(-30, -50), (30, -50), (30, 50), (-30, 50)])
        camera = Camera(6.17, 4.5, 4000, 3000)
        plan = plan_survey(points, camera, altitude_m=20.0, heading=0.0, front_overlap_pct=70.0, side_overlap_pct=60.0, speed_mps=8.0, battery_min=22.0, reserve_pct=20.0, turn_time_s=4.0)
        summary = plan["summary"]
        self.assertEqual(summary["lines"], 4)
        self.assertEqual(summary["segments"], 4)
        self.assertEqual(len(plan["segments"]), 4)
        self.assertEqual(len(plan["waypoints"]), 8)
        self.assertEqual(summary["photos_estimated"], 56)
        self.assertEqual([wp["id"] for wp in plan["waypoints"]], [1, 2, 3, 4, 5, 6, 7, 8])
        self.assertEqual([wp["role"] for wp in plan["waypoints"][:4]], ["line_start", "line_end", "line_start", "line_end"])
        self.assertAlmostEqual(summary["boundary_area_m2"], 6000.0, delta=2.0)
        self.assertAlmostEqual(summary["heading_deg"], 0.0, places=2)
        self.assertAlmostEqual(summary["altitude_m"], 20.0, places=2)
        self.assertAlmostEqual(summary["gsd_cm_px"], 0.6856, places=4)
        self.assertAlmostEqual(summary["line_spacing_m"], 10.86, places=2)
        self.assertAlmostEqual(summary["photo_spacing_m"], 6.17, places=2)
        self.assertAlmostEqual(summary["survey_length_m"], 400.0, places=1)
        self.assertAlmostEqual(summary["total_distance_m"], 537.8, places=1)
        self.assertAlmostEqual(summary["flight_time_min"], 1.32, places=2)
        self.assertAlmostEqual(summary["usable_battery_min"], 17.6, places=2)
        self.assertEqual(summary["battery_swaps"], 0)
        self.assertEqual(summary["altitude_source"], "altitude")
        for segment in plan["segments"]:
            self.assertAlmostEqual(segment["length_m"], 100.0, places=1)
            self.assertEqual(segment["photos"], 14)
        # Coverage: every point of the field lies within half a footprint of some scan line.
        centres = [segment["v_m"] for segment in plan["segments"]]
        across = camera.footprint_m(20.0)[1]
        self.assertAlmostEqual(min(centres) - across / 2.0, -30.0, delta=0.2)
        self.assertAlmostEqual(max(centres) + across / 2.0, 30.0, delta=0.2)
        gaps = [b - a for a, b in zip(sorted(centres), sorted(centres)[1:])]
        self.assertTrue(all(gap <= 10.9689 + 1e-3 for gap in gaps))
        for waypoint in plan["waypoints"]:
            lon, lat = waypoint["lon"], waypoint["lat"]
            self.assertGreater(lon, -105.001)
            self.assertLess(lon, -104.999)

    def test_gsd_mode_concave_polygon_and_battery_swaps(self):
        u_xy = [(-40, 0), (40, 0), (40, 60), (15, 60), (15, 25), (-15, 25), (-15, 60), (-40, 60)]
        points = local_to_lonlat(u_xy)
        camera = Camera()
        expected_alt = camera.altitude_for_gsd(2.0)
        plan = plan_survey(points, camera, gsd_cm_px=2.0, heading=90.0)
        self.assertEqual(plan["summary"]["altitude_source"], "gsd")
        self.assertAlmostEqual(plan["summary"]["altitude_m"], round(expected_alt, 2), places=2)
        self.assertEqual(plan["summary"]["lines"], 1)
        self.assertEqual(plan["summary"]["segments"], 2)
        self.assertEqual(len(plan["waypoints"]), 4)
        self.assertAlmostEqual(plan["summary"]["survey_length_m"], 50.0, places=1)
        self.assertEqual(plan["summary"]["photos_estimated"], 2)
        self.assertLess(plan["segments"][0]["start"][0], plan["segments"][1]["start"][0])
        self.assertLess(plan["segments"][0]["end"][0], plan["segments"][1]["end"][0])
        self.assertAlmostEqual(plan["segments"][0]["length_m"], 25.0, places=1)
        self.assertAlmostEqual(plan["segments"][1]["length_m"], 25.0, places=1)
        plan2 = plan_survey(points, camera, altitude_m=60.0, heading=90.0)
        self.assertEqual(plan2["summary"]["segments"], 2)
        self.assertEqual(plan2["summary"]["altitude_source"], "altitude")
        short_battery = plan_survey(points, camera, altitude_m=60.0, heading=90.0, battery_min=0.5, reserve_pct=20.0)
        self.assertGreater(short_battery["summary"]["battery_swaps"], 0)
        auto = plan_survey(points, camera, altitude_m=60.0, heading="auto")
        self.assertTrue(0.0 <= auto["summary"]["heading_deg"] < 180.0)
        normalized = plan_survey(points, camera, altitude_m=60.0, heading=-90.0)
        self.assertEqual(normalized["summary"]["heading_deg"], 270.0)
        home = local_to_lonlat([(0, 30)])[0]
        with_home = plan_survey(points, camera, altitude_m=60.0, heading=90.0, home=home)
        self.assertLessEqual(with_home["summary"]["total_distance_m"], plan["summary"]["total_distance_m"])
        self.assertEqual(with_home["home"], [round(home[0], 7), round(home[1], 7)])

    def test_mission_validation_errors(self):
        points = local_to_lonlat([(0, 0), (100, 0), (100, 100), (0, 100)])
        camera = Camera(6.17, 4.5, 4000, 3000)
        cases = [
            lambda: plan_survey(points, camera),
            lambda: plan_survey(points, camera, altitude_m=50.0, gsd_cm_px=1.0),
            lambda: plan_survey(points, camera, altitude_m=0.0),
            lambda: plan_survey(points, camera, altitude_m=float("nan")),
            lambda: plan_survey(points, camera, gsd_cm_px=-1.0),
            lambda: plan_survey(points, camera, gsd_cm_px=100.0),
            lambda: plan_survey(points, camera, altitude_m=50.0, front_overlap_pct=95.0),
            lambda: plan_survey(points, camera, altitude_m=50.0, side_overlap_pct=-1.0),
            lambda: plan_survey(points, camera, altitude_m=50.0, heading="north"),
            lambda: plan_survey(points, camera, altitude_m=50.0, heading=float("inf")),
            lambda: plan_survey(points, camera, altitude_m=50.0, speed_mps=0.0),
            lambda: plan_survey(points, camera, altitude_m=50.0, battery_min=0.0),
            lambda: plan_survey(points, camera, altitude_m=50.0, reserve_pct=100.0),
            lambda: plan_survey(points, camera, altitude_m=50.0, reserve_pct=91.0),
            lambda: plan_survey(points, camera, altitude_m=50.0, turn_time_s=-1.0),
            lambda: plan_survey(points, camera, altitude_m=50.0, home=(200.0, 40.0)),
            lambda: plan_survey(points, camera, altitude_m=50.0, home=(-105.0,)),
            lambda: plan_survey(local_to_lonlat([(0, 0), (0.5, 0), (0.5, 0.5), (0, 0.5)]), camera, altitude_m=50.0),
        ]
        for call in cases:
            with self.assertRaises((MissionError, CameraError)):
                call()
        zero_overlap = plan_survey(points, camera, altitude_m=50.0, front_overlap_pct=0.0, side_overlap_pct=0.0, heading=90.0)
        self.assertEqual(zero_overlap["overlap"], {"front_pct": 0.0, "side_pct": 0.0})
        self.assertGreater(zero_overlap["summary"]["line_spacing_m"], 0.0)

    def test_qgc_plan_structure(self):
        points = local_to_lonlat([(-30, -50), (30, -50), (30, 50), (-30, 50)])
        plan = plan_survey(points, Camera(6.17, 4.5, 4000, 3000), altitude_m=20.0, heading=0.0)
        qgc = to_qgc_plan(plan)
        self.assertEqual(qgc["fileType"], "Plan")
        self.assertEqual(qgc["version"], 1)
        self.assertEqual(qgc["groundStation"], "SurveyPlan Grid")
        mission = qgc["mission"]
        self.assertEqual(mission["version"], 2)
        self.assertEqual(mission["firmwareType"], 12)
        self.assertEqual(mission["vehicleType"], 2)
        items = mission["items"]
        self.assertEqual(len(items), len(plan["waypoints"]) + 2)
        self.assertEqual(items[0]["command"], 22)
        self.assertEqual(items[-1]["command"], 20)
        self.assertEqual(items[-1]["frame"], 2)
        self.assertEqual([item["doJumpId"] for item in items], list(range(1, len(items) + 1)))
        for item, waypoint in zip(items[1:-1], plan["waypoints"]):
            self.assertEqual(item["command"], 16)
            self.assertEqual(item["frame"], 3)
            self.assertEqual(item["AltitudeMode"], 1)
            self.assertAlmostEqual(item["params"][4], waypoint["lat"], places=7)
            self.assertAlmostEqual(item["params"][5], waypoint["lon"], places=7)
            self.assertAlmostEqual(item["params"][6], 20.0, places=2)
            self.assertEqual(item["Altitude"], 20.0)
        home = plan["home"]
        self.assertAlmostEqual(mission["plannedHomePosition"][0], home[1], places=7)
        self.assertAlmostEqual(mission["plannedHomePosition"][1], home[0], places=7)
        self.assertAlmostEqual(items[0]["params"][4], home[1], places=7)
        json.dumps(qgc)

    def test_samples_load_and_plan(self):
        wetland = load_boundary(ROOT / "samples" / "wetland-plot.geojson")
        self.assertEqual(len(wetland), 6)
        plan = plan_survey(wetland, Camera(), altitude_m=40.0)
        self.assertGreater(plan["summary"]["boundary_area_m2"], 5400.0)
        self.assertLess(plan["summary"]["boundary_area_m2"], 5800.0)
        self.assertGreater(plan["summary"]["segments"], 1)
        concave = load_boundary(ROOT / "samples" / "concave-field.geojson")
        self.assertEqual(len(concave), 8)


class SurveyCliTests(unittest.TestCase):
    def test_cli_writes_json_and_plan(self):
        with tempfile.TemporaryDirectory() as tmp:
            boundary = Path(tmp) / "field.geojson"
            boundary.write_text(json.dumps(rectangle_geojson(60, 100)), encoding="utf-8")
            json_path = Path(tmp) / "mission.json"
            plan_path = Path(tmp) / "mission.plan"
            out = io.StringIO()
            with redirect_stdout(out):
                rc = main([
                    str(boundary), "--alt", "20", "--heading", "0", "--front", "70", "--side", "60",
                    "--sensor-width", "6.17", "--focal", "4.5", "--image-width", "4000", "--image-height", "3000",
                    "--out-json", str(json_path), "--out-plan", str(plan_path),
                ])
            self.assertEqual(rc, 0)
            text = out.getvalue()
            self.assertIn("SurveyPlan Grid:", text)
            self.assertIn("4 line(s), 4 segment(s), about 56 photo(s)", text)
            self.assertIn("wrote", text)
            plan = json.loads(json_path.read_text(encoding="utf-8"))
            self.assertEqual(plan["summary"]["segments"], 4)
            qgc = json.loads(plan_path.read_text(encoding="utf-8"))
            self.assertEqual(len(qgc["mission"]["items"]), 10)
            out = io.StringIO()
            with redirect_stdout(out):
                rc = main([str(boundary), "--gsd", "0.6855556", "--quiet", "--json"])
            self.assertEqual(rc, 0)
            data = json.loads(out.getvalue())
            self.assertEqual(data["summary"]["altitude_source"], "gsd")
            out = io.StringIO()
            with redirect_stdout(out):
                rc = main([str(ROOT / "samples" / "wetland-plot.geojson"), "--alt", "50", "--quiet"])
            self.assertEqual(rc, 0)
            self.assertEqual(out.getvalue(), "")

    def test_cli_rejects_bad_requests(self):
        with tempfile.TemporaryDirectory() as tmp:
            boundary = Path(tmp) / "field.geojson"
            boundary.write_text(json.dumps(rectangle_geojson(60, 100)), encoding="utf-8")
            bowtie = Path(tmp) / "bowtie.geojson"
            bowtie.write_text(json.dumps({"type": "Polygon", "coordinates": [[[-105.0, 40.0], [-104.99, 40.01], [-105.0, 40.01], [-104.99, 40.0], [-105.0, 40.0]]]}), encoding="utf-8")
            cases = [
                [str(boundary)],
                [str(boundary), "--alt", "50", "--gsd", "2"],
                [str(boundary), "--alt", "-1"],
                [str(boundary), "--alt", "50", "--heading", "north"],
                [str(boundary), "--alt", "50", "--front", "95"],
                [str(boundary), "--alt", "50", "--reserve", "100"],
                [str(boundary), "--alt", "50", "--home-lon", "-105.0"],
                [str(bowtie), "--alt", "50"],
                [str(Path(tmp) / "missing.geojson"), "--alt", "50"],
                [str(ROOT / "samples" / "wetland-plot.geojson"), "--alt", "50", "--sensor-width", "0"],
            ]
            for argv in cases:
                with redirect_stderr(io.StringIO()) as err:
                    with self.assertRaises(SystemExit) as ctx:
                        main(argv)
                self.assertEqual(ctx.exception.code, 2, msg=str(argv))
                self.assertIn("error:", err.getvalue())


if __name__ == "__main__":
    unittest.main()
