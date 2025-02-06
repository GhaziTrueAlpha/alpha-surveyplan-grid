#!/usr/bin/env python3
"""SurveyPlan Grid CLI: turn a GeoJSON polygon into a lawnmower survey mission."""
import argparse
import json
import math
import sys
from pathlib import Path

from camera import Camera, CameraError
from geo import BoundaryError, load_boundary
from mission import MissionError, plan_survey
from plan_export import to_qgc_plan


def parse_heading(text):
    if str(text).strip().lower() == "auto":
        return "auto"
    try:
        value = float(text)
    except (TypeError, ValueError):
        raise MissionError("--heading must be auto or a finite angle in degrees")
    if not math.isfinite(value):
        raise MissionError("--heading must be auto or a finite angle in degrees")
    return value


def build_parser():
    parser = argparse.ArgumentParser(description="Plan a drone lawnmower survey from a GeoJSON polygon.")
    parser.add_argument("boundary", help="GeoJSON Polygon or Feature file")
    altitude = parser.add_mutually_exclusive_group(required=True)
    altitude.add_argument("--alt", type=float, help="flight altitude above ground in metres")
    altitude.add_argument("--gsd", type=float, help="target ground sample distance in cm per pixel")
    parser.add_argument("--heading", default="auto", help="scan heading in degrees clockwise from north, or auto")
    parser.add_argument("--front", type=float, default=75.0, help="front overlap percent")
    parser.add_argument("--side", type=float, default=65.0, help="side overlap percent")
    parser.add_argument("--sensor-width", type=float, default=17.3, help="camera sensor width in mm")
    parser.add_argument("--focal", type=float, default=12.3, help="camera focal length in mm")
    parser.add_argument("--image-width", type=int, default=5280)
    parser.add_argument("--image-height", type=int, default=3960)
    parser.add_argument("--speed", type=float, default=8.0, help="cruise speed in m/s")
    parser.add_argument("--battery-min", type=float, default=22.0, help="flight minutes per battery")
    parser.add_argument("--reserve", type=float, default=20.0, help="battery reserve percent")
    parser.add_argument("--turn-time", type=float, default=4.0, help="extra seconds per line transition")
    parser.add_argument("--home-lon", type=float)
    parser.add_argument("--home-lat", type=float)
    parser.add_argument("--out-json", help="write mission JSON to this path")
    parser.add_argument("--out-plan", help="write QGroundControl .plan JSON to this path")
    parser.add_argument("--json", action="store_true", help="print mission JSON to stdout")
    parser.add_argument("--quiet", action="store_true", help="suppress the human summary")
    return parser


def format_summary(plan, outputs=None):
    summary = plan["summary"]
    lines = [
        f"SurveyPlan Grid: {summary['boundary_area_ha']:.3f} ha, heading {summary['heading_deg']:.1f} deg, altitude {summary['altitude_m']:.1f} m AGL, GSD {summary['gsd_cm_px']:.3f} cm/px",
        f"  footprint along/across: {summary['footprint_along_m']:.1f} / {summary['footprint_across_m']:.1f} m, line spacing {summary['line_spacing_m']:.2f} m, photo interval {summary['photo_spacing_m']:.2f} m",
        f"  {summary['lines']} line(s), {summary['segments']} segment(s), about {summary['photos_estimated']} photo(s)",
        f"  route: survey {summary['survey_length_m']:.1f} m + transit {summary['transit_length_m']:.1f} m = {summary['total_distance_m']:.1f} m",
        f"  time {summary['flight_time_min']:.2f} min at {plan['speed_mps']:.1f} m/s, {summary['battery_swaps']} battery swap(s) with {summary['usable_battery_min']:.1f} min usable per pack",
    ]
    if outputs:
        lines.append("  wrote " + ", ".join(outputs))
    return "\n".join(lines)


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if (args.home_lon is None) != (args.home_lat is None):
        parser.error("--home-lon and --home-lat must be provided together")
    try:
        camera = Camera(args.sensor_width, args.focal, args.image_width, args.image_height)
        points = load_boundary(args.boundary)
        home = None
        if args.home_lon is not None:
            if not (-180.0 <= args.home_lon <= 180.0 and -90.0 <= args.home_lat <= 90.0):
                raise MissionError("home longitude or latitude is out of range")
            home = (args.home_lon, args.home_lat)
        plan = plan_survey(
            points, camera, altitude_m=args.alt, gsd_cm_px=args.gsd, heading=parse_heading(args.heading),
            front_overlap_pct=args.front, side_overlap_pct=args.side, speed_mps=args.speed,
            battery_min=args.battery_min, reserve_pct=args.reserve, turn_time_s=args.turn_time, home=home,
        )
        qgc = to_qgc_plan(plan)
        outputs = []
        if args.out_json:
            Path(args.out_json).write_text(json.dumps(plan, indent=2) + "\n", encoding="utf-8")
            outputs.append(args.out_json)
        if args.out_plan:
            Path(args.out_plan).write_text(json.dumps(qgc, indent=2) + "\n", encoding="utf-8")
            outputs.append(args.out_plan)
    except (BoundaryError, CameraError, MissionError, ValueError, OSError) as exc:
        parser.error(str(exc))
    if args.json:
        print(json.dumps(plan, indent=2))
    elif not args.quiet:
        print(format_summary(plan, outputs))
    return 0


if __name__ == "__main__":
    sys.exit(main())
