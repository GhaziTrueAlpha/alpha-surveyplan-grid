"""Lawnmower survey planning, flight statistics and photo estimates for SurveyPlan Grid."""
import math

from camera import CameraError, line_spacing_m, photo_spacing_m, validate_overlap
from geo import auto_heading, clip_scanline, grid_transform, inverse_grid, polygon_area, project, projection, unproject


class MissionError(ValueError):
    pass


def _finite_number(value, label, low=None, high=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise MissionError(label + " must be a finite number")
    if low is not None and value < low:
        raise MissionError(f"{label} must be >= {low}")
    if high is not None and value > high:
        raise MissionError(f"{label} must be <= {high}")
    return float(value)


def _line_centers(vmin, vmax, across, spacing):
    if vmax - vmin <= across + 1e-9:
        return [(vmin + vmax) / 2.0], spacing
    first = vmin + across / 2.0
    last = vmax - across / 2.0
    count = int(math.ceil((last - first) / spacing - 1e-9)) + 1
    centers = [first + (last - first) * index / (count - 1) for index in range(count)]
    return centers, (last - first) / (count - 1)


def _photos_for_segment(length_m, along_m, spacing_m):
    if length_m <= along_m + 1e-9:
        return 1
    return int(math.ceil((length_m - along_m) / spacing_m - 1e-9)) + 1


def _distance(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def plan_survey(points, camera, altitude_m=None, gsd_cm_px=None, heading="auto", front_overlap_pct=75.0, side_overlap_pct=65.0, speed_mps=8.0, battery_min=22.0, reserve_pct=20.0, turn_time_s=4.0, home=None):
    if (altitude_m is None) == (gsd_cm_px is None):
        raise MissionError("provide exactly one of altitude_m or gsd_cm_px")
    try:
        front = validate_overlap(front_overlap_pct, "front")
        side = validate_overlap(side_overlap_pct, "side")
    except CameraError as exc:
        raise MissionError(str(exc))
    speed = _finite_number(speed_mps, "speed_mps", 0.1, 100.0)
    battery = _finite_number(battery_min, "battery_min", 0.5, 600.0)
    reserve = _finite_number(reserve_pct, "reserve_pct", 0.0, 90.0)
    turn_time = _finite_number(turn_time_s, "turn_time_s", 0.0, 120.0)
    if altitude_m is not None:
        altitude = _finite_number(altitude_m, "altitude_m", 1.0, 500.0)
        gsd = camera.gsd_cm_px(altitude)
        altitude_source = "altitude"
    else:
        gsd_target = _finite_number(gsd_cm_px, "gsd_cm_px", 0.05, 50.0)
        altitude = camera.altitude_for_gsd(gsd_target)
        gsd = camera.gsd_cm_px(altitude)
        altitude_source = "gsd"
        if not 1.0 <= altitude <= 500.0:
            raise MissionError("computed altitude is outside the supported 1 to 500 m range")
    proj = projection(points)
    xy = project(points, proj)
    area = polygon_area(xy)
    if area < 1.0:
        raise MissionError("boundary area is too small for a survey mission")
    if isinstance(heading, str):
        if heading.strip().lower() != "auto":
            raise MissionError("heading must be auto or a finite angle in degrees")
        heading_deg = auto_heading(xy)
    else:
        heading_deg = _finite_number(heading, "heading") % 360.0
    along, across = camera.footprint_m(altitude)
    spacing_target = line_spacing_m(across, side)
    photo_spacing = photo_spacing_m(along, front)
    uv = grid_transform(xy, heading_deg)
    vmin = min(v for _u, v in uv)
    vmax = max(v for _u, v in uv)
    centers, spacing = _line_centers(vmin, vmax, across, spacing_target)
    segments = []
    waypoints = []
    route_xy = []
    survey_length = 0.0
    line_number = 0
    for v in centers:
        intervals = clip_scanline(uv, v)
        if not intervals:
            continue
        line_number += 1
        reverse = line_number % 2 == 0
        ordered = list(reversed(intervals)) if reverse else intervals
        for u0, u1 in ordered:
            start_u, end_u = (u1, u0) if reverse else (u0, u1)
            length = abs(end_u - start_u)
            if length <= 1e-6:
                continue
            sx, sy = inverse_grid(start_u, v, heading_deg)
            ex, ey = inverse_grid(end_u, v, heading_deg)
            slon, slat = unproject(sx, sy, proj)
            elon, elat = unproject(ex, ey, proj)
            photos = _photos_for_segment(length, along, photo_spacing)
            segments.append({"line": line_number, "v_m": round(v, 3), "start": [round(slon, 7), round(slat, 7)], "end": [round(elon, 7), round(elat, 7)], "length_m": round(length, 2), "photos": photos})
            waypoints.append({"id": len(waypoints) + 1, "line": line_number, "role": "line_start", "lat": round(slat, 7), "lon": round(slon, 7), "alt_m": round(altitude, 2)})
            waypoints.append({"id": len(waypoints) + 1, "line": line_number, "role": "line_end", "lat": round(elat, 7), "lon": round(elon, 7), "alt_m": round(altitude, 2)})
            route_xy.extend([(sx, sy), (ex, ey)])
            survey_length += length
    if not segments:
        raise MissionError("no scan lines intersect the boundary at this footprint")
    if home is None:
        home_point = (proj["lon0"], proj["lat0"])
    else:
        if not isinstance(home, (list, tuple)) or len(home) < 2 or not (-180.0 <= float(home[0]) <= 180.0 and -90.0 <= float(home[1]) <= 90.0):
            raise MissionError("home must be a [longitude, latitude] pair in range")
        home_point = (float(home[0]), float(home[1]))
    home_xy = project([home_point], proj)[0]
    total_distance = _distance(home_xy, route_xy[0]) + _distance(route_xy[-1], home_xy)
    for index in range(len(route_xy) - 1):
        total_distance += _distance(route_xy[index], route_xy[index + 1])
    transit_length = max(0.0, total_distance - survey_length)
    flight_time_s = total_distance / speed + max(0, len(segments) - 1) * turn_time
    flight_time_min = flight_time_s / 60.0
    usable_min = battery * (1.0 - reserve / 100.0)
    battery_swaps = max(0, int(math.ceil(flight_time_min / usable_min - 1e-9)) - 1)
    summary = {
        "boundary_area_m2": round(area, 2), "boundary_area_ha": round(area / 10000.0, 5),
        "heading_deg": round(heading_deg, 2), "altitude_m": round(altitude, 2), "altitude_source": altitude_source,
        "gsd_cm_px": round(gsd, 4), "footprint_along_m": round(along, 2), "footprint_across_m": round(across, 2),
        "line_spacing_m": round(spacing, 2), "photo_spacing_m": round(photo_spacing, 2),
        "lines": line_number, "segments": len(segments), "photos_estimated": sum(item["photos"] for item in segments),
        "survey_length_m": round(survey_length, 1), "transit_length_m": round(transit_length, 1),
        "total_distance_m": round(total_distance, 1), "flight_time_min": round(flight_time_min, 2),
        "usable_battery_min": round(usable_min, 2), "battery_swaps": battery_swaps,
    }
    return {
        "summary": summary, "camera": camera.to_dict(),
        "speed_mps": speed, "overlap": {"front_pct": front, "side_pct": side},
        "home": [round(home_point[0], 7), round(home_point[1], 7)],
        "boundary": [[round(lon, 7), round(lat, 7)] for lon, lat in points],
        "segments": segments, "waypoints": waypoints,
    }
