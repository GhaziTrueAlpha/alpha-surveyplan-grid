"""GeoJSON boundary loading, local projection and lawnmower geometry for SurveyPlan Grid."""
import json
import math
from pathlib import Path

METERS_PER_DEG_LAT = 110540.0
METERS_PER_DEG_LON_EQ = 111320.0


class BoundaryError(ValueError):
    pass


def _extract_ring(obj):
    if not isinstance(obj, dict):
        raise BoundaryError("GeoJSON root must be an object")
    kind = obj.get("type")
    if kind == "FeatureCollection":
        features = obj.get("features")
        if not isinstance(features, list) or not features:
            raise BoundaryError("FeatureCollection needs at least one feature")
        polygons = [
            feature for feature in features
            if isinstance(feature, dict) and isinstance(feature.get("geometry"), dict)
            and feature["geometry"].get("type") == "Polygon"
        ]
        if len(polygons) != 1:
            raise BoundaryError("FeatureCollection must contain exactly one Polygon feature")
        return _extract_ring(polygons[0])
    if kind == "Feature":
        return _extract_ring(obj.get("geometry"))
    if kind != "Polygon":
        raise BoundaryError("GeoJSON geometry must be a Polygon (MultiPolygon is not supported)")
    coords = obj.get("coordinates")
    if not isinstance(coords, list) or not coords:
        raise BoundaryError("Polygon has no coordinate rings")
    ring = coords[0]
    if not isinstance(ring, list) or len(ring) < 3:
        raise BoundaryError("Polygon ring needs at least three positions")
    return ring


def _clean_ring(ring):
    points = []
    for position in ring:
        if not isinstance(position, (list, tuple)) or len(position) < 2:
            raise BoundaryError("each position needs longitude and latitude")
        try:
            lon, lat = float(position[0]), float(position[1])
        except (TypeError, ValueError):
            raise BoundaryError("positions must be numeric")
        points.append((lon, lat))
    if len(points) >= 2 and points[0] != points[-1]:
        points.append(points[0])
    if len(points) < 4:
        raise BoundaryError("Polygon ring needs at least three distinct positions")
    return points[:-1]


def load_boundary(source):
    if isinstance(source, (str, Path)):
        try:
            data = json.loads(Path(source).read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise BoundaryError("cannot load GeoJSON: " + str(exc))
    else:
        data = source
    return _clean_ring(_extract_ring(data))


def projection(points):
    if len(points) < 3:
        raise BoundaryError("at least three boundary points are required")
    lat0 = sum(point[1] for point in points) / len(points)
    lon0 = sum(point[0] for point in points) / len(points)
    cos_lat = math.cos(math.radians(lat0))
    return {"lat0": lat0, "lon0": lon0, "kx": METERS_PER_DEG_LON_EQ * cos_lat, "ky": METERS_PER_DEG_LAT}


def project(points, proj):
    return [((lon - proj["lon0"]) * proj["kx"], (lat - proj["lat0"]) * proj["ky"]) for lon, lat in points]


def unproject(x, y, proj):
    return (proj["lon0"] + x / proj["kx"], proj["lat0"] + y / proj["ky"])


def polygon_area(xy):
    if len(xy) < 3:
        return 0.0
    total = 0.0
    for index in range(len(xy)):
        x1, y1 = xy[index]
        x2, y2 = xy[(index + 1) % len(xy)]
        total += x1 * y2 - x2 * y1
    return abs(total) / 2.0


def auto_heading(xy):
    best_angle = 0.0
    best_width = None
    for index in range(len(xy)):
        a = xy[index]
        b = xy[(index + 1) % len(xy)]
        dx, dy = b[0] - a[0], b[1] - a[1]
        if math.hypot(dx, dy) < 1e-9:
            continue
        angle = math.degrees(math.atan2(dx, dy)) % 180.0
        uv = grid_transform(xy, angle)
        width = max(v for _u, v in uv) - min(v for _u, v in uv)
        if best_width is None or width < best_width - 1e-9 or (abs(width - best_width) <= 1e-9 and angle < best_angle):
            best_width = width
            best_angle = angle
    if best_width is None or best_width <= 1e-9:
        raise BoundaryError("cannot choose a heading for a degenerate polygon")
    return best_angle


def grid_transform(xy, heading_deg):
    theta = math.radians(heading_deg)
    sine = math.sin(theta)
    cosine = math.cos(theta)
    return [(x * sine + y * cosine, x * cosine - y * sine) for x, y in xy]


def inverse_grid(u, v, heading_deg):
    theta = math.radians(heading_deg)
    sine = math.sin(theta)
    cosine = math.cos(theta)
    return (u * sine + v * cosine, u * cosine - v * sine)


def clip_scanline(uv_polygon, v):
    intersections = []
    count = len(uv_polygon)
    for index in range(count):
        u1, v1 = uv_polygon[index]
        u2, v2 = uv_polygon[(index + 1) % count]
        if (v1 <= v < v2) or (v2 <= v < v1):
            t = (v - v1) / (v2 - v1)
            intersections.append(u1 + t * (u2 - u1))
    intersections.sort()
    segments = []
    for index in range(0, len(intersections) - 1, 2):
        if intersections[index + 1] - intersections[index] > 1e-9:
            segments.append((intersections[index], intersections[index + 1]))
    return segments
