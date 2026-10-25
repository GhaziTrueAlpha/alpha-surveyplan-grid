"""GeoJSON boundary loading, local projection and lawnmower geometry for SurveyPlan Grid."""
import json
import math
from pathlib import Path

METERS_PER_DEG_LAT = 110540.0
METERS_PER_DEG_LON_EQ = 111320.0


class BoundaryError(ValueError):
    pass


def _finite(value):
    return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)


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
        if not isinstance(position, (list, tuple)) or len(position) < 2 or not _finite(position[0]) or not _finite(position[1]):
            raise BoundaryError("each position needs finite longitude and latitude")
        lon, lat = float(position[0]), float(position[1])
        if not (-180.0 <= lon <= 180.0 and -90.0 <= lat <= 90.0):
            raise BoundaryError("longitude or latitude is out of range")
        if points and abs(lon - points[-1][0]) < 1e-12 and abs(lat - points[-1][1]) < 1e-12:
            continue
        points.append((lon, lat))
    if len(points) >= 2 and abs(points[0][0] - points[-1][0]) < 1e-12 and abs(points[0][1] - points[-1][1]) < 1e-12:
        points.pop()
    if len(points) < 3:
        raise BoundaryError("Polygon needs at least three distinct vertices")
    return points


def _orient(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _on_segment(a, b, point):
    return (
        min(a[0], b[0]) - 1e-12 <= point[0] <= max(a[0], b[0]) + 1e-12
        and min(a[1], b[1]) - 1e-12 <= point[1] <= max(a[1], b[1]) + 1e-12
    )


def _segments_intersect(a, b, c, d):
    o1, o2, o3, o4 = _orient(a, b, c), _orient(a, b, d), _orient(c, d, a), _orient(c, d, b)
    if ((o1 > 1e-12 and o2 < -1e-12) or (o1 < -1e-12 and o2 > 1e-12)) and ((o3 > 1e-12 and o4 < -1e-12) or (o3 < -1e-12 and o4 > 1e-12)):
        return True
    return (
        (abs(o1) <= 1e-12 and _on_segment(a, b, c))
        or (abs(o2) <= 1e-12 and _on_segment(a, b, d))
        or (abs(o3) <= 1e-12 and _on_segment(c, d, a))
        or (abs(o4) <= 1e-12 and _on_segment(c, d, b))
    )


def polygon_self_intersects(points):
    count = len(points)
    for i in range(count):
        a, b = points[i], points[(i + 1) % count]
        for j in range(i + 2, count):
            if i == 0 and j == count - 1:
                continue
            c, d = points[j], points[(j + 1) % count]
            if _segments_intersect(a, b, c, d):
                return True
    return False


def load_boundary(source):
    if isinstance(source, (str, Path)):
        try:
            data = json.loads(Path(source).read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise BoundaryError("cannot load GeoJSON: " + str(exc))
    else:
        data = source
    points = _clean_ring(_extract_ring(data))
    proj = projection(points)
    local = project(points, proj)
    if polygon_self_intersects(local):
        raise BoundaryError("Polygon boundary self-intersects")
    if polygon_area(local) < 1e-4:
        raise BoundaryError("Polygon has zero area")
    return points


def projection(points):
    if len(points) < 3:
        raise BoundaryError("at least three boundary points are required")
    lat0 = sum(point[1] for point in points) / len(points)
    lon0 = sum(point[0] for point in points) / len(points)
    cos_lat = math.cos(math.radians(lat0))
    if abs(cos_lat) < 1e-6:
        raise BoundaryError("local projection is undefined at the poles")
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
