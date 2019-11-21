"""GeoJSON boundary loading and local projection for SurveyPlan Grid."""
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
