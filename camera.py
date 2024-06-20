"""Camera footprint, ground sample distance and overlap spacing for SurveyPlan Grid."""
from dataclasses import dataclass
import math


class CameraError(ValueError):
    pass


def _positive(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise CameraError(label + " must be a positive finite number")
    return float(value)


@dataclass(frozen=True)
class Camera:
    sensor_width_mm: float = 17.3
    focal_length_mm: float = 12.3
    image_width_px: int = 5280
    image_height_px: int = 3960

    def __post_init__(self):
        _positive(self.sensor_width_mm, "sensor_width_mm")
        _positive(self.focal_length_mm, "focal_length_mm")
        for label, value in (("image_width_px", self.image_width_px), ("image_height_px", self.image_height_px)):
            if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
                raise CameraError(label + " must be a positive integer")

    @property
    def sensor_height_mm(self):
        return self.sensor_width_mm * self.image_height_px / self.image_width_px

    def footprint_m(self, altitude_m):
        altitude = _positive(altitude_m, "altitude_m")
        across = altitude * self.sensor_width_mm / self.focal_length_mm
        along = altitude * self.sensor_height_mm / self.focal_length_mm
        return along, across

    def gsd_cm_px(self, altitude_m):
        _along, across = self.footprint_m(altitude_m)
        return across * 100.0 / self.image_width_px

    def altitude_for_gsd(self, gsd_cm_px):
        gsd = _positive(gsd_cm_px, "gsd_cm_px")
        return gsd * self.focal_length_mm * self.image_width_px / (100.0 * self.sensor_width_mm)

    def to_dict(self):
        return {
            "sensor_width_mm": float(self.sensor_width_mm), "focal_length_mm": float(self.focal_length_mm),
            "image_width_px": self.image_width_px, "image_height_px": self.image_height_px,
            "sensor_height_mm": round(self.sensor_height_mm, 4),
        }


def validate_overlap(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not 0.0 <= value < 95.0:
        raise CameraError(label + " overlap must be between 0 and 95 percent")
    return float(value)


def line_spacing_m(across_m, side_overlap_pct):
    across = _positive(across_m, "across_m")
    overlap = validate_overlap(side_overlap_pct, "side")
    return across * (1.0 - overlap / 100.0)


def photo_spacing_m(along_m, front_overlap_pct):
    along = _positive(along_m, "along_m")
    overlap = validate_overlap(front_overlap_pct, "front")
    return along * (1.0 - overlap / 100.0)
