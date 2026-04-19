# SurveyPlan Grid flight planning guide

## Inputs
- Boundary: a GeoJSON Polygon, Feature or single-polygon FeatureCollection. Longitude first, latitude second. Rings may omit the closing duplicate. Coordinates use a local equirectangular projection centred on the polygon; this is accurate for farm and construction-site scale plots, not for continent-scale work.
- Camera: sensor width in mm, focal length in mm, image width and height in pixels. Defaults approximate a 20 MP 4/3 camera (17.3 mm sensor, 12.3 mm lens, 5280 x 3960 px).
- Altitude: pass --alt in metres above ground, or --gsd in cm per pixel. Exactly one is required. altitude = gsd_cm * focal_mm * image_width_px / (100 * sensor_width_mm).

## Coverage formulas
- Across-track footprint = altitude * sensor_width / focal.
- Along-track footprint = altitude * sensor_height / focal, where sensor_height = sensor_width * image_height / image_width.
- Side line spacing = across_track * (1 - side_overlap / 100).
- Photo interval = along_track * (1 - front_overlap / 100).
- Scan lines are rotated from the heading frame. Auto heading evaluates every boundary edge direction and chooses the one with the smallest perpendicular width, which usually minimises turns.
- Line centres start half a footprint inside the lower boundary edge and finish half a footprint inside the upper edge so every strip covers the boundary. The planner tightens the final spacing slightly if needed so no gap exceeds the requested line spacing.
- Estimated photos per scan segment: 1 when the segment is shorter than one along-track footprint, otherwise ceil((segment_length - along_track) / photo_interval) + 1.

## Flight and batteries
- Total distance includes home to first line, all survey segments, inter-line connectors and last line back to home. Transit is total minus survey length.
- Flight time = total distance / speed + 4 seconds per extra segment by default. Battery swaps = ceil(flight_time / (battery_min * (1 - reserve / 100))) - 1, clamped at zero.

## QGroundControl export
--out-plan writes a Plan version 1 document with mission version 2, firmwareType 12 (PX4), vehicleType 2 (multi-rotor), takeoff command 22 at home, command 16 waypoints in zigzag order, and RTL command 20. Waypoints use frame 3 (relative altitude) and AltitudeMode 1. Review all imported missions in your ground station before flight.
