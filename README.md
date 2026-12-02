# SurveyPlan Grid

Drone pilots quoting mapping jobs still hand-draw lawnmower lines and guess battery swaps because desktop planners lock the output to one vendor. SurveyPlan Grid turns a GeoJSON boundary and camera specs into a coverage-safe survey grid with GSD, overlap spacing, photo counts, battery planning, portable mission JSON and a QGroundControl .plan file.

**Stack:** Drone  
**Edition:** Public  
**Maintainer:** Alpha Insiders

## Features
- Auto-pick the minimum-width scan heading or accept a fixed heading in degrees clockwise from north
- Compute GSD, altitude, along/across footprint and overlap-adjusted line and photo spacing
- Clip scan lines against concave polygons, zigzag waypoints and estimate photos, transit, time and battery swaps
- Export mission JSON and a QGroundControl-compatible .plan file with takeoff, waypoints and RTL

## Quick start
```bash
python surveyplan.py samples/wetland-plot.geojson --alt 80 --front 75 --side 65 --out-json mission.json --out-plan mission.plan ; python surveyplan.py samples/wetland-plot.geojson --gsd 2.0 --json ; python tests/test_surveyplan.py
```

## Project layout
- `CHANGELOG.md`
- `LICENSE`
- `README.md`
- `VERSION`
- `camera.py`
- `docs/DEVLOG.md`
- `docs/flight-planning.md`
- `geo.py`
- `mission.py`
- `plan_export.py`
- `samples/concave-field.geojson`
- `samples/wetland-plot.geojson`
- `surveyplan.py`
- `tests/test_surveyplan.py`

## Versioning
This repository follows a versioned commit timeline: each commit in the history records a concrete milestone, starting from 0.1.0 up to v1.0.0. See `CHANGELOG.md` for the full release timeline.

## License
MIT © 2026 Alpha Insiders
