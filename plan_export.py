"""Convert a SurveyPlan Grid mission into a QGroundControl Plan document."""
import json


def to_qgc_plan(plan):
    summary = plan["summary"]
    altitude = summary["altitude_m"]
    home = plan["home"]
    items = []

    def add_coord(command, lat, lon, alt_value, frame=3):
        items.append({
            "AMSLAltAboveTerrain": None, "Altitude": round(alt_value, 2), "AltitudeMode": 1,
            "autoContinue": True, "command": command, "doJumpId": len(items) + 1, "frame": frame,
            "params": [0, 0, 0, None, round(lat, 7), round(lon, 7), round(alt_value, 2)],
            "type": "SimpleItem",
        })

    add_coord(22, home[1], home[0], altitude)
    for waypoint in plan["waypoints"]:
        add_coord(16, waypoint["lat"], waypoint["lon"], waypoint["alt_m"])
    items.append({
        "AMSLAltAboveTerrain": None, "Altitude": 0.0, "AltitudeMode": 1, "autoContinue": True,
        "command": 20, "doJumpId": len(items) + 1, "frame": 2, "params": [0, 0, 0, 0, 0, 0, 0], "type": "SimpleItem",
    })
    return {
        "fileType": "Plan", "version": 1, "groundStation": "SurveyPlan Grid",
        "geoFence": {"circles": [], "polygons": [], "version": 2},
        "rallyPoints": {"points": [], "version": 2},
        "mission": {
            "version": 2, "firmwareType": 12, "vehicleType": 2, "cruiseSpeed": 15, "hoverSpeed": 5,
            "globalPlanAltitudeMode": 1, "plannedHomePosition": [round(home[1], 7), round(home[0], 7), 0.0],
            "items": items,
        },
    }


def export_plan_json(plan, path):
    payload = json.dumps(to_qgc_plan(plan), indent=2) + "\n"
    with open(path, "w", encoding="utf-8") as handle:
        handle.write(payload)
    return len(payload)
