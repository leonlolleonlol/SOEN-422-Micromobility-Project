from flask import Flask, request, jsonify, send_file
import os
import math
import sqlite3

app = Flask(__name__)
RADIUS_M = 10        # reports closer than this = same pothole
RIDES_NEEDED = 3     # rides needed to confirm a pothole
NEARBY_M = 300       # how far ahead to warn the rider

# online: Postgres (DATABASE_URL set on Render). On my laptop: local file.
DATABASE_URL = os.environ.get("DATABASE_URL")
if DATABASE_URL:
    import psycopg
    from psycopg.rows import dict_row
    P = "%s"
    def db():
        return psycopg.connect(DATABASE_URL, row_factory=dict_row)
else:
    P = "?"
    def db():
        conn = sqlite3.connect("potholes.db")
        conn.row_factory = sqlite3.Row
        return conn

with db() as conn:
    conn.execute("""
        CREATE TABLE IF NOT EXISTS reports (
            event_id TEXT PRIMARY KEY,
            ride_id TEXT,
            timestamp TEXT,
            lat DOUBLE PRECISION,
            lon DOUBLE PRECISION,
            gps_fix INTEGER,
            satellites INTEGER,
            evidence TEXT,
            range_delta_cm DOUBLE PRECISION,
            lidar_confidence DOUBLE PRECISION,
            vision_confidence DOUBLE PRECISION
        )
    """)

# distance in meters between two GPS points
def distance_m(lat1, lon1, lat2, lon2):
    R = 6371000
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = p2 - p1
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp/2)**2 + math.cos(p1)*math.cos(p2)*math.sin(dl/2)**2
    return 2 * R * math.asin(math.sqrt(a))

# group reports that are close together (each group = one pothole)
def group_reports():
    with db() as conn:
        rows = conn.execute(
            "SELECT * FROM reports WHERE gps_fix = 1 ORDER BY timestamp"
        ).fetchall()
    groups = []
    for r in rows:
        for g in groups:
            if distance_m(r["lat"], r["lon"], g["lat"], g["lon"]) <= RADIUS_M:
                g["reports"].append(r)
                break
        else:
            groups.append({"lat": r["lat"], "lon": r["lon"], "reports": [r]})
    return groups

# turn the groups into potholes for the map and the board
def build_hazards():
    hazards = []
    for i, g in enumerate(group_reports(), start=1):
        reports = g["reports"]
        rides = {r["ride_id"] for r in reports}
        has_lidar = any(r["evidence"] in ("range", "lidar", "both") for r in reports)
        has_camera = any(r["evidence"] in ("vision", "camera", "both") for r in reports)
        hazards.append({
            "hazard_id": i,
            "lat": g["lat"],
            "lon": g["lon"],
            "ride_count": len(rides),
            "report_count": len(reports),
            "has_lidar": has_lidar,
            "has_camera": has_camera,
            "corroborated": len(rides) >= RIDES_NEEDED and has_lidar and has_camera,
            "evidence": sorted({r["evidence"] for r in reports if r["evidence"]}),
            "last_seen": max((r["timestamp"] for r in reports if r["timestamp"]), default=None),
        })
    return hazards

# confirmed potholes near a position
def nearby_hazards(lat, lon):
    return [h for h in build_hazards()
            if h["corroborated"]
            and distance_m(lat, lon, h["lat"], h["lon"]) <= NEARBY_M]

# the sensing TTGO sends a report here
@app.post("/reports")
def add_report():
    r = request.get_json()
    with db() as conn:
        cur = conn.execute(
            f"INSERT INTO reports VALUES ({','.join([P] * 11)}) "
            "ON CONFLICT (event_id) DO NOTHING",
            (r["event_id"], r.get("ride_id"), r.get("timestamp"),
             r["lat"], r["lon"], 1 if r.get("gps_fix") else 0, r.get("satellites"),
             r.get("evidence"), r.get("range_delta_cm"),
             r.get("lidar_confidence"), r.get("vision_confidence")),
        )
        duplicate = cur.rowcount == 0
    return jsonify({
        "acked": [r["event_id"]],
        "duplicate": duplicate,
        "hazards": nearby_hazards(r["lat"], r["lon"]),
    })

# see every saved report
@app.get("/reports")
def list_reports():
    with db() as conn:
        rows = conn.execute("SELECT * FROM reports").fetchall()
    return jsonify([dict(row) for row in rows])

# see all potholes (or only nearby confirmed ones with ?lat=..&lon=..)
@app.get("/hazards")
def get_hazards():
    lat = request.args.get("lat", type=float)
    lon = request.args.get("lon", type=float)
    if lat is not None and lon is not None:
        return jsonify(nearby_hazards(lat, lon))
    return jsonify(build_hazards())

# ---------- admin: deleting potholes ----------

ADMIN_KEY = os.environ.get("ADMIN_KEY")

def is_admin():
    return ADMIN_KEY and request.headers.get("X-Admin-Key") == ADMIN_KEY

# delete one pothole (all its reports) by its number on the map
@app.delete("/hazards/<int:hazard_id>")
def delete_hazard(hazard_id):
    if not is_admin():
        return jsonify({"error": "wrong or missing admin key"}), 403
    groups = group_reports()
    if hazard_id < 1 or hazard_id > len(groups):
        return jsonify({"error": "no pothole with that number"}), 404
    ids = [r["event_id"] for r in groups[hazard_id - 1]["reports"]]
    with db() as conn:
        for event_id in ids:
            conn.execute(f"DELETE FROM reports WHERE event_id = {P}", (event_id,))
    return jsonify({"deleted_pothole": hazard_id, "deleted_reports": len(ids)})

# delete everything
@app.delete("/reports")
def delete_all():
    if not is_admin():
        return jsonify({"error": "wrong or missing admin key"}), 403
    with db() as conn:
        cur = conn.execute("DELETE FROM reports")
        deleted = cur.rowcount
    return jsonify({"deleted_reports": deleted})

# the map page
@app.get("/")
def map_page():
    return send_file("map.html")

if __name__ == "__main__":
    app.run(debug=True, port=8000)
