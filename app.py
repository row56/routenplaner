"""
Routenplaner backend.
Geocoding via Nominatim, real driving distances via OSRM, TSP via OR-Tools.

Run:  python app.py   ->  http://localhost:5000
"""
import os
import re
import time
import math
import requests
from flask import Flask, request, jsonify, send_from_directory
from ortools.constraint_solver import pywrapcp, routing_enums_pb2

app = Flask(__name__, static_folder="static")

# Configurable via environment variables. Defaults are the public demo servers.
# For serious use, run your own OSRM via Docker and set OSRM_URL.
NOMINATIM_URL = os.environ.get("NOMINATIM_URL", "https://nominatim.openstreetmap.org/search")
OSRM_URL = os.environ.get("OSRM_URL", "https://router.project-osrm.org")
USER_AGENT = os.environ.get("GEOCODER_UA", "routenplaner-local/1.0")

_geo_cache = {}

COORD_RE = re.compile(r"^\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*$")


# ---------------------------------------------------------------- Geocoding
def geocode(query):
    """Address -> {lat, lng, label} or None. Also accepts 'lat, lng'."""
    if query in _geo_cache:
        return _geo_cache[query]

    m = COORD_RE.match(query)
    if m:
        res = {"lat": float(m.group(1)), "lng": float(m.group(2)), "label": query}
        _geo_cache[query] = res
        return res

    r = requests.get(
        NOMINATIM_URL,
        params={"format": "json", "limit": 1, "q": query},
        headers={"User-Agent": USER_AGENT},
        timeout=15,
    )
    r.raise_for_status()
    data = r.json()
    res = None
    if data:
        res = {
            "lat": float(data[0]["lat"]),
            "lng": float(data[0]["lon"]),
            "label": data[0].get("display_name", query),
        }
    _geo_cache[query] = res
    return res


# ---------------------------------------------------------------- OSRM
def osrm_table(points):
    """points: [{lat,lng}] -> (distances in m, durations in s), both NxN."""
    coords = ";".join(f"{p['lng']},{p['lat']}" for p in points)
    url = f"{OSRM_URL}/table/v1/driving/{coords}"
    r = requests.get(url, params={"annotations": "distance,duration"}, timeout=40)
    r.raise_for_status()
    data = r.json()
    if data.get("code") != "Ok":
        raise RuntimeError(f"OSRM table: {data.get('code')}")
    return data["distances"], data["durations"]


def osrm_route_geometry(ordered_points, roundtrip):
    """Street geometry for the optimized order. -> [[lat,lng], ...]"""
    pts = list(ordered_points)
    if roundtrip:
        pts = pts + [pts[0]]
    coords = ";".join(f"{p['lng']},{p['lat']}" for p in pts)
    url = f"{OSRM_URL}/route/v1/driving/{coords}"
    r = requests.get(url, params={"overview": "full", "geometries": "geojson"}, timeout=40)
    r.raise_for_status()
    data = r.json()
    if data.get("code") != "Ok":
        raise RuntimeError(f"OSRM route: {data.get('code')}")
    line = data["routes"][0]["geometry"]["coordinates"]  # [lng,lat]
    return [[c[1], c[0]] for c in line]


# ---------------------------------------------------------------- Haversine fallback
def haversine(a, b):
    R = 6371000.0
    p1, p2 = math.radians(a["lat"]), math.radians(b["lat"])
    dphi = math.radians(b["lat"] - a["lat"])
    dlmb = math.radians(b["lng"] - a["lng"])
    h = math.sin(dphi / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dlmb / 2) ** 2
    return 2 * R * math.asin(math.sqrt(h))


def haversine_matrix(points):
    n = len(points)
    M = [[0.0] * n for _ in range(n)]
    for i in range(n):
        for j in range(i + 1, n):
            d = haversine(points[i], points[j])
            M[i][j] = M[j][i] = d
    return M


def unreachable_points(matrix, points):
    """OSRM returns null where there is no road connection (e.g. islands).
    Returns the points with the most missing connections, or [] if none."""
    missing = [sum(v is None for v in row) for row in matrix]
    worst = max(missing)
    if worst == 0:
        return []
    return [points[i]["query"] for i, m in enumerate(missing) if m == worst]


# ---------------------------------------------------------------- TSP (OR-Tools)
def solve_tsp(matrix, roundtrip=True, fix_start=True, time_limit=5):
    n = len(matrix)
    if n <= 2:
        return list(range(n))

    M = [[int(round(matrix[i][j])) for j in range(n)] for i in range(n)]

    if roundtrip:
        manager = pywrapcp.RoutingIndexManager(n, 1, 0)
        work = M
    else:
        # Open tour: add a dummy node n with zero cost to and from every point.
        size = n + 1
        work = [[0] * size for _ in range(size)]
        for i in range(n):
            for j in range(n):
                work[i][j] = M[i][j]
        if fix_start:
            manager = pywrapcp.RoutingIndexManager(size, 1, [0], [n])
        else:
            manager = pywrapcp.RoutingIndexManager(size, 1, n)

    routing = pywrapcp.RoutingModel(manager)

    def cb(fi, ti):
        return work[manager.IndexToNode(fi)][manager.IndexToNode(ti)]

    cb_idx = routing.RegisterTransitCallback(cb)
    routing.SetArcCostEvaluatorOfAllVehicles(cb_idx)

    params = pywrapcp.DefaultRoutingSearchParameters()
    params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    params.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
    params.time_limit.FromSeconds(time_limit)

    sol = routing.SolveWithParameters(params)
    if sol is None:
        return list(range(n))

    order, index = [], routing.Start(0)
    while not routing.IsEnd(index):
        node = manager.IndexToNode(index)
        if node < n:
            order.append(node)
        index = sol.Value(routing.NextVar(index))
    return order


# ---------------------------------------------------------------- Routes
@app.route("/")
def index():
    return send_from_directory("static", "index.html")


@app.route("/api/optimize", methods=["POST"])
def optimize():
    body = request.get_json(force=True)
    raw = [s.strip() for s in body.get("addresses", []) if s and s.strip()]
    roundtrip = bool(body.get("roundtrip", True))
    fix_start = bool(body.get("fix_start", True))
    optimize_by = body.get("optimize_by", "distance")  # 'distance' | 'duration'

    if len(raw) < 2:
        return jsonify({"error": "Enter at least 2 addresses."}), 400

    # 1) Geocoding (rate-limited for Nominatim)
    points, failed = [], []
    try:
        for i, q in enumerate(raw):
            res = geocode(q)
            if res:
                points.append({**res, "query": q})
            else:
                failed.append(q)
            if not COORD_RE.match(q) and i < len(raw) - 1:
                time.sleep(1.0)  # Nominatim: max 1 request per second
    except requests.RequestException as e:
        return jsonify({"error": f"Geocoding failed: {e}"}), 502

    if len(points) < 2:
        return jsonify({"error": "Too few addresses found.", "failed": failed}), 400

    # 2) Distance and duration matrix (OSRM, Haversine fallback)
    using_fallback = False
    geometry = None
    try:
        dist_m, dur_m = osrm_table(points)
    except Exception:
        using_fallback = True
        dist_m = haversine_matrix(points)
        dur_m = [[d / 13.9 for d in row] for row in dist_m]  # roughly 50 km/h

    if not using_fallback:
        bad = unreachable_points(dist_m, points)
        if bad:
            return jsonify({"error": "No road connection for some addresses.", "failed": bad}), 422

    cost_matrix = dur_m if optimize_by == "duration" else dist_m

    # 3) Solve the TSP
    order = solve_tsp(cost_matrix, roundtrip=roundtrip, fix_start=fix_start,
                      time_limit=5 if len(points) > 25 else 3)

    ordered_pts = [points[i] for i in order]

    # 4) Street geometry (only if OSRM worked)
    if not using_fallback:
        try:
            geometry = osrm_route_geometry(ordered_pts, roundtrip)
        except Exception:
            geometry = None
    if geometry is None:
        geometry = [[p["lat"], p["lng"]] for p in ordered_pts]
        if roundtrip:
            geometry.append([ordered_pts[0]["lat"], ordered_pts[0]["lng"]])

    # 5) Build the response
    stops, total_dist, total_dur = [], 0.0, 0.0
    for pos, idx in enumerate(order):
        if pos == 0:
            leg_d = leg_t = 0.0
        else:
            leg_d = dist_m[order[pos - 1]][idx]
            leg_t = dur_m[order[pos - 1]][idx]
            total_dist += leg_d
            total_dur += leg_t
        p = points[idx]
        stops.append({
            "label": p["label"], "query": p["query"],
            "lat": p["lat"], "lng": p["lng"],
            "leg_distance": leg_d, "leg_duration": leg_t,
        })
    return_leg = None
    if roundtrip and len(order) > 1:
        rd = dist_m[order[-1]][order[0]]
        rt = dur_m[order[-1]][order[0]]
        total_dist += rd
        total_dur += rt
        return_leg = {"distance": rd, "duration": rt}

    return jsonify({
        "stops": stops,
        "return_leg": return_leg,       # back to start (round trip only)
        "total_distance": total_dist,   # meters
        "total_duration": total_dur,    # seconds
        "geometry": geometry,           # [[lat,lng], ...]
        "roundtrip": roundtrip,
        "optimize_by": optimize_by,
        "fallback": using_fallback,     # True = straight-line instead of roads
        "failed": failed,
    })


if __name__ == "__main__":
    app.run(host="127.0.0.1", port=5000, debug=False)
