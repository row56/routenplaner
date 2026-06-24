"""
Routenplaner - Backend
Geocoding via Nominatim, echte Fahrdistanzen via OSRM, TSP via OR-Tools.

Start:  python app.py   ->  http://localhost:5000
"""
import os
import re
import time
import math
import requests
from flask import Flask, request, jsonify, send_from_directory
from ortools.constraint_solver import pywrapcp, routing_enums_pb2

app = Flask(__name__, static_folder="static")

# Konfigurierbar per Umgebungsvariable. Default = oeffentliche Demo-Server.
# Fuer ernsthafte Nutzung eigenen OSRM via Docker betreiben und OSRM_URL setzen.
NOMINATIM_URL = os.environ.get("NOMINATIM_URL", "https://nominatim.openstreetmap.org/search")
OSRM_URL = os.environ.get("OSRM_URL", "https://router.project-osrm.org")
USER_AGENT = os.environ.get("GEOCODER_UA", "routenplaner-local/1.0")

_geo_cache = {}

COORD_RE = re.compile(r"^\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*$")


# ---------------------------------------------------------------- Geocoding
def geocode(query):
    """Adresse -> {lat, lng, label} oder None. Akzeptiert auch 'lat, lng'."""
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
def osrm_table(points, annotation):
    """points: [{lat,lng}] -> NxN Matrix (annotation = 'distance' Meter oder 'duration' Sek)."""
    coords = ";".join(f"{p['lng']},{p['lat']}" for p in points)
    url = f"{OSRM_URL}/table/v1/driving/{coords}"
    r = requests.get(url, params={"annotations": annotation}, timeout=40)
    r.raise_for_status()
    data = r.json()
    if data.get("code") != "Ok":
        raise RuntimeError(f"OSRM table: {data.get('code')}")
    return data["distances"] if annotation == "distance" else data["durations"]


def osrm_table_both(points):
    coords = ";".join(f"{p['lng']},{p['lat']}" for p in points)
    url = f"{OSRM_URL}/table/v1/driving/{coords}"
    r = requests.get(url, params={"annotations": "distance,duration"}, timeout=40)
    r.raise_for_status()
    data = r.json()
    if data.get("code") != "Ok":
        raise RuntimeError(f"OSRM table: {data.get('code')}")
    return data["distances"], data["durations"]


def osrm_route_geometry(ordered_points, roundtrip):
    """Echte Strassen-Geometrie fuer die optimierte Reihenfolge. -> [[lat,lng], ...]"""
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


# ---------------------------------------------------------------- Haversine-Fallback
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


# ---------------------------------------------------------------- TSP (OR-Tools)
def solve_tsp(matrix, roundtrip=True, fix_start=True, time_limit=5):
    n = len(matrix)
    if n <= 2:
        return list(range(n))

    M = [[int(round(matrix[i][j])) for j in range(n)] for i in range(n)]

    if roundtrip:
        manager = pywrapcp.RoutingIndexManager(n, 1, 0)
        work, real_n = M, n
    elif fix_start:
        size = n + 1
        work = [[0] * size for _ in range(size)]
        for i in range(n):
            for j in range(n):
                work[i][j] = M[i][j]
        manager = pywrapcp.RoutingIndexManager(size, 1, [0], [n])
        real_n = n
    else:
        size = n + 1
        work = [[0] * size for _ in range(size)]
        for i in range(n):
            for j in range(n):
                work[i][j] = M[i][j]
        manager = pywrapcp.RoutingIndexManager(size, 1, n)
        real_n = n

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
        if node < real_n:
            order.append(node)
        index = sol.Value(routing.NextVar(index))
    return order


def leg(matrix, a, b):
    return matrix[a][b]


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
        return jsonify({"error": "Mindestens 2 Adressen angeben."}), 400

    # 1) Geocoding (mit Rate-Limit fuer Nominatim)
    points, failed = [], []
    try:
        for i, q in enumerate(raw):
            res = geocode(q)
            if res:
                points.append({**res, "query": q})
            else:
                failed.append(q)
            if not COORD_RE.match(q) and i < len(raw) - 1:
                time.sleep(1.0)  # Nominatim: max 1 Anfrage/Sek
    except requests.RequestException as e:
        return jsonify({"error": f"Geocoding fehlgeschlagen: {e}"}), 502

    if len(points) < 2:
        return jsonify({"error": "Zu wenige Adressen gefunden.", "failed": failed}), 400

    # 2) Distanz- + Zeitmatrix (OSRM, mit Haversine-Fallback)
    using_fallback = False
    geometry = None
    try:
        dist_m, dur_m = osrm_table_both(points)
    except Exception:
        using_fallback = True
        dist_m = haversine_matrix(points)
        dur_m = [[d / 13.9 for d in row] for row in dist_m]  # grob 50 km/h

    cost_matrix = dur_m if optimize_by == "duration" else dist_m

    # 3) TSP loesen
    order = solve_tsp(cost_matrix, roundtrip=roundtrip, fix_start=fix_start,
                      time_limit=5 if len(points) > 25 else 3)

    ordered_pts = [points[i] for i in order]

    # 4) Echte Geometrie (nur wenn OSRM lief)
    if not using_fallback:
        try:
            geometry = osrm_route_geometry(ordered_pts, roundtrip)
        except Exception:
            geometry = None
    if geometry is None:
        geometry = [[p["lat"], p["lng"]] for p in ordered_pts]
        if roundtrip:
            geometry.append([ordered_pts[0]["lat"], ordered_pts[0]["lng"]])

    # 5) Aufbereiten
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
        rt_ = dur_m[order[-1]][order[0]]
        total_dist += rd
        total_dur += rt_
        return_leg = {"distance": rd, "duration": rt_}

    return jsonify({
        "stops": stops,
        "return_leg": return_leg,       # Rückweg zum Start (nur bei Rundreise)
        "total_distance": total_dist,   # Meter
        "total_duration": total_dur,    # Sekunden
        "geometry": geometry,           # [[lat,lng], ...]
        "roundtrip": roundtrip,
        "optimize_by": optimize_by,
        "fallback": using_fallback,     # True = Luftlinie statt Strasse
        "failed": failed,
    })


if __name__ == "__main__":
    app.run(host="127.0.0.1", port=5000, debug=False)
