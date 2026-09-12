# Routenplaner

Tour optimization for many addresses. Geocoding via Nominatim, real driving
distances via OSRM, TSP solved with Google OR-Tools. Clean web frontend with a
map.

## Setup

```bash
pip install -r requirements.txt
python app.py
```

Then open http://localhost:5000 in your browser.

## Usage

- Addresses go in the text field, one per line. You can also pass `lat, lng`
  directly instead of an address (this skips geocoding).
- **Optimize for**: shortest distance or fastest driving time.
- **Round trip**: return to the start, or leave the tour open.
- **Fixed start**: use the first address as the starting point, otherwise the
  solver also picks the best starting point.

Result: the optimized order on the map (real street geometry) plus a route log
with distance and driving time per leg.

## How it computes

1. **Geocoding** (Nominatim): address → coordinates. Nominatim allows at most
   1 request per second, so 50 addresses take about a minute on the first run.
   Results are cached in-process.
2. **Distance matrix** (OSRM `/table`): real driving distances and times between
   all points in a single call.
3. **TSP** (OR-Tools): the order with minimal total distance or time.
   Path-Cheapest-Arc as the initial solution, then Guided Local Search. For 50
   points this is practically optimal within a few seconds.
4. **Geometry** (OSRM `/route`): the actual line along the streets for the final
   order.

## OSRM: demo server vs. your own server

By default the tool uses the public OSRM demo server
(`router.project-osrm.org`). That is fine for testing, but it has fair-use
limits and only the `driving` profile. For serious or frequent use, run your own
OSRM via Docker:

```bash
# Example: map of Brandenburg
wget https://download.geofabrik.de/europe/germany/brandenburg-latest.osm.pbf
docker run -t -v "${PWD}:/data" ghcr.io/project-osrm/osrm-backend osrm-extract -p /opt/car.lua /data/brandenburg-latest.osm.pbf
docker run -t -v "${PWD}:/data" ghcr.io/project-osrm/osrm-backend osrm-partition /data/brandenburg-latest.osrm
docker run -t -v "${PWD}:/data" ghcr.io/project-osrm/osrm-backend osrm-customize /data/brandenburg-latest.osrm
docker run -t -i -p 5001:5000 -v "${PWD}:/data" ghcr.io/project-osrm/osrm-backend osrm-routed --algorithm mld /data/brandenburg-latest.osrm
```

Then start the route planner against your own OSRM:

```bash
OSRM_URL=http://localhost:5001 python app.py
```

If OSRM is unreachable, the tool automatically falls back to straight-line
(Haversine) distances and says so. The order usually stays usable, but the
distances are then as-the-crow-flies rather than along roads.

## Configuration (environment variables)

| Variable        | Default                                      | Purpose                   |
|-----------------|----------------------------------------------|---------------------------|
| `OSRM_URL`      | `https://router.project-osrm.org`            | OSRM server               |
| `NOMINATIM_URL` | `https://nominatim.openstreetmap.org/search` | Geocoder                  |
| `GEOCODER_UA`   | `routenplaner-local/1.0`                     | User-Agent for Nominatim  |

## Files

```
app.py              Flask backend: geocoding, OSRM, OR-Tools solver
static/index.html   Frontend (standalone, no build step)
requirements.txt
LICENSE             MIT
.gitignore
```

## License

MIT. Swap out `LICENSE` if you need something else.
