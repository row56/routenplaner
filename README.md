# Routenplaner

Tourenoptimierung für viele Adressen. Geocoding über Nominatim, echte
Fahrdistanzen über OSRM, TSP gelöst mit Google OR-Tools. Schönes Web-Frontend
mit Karte.

## Setup

```bash
pip install -r requirements.txt
python app.py
```

Dann im Browser: http://localhost:5000

## Bedienung

- Adressen in das Feld, eine pro Zeile. Statt Adresse geht auch direkt `lat, lng`
  (überspringt das Geocoding).
- **Optimieren nach**: kürzeste Strecke oder schnellste Fahrzeit.
- **Rundreise**: zurück zum Start, oder offene Tour.
- **Fixer Start**: erste Adresse als Beginn, sonst sucht der Solver auch den
  besten Startpunkt.

Ergebnis: optimierte Reihenfolge auf der Karte (echte Straßengeometrie) plus
Wegprotokoll mit Distanz und Fahrzeit je Etappe.

## Wie es rechnet

1. **Geocoding** (Nominatim): Adresse → Koordinaten. Nominatim erlaubt max
   1 Anfrage/Sekunde, 50 Adressen dauern also ~1 Minute beim ersten Lauf.
   Ergebnisse werden im Prozess gecacht.
2. **Distanzmatrix** (OSRM `/table`): echte Fahrdistanzen und -zeiten zwischen
   allen Punkten in einem Aufruf.
3. **TSP** (OR-Tools): Reihenfolge mit minimaler Gesamtstrecke bzw. -zeit.
   Path-Cheapest-Arc als Startlösung, dann Guided Local Search. Bei 50 Punkten
   praktisch optimal in wenigen Sekunden.
4. **Geometrie** (OSRM `/route`): die tatsächliche Linie entlang der Straßen für
   die finale Reihenfolge.

## OSRM: Demo-Server vs. eigener Server

Standardmäßig nutzt das Tool den öffentlichen OSRM-Demo-Server
(`router.project-osrm.org`). Der ist für Tests okay, hat aber Fair-Use-Limits
und nur das `driving`-Profil. Für ernsthaften oder häufigen Einsatz lieber
eigenen OSRM per Docker:

```bash
# Beispiel: Karte von Brandenburg
wget https://download.geofabrik.de/europe/germany/brandenburg-latest.osm.pbf
docker run -t -v "${PWD}:/data" ghcr.io/project-osrm/osrm-backend osrm-extract -p /opt/car.lua /data/brandenburg-latest.osm.pbf
docker run -t -v "${PWD}:/data" ghcr.io/project-osrm/osrm-backend osrm-partition /data/brandenburg-latest.osrm
docker run -t -v "${PWD}:/data" ghcr.io/project-osrm/osrm-backend osrm-customize /data/brandenburg-latest.osrm
docker run -t -i -p 5001:5000 -v "${PWD}:/data" ghcr.io/project-osrm/osrm-backend osrm-routed --algorithm mld /data/brandenburg-latest.osrm
```

Dann den Routenplaner mit eigenem OSRM starten:

```bash
OSRM_URL=http://localhost:5001 python app.py
```

Falls OSRM nicht erreichbar ist, fällt das Tool automatisch auf Luftlinie
(Haversine) zurück und zeigt das an. Reihenfolge bleibt meist brauchbar, die
Distanzen sind dann aber Luftlinie statt Straße.

## Konfiguration (Umgebungsvariablen)

| Variable        | Default                                   | Zweck                          |
|-----------------|-------------------------------------------|--------------------------------|
| `OSRM_URL`      | `https://router.project-osrm.org`         | OSRM-Server                    |
| `NOMINATIM_URL` | `https://nominatim.openstreetmap.org/search` | Geocoder                    |
| `GEOCODER_UA`   | `routenplaner-local/1.0`                  | User-Agent für Nominatim       |

## Dateien

```
app.py              Flask-Backend: Geocoding, OSRM, OR-Tools-Solver
static/index.html   Frontend (eigenständig, kein Build nötig)
requirements.txt
LICENSE             MIT
.gitignore
```

## Auf GitHub pushen

Das Repo ist lokal schon initialisiert (ein Commit). Neues leeres Repo auf
GitHub anlegen, dann:

```bash
git remote add origin git@github.com:row56/routenplaner.git
git branch -M main
git push -u origin main
```

## Lizenz

MIT. Bei Bedarf einfach `LICENSE` austauschen.
