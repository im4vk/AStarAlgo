# A* Routing Toolkit (Road networks + Spherical demo)
![f](./cache/nyc_astar.gif)


This folder provides two A*-based tools:

- Road-network routing over OpenStreetMap data with A*, Weighted A*, and an inadmissible variant, plus optional visualizations and map exports.
- A spherical A* demo over a latitude–longitude grid (great-circle distances), primarily for educational purposes.

## Contents

- `road_route.py` — A*, Weighted, and Inadmissible A* on real roads using OSMnx/NetworkX
  - Supports length or time cost, bbox/place providers, multi-city routing, step-by-step GIF/MP4 visualization, and Folium HTML map export
- `geo_route.py` — A*, Weighted A*, and Inadmissible A* on a spherical grid (approximate), using great-circle distances
- `cities.py` — Small city-name to lat/lon helper for the spherical demo

---

## Environment setup

A virtual environment is already present in this folder (`Astar/venv`). If not active, you can install dependencies into it using:

```bash
# From project root or from Astar/
python3 -m pip install --upgrade pip
python3 -m pip install "osmnx>=1.9.3,<2" networkx scikit-learn matplotlib pillow folium
```

If you prefer using the bundled venv explicitly:

```bash
# macOS/Linux
source /Users/avinash.kumar2/Downloads/GenAI/beverage-alc-genai/Astar/venv/bin/activate
pip install --upgrade pip
pip install "osmnx>=1.9.3,<2" networkx scikit-learn matplotlib pillow folium
```

Note: OSMnx fetches data from Overpass API. Large areas can be slow and may hit rate/size limits.

---

## Road routing (OpenStreetMap)

Compute shortest routes via real roads. Start/goal can be addresses/place names (geocoded via Nominatim) or raw `lat,lon` pairs.

### Basic single route (bbox provider)

```bash
python3 /Users/avinash.kumar2/Downloads/GenAI/beverage-alc-genai/Astar/road_route.py \
  --start "New York, NY" \
  --goal "Boston, MA" \
  --provider bbox --buffer-km 20 \
  --algo astar --cost length
```

- `--cost length` uses meters; `--cost time` uses seconds (requires inferred speeds).
- `--provider bbox` builds a bounding-box corridor around start/goal with `--buffer-km`.

### Country/region scope (place provider)

```bash
python3 /Users/avinash.kumar2/Downloads/GenAI/beverage-alc-genai/Astar/road_route.py \
  --start "Los Angeles, CA" \
  --goal "San Francisco, CA" \
  --provider place --place "California, USA" \
  --algo astar --cost time
```

### Weighted / Inadmissible A*

```bash
# Faster search, may be suboptimal (w > 1)
python3 /Users/avinash.kumar2/Downloads/GenAI/beverage-alc-genai/Astar/road_route.py \
  --start "Paris, France" --goal "Lyon, France" \
  --provider place --place "France" \
  --algo weighted --weight 1.8

# Inadmissible variant (same heuristic inflation), labeled separately
python3 /Users/avinash.kumar2/Downloads/GenAI/beverage-alc-genai/Astar/road_route.py \
  --start "Paris, France" --goal "Lyon, France" \
  --provider place --place "France" \
  --algo inadmissible --weight 2.0
```

### Multi-city routing (fixed order)

Provide a semicolon-separated list; the tool routes each leg and prints per-leg and total summaries.

```bash
python3 /Users/avinash.kumar2/Downloads/GenAI/beverage-alc-genai/Astar/road_route.py \
  --cities "New York, NY; Boston, MA; Providence, RI" \
  --provider bbox --buffer-km 20 \
  --algo astar --cost length \
  --save-folium /Users/avinash.kumar2/Downloads/GenAI/beverage-alc-genai/Astar/cache/ny_bos_prov.html \
  --viz-gif /Users/avinash.kumar2/Downloads/GenAI/beverage-alc-genai/Astar/cache/ny_bos_prov.gif \
  --viz-color f --viz-sample 10 --viz-max-frames 200
```

Interactive prompts (for cities and place scope):

```bash
python3 /Users/avinash.kumar2/Downloads/GenAI/beverage-alc-genai/Astar/road_route.py --interactive --provider place
```

### Visualizations and exports

- Save a step-by-step A* visualization as GIF/MP4:

```bash
# GIF (color nodes by f or g; sample every 5 expansions; max 400 frames)
python3 /Users/avinash.kumar2/Downloads/GenAI/beverage-alc-genai/Astar/road_route.py \
  --start "40.7812,-73.9665" --goal "40.7580,-73.9855" \
  --provider bbox --buffer-km 3 \
  --algo astar --cost length \
  --viz-gif /Users/avinash.kumar2/Downloads/GenAI/beverage-alc-genai/Astar/cache/nyc_astar.gif \
  --viz-color f --viz-sample 5 --viz-max-frames 200

# MP4 (requires ffmpeg on your system)
python3 /Users/avinash.kumar2/Downloads/GenAI/beverage-alc-genai/Astar/road_route.py \
  --start "A" --goal "B" --provider bbox \
  --viz-mp4 /tmp/route.mp4 --viz-color g
```

- Export a Folium HTML map and/or GeoJSON:

```bash
python3 /Users/avinash.kumar2/Downloads/GenAI/beverage-alc-genai/Astar/road_route.py \
  --start "New York, NY" --goal "Boston, MA" \
  --provider bbox --buffer-km 20 \
  --algo astar --cost length \
  --save-folium /Users/avinash.kumar2/Downloads/GenAI/beverage-alc-genai/Astar/cache/route.html \
  --save-geojson /Users/avinash.kumar2/Downloads/GenAI/beverage-alc-genai/Astar/cache/route.geojson
```

### Notes and tips

- For very long routes, prefer `--provider place` with a country/region scope, or a corridor of states/provinces.
- `--cost time` uses inferred speeds (fallback 50 km/h) and yields optimistic A* heuristics.
- Large areas may trigger Overpass API subdivision; expect longer fetch times.

---

## Spherical A* demo (great-circle)

Educational demo of A*, Weighted A*, and an inadmissible variant over a coarse lat–lon grid. This computes approximate geodesic distances, not road routes.

### Example: New York → London

```bash
python3 /Users/avinash.kumar2/Downloads/GenAI/beverage-alc-genai/Astar/geo_route.py \
  --start "New York" --goal "London" \
  --algo astar --grid-deg 2.0
```

- Use `--algo weighted --weight 1.8` for faster (potentially suboptimal) search.
- Use `--print-path` to dump grid path coordinates.

---

## Troubleshooting

- If you see CRS/nearest node errors, ensure `scikit-learn` is installed (used by OSMnx for nearest node queries on unprojected graphs).
- For MP4 export, ensure `ffmpeg` is installed and on PATH.
- If Overpass queries are slow or fail, try smaller `--buffer-km`, use city-level `--place`, or retry later.

---

## License

Provided as-is for educational and internal use.
