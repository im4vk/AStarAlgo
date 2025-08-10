from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Optional, Tuple, Dict, Set

import networkx as nx

# Third-party heavy deps; ensure installed in venv: osmnx pulls geopandas, shapely, etc.
try:
    import osmnx as ox
except Exception as exc:  # pragma: no cover
    raise SystemExit(
        "osmnx is required. Install in your venv: pip install osmnx"
    ) from exc


ox.settings.log_console = False


EARTH_RADIUS_M = 6371008.8


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dphi = phi2 - phi1
    dlambda = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(
        dlambda / 2
    ) ** 2
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
    return EARTH_RADIUS_M * c


def parse_point(s: str) -> Tuple[float, float]:
    """Parse 'lat,lon' or geocode a place/address string using Nominatim.

    Returns (lat, lon) in degrees.
    """
    t = s.strip()
    # Try direct coordinates first
    if "," in t:
        a, b = t.split(",", 1)
        try:
            return float(a.strip()), float(b.strip())
        except ValueError:
            pass
    # Fall back to geocoding via OSM Nominatim
    loc = ox.geocode(t)
    # ox.geocode returns (lat, lon)
    return float(loc[0]), float(loc[1])


def deg_buffer(lat: float, buffer_km: float) -> Tuple[float, float]:
    dlat = buffer_km / 111.0
    dlon = buffer_km / (111.0 * max(0.1, math.cos(math.radians(lat))))
    return dlat, dlon


def build_graph(
    start: Tuple[float, float],
    goal: Tuple[float, float],
    provider: str,
    buffer_km: float,
    place: Optional[str],
    network_type: str = "drive",
):
    if provider == "place":
        if not place:
            raise ValueError("--place is required when --provider place")
        G = ox.graph_from_place(place, network_type=network_type, simplify=True)
    elif provider == "bbox":
        (slat, slon), (glat, glon) = start, goal
        mid_lat = (slat + glat) / 2.0
        dlat, dlon = deg_buffer(mid_lat, buffer_km)
        north = max(slat, glat) + dlat
        south = min(slat, glat) - dlat
        east = max(slon, glon) + dlon
        west = min(slon, glon) - dlon
        G = ox.graph_from_bbox(north, south, east, west, network_type=network_type, simplify=True)
    else:
        raise ValueError(f"Unknown provider: {provider}")

    # Retain only largest connected component to avoid dead-ends
    G = ox.utils_graph.get_largest_component(G, strongly=True)
    return G


def to_simple_digraph(G_multi: nx.MultiDiGraph, weight_key: str) -> nx.DiGraph:
    H = nx.DiGraph()
    # Preserve graph-level attributes like CRS
    H.graph.update(G_multi.graph)
    H.add_nodes_from(G_multi.nodes(data=True))
    for u, v, data in G_multi.edges(data=True):
        w = data.get(weight_key)
        if w is None:
            continue
        if H.has_edge(u, v):
            if w < H[u][v].get(weight_key, float("inf")):
                H[u][v].clear()
                H[u][v].update(data)
        else:
            H.add_edge(u, v, **data)
    return H


def ensure_speeds_and_times(G: nx.MultiDiGraph) -> None:
    if not all("length" in d for _, _, d in G.edges(data=True)):
        G = ox.add_edge_lengths(G)
    ox.speed.add_edge_speeds(G, fallback=50)  # km/h fallback
    ox.speed.add_edge_travel_times(G)


def astar_route(
    G_in: nx.MultiDiGraph,
    start: Tuple[float, float],
    goal: Tuple[float, float],
    algo: str,
    weight: float,
    cost: str,
    capture_steps: bool = False,
    viz_sample_every: int = 1,
    viz_max_frames: int = 1000,
) -> Tuple[List[int], float, Optional[List[Dict[str, object]]]]:
    # Prepare graph and weights
    if cost == "time":
        ensure_speeds_and_times(G_in)
        weight_key = "travel_time"  # seconds
    else:
        # ensure 'length' exists
        if not all("length" in d for _, _, d in G_in.edges(data=True)):
            G_in = ox.add_edge_lengths(G_in)
        weight_key = "length"  # meters

    G = to_simple_digraph(G_in, weight_key=weight_key)

    # Nearest nodes by (lon, lat)
    s_lat, s_lon = start
    g_lat, g_lon = goal
    # Use original graph for nearest nodes to ensure CRS metadata is available
    s_node = ox.distance.nearest_nodes(G_in, s_lon, s_lat)
    g_node = ox.distance.nearest_nodes(G_in, g_lon, g_lat)

    # Heuristic: straight-line distance or time proxy
    def heuristic(u: int, v: int) -> float:
        u_lat = G.nodes[u]["y"]
        u_lon = G.nodes[u]["x"]
        v_lat = G.nodes[v]["y"]
        v_lon = G.nodes[v]["x"]
        meters = haversine_m(u_lat, u_lon, v_lat, v_lon)
        if cost == "time":
            # Estimate optimistic time using a high speed (e.g., 130 km/h)
            max_speed_m_s = 130_000 / 3600.0
            h = meters / max_speed_m_s
        else:
            h = meters
        if algo == "astar":
            return h
        else:  # weighted or inadmissible: inflate heuristic
            return weight * h

    # Weight accessor
    def weight_fn(u: int, v: int, d: dict) -> float:
        return float(d.get(weight_key, float("inf")))

    if not capture_steps:
        path_nodes = nx.astar_path(G, s_node, g_node, heuristic=heuristic, weight=weight_fn)
        total = 0.0
        for u, v in zip(path_nodes[:-1], path_nodes[1:]):
            total += weight_fn(u, v, G[u][v])
        return path_nodes, total, None

    # Custom A* to record steps
    import heapq

    counter = 0
    open_heap: List[Tuple[float, int, int]] = []  # (f, counter, node)
    g_score: Dict[int, float] = {s_node: 0.0}
    came_from: Dict[int, int] = {}
    open_set: Set[int] = {s_node}
    closed: Set[int] = set()

    def f_of(node: int) -> float:
        h = heuristic(node, g_node)
        return g_score.get(node, float("inf")) + h

    heapq.heappush(open_heap, (f_of(s_node), counter, s_node))

    frames: List[Dict[str, object]] = []
    steps_captured = 0
    expansions = 0
    while open_heap:
        _, _, current = heapq.heappop(open_heap)
        if current in closed:
            continue
        closed.add(current)
        expansions += 1

        if expansions % max(1, viz_sample_every) == 0 and steps_captured < viz_max_frames:
            # capture g and f values for optional colorization
            captured_nodes = set(open_set) | set(closed) | {current}
            g_vals = {n: float(g_score.get(n, float("inf"))) for n in captured_nodes}
            f_vals = {
                n: float(g_score.get(n, float("inf")) + heuristic(n, g_node)) for n in captured_nodes
            }
            frames.append(
                {
                    "current": [current],
                    "open": list(open_set),
                    "closed": list(closed),
                    "g": g_vals,
                    "f": f_vals,
                }
            )
            steps_captured += 1

        if current == g_node:
            break

        for neighbor in G.successors(current):
            tentative_g = g_score[current] + weight_fn(current, neighbor, G[current][neighbor])
            if tentative_g < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                counter += 1
                heapq.heappush(open_heap, (tentative_g + heuristic(neighbor, g_node), counter, neighbor))
                open_set.add(neighbor)

    # Reconstruct path
    if g_node not in came_from and g_node != s_node:
        path_nodes = [s_node, g_node]
    else:
        path_nodes = [g_node]
        c = g_node
        while c != s_node:
            c = came_from.get(c, s_node)
            path_nodes.append(c)
            if c == s_node:
                break
        path_nodes.reverse()

    total = 0.0
    for u, v in zip(path_nodes[:-1], path_nodes[1:]):
        total += weight_fn(u, v, G[u][v])
    return path_nodes, total, frames


def render_viz_gif(
    G: nx.DiGraph,
    steps: List[Dict[str, object]],
    path_nodes: List[int],
    out_path: str,
    color_mode: str = "none",
) -> None:
    try:
        import matplotlib.pyplot as plt
        from matplotlib.collections import LineCollection
        from matplotlib.animation import FuncAnimation, PillowWriter
    except Exception as exc:  # pragma: no cover
        raise SystemExit("matplotlib is required for --viz gif. pip install matplotlib") from exc

    # Build edges as a LineCollection (static background)
    lines = []
    for u, v in G.edges():
        x1, y1 = G.nodes[u]["x"], G.nodes[u]["y"]
        x2, y2 = G.nodes[v]["x"], G.nodes[v]["y"]
        lines.append([(x1, y1), (x2, y2)])

    fig, ax = plt.subplots(figsize=(8, 8))
    lc = LineCollection(lines, colors="#cccccc", linewidths=0.5, alpha=0.7)
    ax.add_collection(lc)

    xs = [G.nodes[n]["x"] for n in G.nodes]
    ys = [G.nodes[n]["y"] for n in G.nodes]
    ax.set_xlim(min(xs), max(xs))
    ax.set_ylim(min(ys), max(ys))
    ax.set_aspect("equal", adjustable="box")
    ax.axis("off")

    # Dynamic artists
    open_scatter = ax.scatter([], [], s=4, c="#ff9800", label="open")
    closed_scatter = ax.scatter([], [], s=2, c="#e53935", label="closed")
    current_scatter = ax.scatter([], [], s=18, c="#1e88e5", label="current")
    path_line, = ax.plot([], [], color="#2e7d32", linewidth=2, label="path")

    def update(frame_idx: int):
        step = steps[frame_idx]
        open_nodes = step["open"]  # type: ignore[index]
        closed_nodes = step["closed"]  # type: ignore[index]
        current_nodes = step["current"]  # type: ignore[index]
        if color_mode in ("f", "g") and ("f" in step or "g" in step):
            import numpy as np
            from matplotlib import cm
            vals_map = step["f"] if color_mode == "f" else step["g"]  # type: ignore[index]
            def colored_offsets(nodes_list):
                if not nodes_list:
                    return [], []
                vals = [float(vals_map.get(n, float("inf"))) for n in nodes_list]  # type: ignore[arg-type]
                arr = np.array(vals, dtype=float)
                finite = arr[np.isfinite(arr)]
                if finite.size == 0:
                    colors = ["#ff9800"] * len(nodes_list)
                else:
                    vmin, vmax = float(finite.min()), float(finite.max())
                    vmax = vmin + 1e-9 if vmax == vmin else vmax
                    norm = (arr - vmin) / (vmax - vmin)
                    cmap = cm.get_cmap("viridis")
                    colors = [cmap(float(x)) for x in norm]
                offsets = [(G.nodes[n]["x"], G.nodes[n]["y"]) for n in nodes_list]
                return offsets, colors
            open_offsets, open_colors = colored_offsets(open_nodes)
            closed_offsets, closed_colors = colored_offsets(closed_nodes)
            open_scatter.set_offsets(open_offsets)
            open_scatter.set_color(open_colors)
            closed_scatter.set_offsets(closed_offsets)
            closed_scatter.set_color(closed_colors)
        else:
            open_scatter.set_offsets([(G.nodes[n]["x"], G.nodes[n]["y"]) for n in open_nodes])
            closed_scatter.set_offsets([(G.nodes[n]["x"], G.nodes[n]["y"]) for n in closed_nodes])
        current_scatter.set_offsets([(G.nodes[n]["x"], G.nodes[n]["y"]) for n in current_nodes])
        if frame_idx == len(steps) - 1 and path_nodes:
            xs_p = [G.nodes[n]["x"] for n in path_nodes]
            ys_p = [G.nodes[n]["y"] for n in path_nodes]
            path_line.set_data(xs_p, ys_p)
        return open_scatter, closed_scatter, current_scatter, path_line

    anim = FuncAnimation(fig, update, frames=len(steps), interval=50, blit=True)
    writer = PillowWriter(fps=10)
    anim.save(out_path, writer=writer)
    plt.close(fig)


def render_viz_mp4(
    G: nx.DiGraph,
    steps: List[Dict[str, object]],
    path_nodes: List[int],
    out_path: str,
    color_mode: str = "none",
    fps: int = 20,
) -> None:
    try:
        import matplotlib.pyplot as plt
        from matplotlib.collections import LineCollection
        from matplotlib.animation import FuncAnimation, FFMpegWriter
    except Exception as exc:  # pragma: no cover
        raise SystemExit("matplotlib with ffmpeg is required for --viz-mp4. Install ffmpeg.") from exc

    lines = []
    for u, v in G.edges():
        x1, y1 = G.nodes[u]["x"], G.nodes[u]["y"]
        x2, y2 = G.nodes[v]["x"], G.nodes[v]["y"]
        lines.append([(x1, y1), (x2, y2)])

    fig, ax = plt.subplots(figsize=(8, 8))
    lc = LineCollection(lines, colors="#cccccc", linewidths=0.5, alpha=0.7)
    ax.add_collection(lc)
    xs = [G.nodes[n]["x"] for n in G.nodes]
    ys = [G.nodes[n]["y"] for n in G.nodes]
    ax.set_xlim(min(xs), max(xs))
    ax.set_ylim(min(ys), max(ys))
    ax.set_aspect("equal", adjustable="box")
    ax.axis("off")

    open_scatter = ax.scatter([], [], s=4, c="#ff9800")
    closed_scatter = ax.scatter([], [], s=2, c="#e53935")
    current_scatter = ax.scatter([], [], s=18, c="#1e88e5")
    path_line, = ax.plot([], [], color="#2e7d32", linewidth=2)

    def update(frame_idx: int):
        step = steps[frame_idx]
        open_nodes = step["open"]  # type: ignore[index]
        closed_nodes = step["closed"]  # type: ignore[index]
        current_nodes = step["current"]  # type: ignore[index]
        if color_mode in ("f", "g") and ("f" in step or "g" in step):
            import numpy as np
            from matplotlib import cm
            vals_map = step["f"] if color_mode == "f" else step["g"]  # type: ignore[index]
            def colored_offsets(nodes_list):
                if not nodes_list:
                    return [], []
                vals = [float(vals_map.get(n, float("inf"))) for n in nodes_list]  # type: ignore[arg-type]
                arr = np.array(vals, dtype=float)
                finite = arr[np.isfinite(arr)]
                if finite.size == 0:
                    colors = ["#ff9800"] * len(nodes_list)
                else:
                    vmin, vmax = float(finite.min()), float(finite.max())
                    vmax = vmin + 1e-9 if vmax == vmin else vmax
                    norm = (arr - vmin) / (vmax - vmin)
                    cmap = cm.get_cmap("viridis")
                    colors = [cmap(float(x)) for x in norm]
                offsets = [(G.nodes[n]["x"], G.nodes[n]["y"]) for n in nodes_list]
                return offsets, colors
            open_offsets, open_colors = colored_offsets(open_nodes)
            closed_offsets, closed_colors = colored_offsets(closed_nodes)
            open_scatter.set_offsets(open_offsets)
            open_scatter.set_color(open_colors)
            closed_scatter.set_offsets(closed_offsets)
            closed_scatter.set_color(closed_colors)
        else:
            open_scatter.set_offsets([(G.nodes[n]["x"], G.nodes[n]["y"]) for n in open_nodes])
            closed_scatter.set_offsets([(G.nodes[n]["x"], G.nodes[n]["y"]) for n in closed_nodes])
        current_scatter.set_offsets([(G.nodes[n]["x"], G.nodes[n]["y"]) for n in current_nodes])
        if frame_idx == len(steps) - 1 and path_nodes:
            xs_p = [G.nodes[n]["x"] for n in path_nodes]
            ys_p = [G.nodes[n]["y"] for n in path_nodes]
            path_line.set_data(xs_p, ys_p)
        return open_scatter, closed_scatter, current_scatter, path_line

    from matplotlib.animation import FuncAnimation
    anim = FuncAnimation(fig, update, frames=len(steps), interval=50, blit=True)
    writer = FFMpegWriter(fps=fps)
    anim.save(out_path, writer=writer)
    plt.close(fig)


def export_folium_map(G: nx.DiGraph, nodes: List[int], out_html: str) -> None:
    try:
        import folium
    except Exception as exc:  # pragma: no cover
        raise SystemExit("folium is required for --save-folium. pip install folium") from exc
    # Center map at path midpoint
    if nodes:
        mid_idx = len(nodes) // 2
        center = (G.nodes[nodes[mid_idx]]["y"], G.nodes[nodes[mid_idx]]["x"])
    else:
        # fallback to first node
        first = next(iter(G.nodes))
        center = (G.nodes[first]["y"], G.nodes[first]["x"])
    m = folium.Map(location=center, zoom_start=13, tiles="cartodbpositron")
    # Add path polyline
    coords = [(G.nodes[n]["y"], G.nodes[n]["x"]) for n in nodes]
    if coords:
        folium.PolyLine(coords, color="green", weight=4, opacity=0.9).add_to(m)
        folium.CircleMarker(coords[0], radius=5, color="blue", fill=True, tooltip="start").add_to(m)
        folium.CircleMarker(coords[-1], radius=5, color="red", fill=True, tooltip="goal").add_to(m)
    m.save(out_html)
def path_to_geojson(G: nx.DiGraph, nodes: List[int]) -> dict:
    coords = [(G.nodes[n]["x"], G.nodes[n]["y"]) for n in nodes]
    return {
        "type": "FeatureCollection",
        "features": [
            {
                "type": "Feature",
                "properties": {},
                "geometry": {"type": "LineString", "coordinates": coords},
            }
        ],
    }


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Road routing via A*/Weighted on OSM")
    p.add_argument("--cities", type=str, default=None, help="Semicolon-separated list of cities/addresses or 'lat,lon' (e.g., 'NYC; Boston, MA')")
    p.add_argument("--start", required=False, help="'lat,lon' or address/place")
    p.add_argument("--goal", required=False, help="'lat,lon' or address/place")
    p.add_argument("--interactive", action="store_true", help="Prompt for cities and scope when missing")
    p.add_argument("--algo", choices=["astar", "weighted", "inadmissible"], default="astar")
    p.add_argument("--weight", type=float, default=1.5, help=">1 for weighted/inadmissible")
    p.add_argument("--cost", choices=["length", "time"], default="length")
    p.add_argument("--provider", choices=["bbox", "place"], default="bbox")
    p.add_argument("--place", type=str, default=None, help="Place name when provider=place")
    p.add_argument("--buffer-km", type=float, default=20.0, help="BBox buffer around start/goal")
    p.add_argument("--print-path", action="store_true", help="Print node coords (lat,lon)")
    p.add_argument("--save-geojson", type=str, default=None, help="Output GeoJSON filepath")
    p.add_argument("--save-folium", type=str, default=None, help="Output Folium HTML map filepath")
    p.add_argument("--viz-color", choices=["none", "f", "g"], default="none", help="Color by f or g")
    p.add_argument("--viz-mp4", type=str, default=None, help="Save A* step visualization as MP4 (requires ffmpeg)")
    p.add_argument("--viz-gif", type=str, default=None, help="Save A* step visualization as GIF")
    p.add_argument("--viz-sample", type=int, default=10, help="Capture every Nth expansion")
    p.add_argument("--viz-max-frames", type=int, default=400, help="Max frames to render")
    return p.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> None:
    args = parse_args(argv)
    # Collect coordinates from --cities or start/goal
    coords: List[Tuple[float, float]] = []
    if args.cities:
        raw = [s.strip() for s in args.cities.replace("\n", ";").split(";") if s.strip()]
        if len(raw) < 2:
            raise SystemExit("--cities requires at least two entries")
        coords = [parse_point(x) for x in raw]
    else:
        if not args.start or not args.goal:
            if args.interactive:
                try:
                    start_in = input("Enter start city/address (or lat,lon): ").strip()
                    goal_in = input("Enter goal city/address (or lat,lon): ").strip()
                    args.start, args.goal = start_in, goal_in
                except EOFError:
                    raise SystemExit("Start/goal required")
            else:
                raise SystemExit("--start and --goal are required (or use --cities)")
        coords = [parse_point(args.start), parse_point(args.goal)]

    # Choose provider/place interactively if requested and missing
    provider = args.provider
    place = args.place
    if args.interactive and provider == "place" and not place:
        try:
            place = input("Enter scope (country/region/city place name for OSM): ").strip()
        except EOFError:
            pass

    # Build graph using bbox across all points when provider=bbox
    if provider == "bbox":
        min_lat = min(lat for lat, _ in coords)
        max_lat = max(lat for lat, _ in coords)
        min_lon = min(lon for _, lon in coords)
        max_lon = max(lon for _, lon in coords)
        start = (min_lat, min_lon)
        goal = (max_lat, max_lon)
    else:
        # dummy for function signature; actual area comes from place
        start = coords[0]
        goal = coords[-1]

    G = build_graph(
        start=start,
        goal=goal,
        provider=args.provider,
        buffer_km=args.buffer_km,
        place=place,
        network_type="drive",
    )

    # Route across legs
    combined_nodes: List[int] = []
    total_sum: float = 0.0
    legs_info: List[Tuple[int, float]] = []  # (num_nodes, cost)
    viz_leg_index = 0
    steps = None
    for i in range(len(coords) - 1):
        leg_start, leg_goal = coords[i], coords[i + 1]
        capture = bool(args.viz_gif or args.viz_mp4) and (i == viz_leg_index)
        leg_nodes, leg_total, leg_steps = astar_route(
            G_in=G,
            start=leg_start,
            goal=leg_goal,
            algo=args.algo,
            weight=args.weight,
            cost=args.cost,
            capture_steps=capture,
            viz_sample_every=max(1, args.viz_sample),
            viz_max_frames=max(1, args.viz_max_frames),
        )
        if not combined_nodes:
            combined_nodes = leg_nodes[:]
        else:
            combined_nodes.extend(leg_nodes[1:])
        total_sum += leg_total
        legs_info.append((len(leg_nodes), leg_total))
        if capture and leg_steps is not None:
            steps = leg_steps

    unit = "m" if args.cost == "length" else "s"
    print(f"Cities: {len(coords)}  Legs: {len(coords)-1}")
    print(f"Algorithm: {args.algo}  weight={args.weight}  cost={args.cost}  provider={provider}")
    for idx, (nn, cc) in enumerate(legs_info, start=1):
        print(f"Leg {idx}: {cc:.2f} {unit}  Nodes: {nn}")
    print(f"Total: {total_sum:.2f} {unit}  Nodes: {len(combined_nodes)}")
    if args.print_path:
        for n in combined_nodes:
            print(f"{G.nodes[n]['y']:.6f},{G.nodes[n]['x']:.6f}")
    if args.save_geojson:
        gj = path_to_geojson(G, combined_nodes)
        out = Path(args.save_geojson)
        out.write_text(json.dumps(gj))
        print(f"Saved GeoJSON to {out}")
    if args.save_folium:
        G_simple = to_simple_digraph(G, weight_key=("travel_time" if args.cost == "time" else "length"))
        export_folium_map(G_simple, combined_nodes, args.save_folium)
        print(f"Saved Folium map to {args.save_folium}")
    if (args.viz_gif or args.viz_mp4) and steps is not None:
        # Render over the simplified directed graph (has same node coordinates)
        G_simple = to_simple_digraph(G, weight_key=("travel_time" if args.cost == "time" else "length"))
        if args.viz_gif:
            render_viz_gif(G_simple, steps, combined_nodes, args.viz_gif, color_mode=args.viz_color)
            print(f"Saved A* visualization to {args.viz_gif}")
        if args.viz_mp4:
            render_viz_mp4(G_simple, steps, combined_nodes, args.viz_mp4, color_mode=args.viz_color)
            print(f"Saved A* visualization to {args.viz_mp4}")


if __name__ == "__main__":
    main()


