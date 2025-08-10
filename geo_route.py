from __future__ import annotations

import argparse
import heapq
import math
from dataclasses import dataclass
from typing import Callable, Dict, Iterable, List, Optional, Tuple

try:
    from .cities import lookup_city
except Exception:  # fallback when run as a script
    from cities import lookup_city  # type: ignore


EARTH_RADIUS_KM: float = 6371.0088


def haversine_km(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance between two points on Earth in kilometers."""
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dphi = phi2 - phi1
    dlambda = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(
        dlambda / 2
    ) ** 2
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
    return EARTH_RADIUS_KM * c


@dataclass(frozen=True)
class Node:
    lat: float
    lon: float


def clamp_lat(lat: float) -> float:
    return max(-90.0, min(90.0, lat))


def wrap_lon(lon: float) -> float:
    # Wrap longitude to [-180, 180)
    while lon < -180.0:
        lon += 360.0
    while lon >= 180.0:
        lon -= 360.0
    return lon


def build_grid(grid_deg: float) -> List[Node]:
    nodes: List[Node] = []
    lat = -90.0
    while lat <= 90.0 + 1e-9:
        lon = -180.0
        while lon < 180.0 - 1e-9:
            nodes.append(Node(lat=round(lat, 6), lon=round(lon, 6)))
            lon += grid_deg
        lat += grid_deg
    return nodes


def node_neighbors(node: Node, grid_deg: float) -> List[Node]:
    # 8-connectivity
    neighbors: List[Node] = []
    for dlat in (-grid_deg, 0.0, grid_deg):
        for dlon in (-grid_deg, 0.0, grid_deg):
            if dlat == 0.0 and dlon == 0.0:
                continue
            nlat = clamp_lat(node.lat + dlat)
            nlon = wrap_lon(node.lon + dlon)
            # avoid creating a duplicate of current node at poles when dlon != 0
            if nlat in (-90.0, 90.0):
                nlon = node.lon
            neighbors.append(Node(nlat, nlon))
    return neighbors


def nearest_grid_nodes(lat: float, lon: float, grid_deg: float, k: int = 8) -> List[Node]:
    # round to nearest grid cell and explore local neighborhood to collect k candidates
    base_lat = round(round(lat / grid_deg) * grid_deg, 6)
    base_lon = round(round(lon / grid_deg) * grid_deg, 6)
    candidates: List[Tuple[float, Node]] = []
    radius_steps = max(1, int(math.ceil(k / 4)))
    for i in range(-radius_steps, radius_steps + 1):
        for j in range(-radius_steps, radius_steps + 1):
            nlat = clamp_lat(base_lat + i * grid_deg)
            nlon = wrap_lon(base_lon + j * grid_deg)
            if nlat in (-90.0, 90.0):
                nlon = base_lon
            node = Node(nlat, nlon)
            d = haversine_km(lat, lon, node.lat, node.lon)
            candidates.append((d, node))
    candidates.sort(key=lambda x: x[0])
    uniq: List[Node] = []
    seen = set()
    for _, n in candidates:
        if (n.lat, n.lon) in seen:
            continue
        uniq.append(n)
        seen.add((n.lat, n.lon))
        if len(uniq) >= k:
            break
    return uniq


class PriorityQueue:
    def __init__(self) -> None:
        self._data: List[Tuple[float, int, Tuple[float, float]]] = []
        self._counter: int = 0

    def push(self, priority: float, item: Tuple[float, float]) -> None:
        self._counter += 1
        heapq.heappush(self._data, (priority, self._counter, item))

    def pop(self) -> Tuple[float, float]:
        _, _, item = heapq.heappop(self._data)
        return item

    def __len__(self) -> int:
        return len(self._data)


def astar_route(
    start: Tuple[float, float],
    goal: Tuple[float, float],
    grid_deg: float = 1.0,
    mode: str = "astar",
    weight: float = 1.0,
) -> Tuple[List[Tuple[float, float]], float, int]:
    """Run A*/weighted/inadmissible search on a spherical grid.

    Returns (path_coords, total_distance_km, expanded_nodes)
    """
    start_lat, start_lon = start
    goal_lat, goal_lon = goal

    # Build implicit graph via neighbor function
    def heuristic(n: Node) -> float:
        base = haversine_km(n.lat, n.lon, goal_lat, goal_lon)
        if mode == "astar":
            return base
        elif mode == "weighted":
            return weight * base
        elif mode == "inadmissible":
            return weight * base  # over-inflation makes it inadmissible
        else:
            raise ValueError(f"Unknown mode: {mode}")

    # Connect floating endpoints to nearest grid nodes
    start_connect = nearest_grid_nodes(start_lat, start_lon, grid_deg, k=8)
    goal_connect = nearest_grid_nodes(goal_lat, goal_lon, grid_deg, k=8)

    # A* over implicit nodes: keys are (lat, lon)
    start_id = (start_lat, start_lon)
    goal_id = (goal_lat, goal_lon)

    g_score: Dict[Tuple[float, float], float] = {start_id: 0.0}
    came_from: Dict[Tuple[float, float], Tuple[float, float]] = {}

    open_set = PriorityQueue()
    start_h = haversine_km(start_lat, start_lon, goal_lat, goal_lon)
    if mode == "astar":
        start_f = start_h
    else:
        start_f = weight * start_h
    open_set.push(start_f, start_id)

    closed: set[Tuple[float, float]] = set()
    expanded = 0

    # Helper to iterate neighbors including endpoint-connection logic
    def iter_neighbors(lat: float, lon: float) -> Iterable[Tuple[float, float, float]]:
        node = Node(lat, lon)
        # If node is an endpoint, neighbors are its connection set
        if (lat, lon) == start_id:
            for n in start_connect:
                cost = haversine_km(lat, lon, n.lat, n.lon)
                yield (n.lat, n.lon, cost)
            return
        if (lat, lon) == goal_id:
            for n in goal_connect:
                cost = haversine_km(lat, lon, n.lat, n.lon)
                yield (n.lat, n.lon, cost)
            return

        # Normal grid node: connect to its 8 neighbors and possibly connect to goal
        for neigh in node_neighbors(node, grid_deg):
            yield (neigh.lat, neigh.lon, haversine_km(lat, lon, neigh.lat, neigh.lon))

        # Also allow direct connection to goal to allow exact termination
        direct_to_goal = haversine_km(lat, lon, goal_lat, goal_lon)
        yield (goal_lat, goal_lon, direct_to_goal)

    while len(open_set) > 0:
        current = open_set.pop()
        if current in closed:
            continue
        closed.add(current)
        expanded += 1

        if current == goal_id:
            break

        cur_g = g_score[current]
        for nlat, nlon, edge_cost in iter_neighbors(*current):
            neighbor_id = (nlat, nlon)
            tentative_g = cur_g + edge_cost
            if neighbor_id in g_score and tentative_g >= g_score[neighbor_id]:
                continue
            g_score[neighbor_id] = tentative_g
            came_from[neighbor_id] = current
            # f = g + h
            if neighbor_id == goal_id:
                h = 0.0
            else:
                h = heuristic(Node(nlat, nlon))
            f = tentative_g + h
            open_set.push(f, neighbor_id)

    # Reconstruct if reached
    if goal_id not in came_from and goal_id != start_id:
        # No path found (should be rare with direct edge)
        return [start, goal], haversine_km(*start, *goal), expanded

    path: List[Tuple[float, float]] = [goal_id]
    cur = goal_id
    while cur != start_id:
        cur = came_from.get(cur, start_id)
        path.append(cur)
        if cur == start_id:
            break
    path.reverse()

    # Distance is sum of segment haversine
    total = 0.0
    for (a_lat, a_lon), (b_lat, b_lon) in zip(path[:-1], path[1:]):
        total += haversine_km(a_lat, a_lon, b_lat, b_lon)
    return path, total, expanded


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="A*/Weighted A* routing on a spherical grid")
    p.add_argument("--start", required=True, help="City name or 'lat,lon'")
    p.add_argument("--goal", required=True, help="City name or 'lat,lon'")
    p.add_argument(
        "--algo",
        choices=["astar", "weighted", "inadmissible"],
        default="astar",
        help="Search variant",
    )
    p.add_argument("--weight", type=float, default=1.5, help="Weight for weighted/inadmissible")
    p.add_argument("--grid-deg", type=float, default=1.0, help="Grid step in degrees")
    p.add_argument("--print-path", action="store_true", help="Print path coordinates")
    return p.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> None:
    args = parse_args(argv)
    start = lookup_city(args.start)
    goal = lookup_city(args.goal)
    path, dist_km, expanded = astar_route(
        start=start,
        goal=goal,
        grid_deg=args.grid_deg,
        mode=args.algo,
        weight=args.weight,
    )
    print(f"Start: {start}  Goal: {goal}")
    print(f"Algorithm: {args.algo}  weight={args.weight}  grid={args.grid_deg}°")
    print(f"Distance: {dist_km:.2f} km  Expanded nodes: {expanded}")
    if args.print_path:
        for lat, lon in path:
            print(f"{lat:.6f},{lon:.6f}")


if __name__ == "__main__":
    main()


