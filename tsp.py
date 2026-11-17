"""Delivery tour planning (travelling salesman) over a distance matrix.

The matrix can come from Floyd–Warshall (shortest paths between all stops) or from
the OSRM road-distance API. Both solvers start and end at node 0 (the warehouse).
"""

from __future__ import annotations

import json
import math
import urllib.request

INF = math.inf
EXACT_LIMIT = 10  # branch and bound explores O(n!) tours in the worst case


def get_osrm_distance_matrix(points):
    """Road distances (metres) between all pairs of {lat, lng} points via the public OSRM Table API."""
    coords = ";".join(f"{p['lng']},{p['lat']}" for p in points)
    url = f"https://router.project-osrm.org/table/v1/driving/{coords}?annotations=distance"
    req = urllib.request.Request(url, headers={"User-Agent": "DeliveryOptimizer/1.1"})
    with urllib.request.urlopen(req, timeout=15) as response:
        data = json.loads(response.read().decode("utf-8"))
    if data.get("code") != "Ok":
        raise RuntimeError("Failed to fetch distance matrix from OSRM. Ensure coordinates are valid.")
    return [[INF if d is None else d for d in row] for row in data["distances"]]


def _tour_length(dist, tour):
    return sum(dist[a][b] for a, b in zip(tour, tour[1:]))


def greedy_tsp(dist):
    """Nearest-neighbour heuristic. Returns (tour, length); length is INF if the tour is impossible."""
    n = len(dist)
    if n == 0:
        return [], 0.0
    if n == 1:
        return [0, 0], 0.0
    unvisited = set(range(1, n))
    tour = [0]
    while unvisited:
        cur = tour[-1]
        nxt = min(unvisited, key=lambda x: (dist[cur][x], x))
        tour.append(nxt)
        unvisited.remove(nxt)
    tour.append(0)
    return tour, _tour_length(dist, tour)


def branch_and_bound_tsp(dist):
    """Exact shortest tour via depth-first branch and bound.

    The bound is the partial length plus, for every node still to be left, the cheapest
    edge out of it: a valid lower bound that prunes far more than partial length alone.
    The greedy tour seeds the incumbent so pruning starts immediately.
    """
    n = len(dist)
    if n == 0:
        return [], 0.0
    if n == 1:
        return [0, 0], 0.0
    if n > EXACT_LIMIT:
        raise ValueError(f"exact search is limited to {EXACT_LIMIT} nodes; use greedy_tsp")

    min_out = [min((dist[i][j] for j in range(n) if j != i), default=INF) for i in range(n)]
    best_tour, best_len = greedy_tsp(dist)
    if best_len == INF:
        best_tour = None

    path = [0]
    visited = [False] * n
    visited[0] = True

    def dfs(cur, length, remaining_bound):
        nonlocal best_tour, best_len
        if len(path) == n:
            total = length + dist[cur][0]
            if total < best_len:
                best_len, best_tour = total, path + [0]
            return
        for nxt in sorted(range(n), key=lambda x: dist[cur][x]):
            if visited[nxt] or dist[cur][nxt] == INF:
                continue
            new_len = length + dist[cur][nxt]
            bound = new_len + remaining_bound - min_out[cur]
            if bound >= best_len:
                continue
            visited[nxt] = True
            path.append(nxt)
            dfs(nxt, new_len, remaining_bound - min_out[cur])
            path.pop()
            visited[nxt] = False

    dfs(0, 0.0, sum(min_out))
    return (best_tour, best_len) if best_tour else (None, INF)


def plan_tour(dist):
    """Exact tour for small instances, nearest-neighbour otherwise."""
    if len(dist) <= EXACT_LIMIT:
        tour, length = branch_and_bound_tsp(dist)
        return tour, length, "branch-and-bound (optimal)"
    tour, length = greedy_tsp(dist)
    return tour, length, "nearest-neighbour (heuristic)"
