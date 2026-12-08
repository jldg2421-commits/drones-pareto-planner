"""Pareto branch and bound over the declared matrix of balanced paths."""
from dataclasses import dataclass
import math

from geo_heuristic.visibility_geo import EPS, FlightRoute, Objective, UrbanVisibilityGraph, dominates, pareto_filter


@dataclass
class SearchResult:
    front: list
    explored: int
    status: str


def solve_branch_and_bound(graph: UrbanVisibilityGraph, max_nodes: int = 45000) -> SearchResult:
    n = graph.num_dest
    matrix = graph.paths["balanced"]
    stations = tuple(range(n + 1, graph.num_key))
    destinations = tuple(range(1, n + 1))
    remaining_all = (1 << n) - 1
    minimum = [
        tuple(min((matrix[u][v][dim] for v in range(graph.num_key) if u != v), default=0.0)
              for dim in (0, 1))
        for u in range(graph.num_key)
    ]
    order = [sorted(destinations + stations, key=lambda v: sum(row[v][:2])) for row in matrix]
    archive = []
    explored = 0
    stopped = False

    def search(u, remaining, used_stations, battery, distance, risk, charges, route):
        nonlocal explored, stopped, archive
        if explored >= max_nodes:
            stopped = True
            return
        explored += 1
        pending = [v for v in destinations if remaining & (1 << (v - 1))]
        bound: Objective = (
            distance + minimum[u][0] + sum(minimum[v][0] for v in pending),
            risk + minimum[u][1] + sum(minimum[v][1] for v in pending),
            charges,
        )
        if any(dominates(obj, bound) for obj, _ in archive):
            return

        if not remaining:
            d, r, energy, _ = matrix[u][0]
            if energy <= battery + EPS:
                obj = (distance + d, risk + r, charges)
                if not any(other == obj or dominates(other, obj) for other, _ in archive):
                    archive = [(other, path) for other, path in archive if not dominates(obj, other)]
                    archive.append((obj, FlightRoute(route + [0], "balanced")))

        for v in order[u]:
            if stopped:
                return
            d, r, energy, _ = matrix[u][v]
            if not math.isfinite(energy) or energy > battery + EPS:
                continue
            if v <= n:
                bit = 1 << (v - 1)
                if remaining & bit:
                    search(v, remaining ^ bit, 0, battery - energy, distance + d, risk + r, charges, route + [v])
            else:
                bit = 1 << (v - n - 1)
                if not used_stations & bit:
                    search(v, remaining, used_stations | bit, graph.battery_cap,
                           distance + d, risk + r, charges + 1, route + [v])

    search(0, remaining_all, 0, graph.battery_cap, 0.0, 0.0, 0, [0])
    return SearchResult(pareto_filter(archive), explored, "node_limit" if stopped else "complete")

