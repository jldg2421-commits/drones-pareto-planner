import itertools
import unittest

from datasets.generator import generate_urban_instance
from exact_bb.solver import solve_branch_and_bound
from geo_heuristic.planner import solve_geometric_visibility
from geo_heuristic.visibility_geo import (
    UrbanVisibilityGraph, compute_hypervolume_3d, dominates, segment_is_visible, segments_intersect,
)
from metaheuristic.sa_pareto import solve_multiobjective_sa


def check_route(graph, objective, route):
    assert route[0] == route[-1] == 0 and 0 not in route[1:-1]
    assert sorted(v for v in route[1:-1] if v <= graph.num_dest) == list(range(1, graph.num_dest + 1))
    battery = graph.battery_cap
    distance = risk = charges = 0
    for u, v in zip(route, route[1:]):
        d, r, energy, path = graph.paths[route.mode][u][v]
        assert path and path[0] == u and path[-1] == v
        assert all(segment_is_visible(graph.all_points[a], graph.all_points[b], graph.no_fly)
                   for a, b in zip(path, path[1:]))
        battery -= energy
        assert battery >= -1e-8
        distance += d
        risk += r
        if v > graph.num_dest:
            charges += 1
            battery = graph.battery_cap
    assert abs(distance - objective[0]) <= 1e-8 and abs(risk - objective[1]) <= 1e-8
    assert charges == objective[2]


def exhaustive(graph):
    stations = tuple(range(graph.num_dest + 1, graph.num_key))
    gaps = [p for k in range(len(stations) + 1) for p in itertools.permutations(stations, k)]
    values = set()
    for order in itertools.permutations(range(1, graph.num_dest + 1)):
        for schedule in itertools.product(gaps, repeat=len(order) + 1):
            route = [0]
            for gap, v in zip(schedule, (*order, 0)):
                route.extend((*gap, v))
            used = distance = risk = charges = 0
            for u, v in zip(route, route[1:]):
                d, r, energy, _ = graph.paths["balanced"][u][v]
                used += energy
                if used > graph.battery_cap + 1e-9:
                    break
                distance += d
                risk += r
                if v in stations:
                    used = 0
                    charges += 1
            else:
                values.add((distance, risk, charges))
    return {tuple(round(x, 8) for x in p) for p in values
            if not any(all(a <= b + 1e-9 for a, b in zip(q, p))
                       and any(a < b - 1e-9 for a, b in zip(q, p)) for q in values)}


class Verification(unittest.TestCase):
    def test_geometry_and_hypervolume(self):
        self.assertTrue(segments_intersect((0, 0), (10, 10), (0, 10), (10, 0)))
        self.assertFalse(segments_intersect((0, 0), (5, 0), (6, 0), (10, 0)))
        self.assertTrue(segments_intersect((0, 0), (5, 0), (5, 0), (10, 0)))
        self.assertEqual(compute_hypervolume_3d([(1, 2, 0), (2, 1, 1)], (4, 4, 3)), 22)

    def test_station_chain(self):
        graph = UrbanVisibilityGraph(dict(hub=[0, 0], destinations=[[18, 0]],
                                         chargers=[[5, 0], [10, 0], [15, 0]],
                                         no_fly_zones=[], battery_capacity=8))
        result = solve_branch_and_bound(graph)
        self.assertEqual(result.status, "complete")
        self.assertEqual(result.front[0][0][2], 6)
        check_route(graph, *result.front[0])
        ok, obj, route = graph.evaluate_tour([0, 1, 0])
        self.assertTrue(ok)
        check_route(graph, obj, route)

    def test_exhaustive(self):
        graph = UrbanVisibilityGraph(dict(hub=[0, 0], destinations=[[6, 0], [1, 2], [4, 2]],
                                         chargers=[[4, 0], [2, 1]], no_fly_zones=[],
                                         risk_zones=[dict(center=[3, 1], radius=1.2)], battery_capacity=8))
        result = solve_branch_and_bound(graph)
        self.assertEqual(result.status, "complete")
        self.assertTrue(result.front)
        self.assertEqual({tuple(round(x, 8) for x in obj) for obj, _ in result.front}, exhaustive(graph))
        self.assertEqual(solve_branch_and_bound(graph, max_nodes=1).status, "node_limit")

    def test_generated_routes(self):
        for seed in (10, 20, 30):
            graph = UrbanVisibilityGraph(generate_urban_instance(num_destinations=8, seed=seed))
            fronts = (solve_branch_and_bound(graph, max_nodes=30000).front,
                      solve_geometric_visibility(graph), solve_multiobjective_sa(graph, seed=seed, iterations=200))
            for front in fronts:
                self.assertTrue(front)
                for obj, route in front:
                    check_route(graph, obj, route)
                    self.assertFalse(any(dominates(other, obj) for other, _ in front))


def run_verification_suite():
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Verification))
    if not result.wasSuccessful():
        raise SystemExit(1)


if __name__ == "__main__":
    run_verification_suite()
