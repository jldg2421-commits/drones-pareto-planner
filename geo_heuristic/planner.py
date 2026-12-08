"""
Enfoque 2: Algoritmo geométrico basado en visibilidad e intersección de segmentos (Tema 7).
Genera rutas factibles rápidas explorando distintos compromisos (distancia, riesgo, equilibrado)
mediante construcción por inserción más cercana y búsqueda local 2-opt multiobjetivo.
"""
from __future__ import annotations
from typing import List, Tuple
from geo_heuristic.visibility_geo import Objective, UrbanVisibilityGraph, pareto_filter


def _nearest_insertion_tour(graph: UrbanVisibilityGraph, mode: str, start_dest: int) -> List[int]:
    """Construye un ciclo Hamiltoniano sobre 0..N mediante inserción del vecino más cercano."""
    mat = graph.paths[mode]
    n = graph.num_dest
    unvisited = set(range(1, n + 1))
    tour = [0, start_dest, 0]
    unvisited.remove(start_dest)

    while unvisited:
        best_node = -1
        best_pos = -1
        best_delta = float("inf")
        for node in unvisited:
            for pos in range(len(tour) - 1):
                u, v = tour[pos], tour[pos + 1]
                d_un = mat[u][node][0] + mat[u][node][1]
                d_nv = mat[node][v][0] + mat[node][v][1]
                d_uv = mat[u][v][0] + mat[u][v][1]
                delta = d_un + d_nv - d_uv
                if delta < best_delta:
                    best_delta = delta
                    best_node = node
                    best_pos = pos + 1
        tour.insert(best_pos, best_node)
        unvisited.remove(best_node)
    return tour


def _two_opt_improve(graph: UrbanVisibilityGraph, tour: List[int], mode: str) -> List[int]:
    """Refinamiento determinista 2-opt preservando factibilidad geométrica y de batería."""
    best_tour = list(tour)
    ok, best_obj, _ = graph.evaluate_tour(best_tour, mode=mode)
    if not ok:
        return best_tour

    improved = True
    n = len(best_tour)
    while improved:
        improved = False
        for i in range(1, n - 2):
            for j in range(i + 1, n - 1):
                cand = best_tour[:i] + best_tour[i : j + 1][::-1] + best_tour[j + 1 :]
                ok_c, obj_c, _ = graph.evaluate_tour(cand, mode=mode)
                if ok_c and (obj_c[0] + obj_c[1] + 25.0 * obj_c[2]) < (
                    best_obj[0] + best_obj[1] + 25.0 * best_obj[2] - 1e-6
                ):
                    best_tour = cand
                    best_obj = obj_c
                    improved = True
    return best_tour


def solve_geometric_visibility(graph: UrbanVisibilityGraph) -> List[Tuple[Objective, List[int]]]:
    """
    Ejecuta el planificador geométrico multi-criterio sobre el grafo de visibilidad
    y devuelve la aproximación a la frontera de Pareto 3D.
    """
    candidates: List[Tuple[Objective, List[int]]] = []
    n = graph.num_dest
    # Probar múltiples destinos semilla y modos de peso (distancia, riesgo, equilibrado)
    seeds = list(range(1, min(n + 1, 7)))
    for mode in ("dist", "risk", "balanced"):
        for s in seeds:
            base_tour = _nearest_insertion_tour(graph, mode=mode, start_dest=s)
            opt_tour = _two_opt_improve(graph, base_tour, mode=mode)
            ok, obj, full_route = graph.evaluate_tour(opt_tour, mode=mode)
            if ok:
                candidates.append((obj, full_route))

    return pareto_filter(candidates)
