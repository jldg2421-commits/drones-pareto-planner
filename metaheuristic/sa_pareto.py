"""
Enfoque 3: Metaheurística multiobjetivo basada en Simulated Annealing con archivo externo
de Pareto y poda por distancia de apiñamiento (crowding distance estilo NSGA-II, Tema 6-8).
"""
from __future__ import annotations
import math
import random
from typing import List, Tuple
from geo_heuristic.visibility_geo import Objective, UrbanVisibilityGraph, dominates, pareto_filter
from geo_heuristic.planner import _nearest_insertion_tour


def _crowding_prune(
    front: List[Tuple[Objective, List[int]]],
    max_size: int = 25,
) -> List[Tuple[Objective, List[int]]]:
    """Limita el tamaño del archivo de Pareto conservando diversidad mediante crowding distance."""
    if len(front) <= max_size:
        return front
    m = len(front)
    dist_crowd = [0.0] * m
    for dim in range(3):
        order = sorted(range(m), key=lambda idx: front[idx][0][dim])
        dist_crowd[order[0]] = math.inf
        dist_crowd[order[-1]] = math.inf
        span = front[order[-1]][0][dim] - front[order[0]][0][dim]
        if span <= 1e-9:
            continue
        for k in range(1, m - 1):
            dist_crowd[order[k]] += (
                front[order[k + 1]][0][dim] - front[order[k - 1]][0][dim]
            ) / span
    keep = sorted(range(m), key=lambda idx: dist_crowd[idx], reverse=True)[:max_size]
    return [front[idx] for idx in sorted(keep)]


def _mutate_tour(tour: List[int], rng: random.Random) -> List[int]:
    """Aplica aleatoriamente 2-opt, swap o inserción sobre los destinos interiores del tour."""
    cand = list(tour)
    n = len(cand)
    if n <= 4:
        return cand
    op = rng.random()
    i = rng.randint(1, n - 3)
    j = rng.randint(i + 1, n - 2)
    if op < 0.5:
        # 2-opt segment reversal
        cand[i : j + 1] = reversed(cand[i : j + 1])
    elif op < 0.8:
        # Swap de dos destinos
        cand[i], cand[j] = cand[j], cand[i]
    else:
        # Reubicación (Or-opt de 1 nodo)
        node = cand.pop(i)
        cand.insert(j, node)
    return cand


def solve_multiobjective_sa(
    graph: UrbanVisibilityGraph,
    seed: int = 42,
    iterations: int = 450,
) -> List[Tuple[Objective, List[int]]]:
    """
    Simulated Annealing multiobjetivo con vectores de peso escalarizados dinámicos
    y archivo elitista de Pareto con crowding distance.
    """
    rng = random.Random(seed)
    archive: List[Tuple[Objective, List[int]]] = []

    # Semillas iniciales combinando heurística geométrica y permutaciones aleatorias
    modes = ["dist", "risk", "balanced"]
    for idx, mode in enumerate(modes):
        t0 = _nearest_insertion_tour(graph, mode=mode, start_dest=min(idx + 1, graph.num_dest))
        ok, obj, full_r = graph.evaluate_tour(t0, mode=mode)
        if ok:
            archive.append((obj, full_r))

    # Búsqueda estocástica multi-arranque con enfriamiento geométrico
    for restart in range(3):
        mode = modes[restart % len(modes)]
        w_d = [0.85, 0.15, 0.50][restart]
        w_r = [0.15, 0.85, 0.50][restart]
        w_c = 35.0

        curr_tour = _nearest_insertion_tour(
            graph, mode=mode, start_dest=rng.randint(1, graph.num_dest)
        )
        ok, curr_obj, curr_full = graph.evaluate_tour(curr_tour, mode=mode)
        if not ok:
            continue
        curr_energy = w_d * curr_obj[0] + w_r * curr_obj[1] + w_c * curr_obj[2]

        temp = 35.0
        cooling = 0.985
        steps = iterations // 3

        for _ in range(steps):
            cand_tour = _mutate_tour(curr_tour, rng)
            ok_c, cand_obj, cand_full = graph.evaluate_tour(cand_tour, mode=mode)
            if not ok_c:
                temp *= cooling
                continue

            cand_energy = w_d * cand_obj[0] + w_r * cand_obj[1] + w_c * cand_obj[2]
            delta = cand_energy - curr_energy

            # Actualizar archivo de Pareto si no está dominada
            if not any(dominates(a_obj, cand_obj) for a_obj, _ in archive):
                archive = _crowding_prune(pareto_filter(archive + [(cand_obj, cand_full)]))

            if delta <= 0 or rng.random() < math.exp(-delta / max(temp, 1e-4)):
                curr_tour = cand_tour
                curr_obj = cand_obj
                curr_energy = cand_energy

            temp *= cooling

    return pareto_filter(archive)
