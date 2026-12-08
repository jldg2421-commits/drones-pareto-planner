"""Run five replicates and retain the evidence behind every aggregate."""
import csv
import json
import math
import platform
import statistics
import time
import tracemalloc
from pathlib import Path

from datasets.generator import ensure_default_datasets
from exact_bb.solver import solve_branch_and_bound
from geo_heuristic.planner import solve_geometric_visibility
from geo_heuristic.visibility_geo import UrbanVisibilityGraph, compute_diversity, compute_hypervolume_3d
from metaheuristic.sa_pareto import solve_multiobjective_sa
from tests.verify_suite import check_route

ALGORITHMS = ("BB_balanced", "Geo_Visibility", "Meta_SA_Pareto")
SEEDS = (123, 124, 125, 126, 127)


def execute(graph, algorithm, seed, budget):
    if algorithm == ALGORITHMS[0]:
        result = solve_branch_and_bound(graph, max_nodes=budget)
        return result.front, result.status, result.explored
    if algorithm == ALGORITHMS[1]:
        return solve_geometric_visibility(graph), "heuristic", None
    return solve_multiobjective_sa(graph, seed=seed, iterations=450), "heuristic", None


def measure(graph, algorithm, seed, budget):
    tracemalloc.start()
    try:
        execute(graph, algorithm, seed, budget)
        _, peak = tracemalloc.get_traced_memory()
    finally:
        tracemalloc.stop()

    start = time.perf_counter_ns()
    front, status, explored = execute(graph, algorithm, seed, budget)
    elapsed = (time.perf_counter_ns() - start) / 1e6
    for objective, route in front:
        check_route(graph, objective, route)
    return {
        "seed": seed if algorithm == ALGORITHMS[2] else None,
        "status": status, "nodes": explored, "node_budget": budget if explored is not None else None,
        "time_ms": elapsed, "mem_kib": peak / 1024,
        "front": [
            {"dist": d, "risk": r, "recharges": c, "route": list(route), "mode": route.mode}
            for (d, r, c), route in front
        ],
    }


def evaluate_instance_file(json_path):
    instance = json.loads(Path(json_path).read_text(encoding="utf-8"))
    start = time.perf_counter_ns()
    graph = UrbanVisibilityGraph(instance)
    graph_ms = (time.perf_counter_ns() - start) / 1e6
    n = graph.num_dest
    budget = 250000 if n <= 10 else 60000 if n == 15 else 25000
    runs = {algorithm: [] for algorithm in ALGORITHMS}
    for index, seed in enumerate(SEEDS):
        # Rotate solver order across replicates.
        for algorithm in ALGORITHMS[index % 3:] + ALGORITHMS[:index % 3]:
            runs[algorithm].append(measure(graph, algorithm, seed, budget))
    points = [p for replicas in runs.values() for run in replicas for p in run["front"]]
    reference = tuple(max((p[k] for p in points), default=0) * 1.15 + margin
                      for k, margin in (("dist", 1.0), ("risk", 1.0)))
    reference += (max((p["recharges"] for p in points), default=0) + 2,)
    summaries = []
    for algorithm, replicas in runs.items():
        for run in replicas:
            objectives = [(p["dist"], p["risk"], p["recharges"]) for p in run["front"]]
            run["pareto_size"] = len(objectives)
            run["hypervolume"] = compute_hypervolume_3d(objectives, reference)
            run["hypervolume_normalized"] = run["hypervolume"] / math.prod(reference)
            run["diversity"] = compute_diversity(objectives, reference)
        row = dict(n=n, instance=instance["name"], algorithm=algorithm,
                   status="/".join(sorted({run["status"] for run in replicas})),
                   nonempty=sum(bool(run["front"]) for run in replicas), graph_ms=graph_ms)
        for key in ("time_ms", "mem_kib", "pareto_size", "hypervolume", "hypervolume_normalized", "diversity"):
            values = [run[key] for run in replicas]
            row[key] = statistics.mean(values)
            row[f"{key}_sd"] = statistics.stdev(values)
        row["mem_kib_max"] = max(run["mem_kib"] for run in replicas)
        summaries.append(row)
    return {"reference": reference, "runs": runs}, summaries


def plot(rows, key, label, destination, log=False):
    sizes = sorted({row["n"] for row in rows})
    transform = math.log10 if log else float
    lower = math.floor(min(transform(row[key]) for row in rows)) if log else 0
    upper = math.ceil(max(transform(row[key]) for row in rows)) if log else max(row[key] for row in rows) * 1.1
    upper = max(upper, lower + (1 if log else 1e-9))
    width, height = 720, 390
    left, right, top, bottom = 85, 680, 65, 305

    def x(n):
        return (left + right) / 2 if len(sizes) == 1 else left + (sizes.index(n) / (len(sizes) - 1)) * (right - left)

    def y(value):
        return bottom - (transform(value) - lower) / (upper - lower) * (bottom - top)

    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="white"/>',
        '<g font-family="Arial, sans-serif" font-size="13" fill="#222">',
        f'<text x="{left}" y="32" font-size="20" font-weight="bold">{label}</text>',
    ]
    for j in range(5):
        val = lower + (upper - lower) * j / 4
        value = 10 ** val if log else val
        yy = y(value)
        svg.append(f'<path d="M {left} {yy} H {right}" stroke="#d7dee5"/>')
        svg.append(f'<text x="{left - 8}" y="{yy + 4}" text-anchor="end">{value:.3g}</text>')
    for n in sizes:
        svg.append(f'<text x="{x(n)}" y="328" text-anchor="middle">{n}</text>')
    svg.append('<text x="383" y="349" text-anchor="middle">Número de destinos</text>')
    for index, (algorithm, color) in enumerate(zip(ALGORITHMS, ("#2453a6", "#007f69", "#a4480a"))):
        values = sorted((row for row in rows if row["algorithm"] == algorithm), key=lambda row: row["n"])
        coords = " ".join(f'{x(row["n"]):.1f},{y(row[key]):.1f}' for row in values)
        dash = ' stroke-dasharray="6 4"' if index == 0 else ""
        svg.append(f'<polyline points="{coords}" fill="none" stroke="{color}" stroke-width="2"{dash}/>')
        for row in values:
            fill = "white" if row["status"] == "node_limit" else color
            svg.append(f'<circle cx="{x(row["n"])}" cy="{y(row[key])}" r="5" fill="{fill}" stroke="{color}" stroke-width="2"/>')
        svg.append(f'<text x="{left + index * 190}" y="375" fill="{color}">{algorithm}</text>')
    svg.append("</g></svg>")
    destination.write_text("\n".join(svg), encoding="utf-8")


def run_all_experiments(instance_paths=None):
    if not instance_paths:
        instance_paths = ensure_default_datasets("datasets")
    output = Path("results")
    output.mkdir(exist_ok=True)
    records, rows = {}, []
    for path in instance_paths:
        evidence, summary = evaluate_instance_file(path)
        records[str(path)] = evidence
        rows.extend(summary)
        for row in summary:
            print(f'N={row["n"]:2}  {row["algorithm"]:15}  {row["status"]:10}  '
                  f'{row["time_ms"]:.2f} ms  HV={row["hypervolume_normalized"]:.4f}', flush=True)
    with (output / "pareto_metrics.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (output / "pareto_fronts.json").write_text(json.dumps({
        "environment": {"python": platform.python_version(), "system": platform.platform(),
                        "processor": platform.processor()},
        "instances": records,
    }, indent=2, allow_nan=False, ensure_ascii=False), encoding="utf-8")
    plot(rows, "time_ms", "Tiempo medio (ms, escala logarítmica)", output / "tiempo.svg", log=True)
    plot(rows, "hypervolume_normalized", "Hipervolumen dominado normalizado", output / "hipervolumen.svg")
    plot(rows, "diversity", "Distancia media entre objetivos normalizados", output / "diversidad.svg")
    return rows
