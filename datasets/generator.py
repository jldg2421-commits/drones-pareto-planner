"""
Generador reproducible de instancias urbanas (.json) para planificación multiobjetivo de drones.
Incluye:
- Hub central
- N destinos de entrega (N = 10, 15, 20, 25) fuera de polígonos no-fly
- Estaciones de recarga estratégicas
- >= 3 polígonos no-fly convexos/no-convexos disjuntos
- Zonas urbanas sensibles (hospitales/escuelas) con penalización de riesgo
"""
from __future__ import annotations
import json
import math
import os
import random
from typing import List, Tuple
from geo_heuristic.visibility_geo import Point, Polygon, point_in_polygon, segments_intersect


def _polygons_overlap(p1: Polygon, p2: Polygon) -> bool:
    for v in p1:
        if point_in_polygon(v, p2):
            return True
    for v in p2:
        if point_in_polygon(v, p1):
            return True
    for i in range(len(p1)):
        for j in range(len(p2)):
            if segments_intersect(p1[i], p1[(i + 1) % len(p1)], p2[j], p2[(j + 1) % len(p2)]):
                return True
    return False


def generate_urban_instance(num_destinations: int, seed: int = 100) -> dict:
    rng = random.Random(seed)
    map_size = 100.0
    hub: Point = (50.0, 50.0)

    # 4 polígonos no-fly fijos en cuadrantes urbanos bien separados del hub y entre sí
    no_fly_zones: List[Polygon] = [
        [(20.0, 22.0), (34.0, 20.0), (36.0, 34.0), (22.0, 36.0)],
        [(64.0, 20.0), (80.0, 22.0), (78.0, 36.0), (62.0, 34.0)],
        [(20.0, 64.0), (35.0, 62.0), (37.0, 78.0), (21.0, 79.0)],
        [(63.0, 63.0), (79.0, 65.0), (77.0, 80.0), (62.0, 77.0)],
    ]

    # Zonas sensibles de alto riesgo (sobrevuelo permitido con mayor coste de riesgo)
    risk_zones = [
        {"name": "Hospital_Norte", "center": [50.0, 76.0], "radius": 13.0, "penalty": 2.4},
        {"name": "Campus_Sur", "center": [50.0, 24.0], "radius": 13.0, "penalty": 2.1},
        {"name": "Centro_Comercial_Oeste", "center": [15.0, 50.0], "radius": 11.0, "penalty": 1.8},
    ]

    # 4 estaciones de recarga estratégicas distribuidas alrededor del anillo urbano
    chargers: List[Point] = [
        (48.0, 86.0),
        (86.0, 50.0),
        (50.0, 14.0),
        (14.0, 48.0),
    ]

    def is_valid_point(pt: Point, existing: List[Point], min_sep: float = 5.5) -> bool:
        if math.hypot(pt[0] - hub[0], pt[1] - hub[1]) < min_sep:
            return False
        for ch in chargers:
            if math.hypot(pt[0] - ch[0], pt[1] - ch[1]) < min_sep:
                return False
        for ex in existing:
            if math.hypot(pt[0] - ex[0], pt[1] - ex[1]) < min_sep:
                return False
        for poly in no_fly_zones:
            if point_in_polygon(pt, poly):
                return False
            # Evitar quedar pegado exactamente a un vértice del polígono
            for vx, vy in poly:
                if math.hypot(pt[0] - vx, pt[1] - vy) < 3.0:
                    return False
        return True

    destinations: List[Point] = []
    attempts = 0
    while len(destinations) < num_destinations and attempts < 10000:
        attempts += 1
        cand = (round(rng.uniform(7.0, map_size - 7.0), 2), round(rng.uniform(7.0, map_size - 7.0), 2))
        if is_valid_point(cand, destinations, min_sep=4.2 if num_destinations >= 20 else 5.0):
            destinations.append(cand)

    return {
        "name": f"city_n{num_destinations}",
        "num_destinations": num_destinations,
        "battery_capacity": 165.0,
        "battery_rate": 1.0,
        "hub": list(hub),
        "destinations": [list(p) for p in destinations],
        "chargers": [list(p) for p in chargers],
        "no_fly_zones": [[list(v) for v in poly] for poly in no_fly_zones],
        "risk_zones": risk_zones,
    }


def ensure_default_datasets(folder: str = "datasets") -> List[str]:
    os.makedirs(folder, exist_ok=True)
    paths = []
    for idx, n in enumerate([10, 15, 20, 25]):
        fpath = os.path.join(folder, f"city_n{n}.json")
        if not os.path.exists(fpath):
            inst = generate_urban_instance(n, seed=2026 + idx * 17)
            with open(fpath, "w", encoding="utf-8") as f:
                json.dump(inst, f, indent=2, ensure_ascii=False)
        paths.append(fpath)
    return paths
