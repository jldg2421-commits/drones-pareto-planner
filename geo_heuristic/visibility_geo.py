"""
Módulo de geometría computacional (Tema 7), grafo de visibilidad y utilidades Pareto.
Implementa intersección exacta de segmentos mediante orientación (productos cruzados),
detección de punto en polígono, shortest-paths multi-peso y métricas de frontera de Pareto.
"""
from __future__ import annotations
import heapq
import math
from typing import Dict, List, Sequence, Tuple

class FlightRoute(list):
    def __init__(self, nodes, mode):
        super().__init__(nodes)
        self.mode = mode


Point = Tuple[float, float]
Polygon = List[Point]
Objective = Tuple[float, float, int]  # (distancia, riesgo, num_recargas)

EPS = 1e-9


def orientation(a: Point, b: Point, c: Point) -> int:
    """Devuelve 0 si colineales, 1 si sentido horario, 2 si antihorario."""
    val = (b[1] - a[1]) * (c[0] - b[0]) - (b[0] - a[0]) * (c[1] - b[1])
    if abs(val) <= EPS:
        return 0
    return 1 if val > 0 else 2


def on_segment(a: Point, b: Point, c: Point) -> bool:
    """Comprueba si el punto b yace sobre el segmento cerrado ac (asumiendo colinealidad)."""
    return (
        min(a[0], c[0]) - EPS <= b[0] <= max(a[0], c[0]) + EPS
        and min(a[1], c[1]) - EPS <= b[1] <= max(a[1], c[1]) + EPS
    )


def segments_intersect(p1: Point, q1: Point, p2: Point, q2: Point) -> bool:
    """Test clásico de intersección de segmentos p1q1 y p2q2 (Tema 7)."""
    o1 = orientation(p1, q1, p2)
    o2 = orientation(p1, q1, q2)
    o3 = orientation(p2, q2, p1)
    o4 = orientation(p2, q2, q1)

    if o1 != o2 and o3 != o4:
        return True
    if o1 == 0 and on_segment(p1, p2, q1):
        return True
    if o2 == 0 and on_segment(p1, q2, q1):
        return True
    if o3 == 0 and on_segment(p2, p1, q2):
        return True
    if o4 == 0 and on_segment(p2, q1, q2):
        return True
    return False


def point_in_polygon(pt: Point, poly: Polygon) -> bool:
    """Test ray-casting para determinar si un punto es estrictamente interior a un polígono."""
    x, y = pt
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        # Si está justo en el borde no lo consideramos estrictamente interior
        if orientation((x1, y1), pt, (x2, y2)) == 0 and on_segment((x1, y1), pt, (x2, y2)):
            return False
        if ((y1 > y) != (y2 > y)) and (x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-18) + x1):
            inside = not inside
    return inside


def segment_crosses_polygon(p1: Point, p2: Point, poly: Polygon) -> bool:
    """
    Comprueba si el segmento abierto (p1, p2) atraviesa el interior de un polígono no-fly.
    Permite tocar vértices del polígono (necesario para navegar por el grafo de visibilidad),
    pero prohíbe cruzar cualquier arista o pasar por el interior del polígono.
    """
    if point_in_polygon(p1, poly) or point_in_polygon(p2, poly):
        return True
    mid = ((p1[0] + p2[0]) * 0.5, (p1[1] + p2[1]) * 0.5)
    if point_in_polygon(mid, poly):
        return True

    m = len(poly)
    for i in range(m):
        v1 = poly[i]
        v2 = poly[(i + 1) % m]
        # Si comparten un extremo con la arista del polígono, no hay cruce propio
        if (abs(p1[0] - v1[0]) < EPS and abs(p1[1] - v1[1]) < EPS) or (
            abs(p1[0] - v2[0]) < EPS and abs(p1[1] - v2[1]) < EPS
        ) or (abs(p2[0] - v1[0]) < EPS and abs(p2[1] - v1[1]) < EPS) or (
            abs(p2[0] - v2[0]) < EPS and abs(p2[1] - v2[1]) < EPS
        ):
            continue
        if segments_intersect(p1, p2, v1, v2):
            return True
    return False


def segment_is_visible(p1: Point, p2: Point, no_fly_zones: Sequence[Polygon]) -> bool:
    """Devuelve True si el segmento p1-p2 está libre de colisiones con todas las zonas no-fly."""
    if abs(p1[0] - p2[0]) < EPS and abs(p1[1] - p2[1]) < EPS:
        return True
    for poly in no_fly_zones:
        if segment_crosses_polygon(p1, p2, poly):
            return False
    return True


def euclidean(p1: Point, p2: Point) -> float:
    return math.hypot(p2[0] - p1[0], p2[1] - p1[1])


def segment_risk_factor(p1: Point, p2: Point, no_fly_zones: Sequence[Polygon], risk_zones: Sequence[dict]) -> float:
    """
    Calcula el riesgo acumulado de volar en línea recta de p1 a p2:
    - Penaliza la proximidad a zonas no-fly (margen de seguridad urbano).
    - Suma el sobrepeso de cruzar zonas sensibles (hospitales, colegios, aglomeraciones).
    """
    dist = euclidean(p1, p2)
    if dist < EPS:
        return 0.0
    # Muestreo de 5 puntos interiores en el segmento
    risk_mult = 1.0
    for k in range(1, 6):
        t = k / 6.0
        px = p1[0] + t * (p2[0] - p1[0])
        py = p1[1] + t * (p2[1] - p1[1])
        # Proximidad a polígonos no-fly
        for poly in no_fly_zones:
            min_v_dist = min(math.hypot(px - vx, py - vy) for vx, vy in poly)
            if min_v_dist < 12.0:
                risk_mult += 0.35 * (1.0 - min_v_dist / 12.0)
        # Zonas sensibles de sobrevuelo permitido pero alto riesgo
        for rz in risk_zones:
            cx, cy = rz["center"]
            rad = rz["radius"]
            if math.hypot(px - cx, py - cy) <= rad:
                risk_mult += rz.get("penalty", 1.5)
    return dist * (risk_mult / 5.0) * 1.25


class UrbanVisibilityGraph:
    """
    Construye el grafo de visibilidad completo sobre:
    - Nodo 0: Hub central
    - Nodos 1..N: Destinos de entrega
    - Nodos N+1..N+C: Estaciones de recarga
    - Nodos auxiliares: Vértices de los polígonos no-fly (para rodear obstáculos)
    Precalcula los caminos mínimos factibles entre todos los nodos clave (hub, destinos, recargas)
    bajo distintos compromisos (distancia vs. riesgo).
    """

    def __init__(self, instance: dict):
        self.instance = instance
        self.hub: Point = tuple(instance["hub"])
        self.destinations: List[Point] = [tuple(p) for p in instance["destinations"]]
        self.chargers: List[Point] = [tuple(p) for p in instance["chargers"]]
        self.no_fly: List[Polygon] = [[tuple(v) for v in poly] for poly in instance["no_fly_zones"]]
        self.risk_zones: List[dict] = instance.get("risk_zones", [])
        self.battery_cap: float = float(instance["battery_capacity"])
        self.battery_rate: float = float(instance.get("battery_rate", 1.0))

        self.num_dest = len(self.destinations)
        self.num_chargers = len(self.chargers)

        # Nodos clave: 0 = hub, 1..N = destinos, N+1..N+C = recargas
        self.key_points: List[Point] = [self.hub] + self.destinations + self.chargers
        self.num_key = len(self.key_points)

        # Todos los vértices del grafo de visibilidad (clave + esquinas de polígonos no-fly)
        self.all_points: List[Point] = list(self.key_points)
        for poly in self.no_fly:
            for v in poly:
                self.all_points.append(v)

        self.adj: List[List[Tuple[int, float, float]]] = [[] for _ in range(len(self.all_points))]
        self._build_visibility_edges()

        # Matrices de caminos mínimos entre nodos clave:
        # 'dist': minimiza distancia; 'risk': minimiza riesgo; 'balanced': compromiso 50/50
        self.paths: Dict[str, List[List[Tuple[float, float, float, List[int]]]]] = {}
        for mode, alpha in [("dist", 1.0), ("risk", 0.0), ("balanced", 0.5)]:
            self.paths[mode] = self._compute_all_pairs_key(alpha)

    def _build_visibility_edges(self) -> None:
        m = len(self.all_points)
        for i in range(m):
            for j in range(i + 1, m):
                p1, p2 = self.all_points[i], self.all_points[j]
                if segment_is_visible(p1, p2, self.no_fly):
                    d = euclidean(p1, p2)
                    r = segment_risk_factor(p1, p2, self.no_fly, self.risk_zones)
                    self.adj[i].append((j, d, r))
                    self.adj[j].append((i, d, r))

    def _dijkstra_from(self, src: int, alpha: float) -> Tuple[List[float], List[float], List[int]]:
        m = len(self.all_points)
        best_cost = [math.inf] * m
        best_dist = [math.inf] * m
        best_risk = [math.inf] * m
        parent = [-1] * m

        best_cost[src] = 0.0
        best_dist[src] = 0.0
        best_risk[src] = 0.0
        pq: List[Tuple[float, int]] = [(0.0, src)]

        while pq:
            cost, u = heapq.heappop(pq)
            if cost > best_cost[u] + EPS:
                continue
            for v, d, r in self.adj[u]:
                w = alpha * d + (1.0 - alpha) * r
                nc = cost + w
                if nc + EPS < best_cost[v]:
                    best_cost[v] = nc
                    best_dist[v] = best_dist[u] + d
                    best_risk[v] = best_risk[u] + r
                    parent[v] = u
                    heapq.heappush(pq, (nc, v))
        return best_dist, best_risk, parent

    def _compute_all_pairs_key(self, alpha: float) -> List[List[Tuple[float, float, float, List[int]]]]:
        k = self.num_key
        mat: List[List[Tuple[float, float, float, List[int]]]] = [
            [(math.inf, math.inf, math.inf, []) for _ in range(k)] for _ in range(k)
        ]
        for i in range(k):
            dists, risks, parent = self._dijkstra_from(i, alpha)
            for j in range(k):
                if i == j:
                    mat[i][j] = (0.0, 0.0, 0.0, [i])
                elif dists[j] < math.inf:
                    path = []
                    curr = j
                    while curr != -1:
                        path.append(curr)
                        curr = parent[curr]
                    path.reverse()
                    bat = dists[j] * self.battery_rate
                    mat[i][j] = (dists[j], risks[j], bat, path)
        return mat

    def evaluate_tour(self, tour: Sequence[int], mode: str = "dist") -> Tuple[bool, Objective, List[int]]:
        """
        Evalúa un recorrido sobre nodos clave (empezando y terminando en 0 = hub,
        visitando todos los destinos 1..N una vez e intercalando recargas si es necesario).
        Inserta automáticamente la estación de recarga óptima cuando la batería no alcanza
        para el siguiente salto o para volver al hub.
        Devuelve (es_factible, (dist_total, riesgo_total, num_recargas), secuencia_clave_con_recargas).
        """
        mat = self.paths[mode]
        charger_ids = list(range(self.num_dest + 1, self.num_key))
        bat = self.battery_cap
        total_dist = 0.0
        total_risk = 0.0
        recharges = 0
        full_seq = [tour[0]]

        for idx in range(len(tour) - 1):
            u = tour[idx]
            v = tour[idx + 1]
            d_uv, r_uv, b_uv, _ = mat[u][v]
            if d_uv == math.inf:
                return False, (math.inf, math.inf, 10**9), []

            # Margen mínimo necesario tras llegar a v: poder ir de v a la recarga más cercana (o al hub si v==0)
            if v == 0:
                min_reserve = 0.0
            else:
                min_reserve = min(
                    [mat[v][0][2]] + [mat[v][c][2] for c in charger_ids]
                )

            if bat >= b_uv + min_reserve - EPS:
                bat -= b_uv
                total_dist += d_uv
                total_risk += r_uv
                full_seq.append(v)
            else:
                # Buscar mejor estación de recarga accesible desde u que permita alcanzar v
                best_c = None
                best_score = math.inf
                for c in charger_ids:
                    d_uc, r_uc, b_uc, _ = mat[u][c]
                    d_cv, r_cv, b_cv, _ = mat[c][v]
                    if bat >= b_uc - EPS and self.battery_cap >= b_cv + min_reserve - EPS:
                        score = (d_uc + d_cv) + (r_uc + r_cv)
                        if score < best_score:
                            best_score = score
                            best_c = c
                if best_c is None:
                    return self._recover_tour(tour, mode)
                d_uc, r_uc, b_uc, _ = mat[u][best_c]
                d_cv, r_cv, b_cv, _ = mat[best_c][v]
                total_dist += d_uc + d_cv
                total_risk += r_uc + r_cv
                bat = self.battery_cap - b_cv
                recharges += 1
                full_seq.append(best_c)
                full_seq.append(v)

        return True, (total_dist, total_risk, recharges), FlightRoute(full_seq, mode)

    def _recover_tour(self, tour, mode):
        # Search the fixed order using an independent battery state per branch.
        matrix = self.paths[mode]
        stations = range(self.num_dest + 1, self.num_key)
        dead = set()

        def walk(u, idx, battery, used):
            if idx == len(tour):
                return []
            state = (u, idx, battery, used)
            if state in dead:
                return None
            v = tour[idx]
            energy = matrix[u][v][2]
            if energy <= battery + EPS:
                rest = walk(v, idx + 1, battery - energy, frozenset())
                if rest is not None:
                    return [v] + rest
            for c in stations:
                if c not in used and matrix[u][c][2] <= battery + EPS:
                    rest = walk(c, idx, self.battery_cap, used | {c})
                    if rest is not None:
                        return [c] + rest
            dead.add(state)
            return None

        tail = walk(tour[0], 1, self.battery_cap, frozenset())
        if tail is None:
            return False, (math.inf, math.inf, 10**9), []
        route = FlightRoute([tour[0]] + tail, mode)
        legs = [matrix[u][v] for u, v in zip(route, route[1:])]
        return True, (sum(leg[0] for leg in legs), sum(leg[1] for leg in legs),
                      sum(v > self.num_dest for v in route)), route


# --- Funciones de dominancia de Pareto, Hipervolumen 3D y Diversidad ---

def dominates(a: Objective, b: Objective) -> bool:
    """Devuelve True si el vector objetivo 'a' domina en sentido de Pareto a 'b' (minimización)."""
    return (
        a[0] <= b[0] + EPS
        and a[1] <= b[1] + EPS
        and a[2] <= b[2]
        and (a[0] < b[0] - EPS or a[1] < b[1] - EPS or a[2] < b[2])
    )


def pareto_filter(solutions: Sequence[Tuple[Objective, List[int]]]) -> List[Tuple[Objective, List[int]]]:
    """Filtra una lista de (objetivo, ruta) conservando únicamente soluciones únicas no dominadas."""
    unique: List[Tuple[Objective, List[int]]] = []
    seen = set()
    for obj, route in solutions:
        key = tuple(obj)
        if key not in seen:
            seen.add(key)
            unique.append((obj, route))

    front: List[Tuple[Objective, List[int]]] = []
    for i, (obj_i, route_i) in enumerate(unique):
        is_dom = False
        for j, (obj_j, _) in enumerate(unique):
            if i != j and dominates(obj_j, obj_i):
                is_dom = True
                break
        if not is_dom:
            front.append((obj_i, route_i))
    front.sort(key=lambda x: (x[0][0], x[0][1], x[0][2]))
    return front


def compute_hypervolume_3d(front: Sequence[Objective], ref_point: Objective) -> float:
    """
    Calcula el hipervolumen dominado exacto en 3D (distancia, riesgo, recargas)
    respecto a un punto de referencia peor ref_point = (R_d, R_r, R_c).
    """
    valid = [
        p for p in front
        if p[0] < ref_point[0] and p[1] < ref_point[1] and p[2] < ref_point[2]
    ]
    if not valid:
        return 0.0

    # Descomposición exacta por rebanadas en la tercera dimensión entera (recargas)
    max_c = int(ref_point[2])
    hv = 0.0
    for c_level in range(max_c):
        # Puntos con recargas <= c_level dominan la rebanada [c_level, c_level + 1]
        pts_2d = [(p[0], p[1]) for p in valid if p[2] <= c_level]
        if not pts_2d:
            continue
        pts_2d.sort(key=lambda x: (x[0], x[1]))
        # Filtrar frontera 2D no dominada
        nd_2d: List[Tuple[float, float]] = []
        min_y = math.inf
        for x, y in pts_2d:
            if y < min_y - EPS:
                nd_2d.append((x, y))
                min_y = y
        # Área 2D dominada respecto a (ref_point[0], ref_point[1])
        area = 0.0
        for idx, (x, y) in enumerate(nd_2d):
            next_x = nd_2d[idx + 1][0] if idx + 1 < len(nd_2d) else ref_point[0]
            area += (next_x - x) * (ref_point[1] - y)
        hv += area * 1.0  # grosor 1 unidad de recarga
    return hv


def compute_diversity(front: Sequence[Objective], ref_point: Objective) -> float:
    """
    Calcula la diversidad de la frontera de Pareto como la distancia euclídea media
    entre todas las parejas de soluciones normalizadas en [0, 1]^3.
    """
    k = len(front)
    if k < 2:
        return 0.0
    norm = [
        (
            p[0] / max(ref_point[0], 1.0),
            p[1] / max(ref_point[1], 1.0),
            p[2] / max(ref_point[2], 1.0),
        )
        for p in front
    ]
    total_d = 0.0
    pairs = 0
    for i in range(k):
        for j in range(i + 1, k):
            d = math.sqrt(
                (norm[i][0] - norm[j][0]) ** 2
                + (norm[i][1] - norm[j][1]) ** 2
                + (norm[i][2] - norm[j][2]) ** 2
            )
            total_d += d
            pairs += 1
    return total_d / pairs if pairs > 0 else 0.0
