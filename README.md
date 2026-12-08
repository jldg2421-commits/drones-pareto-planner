# Actividad 2. Planificación multiobjetivo de rutas de drones

José Luis Durán Gómez · Diseño Avanzado de Algoritmos

## Reproducción

Python 3.10 o posterior. El código y los gráficos usan solo la biblioteca estándar.

```bash
python main.py
python -m tests.verify_suite
python main.py --instance datasets/city_n15.json
```

En Windows se puede usar `py` en lugar de `python`. Con GNU Make, `make run` lanza la batería y el benchmark. La ejecución escribe en `results/`. Una ejecución sobre una sola instancia sustituye los resultados de esa carpeta. Usa el comando sin argumentos para regenerar los cuatro escenarios.

## Modelo

Se busca un circuito de servicio que empieza con carga completa en el hub, visita cada destino una vez y vuelve al hub. Una estación puede volver a usarse en distintos intervalos entre entregas. Cada parada en estación cuenta como una recarga y restaura la capacidad completa. Sobrevolar las coordenadas de un destino o de una estación durante un camino intermedio representa tránsito. La visita de servicio o la recarga ocurre únicamente en los puntos de parada explícitos. El hub solo actúa como parada inicial y final.

El grafo de visibilidad usa distancias euclídeas y un consumo proporcional a la distancia. El riesgo se aproxima mediante cinco muestras interiores por segmento, con penalizaciones por cercanía a vértices no-fly y por exposición a zonas sensibles circulares. Para los polígonos rectangulares suministrados se permite recorrer los lados entre vértices y tocar las esquinas cuando se sale de ellas por un segmento visible. Los escenarios usan unidades abstractas. El JSON contiene `hub`, `destinations`, `chargers`, `no_fly_zones`, `battery_capacity`, `battery_rate`, `risk_zones` y `name`. Se presupone al menos un destino y puntos de servicio fuera de las zonas restringidas.

## Algoritmos y alcance de la búsqueda

- **Branch and Bound.** Ramifica por siguiente entrega o estación y puede recargar antes de que resulte obligatorio, incluso varias veces entre dos entregas. Usa un camino equilibrado prefijado por par de puntos de servicio. Una estación repetida entre dos entregas formaría un ciclo con la misma carga de salida, coste no negativo y recargas adicionales. Suprimir ese ciclo es suficiente para recuperar cualquier vector de Pareto. La cota suma, por objetivo, el menor coste de salida del punto actual y de cada destino pendiente. Cada uno debe tener una salida y se omiten los costes adicionales de atravesar estaciones. Solo se poda por dominancia de esa cota. `complete` indica frente completo del **modelo de caminos equilibrados fijos**. `node_limit` indica frente parcial, incluso si hay soluciones. No se usa un límite de reloj.
- **Heurística geométrica.** Usa el mismo grafo, tres matrices ponderadas de caminos de visibilidad y varios puntos de inicio. Construye por inserción y refina con 2-opt. La evaluación intenta una recarga voraz y, si no puede completar la ruta, busca un itinerario para ese mismo orden de entregas.
- **Simulated Annealing.** Usa las tres matrices, reinicios con distintas ponderaciones, operadores 2-opt, intercambio e inserción. Conserva un archivo acotado por distancia de apiñamiento. La referencia equilibrada del primer algoritmo y los caminos adicionales de las heurísticas deben tenerse en cuenta al interpretar el hipervolumen.

Con V vértices de visibilidad, E aristas, K puntos de servicio y P lados de obstáculos, la prueba de visibilidad para todos los pares cuesta O(V²P), más la evaluación de zonas sensibles. Las tres matrices requieren O(K(V+E) log V) con Dijkstra y hasta O(K²V) para materializar caminos. Con n destinos y c estaciones, cada uno de los n+1 huecos admite hasta S = Σ P(c,k) secuencias de estaciones distintas, incluyendo la vacía. Esto da hasta n! S^(n+1) itinerarios antes de podar. Con B estados visitados y F como máximo de puntos en el archivo, la búsqueda cuesta O(B(n+c+F) + F²) después del grafo, incluyendo comparar y filtrar el frente. Con ruta copiada en cada llamada, la pila puede almacenar O(L²) identificadores para L = O((n+1)(c+1)) de profundidad máxima. Se añade memoria O(FL) para el frente. La inserción realiza O(n³) consultas por inicio. Cada pasada 2-opt prueba O(n²) recorridos. El coste voraz por evaluación es O(nc) y la recuperación puede explorar hasta S^(n+1) planes antes de agotar alternativas. Annealing realiza un número acotado de iteraciones, con el coste de evaluar cada candidato más el filtrado del archivo acotado.

## Benchmark e interpretación

Cinco réplicas por algoritmo e instancia. Para Simulated Annealing se usan las semillas 123 a 127. Se rota el orden de los algoritmos por réplica. Cada tiempo usa reloj de pared de alta resolución y el pico de asignaciones Python se mide en una ejecución aparte con `tracemalloc` para evitar cargar el cronómetro con la instrumentación. El tiempo compartido de construcción del grafo se registra por escenario. La memoria del grafo y la memoria total del proceso quedan fuera de la métrica de asignaciones del solver.

- `pareto_fronts.json` guarda entorno, referencia y 60 réplicas con estado, semilla, nodos, rutas, modos y métricas.
- `pareto_metrics.csv` resume tiempo, memoria, tamaño, hipervolumen y diversidad con media y desviación estándar muestral. Incluye también el máximo de los cinco picos de memoria.
- Los SVG muestran tiempo vs. N con escala logarítmica, hipervolumen normalizado y diversidad. Un círculo hueco indica que Branch and Bound agotó su presupuesto. El gráfico conecta medias por instancia.
- El punto de referencia es común a los algoritmos y réplicas de un escenario. Cada componente continua es el máximo observado ampliado un 15 % más una unidad. La referencia de recargas es el máximo más dos. El hipervolumen normalizado se divide por el volumen de la caja de referencia. Se interpreta principalmente dentro de cada escenario, porque la caja cambia con la instancia. La diversidad es la distancia euclídea media entre pares de objetivos normalizados por la referencia. Se registra cero para frentes con menos de dos puntos, por lo que también se debe mirar el tamaño del frente.

## Validación

Las pruebas cubren intersecciones, un hipervolumen calculable a mano, una cadena de estaciones que la versión anterior perdía, una comparación con enumeración exhaustiva independiente del algoritmo de poda y el límite de nodos. Las rutas de prueba y de benchmark se reproducen con su camino real por tramo, verificando batería, recargas, geometría, visitas y objetivos. Las pruebas sobre instancias generadas también verifican la no dominancia del frente devuelto.
