"""
Punto de entrada principal de la Actividad 2:
Planificación multiobjetivo de rutas de drones en entornos urbanos con zonas no-fly.

Uso:
  python main.py                                  # Ejecuta tests + 4 instancias (N=10,15,20,25)
  python main.py --instance datasets/city_n15.json # Ejecuta una instancia JSON específica
"""
from __future__ import annotations
import argparse
from benchmark.runner import run_all_experiments
from tests.verify_suite import run_verification_suite


def main() -> None:
    parser = argparse.ArgumentParser(description="Planificación multiobjetivo de rutas de drones")
    parser.add_argument(
        "--instance",
        type=str,
        default=None,
        help="Ruta a un archivo .json de instancia urbana específico",
    )
    args = parser.parse_args()

    run_verification_suite()
    instances = [args.instance] if args.instance else None
    run_all_experiments(instance_paths=instances)


if __name__ == "__main__":
    main()
