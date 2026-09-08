"""CLI: simulates a lap and exports telemetry.

Usage:
    python -m ev_lap_sim.run examples/car_configs/fse_example.json ^
                             examples/track_configs/autocross_fsae.json ^
                             --out output
"""

from __future__ import annotations

import argparse

from .io.telemetry_export import export_telemetry
from .models.track import Track
from .models.vehicle import Vehicle
from .physics.lap_simulation import simulate_lap
from .physics.solver import simulate_lap_transient


def main() -> None:
    parser = argparse.ArgumentParser(description="EV Lap Time Simulator")
    parser.add_argument("car", help="car configuration JSON")
    parser.add_argument(
        "track",
        help="track: JSON (segments) or real trace .gpx/.kml/.csv (lat-long or x-y)",
    )
    parser.add_argument(
        "--model", choices=["qss", "transient"], default="qss",
        help="qss = point mass (fast) | transient = 3-DOF bicycle (ChassisSim-style)",
    )
    parser.add_argument("--out", default="output", help="telemetry output folder")
    parser.add_argument("--no-export", action="store_true", help="skip file export")
    args = parser.parse_args()

    vehicle = Vehicle.from_json(args.car)
    if args.track.lower().endswith((".gpx", ".kml", ".csv")):
        from .io.track_import import import_track

        track = import_track(args.track)
    else:
        track = Track.from_json(args.track)
    if args.model == "transient":
        result = simulate_lap_transient(vehicle, track)
    else:
        result = simulate_lap(vehicle, track)

    print(result.summary())
    if not args.no_export:
        paths = export_telemetry(result, args.out, suffix=f"_{args.model}")
        for p in paths:
            print(f"Telemetry exported: {p}")


if __name__ == "__main__":
    main()
