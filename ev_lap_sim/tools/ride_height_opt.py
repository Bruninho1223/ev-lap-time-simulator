"""Static ride-height optimisation with the CFD aeromap.

Sweeps the static floor heights (front, rear) and runs the lap model on one or more
tracks. Setups that violate FS Rules 2026 T2.2.1 (minimum STATIC ground clearance of
30 mm for any part except the tires) are flagged and excluded from the optimum.

Lowest static point of the car (rigid body, from the CFD geometry at 35/35 mm):
  - floor: at the axles (hF0, hR0) and along the floor between x = +0.29 m and -1.80 m
  - front-wing endplates: x = +0.29 ... +0.90 m ahead of the front axle (35 mm at 35/35)
For a straight line through (0, hF0) and (-L, hR0): z(x) = hF0 + (hF0 - hR0) * x / L.

Usage:
    python -m ev_lap_sim.tools.ride_height_opt examples/car_configs/fse_v94_aeromap.json ^
        examples/track_configs/autocross_fsae.json examples/track_configs/endurance_germany.json ^
        --front 30:50:2 --rear 30:50:2 --spring-scale 1.0 --out output/ride_height
"""

from __future__ import annotations

import argparse
import dataclasses
import time
from pathlib import Path

import numpy as np
import pandas as pd

from ..models.track import Track
from ..models.vehicle import Vehicle
from ..physics.lap_simulation import simulate_lap

MIN_STATIC_MM = 30.0           # FS Rules 2026 T2.2.1
X_CHECK = (0.90, 0.29, -1.80)  # m: wing tip, wing/floor front, floor rear end


def static_min_height(hF0: float, hR0: float, L: float = 1.55) -> float:
    return min(hF0 + (hF0 - hR0) * x / L for x in X_CHECK)


def _rng(s: str) -> list[float]:
    a, b, c = (float(t) for t in s.split(":"))
    return list(np.arange(a, b + 1e-9, c))


def _with_setup(car: Vehicle, hF0: float, hR0: float, spring_scale: float) -> Vehicle:
    am = car.aero.aeromap
    if spring_scale != 1.0:
        am = dataclasses.replace(am, k_axle_front=am.k_axle_front * spring_scale,
                                 k_axle_rear=am.k_axle_rear * spring_scale, _table=())
    am = am.with_static_heights(hF0, hR0)
    return dataclasses.replace(car, aero=dataclasses.replace(car.aero, aeromap=am))


def main() -> None:
    p = argparse.ArgumentParser(description="Static ride-height optimisation (aeromap)")
    p.add_argument("car")
    p.add_argument("tracks", nargs="+")
    p.add_argument("--front", default="30:50:2", help="start:stop:step [mm]")
    p.add_argument("--rear", default="30:50:2")
    p.add_argument("--spring-scale", type=float, default=1.0,
                   help="multiplies both axle ride rates (stiffer springs > 1)")
    p.add_argument("--out", default="output/ride_height")
    a = p.parse_args()

    base = Vehicle.from_json(a.car)
    if base.aero.aeromap is None:
        raise SystemExit("car JSON has no aeromap")
    tracks = [Track.from_json(t) for t in a.tracks]
    rows = []
    for hF0 in _rng(a.front):
        for hR0 in _rng(a.rear):
            car = _with_setup(base, hF0, hR0, a.spring_scale)
            am = car.aero.aeromap
            row = {"hF0": hF0, "hR0": hR0, "z_min_static": static_min_height(hF0, hR0)}
            row["legal"] = row["z_min_static"] >= MIN_STATIC_MM - 1e-9
            for v in (15.0, 20.0, 25.0):
                hF, hR = am.ride_heights(v)
                row[f"hF@{v:.0f}"], row[f"hR@{v:.0f}"] = round(hF, 1), round(hR, 1)
            t0 = time.perf_counter()
            for tr in tracks:
                row[f"t_{tr.name}"] = simulate_lap(car, tr).lap_time
            rows.append(row)
            print(f"hF0={hF0:4.1f} hR0={hR0:4.1f} legal={row['legal']!s:5} "
                  + " ".join(f"{tr.name}={row['t_' + tr.name]:.3f}s" for tr in tracks)
                  + f" ({time.perf_counter() - t0:.1f}s)")
    df = pd.DataFrame(rows)
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    stem = f"ride_height_k{a.spring_scale:g}"
    df.to_csv(out / f"{stem}.csv", index=False)
    legal = df[df["legal"]]
    for tr in tracks:
        c = f"t_{tr.name}"
        b = legal.loc[legal[c].idxmin()]
        print(f"\nBest legal setup for {tr.name}: hF0={b.hF0} hR0={b.hR0} -> {b[c]:.3f} s")
    print(f"Saved: {out / (stem + '.csv')}")


if __name__ == "__main__":
    main()
