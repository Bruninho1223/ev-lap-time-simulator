"""Setup sweep: sweeps 1 or 2 parameters and measures the lap time.

Usage:
    # 1 parameter (line)
    python -m ev_lap_sim.tools.sweep examples/car_configs/fse_example.json ^
        examples/track_configs/autocross_fsae.json ^
        --param arb_front --values 0,4000,8000,12000 --model transient

    # 2 parameters (heatmap)
    python -m ev_lap_sim.tools.sweep ... --param arb_front --values 0,6000,12000 ^
        --param2 aero_balance_front --values2 0.40,0.45,0.50 --model transient

Supported parameters (names -> modified field):
    mass, cla, cda, aero_balance_front, brake_balance_front, gear_ratio,
    weight_dist_front, cg_height, arb_front, arb_rear, spring_front,
    spring_rear, mu_lat, power_limit_kw,
    ride_height_front, ride_height_rear  [mm, static; needs an aeromap car JSON]

Note: suspension parameters (arb_*, spring_*) only affect the TRANSIENT
model — the point-mass QSS ignores them.
"""

from __future__ import annotations

import argparse
import dataclasses
import time
from pathlib import Path

import pandas as pd
import plotly.graph_objects as go

from ..models.track import Track
from ..models.vehicle import Vehicle
from ..io.track_import import import_track
from ..physics.lap_simulation import simulate_lap
from ..physics.solver import simulate_lap_transient

BG, PANEL, GRID, FG = "#0d0d14", "#14141f", "#2a2a3a", "#e8e8f0"
NEON_A, NEON_Y = "#00e5ff", "#ffe600"


def _set_param(vehicle: Vehicle, name: str, value: float) -> Vehicle:
    """Returns a copy of the vehicle with the parameter changed."""
    r = dataclasses.replace
    if name == "mass":
        return r(vehicle, mass=value)
    if name == "cla":
        return r(vehicle, aero=r(vehicle.aero, cla=value))
    if name == "cda":
        return r(vehicle, aero=r(vehicle.aero, cda=value))
    if name == "aero_balance_front":
        return r(vehicle, aero_balance_front=value)
    if name == "brake_balance_front":
        return r(vehicle, brake_balance_front=value)
    if name == "gear_ratio":
        return r(vehicle, powertrain=r(vehicle.powertrain, gear_ratio=value))
    if name == "weight_dist_front":
        return r(vehicle, weight_dist_front=value)
    if name == "cg_height":
        return r(vehicle, cg_height=value)
    if name == "arb_front":
        return r(vehicle, suspension=r(vehicle.suspension, arb_roll_stiffness_front=value))
    if name == "arb_rear":
        return r(vehicle, suspension=r(vehicle.suspension, arb_roll_stiffness_rear=value))
    if name == "spring_front":
        return r(vehicle, suspension=r(vehicle.suspension, spring_rate_front=value))
    if name == "spring_rear":
        return r(vehicle, suspension=r(vehicle.suspension, spring_rate_rear=value))
    if name == "mu_lat":
        return r(vehicle, tire=r(vehicle.tire, mu_lat_nom=value))
    if name == "power_limit_kw":
        return r(vehicle, powertrain=r(vehicle.powertrain, power_limit_w=value * 1000.0))
    if name in ("ride_height_front", "ride_height_rear"):
        if vehicle.aero.aeromap is None:
            raise ValueError("ride_height_* needs a car JSON with an aeromap in the aero block")
        am = vehicle.aero.aeromap.with_static_heights(
            h_front=value if name == "ride_height_front" else None,
            h_rear=value if name == "ride_height_rear" else None)
        return r(vehicle, aero=r(vehicle.aero, aeromap=am))
    raise ValueError(f"unknown parameter: {name}")


def run_sweep(
    vehicle: Vehicle,
    track: Track,
    param: str,
    values: list[float],
    param2: str | None = None,
    values2: list[float] | None = None,
    model: str = "qss",
) -> pd.DataFrame:
    """Runs the simulation grid. Returns a long DataFrame (param, [param2], lap_time)."""
    sim = simulate_lap_transient if model == "transient" else simulate_lap
    rows = []
    grid2 = values2 if param2 else [None]
    total = len(values) * len(grid2)
    n = 0
    for v2 in grid2:
        for v1 in values:
            car = _set_param(vehicle, param, v1)
            if param2:
                car = _set_param(car, param2, v2)
            t0 = time.perf_counter()
            res = sim(car, track)
            n += 1
            print(
                f"[{n}/{total}] {param}={v1}"
                + (f", {param2}={v2}" if param2 else "")
                + f" -> {res.lap_time:.3f} s ({time.perf_counter() - t0:.1f} s CPU)"
            )
            row = {param: v1, "lap_time": res.lap_time, "energy_kwh": res.energy_kwh}
            if param2:
                row[param2] = v2
            rows.append(row)
    return pd.DataFrame(rows)


def sweep_figure(df: pd.DataFrame, param: str, param2: str | None = None) -> go.Figure:
    layout = dict(
        paper_bgcolor=PANEL, plot_bgcolor=BG,
        font=dict(color=FG, family="Consolas, monospace"),
    )
    if param2 is None:
        fig = go.Figure(go.Scatter(
            x=df[param], y=df["lap_time"], mode="lines+markers",
            line=dict(color=NEON_A, width=2), marker=dict(size=8, color=NEON_Y),
        ))
        fig.update_layout(
            **layout, title=f"LAP TIME × {param.upper()}",
            xaxis=dict(title=param, gridcolor=GRID),
            yaxis=dict(title="lap time [s]", gridcolor=GRID),
        )
        return fig
    pivot = df.pivot(index=param2, columns=param, values="lap_time")
    fig = go.Figure(go.Heatmap(
        x=pivot.columns, y=pivot.index, z=pivot.values,
        colorscale="Turbo_r", colorbar=dict(title="lap [s]"),
    ))
    fig.update_layout(
        **layout, title=f"LAP TIME — {param.upper()} × {param2.upper()}",
        xaxis=dict(title=param), yaxis=dict(title=param2),
    )
    return fig


def main() -> None:
    p = argparse.ArgumentParser(description="Setup sweep")
    p.add_argument("car")
    p.add_argument("track")
    p.add_argument("--param", required=True)
    p.add_argument("--values", required=True, help="comma-separated list")
    p.add_argument("--param2", default=None)
    p.add_argument("--values2", default=None)
    p.add_argument("--model", choices=["qss", "transient"], default="qss")
    p.add_argument("--out", default="output")
    args = p.parse_args()

    vehicle = Vehicle.from_json(args.car)
    if args.track.lower().endswith((".gpx", ".kml", ".csv")):
        track = import_track(args.track)
    else:
        track = Track.from_json(args.track)

    values = [float(v) for v in args.values.split(",")]
    values2 = [float(v) for v in args.values2.split(",")] if args.values2 else None

    df = run_sweep(vehicle, track, args.param, values, args.param2, values2, args.model)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    stem = f"sweep_{args.param}" + (f"_{args.param2}" if args.param2 else "")
    df.to_csv(out / f"{stem}.csv", index=False)
    sweep_figure(df, args.param, args.param2).write_html(
        out / f"{stem}.html", include_plotlyjs="cdn"
    )

    best = df.loc[df["lap_time"].idxmin()]
    print(f"\nBest: {best.to_dict()}")
    print(f"Saved to: {out}\\{stem}.csv / .html")


if __name__ == "__main__":
    main()
