"""Virtual 7-post rig CLI — Phase 6.

Usage:
    python -m ev_lap_sim.tools.seven_post examples/car_configs/fse_example.json ^
        --fmin 0.5 --fmax 20 --n 25 --amp 0.005 --out output

Generates: frequency sweep (transmissibility + CPL) and damper speed
histogram as HTML (dark/neon style) + CSV.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots

from ..models.vehicle import Vehicle
from ..physics.vertical import heave_sweep, shock_speed_histogram, simulate_seven_post

BG, PANEL, GRID, FG = "#0d0d14", "#14141f", "#2a2a3a", "#e8e8f0"
NEON = ["#00e5ff", "#ff2ec8", "#39ff14", "#ffe600"]

LAYOUT = dict(
    paper_bgcolor=PANEL, plot_bgcolor=BG,
    font=dict(color=FG, family="Consolas, monospace"),
)


def main() -> None:
    p = argparse.ArgumentParser(description="Virtual 7-post rig (Phase 6)")
    p.add_argument("car", help="car JSON (requires suspension/dampers/iyy)")
    p.add_argument("--fmin", type=float, default=0.5)
    p.add_argument("--fmax", type=float, default=20.0)
    p.add_argument("--n", type=int, default=25, help="number of frequencies")
    p.add_argument("--amp", type=float, default=0.005, help="post amplitude [m]")
    p.add_argument("--out", default="output")
    args = p.parse_args()

    vehicle = Vehicle.from_json(args.car)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    # --- frequency sweep ------------------------------------------------
    freqs = np.geomspace(args.fmin, args.fmax, args.n)
    print(f"Heave sweep: {args.fmin}-{args.fmax} Hz ({args.n} points)...")
    sweep = heave_sweep(vehicle, freqs, amplitude=args.amp)
    sweep.to_csv(out / "seven_post_sweep.csv", index=False)

    i_pk = int(sweep["transmissibility"].idxmax())
    print(
        f"Transmissibility peak: {sweep['transmissibility'][i_pk]:.2f} "
        f"at {sweep['freq_hz'][i_pk]:.2f} Hz | "
        f"mean CPL: {sweep['cpl_rel'].mean() * 100:.2f}%"
    )

    fig = make_subplots(rows=2, cols=1, shared_xaxes=True, vertical_spacing=0.08,
                        subplot_titles=("heave transmissibility (body/road)",
                                        "contact patch load variation (CPL)"))
    fig.add_trace(go.Scatter(x=sweep["freq_hz"], y=sweep["transmissibility"],
                             line=dict(color=NEON[0], width=2), name="T"), row=1, col=1)
    fig.add_trace(go.Scatter(x=sweep["freq_hz"], y=sweep["cpl_rel"] * 100.0,
                             line=dict(color=NEON[1], width=2), name="CPL %"), row=2, col=1)
    fig.update_xaxes(type="log", gridcolor=GRID, title_text="frequency [Hz]", row=2, col=1)
    fig.update_xaxes(type="log", gridcolor=GRID)
    fig.update_yaxes(gridcolor=GRID)
    fig.update_layout(**LAYOUT, title="7-POST RIG — HEAVE SWEEP", height=650,
                      showlegend=False)
    fig.write_html(out / "seven_post_sweep.html", include_plotlyjs="cdn")

    # --- damper speed histogram (near the peak) -------------------------
    f_hist = float(sweep["freq_hz"][i_pk])

    def road(t):
        z = args.amp * np.sin(2.0 * np.pi * f_hist * t)
        return (z, z, z, z)

    res = simulate_seven_post(vehicle, road, t_end=4.0)
    hist = shock_speed_histogram(res)
    hist.to_csv(out / "seven_post_shock_histogram.csv", index=False)

    fig2 = go.Figure()
    for i, c in enumerate(("fl", "fr", "rl", "rr")):
        fig2.add_trace(go.Scatter(x=hist["v_damper"], y=hist[c], name=c.upper(),
                                  line=dict(color=NEON[i], width=2)))
    fig2.update_layout(
        **LAYOUT, title=f"SHOCK SPEED HISTOGRAM ({f_hist:.1f} Hz)",
        xaxis=dict(title="damper velocity [m/s]", gridcolor=GRID),
        yaxis=dict(title="density", gridcolor=GRID),
    )
    fig2.write_html(out / "seven_post_shock_histogram.html", include_plotlyjs="cdn")

    print(f"Results saved to: {out}\\seven_post_*.html / *.csv")


if __name__ == "__main__":
    main()
