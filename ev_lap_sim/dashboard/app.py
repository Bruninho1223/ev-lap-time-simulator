"""F1-style interactive dashboard — Phase 5.

Run from the project root:

    python -m ev_lap_sim.dashboard.app

and open http://127.0.0.1:8050 in a browser.

Two laps (A cyan, B magenta) can be simulated with independent car/track/
model and compared: speed, delta time, steering, slip angle, G-G, track map and powertrain/battery
channels. Style: dark background + neon palette.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots

from ev_lap_sim.io.track_import import import_track
from ev_lap_sim.models.track import Track
from ev_lap_sim.models.vehicle import Vehicle
from ev_lap_sim.physics.lap_simulation import LapResult, simulate_lap
from ev_lap_sim.physics.solver import simulate_lap_transient

ROOT = Path(__file__).resolve().parents[2]
CAR_DIR = ROOT / "examples" / "car_configs"
TRACK_DIR = ROOT / "examples" / "track_configs"

# ----------------------------------------------------------------------
# Neon theme
# ----------------------------------------------------------------------
BG = "#0d0d14"
PANEL = "#14141f"
GRID = "#2a2a3a"
FG = "#e8e8f0"
NEON_A = "#00e5ff"   # cyan — lap A
NEON_B = "#ff2ec8"   # magenta — lap B
NEON_G = "#39ff14"   # green
NEON_Y = "#ffe600"   # yellow
COLOR = {"A": NEON_A, "B": NEON_B}

LAYOUT_BASE = dict(
    paper_bgcolor=PANEL,
    plot_bgcolor=BG,
    font=dict(color=FG, family="Consolas, monospace", size=12),
    margin=dict(l=50, r=20, t=40, b=40),
    legend=dict(bgcolor="rgba(0,0,0,0)"),
)


def _axis(title: str) -> dict:
    return dict(title=title, gridcolor=GRID, zerolinecolor=GRID)


def _empty_fig(msg: str = "run a simulation") -> go.Figure:
    fig = go.Figure()
    fig.update_layout(
        **LAYOUT_BASE,
        xaxis=dict(visible=False),
        yaxis=dict(visible=False),
        annotations=[dict(text=msg, showarrow=False, font=dict(color=GRID, size=16))],
    )
    return fig


# ----------------------------------------------------------------------
# Simulation
# ----------------------------------------------------------------------
def load_track_any(path: str | Path) -> Track:
    path = Path(path)
    if path.suffix.lower() in (".gpx", ".kml", ".csv"):
        return import_track(path)
    return Track.from_json(path)


def run_sim(car_path: str, track_path: str, model: str) -> LapResult:
    vehicle = Vehicle.from_json(car_path)
    track = load_track_any(track_path)
    if model == "transient":
        return simulate_lap_transient(vehicle, track)
    return simulate_lap(vehicle, track)


# ----------------------------------------------------------------------
# Figures (pure functions — testable without a browser)
# ----------------------------------------------------------------------
def make_speed_fig(results: dict[str, LapResult]) -> go.Figure:
    if not results:
        return _empty_fig()
    fig = go.Figure()
    for key, res in results.items():
        df = res.telemetry
        fig.add_trace(go.Scatter(
            x=df["s"], y=df["v_kmh"], name=f"{key}: {res.vehicle_name}",
            line=dict(color=COLOR[key], width=1.6),
        ))
    fig.update_layout(
        **LAYOUT_BASE, title="SPEED × DISTANCE",
        xaxis=_axis("distance [m]"), yaxis=_axis("speed [km/h]"),
    )
    return fig


def make_delta_fig(results: dict[str, LapResult]) -> go.Figure:
    if "A" not in results or "B" not in results:
        return _empty_fig("run laps A and B to see the delta")
    a, b = results["A"], results["B"]
    sa, ta = a.telemetry["s"].to_numpy(), a.telemetry["t"].to_numpy()
    sb, tb = b.telemetry["s"].to_numpy(), b.telemetry["t"].to_numpy()
    s_max = min(sa[-1], sb[-1])
    s = np.linspace(0.0, s_max, 500)
    delta = np.interp(s, sb, tb) - np.interp(s, sa, ta)
    fig = go.Figure()
    fig.add_trace(go.Scatter(
        x=s, y=delta, name="Δt (B − A)", line=dict(color=NEON_Y, width=1.8),
        fill="tozeroy", fillcolor="rgba(255,230,0,0.12)",
    ))
    fig.update_layout(
        **LAYOUT_BASE,
        title=f"DELTA TIME  (final: {delta[-1]:+.3f} s — positive = B slower)",
        xaxis=_axis("distance [m]"), yaxis=_axis("Δt [s]"),
    )
    return fig


def make_gg_fig(results: dict[str, LapResult]) -> go.Figure:
    if not results:
        return _empty_fig()
    fig = go.Figure()
    for key, res in results.items():
        df = res.telemetry
        fig.add_trace(go.Scatter(
            x=df["ay_g"], y=df["ax_g"], mode="markers", name=key,
            marker=dict(color=COLOR[key], size=3, opacity=0.55),
        ))
    fig.update_layout(
        **LAYOUT_BASE, title="G-G DIAGRAM",
        xaxis=_axis("lateral acceleration [g]"),
        yaxis=dict(**_axis("longitudinal acceleration [g]"), scaleanchor="x"),
    )
    return fig


def make_map_fig(results: dict[str, LapResult]) -> go.Figure:
    if not results:
        return _empty_fig()
    key = "A" if "A" in results else "B"
    df = results[key].telemetry
    fig = go.Figure()
    fig.add_trace(go.Scatter(
        x=df["x"], y=df["y"], mode="markers",
        marker=dict(
            color=df["v_kmh"], colorscale="Turbo", size=4,
            colorbar=dict(title="km/h", outlinecolor=GRID),
        ),
        name=f"lap {key}",
        text=[f"s={s:.0f} m | {v:.0f} km/h" for s, v in zip(df["s"], df["v_kmh"])],
        hoverinfo="text",
    ))
    fig.update_layout(
        **LAYOUT_BASE, title=f"TRACK MAP — LAP {key} (color = speed)",
        xaxis=dict(**_axis("x [m]"), scaleanchor="y"), yaxis=_axis("y [m]"),
        showlegend=False,
    )
    return fig


def make_steering_fig(results: dict[str, LapResult]) -> go.Figure:
    with_steer = {k: r for k, r in results.items() if "steer_deg" in r.telemetry.columns}
    if not with_steer:
        return _empty_fig("no steering channel (car JSON has no wheelbase)")
    fig = go.Figure()
    for key, res in with_steer.items():
        df = res.telemetry
        # QSS laps carry only a kinematic (Ackermann) estimate — shown dashed
        is_qss = "v_lim_corner" in df.columns
        fig.add_trace(go.Scatter(
            x=df["s"], y=df["steer_deg"],
            name=f"{key}: {res.vehicle_name}" + (" (kinematic est.)" if is_qss else ""),
            line=dict(color=COLOR[key], width=1.4, dash="dot" if is_qss else "solid"),
        ))
    fig.update_layout(
        **LAYOUT_BASE,
        title="STEERING ANGLE × DISTANCE (positive = left | QSS = Ackermann estimate)",
        xaxis=_axis("distance [m]"), yaxis=_axis("steering angle at the wheel [deg]"),
    )
    return fig


def make_slip_fig(results: dict[str, LapResult]) -> go.Figure:
    """Front/rear slip angles (transient model only).

    Row 1: axle slip angle vs distance (front solid, rear dotted) with the
           tyre's peak-Fy slip angle as a reference band.
    Row 2 left: balance |alpha_f| - |alpha_r| (positive = understeer).
    Row 2 right: lateral force coefficient Fy/Fz per axle vs slip angle
           (the "used" part of the tyre curve).
    """
    with_slip = {k: r for k, r in results.items() if "alpha_f_deg" in r.telemetry.columns}
    if not with_slip:
        return _empty_fig("slip angle needs the Transient 3-DOF model")
    fig = make_subplots(
        rows=2, cols=2, vertical_spacing=0.12, horizontal_spacing=0.08,
        specs=[[{"colspan": 2}, None], [{}, {}]],
        subplot_titles=(
            "slip angle × distance [deg] (front solid, rear dotted)",
            "balance |α_f| − |α_r| [deg] (+ = understeer)",
            "Fy/Fz × slip angle (front ●, rear ✕)",
        ),
    )
    peaks = set()
    for key, res in with_slip.items():
        df = res.telemetry
        c = COLOR[key]
        fig.add_trace(go.Scatter(x=df["s"], y=df["alpha_f_deg"], name=f"{key} front",
                                 line=dict(color=c, width=1.3)), row=1, col=1)
        fig.add_trace(go.Scatter(x=df["s"], y=df["alpha_r_deg"], name=f"{key} rear",
                                 line=dict(color=c, width=1.3, dash="dot")), row=1, col=1)
        fig.add_trace(go.Scatter(x=df["s"], y=df["slip_balance_deg"], name=f"{key} balance",
                                 line=dict(color=c, width=1.1), showlegend=False),
                      row=2, col=1)
        if "mu_y_f" in df.columns:
            fig.add_trace(go.Scatter(x=df["alpha_f_deg"], y=df["mu_y_f"], mode="markers",
                                     name=f"{key} front Fy/Fz", showlegend=False,
                                     marker=dict(color=c, size=3, opacity=0.5)),
                          row=2, col=2)
            fig.add_trace(go.Scatter(x=df["alpha_r_deg"], y=df["mu_y_r"], mode="markers",
                                     name=f"{key} rear Fy/Fz", showlegend=False,
                                     marker=dict(color=c, size=4, opacity=0.5,
                                                 symbol="x-thin", line=dict(color=c, width=1))),
                          row=2, col=2)
        if "alpha_peak_deg" in df.columns:
            peaks.add(round(float(df["alpha_peak_deg"].iloc[0]), 2))
    for pk in sorted(peaks):
        for sign in (1, -1):
            fig.add_hline(y=sign * pk, line=dict(color=NEON_Y, width=1, dash="dash"),
                          row=1, col=1)
            fig.add_vline(x=sign * pk, line=dict(color=NEON_Y, width=1, dash="dash"),
                          row=2, col=2)
    title = "SLIP ANGLE (transient model"
    if peaks:
        title += " | yellow = tyre peak-Fy slip ±" + ", ".join(f"{p:.1f}°" for p in sorted(peaks))
    title += ")"
    fig.update_layout(**LAYOUT_BASE, title=title, height=620)
    fig.update_layout(margin=dict(l=50, r=20, t=90, b=40))  # room for title + subtitles
    fig.update_xaxes(gridcolor=GRID, zerolinecolor=GRID)
    fig.update_yaxes(gridcolor=GRID, zerolinecolor=GRID)
    fig.update_xaxes(title_text="distance [m]", row=1, col=1)
    fig.update_xaxes(title_text="distance [m]", matches="x", row=2, col=1)
    fig.update_xaxes(title_text="slip angle [deg]", row=2, col=2)
    fig.update_yaxes(title_text="Fy/Fz [-]", row=2, col=2)
    return fig


def make_powertrain_fig(results: dict[str, LapResult]) -> go.Figure:
    if not results:
        return _empty_fig()
    fig = make_subplots(
        rows=3, cols=1, shared_xaxes=True, vertical_spacing=0.06,
        subplot_titles=("motor torque [Nm]", "electrical power [kW]", "motor speed [rpm]"),
    )
    for key, res in results.items():
        df = res.telemetry
        c = COLOR[key]
        fig.add_trace(go.Scatter(x=df["s"], y=df["motor_torque"], name=f"{key} torque",
                                 line=dict(color=c, width=1.2)), row=1, col=1)
        fig.add_trace(go.Scatter(x=df["s"], y=df["p_elec_kw"], name=f"{key} power",
                                 line=dict(color=c, width=1.2), showlegend=False), row=2, col=1)
        fig.add_trace(go.Scatter(x=df["s"], y=df["motor_rpm"], name=f"{key} rpm",
                                 line=dict(color=c, width=1.2), showlegend=False), row=3, col=1)
    fig.update_layout(**LAYOUT_BASE, title="POWERTRAIN", height=560)
    fig.update_xaxes(gridcolor=GRID, title_text="distance [m]", row=3, col=1)
    fig.update_xaxes(gridcolor=GRID)
    fig.update_yaxes(gridcolor=GRID)
    return fig


def make_battery_fig(results: dict[str, LapResult]) -> go.Figure:
    with_batt = {k: r for k, r in results.items() if "soc" in r.telemetry.columns}
    if not with_batt:
        return _empty_fig("car JSON has no 'battery' block")
    fig = make_subplots(
        rows=3, cols=1, shared_xaxes=True, vertical_spacing=0.06,
        subplot_titles=("SOC [%]", "pack voltage [V]", "current [A] (neg = regen)"),
    )
    for key, res in with_batt.items():
        df = res.telemetry
        c = COLOR[key]
        fig.add_trace(go.Scatter(x=df["s"], y=df["soc"] * 100.0, name=f"{key} SOC",
                                 line=dict(color=c, width=1.2)), row=1, col=1)
        fig.add_trace(go.Scatter(x=df["s"], y=df["pack_voltage"], name=f"{key} V",
                                 line=dict(color=c, width=1.2), showlegend=False), row=2, col=1)
        fig.add_trace(go.Scatter(x=df["s"], y=df["batt_current"], name=f"{key} I",
                                 line=dict(color=c, width=1.2), showlegend=False), row=3, col=1)
    fig.update_layout(**LAYOUT_BASE, title="BATTERY", height=560)
    fig.update_xaxes(gridcolor=GRID, title_text="distance [m]", row=3, col=1)
    fig.update_xaxes(gridcolor=GRID)
    fig.update_yaxes(gridcolor=GRID)
    return fig


def lap_card_text(res: LapResult | None) -> str:
    if res is None:
        return "—"
    txt = f"{res.lap_time:.3f} s  |  {res.energy_kwh:.3f} kWh"
    if "soc" in res.telemetry.columns:
        txt += f"  |  SOC {res.telemetry['soc'].iloc[-1] * 100:.1f}%"
    return txt


# ----------------------------------------------------------------------
# Dash app
# ----------------------------------------------------------------------
def _options_cars() -> list[dict]:
    return [{"label": p.name, "value": str(p)} for p in sorted(CAR_DIR.glob("*.json"))]


def _options_tracks() -> list[dict]:
    files = [
        p for p in sorted(TRACK_DIR.iterdir())
        if p.suffix.lower() in (".json", ".gpx", ".kml", ".csv")
    ]
    return [{"label": p.name, "value": str(p)} for p in files]


def create_app():
    from dash import Dash, Input, Output, State, dcc, html

    app = Dash(__name__, title="EV Lap Sim")
    results: dict[str, LapResult] = {}

    def panel(key: str, color: str) -> html.Div:
        return html.Div(
            style={
                "flex": "1", "backgroundColor": PANEL, "padding": "12px",
                "borderRadius": "8px", "border": f"1px solid {color}",
            },
            children=[
                html.H3(f"LAP {key}", style={"color": color, "margin": "0 0 8px 0"}),
                dcc.Dropdown(id=f"car-{key}", options=_options_cars(),
                             value=_options_cars()[0]["value"] if _options_cars() else None,
                             style={"color": "#111"}),
                dcc.Dropdown(id=f"track-{key}", options=_options_tracks(),
                             value=_options_tracks()[0]["value"] if _options_tracks() else None,
                             style={"color": "#111", "marginTop": "6px"}),
                dcc.RadioItems(
                    id=f"model-{key}",
                    options=[{"label": " QSS point mass (fast)", "value": "qss"},
                             {"label": " Transient 3-DOF (ChassisSim-style)", "value": "transient"}],
                    value="qss",
                    style={"marginTop": "6px", "color": FG},
                    labelStyle={"display": "block", "color": FG,
                                "cursor": "pointer", "marginTop": "2px"},
                ),
                html.Button("RUN", id=f"run-{key}", n_clicks=0, style={
                    "marginTop": "8px", "backgroundColor": color, "color": "#000",
                    "border": "none", "padding": "6px 20px", "fontWeight": "bold",
                    "borderRadius": "4px", "cursor": "pointer",
                }),
                html.Div(id=f"lap-{key}", children="—", style={
                    "marginTop": "8px", "fontSize": "18px", "color": color,
                    "fontFamily": "Consolas, monospace",
                }),
            ],
        )

    graph_style = {"backgroundColor": PANEL, "borderRadius": "8px", "padding": "4px"}

    app.layout = html.Div(
        style={"backgroundColor": BG, "minHeight": "100vh", "padding": "16px",
               "fontFamily": "Consolas, monospace"},
        children=[
            html.H1("EV LAP SIM — FORMULA STUDENT ELECTRIC", style={
                "color": NEON_A, "textShadow": f"0 0 12px {NEON_A}",
                "marginBottom": "12px",
            }),
            html.Div(style={"display": "flex", "gap": "12px"},
                     children=[panel("A", NEON_A), panel("B", NEON_B)]),
            dcc.Loading(color=NEON_A, children=html.Div(
                style={"display": "grid", "gap": "12px", "marginTop": "12px",
                       "gridTemplateColumns": "1fr 1fr"},
                children=[
                    html.Div(dcc.Graph(id="fig-speed"), style={**graph_style, "gridColumn": "1 / span 2"}),
                    html.Div(dcc.Graph(id="fig-delta"), style={**graph_style, "gridColumn": "1 / span 2"}),
                    html.Div(dcc.Graph(id="fig-steering"), style={**graph_style, "gridColumn": "1 / span 2"}),
                    html.Div(dcc.Graph(id="fig-slip"), style={**graph_style, "gridColumn": "1 / span 2"}),
                    html.Div(dcc.Graph(id="fig-gg"), style=graph_style),
                    html.Div(dcc.Graph(id="fig-map"), style=graph_style),
                    html.Div(dcc.Graph(id="fig-powertrain"), style=graph_style),
                    html.Div(dcc.Graph(id="fig-battery"), style=graph_style),
                ],
            )),
        ],
    )

    outputs = [
        Output("fig-speed", "figure"), Output("fig-delta", "figure"),
        Output("fig-steering", "figure"), Output("fig-slip", "figure"),
        Output("fig-gg", "figure"), Output("fig-map", "figure"),
        Output("fig-powertrain", "figure"), Output("fig-battery", "figure"),
        Output("lap-A", "children"), Output("lap-B", "children"),
    ]

    def _all_figs():
        return (
            make_speed_fig(results), make_delta_fig(results),
            make_steering_fig(results), make_slip_fig(results), make_gg_fig(results),
            make_map_fig(results), make_powertrain_fig(results),
            make_battery_fig(results),
            lap_card_text(results.get("A")), lap_card_text(results.get("B")),
        )

    @app.callback(
        outputs,
        Input("run-A", "n_clicks"), Input("run-B", "n_clicks"),
        State("car-A", "value"), State("track-A", "value"), State("model-A", "value"),
        State("car-B", "value"), State("track-B", "value"), State("model-B", "value"),
        prevent_initial_call=True,
    )
    def _run(na, nb, car_a, track_a, model_a, car_b, track_b, model_b):
        from dash import ctx

        key = "A" if ctx.triggered_id == "run-A" else "B"
        car, track, model = (car_a, track_a, model_a) if key == "A" else (car_b, track_b, model_b)
        if car and track:
            results[key] = run_sim(car, track, model)
        return _all_figs()

    return app


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="EV Lap Sim dashboard")
    ap.add_argument("--host", default="127.0.0.1",
                    help="use 0.0.0.0 to allow access from other PCs on the network")
    ap.add_argument("--port", type=int, default=8050)
    args = ap.parse_args()
    create_app().run(debug=False, host=args.host, port=args.port)
