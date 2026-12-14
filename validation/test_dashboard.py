"""Dashboard smoke tests (Phase 5) — figures generated without a browser."""

from pathlib import Path

import plotly.graph_objects as go
import pytest

from ev_lap_sim.dashboard.app import (
    create_app,
    lap_card_text,
    make_battery_fig,
    make_delta_fig,
    make_gg_fig,
    make_map_fig,
    make_powertrain_fig,
    make_slip_fig,
    make_speed_fig,
    make_steering_fig,
    run_sim,
)

ROOT = Path(__file__).resolve().parents[1]
CAR = str(ROOT / "examples" / "car_configs" / "fse_example.json")
TRACK_JSON = str(ROOT / "examples" / "track_configs" / "autocross_fsae.json")
TRACK_GPX = str(ROOT / "examples" / "track_configs" / "autocross_example.gpx")


@pytest.fixture(scope="module")
def results():
    return {
        "A": run_sim(CAR, TRACK_JSON, "qss"),
        "B": run_sim(CAR, TRACK_GPX, "qss"),
    }


def test_all_figures(results):
    for fn in (make_speed_fig, make_delta_fig, make_gg_fig, make_map_fig,
               make_powertrain_fig, make_battery_fig):
        fig = fn(results)
        assert isinstance(fig, go.Figure)
        assert len(fig.data) > 0, f"{fn.__name__} has no traces"


def test_empty_figures_do_not_break():
    for fn in (make_speed_fig, make_delta_fig, make_gg_fig, make_map_fig,
               make_powertrain_fig, make_battery_fig, make_steering_fig, make_slip_fig):
        fig = fn({})
        assert isinstance(fig, go.Figure)


def test_steering_figure():
    """Transient laps have full steering; QSS laps a dashed kinematic estimate."""
    qss = run_sim(CAR, TRACK_JSON, "qss")
    fig_qss = make_steering_fig({"A": qss})
    assert len(fig_qss.data) == 1
    assert fig_qss.data[0].line.dash == "dot"          # marked as estimate
    assert "kinematic" in fig_qss.data[0].name

    transient = run_sim(CAR, TRACK_JSON, "transient")
    fig = make_steering_fig({"A": transient, "B": qss})
    assert len(fig.data) == 2
    max_steer = max(abs(v) for v in fig.data[0].y)     # transient trace
    assert 5.0 < max_steer <= 25.0  # hairpins need lots of lock, capped at max_steer_deg


def test_slip_figure():
    """Slip angle exists only in the transient model; QSS laps are skipped."""
    qss = run_sim(CAR, TRACK_JSON, "qss")
    fig_qss = make_slip_fig({"A": qss})
    assert len(fig_qss.data) == 0                      # placeholder message only

    transient = run_sim(CAR, TRACK_JSON, "transient")
    df = transient.telemetry
    for col in ("alpha_f_deg", "alpha_r_deg", "fy_f", "fy_r",
                "alpha_peak_deg", "slip_balance_deg", "mu_y_f", "mu_y_r"):
        assert col in df.columns
    # FS autocross: slip angles of a few degrees, bounded by the driver/TC
    assert 1.0 < df["alpha_f_deg"].abs().max() < 15.0
    assert 0.5 < df["alpha_r_deg"].abs().max() < 15.0
    # Fy/Fz cannot exceed the tyre's nominal-ish friction by much
    assert df[["mu_y_f", "mu_y_r"]].abs().max().max() < 2.5

    fig = make_slip_fig({"A": transient, "B": qss})
    # A only: front, rear, balance, front Fy/Fz, rear Fy/Fz
    assert len(fig.data) == 5


def test_final_delta_consistent(results):
    fig = make_delta_fig(results)
    final_delta = fig.data[0].y[-1]
    expected = results["B"].lap_time - results["A"].lap_time
    # the delta at the last common sample must have the same sign and order of magnitude
    assert final_delta * expected >= 0.0 or abs(expected) < 0.2
    assert abs(final_delta - expected) < 1.5


def test_lap_time_card(results):
    txt = lap_card_text(results["A"])
    assert "s" in txt and "kWh" in txt and "SOC" in txt
    assert lap_card_text(None) == "—"


def test_app_builds():
    app = create_app()
    assert app.layout is not None
