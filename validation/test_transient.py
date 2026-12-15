"""Tests for the 4-DOF transient model (bicycle + roll, Phase 2)."""

from pathlib import Path

import numpy as np
import pytest

from ev_lap_sim.models.track import Track
from ev_lap_sim.models.vehicle import G, Vehicle
from ev_lap_sim.physics.lap_simulation import simulate_lap
from ev_lap_sim.physics.load_transfer import corner_loads, lateral_transfer_per_axle
from ev_lap_sim.physics.solver import _steady_state_roll, simulate_lap_transient

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def car():
    return Vehicle.from_json(ROOT / "examples" / "car_configs" / "fse_example.json")


@pytest.fixture(scope="module")
def skidpad_results(car):
    track = Track.from_json(ROOT / "examples" / "track_configs" / "skidpad.json")
    return simulate_lap_transient(car, track), simulate_lap(car, track)


@pytest.fixture(scope="module")
def autocross_results(car):
    track = Track.from_json(ROOT / "examples" / "track_configs" / "autocross_fsae.json")
    return simulate_lap_transient(car, track), simulate_lap(car, track)


def test_skidpad_transient_vs_qss(skidpad_results):
    """On the skidpad (quasi-steady regime) transient and QSS must agree.

    The transient must be EQUAL OR SLOWER: load transfer + load
    sensitivity reduce effective grip vs the point-mass model.
    """
    trans, qss = skidpad_results
    assert trans.lap_time >= qss.lap_time * 0.97
    assert trans.lap_time <= qss.lap_time * 1.20


def test_autocross_transient_consistent(autocross_results):
    trans, qss = autocross_results
    assert trans.lap_time >= qss.lap_time * 0.95
    assert trans.lap_time <= qss.lap_time * 1.30


def test_load_sum(autocross_results):
    """Fz_fl+Fz_fr+Fz_rl+Fz_rr = weight + downforce (up to long. transfer)."""
    trans, _ = autocross_results
    df = trans.telemetry
    weight_plus_aero = trans.telemetry["v"].apply(
        lambda v: 300.0 * G + 0.5 * 1.225 * 3.0 * v * v
    )
    rel_error = (df["fz_total"] - weight_plus_aero).abs() / weight_plus_aero
    assert rel_error.max() < 0.02


@pytest.mark.parametrize("g", [0.5, 1.0, 1.5, 2.0])
def test_lateral_transfer_moment_closure(car, g):
    """In steady state: dFz_f·t_f + dFz_r·t_r == m·ay·h_cg (moment balance).

    Regression lock for the audit fix: the elastic + geometric + unsprung
    decomposition must close the total roll moment. It previously under-
    predicted by a systematic −2.57% (constant across ay) because the sprung-
    mass moment arm used the combined cg_height instead of the derived
    sprung_cg_height. The closure is now exact by construction, so the residual
    is float round-off — a 0.5% band catches any regression of the old bias.
    """
    ay = g * G
    phi_ss = _steady_state_roll(car, ay)
    dfz_f, dfz_r = lateral_transfer_per_axle(car, ay, phi_ss, 0.0)
    moment = dfz_f * car.track_front + dfz_r * car.track_rear
    expected_moment = car.mass * ay * car.cg_height
    assert moment == pytest.approx(expected_moment, rel=5e-3)


def test_sprung_cg_height_above_combined(car):
    """The derived sprung CG sits above the combined CG (unsprung mass lower)."""
    assert car.sprung_cg_height > car.cg_height
    # consistency: mass·h_cg == m_s·h_s + m_u·h_u  (h_u = tire radius)
    m_u = car.unsprung_mass_front + car.unsprung_mass_rear
    recombined = (
        car.sprung_mass * car.sprung_cg_height + m_u * car.tire.radius
    ) / car.mass
    assert recombined == pytest.approx(car.cg_height, rel=1e-9)


def test_corner_loads_correct_direction(car):
    """A left turn (ay>0) must load the right (outer) side."""
    ay = 1.0 * G
    phi_ss = _steady_state_roll(car, ay)
    loads = corner_loads(car, 15.0, ay, phi_ss, 0.0, 0.0)
    assert loads.fz_fr > loads.fz_fl
    assert loads.fz_rr > loads.fz_rl


def test_roll_angle_plausible(autocross_results):
    """Roll angle within competition-car range (< 3 degrees)."""
    trans, _ = autocross_results
    roll = trans.telemetry["roll_deg"].abs().max()
    assert roll < 3.0, f"excessive roll: {roll:.2f} degrees"
    # roll gradient ~ 0.5-1.5 deg/g is typical for FSAE
    df = trans.telemetry
    cornering = df[df["ay_g"].abs() > 1.0]
    grad = (cornering["roll_deg"].abs() / cornering["ay_g"].abs()).median()
    assert 0.3 < grad < 2.0


def test_centerline_deviation(autocross_results):
    """The driver must follow the centerline with small deviation."""
    trans, _ = autocross_results
    assert trans.telemetry["n"].abs().max() < 1.0  # m


def test_energy_positive_and_consistent_with_regen(autocross_results):
    """Net energy > 0 and never greater than gross traction energy."""
    trans, _ = autocross_results
    assert trans.energy_kwh > 0.0
    df = trans.telemetry
    dt = df["t"].diff().fillna(0.0)
    e_gross_kwh = float((df["p_elec_kw"] * dt).sum() / 3600.0)
    # with regen, net battery energy is less than gross traction energy
    assert trans.energy_kwh <= e_gross_kwh * 1.02
    # and the difference must be the regenerated energy
    e_regen_kwh = float((df.get("p_regen_kw", 0.0) * dt).sum() / 3600.0)
    assert trans.energy_kwh == pytest.approx(e_gross_kwh - e_regen_kwh, rel=0.05)
