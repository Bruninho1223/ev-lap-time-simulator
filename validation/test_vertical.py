"""Tests for vertical dynamics / 7-post rig (Phase 6) and the setup sweep."""

from pathlib import Path

import numpy as np
import pytest

from ev_lap_sim.models.damper import DamperParams
from ev_lap_sim.models.track import Track
from ev_lap_sim.models.vehicle import Vehicle
from ev_lap_sim.physics.lap_simulation import simulate_lap
from ev_lap_sim.physics.vertical import (
    heave_sweep,
    shock_speed_histogram,
    simulate_seven_post,
)
from ev_lap_sim.tools.sweep import _set_param, run_sweep

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def car():
    return Vehicle.from_json(ROOT / "examples" / "car_configs" / "fse_example.json")


# ----------------------------------------------------------------------
# damper
# ----------------------------------------------------------------------
def test_damper_curve():
    d = DamperParams(2500.0, 1200.0, 3500.0, 1600.0, 0.05, 0.05)
    # LS regions: correct slope
    assert d.force(0.02) == pytest.approx(3500.0 * 0.02)
    assert d.force(-0.02) == pytest.approx(-2500.0 * 0.02)
    # continuity at the bypass
    eps = 1e-6
    assert d.force(0.05 + eps) == pytest.approx(d.force(0.05 - eps), abs=0.1)
    assert d.force(-0.05 - eps) == pytest.approx(d.force(-0.05 + eps), abs=0.1)
    # HS softer than LS (digressive): smaller derivative past the bypass
    dls = d.force(0.049) - d.force(0.048)
    dhs = d.force(0.20) - d.force(0.199)
    assert dhs < dls


# ----------------------------------------------------------------------
# 7-post
# ----------------------------------------------------------------------
def test_static_equilibrium(car):
    """Without excitation, contact loads = static and body at rest."""
    res = simulate_seven_post(
        car, lambda t: (0.0, 0.0, 0.0, 0.0), t_end=1.0, settle=0.2
    )
    df = res.time_history
    assert df["z_s"].abs().max() < 1e-9
    weight = 300.0 * 9.80665
    total = df[[f"f_contact_{c}" for c in ("fl", "fr", "rl", "rr")]].sum(axis=1)
    assert np.allclose(total, weight, rtol=1e-6)


def test_heave_transmissibility(car):
    """Low freq: body follows the road (T~1). High freq: body isolated (T<<1).
    Heave resonance expected near f_n = sqrt(k_total/m_s)/2pi ~ 2.9 Hz."""
    sweep = heave_sweep(car, np.array([0.7, 2.9, 15.0]), amplitude=0.004)
    t_low, t_res, t_high = sweep["transmissibility"]
    assert t_low == pytest.approx(1.0, abs=0.15)
    assert t_high < 0.5
    assert t_res > t_high
    # contact-load variation grows with frequency (up to wheel hop)
    assert sweep["cpl_rel"].iloc[2] > sweep["cpl_rel"].iloc[0]


def test_shock_speed_histogram(car):
    def road(t):
        z = 0.005 * np.sin(2.0 * np.pi * 3.0 * t)
        return (z, z, z, z)

    res = simulate_seven_post(car, road, t_end=3.0)
    hist = shock_speed_histogram(res, bins=41)
    width = hist["v_damper"].iloc[1] - hist["v_damper"].iloc[0]
    for c in ("fl", "fr", "rl", "rr"):
        integral = hist[c].sum() * width
        assert integral == pytest.approx(1.0, abs=0.05)


# ----------------------------------------------------------------------
# setup sweep
# ----------------------------------------------------------------------
def test_set_nested_param(car):
    v = _set_param(car, "arb_front", 12345.0)
    assert v.suspension.arb_roll_stiffness_front == 12345.0
    assert car.suspension.arb_roll_stiffness_front != 12345.0  # original untouched
    v2 = _set_param(car, "power_limit_kw", 60.0)
    assert v2.powertrain.power_limit_w == 60000.0


def test_mass_sweep_heavier_is_slower(car):
    track = Track.from_segments(
        [{"type": "straight", "length": 150},
         {"type": "corner", "radius": 15, "angle_deg": 180, "direction": "left"},
         {"type": "straight", "length": 150},
         {"type": "corner", "radius": 15, "angle_deg": 180, "direction": "left"}],
        name="oval", ds=1.0,
    )
    df = run_sweep(car, track, "mass", [300.0, 360.0], model="qss")
    t300 = df[df["mass"] == 300.0]["lap_time"].iloc[0]
    t360 = df[df["mass"] == 360.0]["lap_time"].iloc[0]
    assert t360 > t300
