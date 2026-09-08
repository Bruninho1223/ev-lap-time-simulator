"""Phase 1 physics regression tests (QSS solver).

Uses a synthetic car with NO aero and NO load sensitivity to allow
comparison against closed-form analytical solutions.
"""

import numpy as np
import pytest

from ev_lap_sim.models.aero import AeroParams
from ev_lap_sim.models.powertrain import PowertrainParams
from ev_lap_sim.models.tire import TireParams
from ev_lap_sim.models.track import Track
from ev_lap_sim.models.vehicle import BrakeParams, G, Vehicle
from ev_lap_sim.physics.lap_simulation import simulate_lap

MU = 1.5
MASS = 300.0


@pytest.fixture
def analytical_car():
    """Car without aero and without load sensitivity: constant mu = 1.5."""
    return Vehicle(
        name="analytical",
        mass=MASS,
        tire=TireParams(
            mu_lat_nom=MU,
            mu_long_nom=MU,
            load_sensitivity=0.0,
            fz_ref=MASS * G / 4.0,
            rolling_resistance=0.0,
            radius=0.2286,
        ),
        aero=AeroParams(cla=0.0, cda=0.0),
        powertrain=PowertrainParams(
            torque_curve_rpm=(0, 8000),
            torque_curve_nm=(240, 240),
            gear_ratio=3.8,
            drivetrain_efficiency=0.9,
            power_limit_w=80000.0,
            max_rpm=8000,
        ),
        brakes=BrakeParams(max_force=1e6),  # brakes never limit (grip only)
    )


def test_skidpad_analytical(analytical_car):
    """On a circle of radius R with constant mu: v = sqrt(mu*g*R)."""
    R = 9.125
    track = Track.from_segments(
        [{"type": "corner", "radius": R, "angle_deg": 360, "direction": "left"}],
        name="skidpad", ds=0.1,
    )
    result = simulate_lap(analytical_car, track)
    v_theoretical = np.sqrt(MU * G * R)
    t_theoretical = 2.0 * np.pi * R / v_theoretical
    assert result.lap_time == pytest.approx(t_theoretical, rel=0.01)
    assert result.telemetry["v"].mean() == pytest.approx(v_theoretical, rel=0.01)


def test_straight_top_speed(analytical_car):
    """Without drag, top speed on a straight is limited by max rpm."""
    track = Track.from_segments(
        [{"type": "straight", "length": 2000}], name="straight", ds=1.0, closed=False,
    )
    result = simulate_lap(analytical_car, track)
    v_top = analytical_car.powertrain.top_speed(analytical_car.tire.radius)
    assert result.telemetry["v"].max() <= v_top + 1e-6
    assert result.telemetry["v"].max() == pytest.approx(v_top, rel=0.02)


def test_powertrain_envelope(analytical_car):
    """Tractive force never exceeds the torque×rpm / power envelope."""
    track = Track.from_segments(
        [{"type": "straight", "length": 300},
         {"type": "corner", "radius": 15, "angle_deg": 180, "direction": "left"},
         {"type": "straight", "length": 300},
         {"type": "corner", "radius": 15, "angle_deg": 180, "direction": "left"}],
        name="oval", ds=0.5,
    )
    result = simulate_lap(analytical_car, track)
    df = result.telemetry
    for _, row in df[df["f_traction"] > 1.0].iterrows():
        f_max = analytical_car.powertrain.max_wheel_force(
            row["v"], analytical_car.tire.radius
        )
        assert row["f_traction"] <= f_max * 1.02 + 1.0


def test_friction_ellipse(analytical_car):
    """Combined lateral+longitudinal usage stays within the friction ellipse."""
    track = Track.from_segments(
        [{"type": "straight", "length": 200},
         {"type": "corner", "radius": 10, "angle_deg": 120, "direction": "right"},
         {"type": "straight", "length": 150},
         {"type": "corner", "radius": 20, "angle_deg": 240, "direction": "left"}],
        name="mixed", ds=0.5,
    )
    result = simulate_lap(analytical_car, track)
    df = result.telemetry
    fy = MASS * df["ay"].abs()
    fx = df["f_traction"] + df["f_brake"]
    fy_max = np.array([analytical_car.max_lat_force(v) for v in df["v"]])
    fx_max = np.array([analytical_car.max_long_force(v) for v in df["v"]])
    usage = (fx / fx_max) ** 2 + (fy / fy_max) ** 2
    assert np.all(usage <= 1.0 + 0.05)


def test_energy_consistency(analytical_car):
    """Electric energy = traction work / efficiency (no regen in Phase 1)."""
    track = Track.from_segments(
        [{"type": "straight", "length": 250},
         {"type": "corner", "radius": 12, "angle_deg": 180, "direction": "left"},
         {"type": "straight", "length": 250},
         {"type": "corner", "radius": 12, "angle_deg": 180, "direction": "left"}],
        name="oval2", ds=0.5,
    )
    result = simulate_lap(analytical_car, track)
    df = result.telemetry
    dt = np.diff(df["t"], append=df["t"].iloc[-1] + df["s"].diff().iloc[-1] / df["v"].iloc[-1])
    traction_work = float(np.sum(df["f_traction"] * df["v"] * dt))
    eff = analytical_car.powertrain.drivetrain_efficiency
    energy_j = result.energy_kwh * 3.6e6
    assert energy_j == pytest.approx(traction_work / eff, rel=0.01)
    assert energy_j > 0.0
    # cumulative energy must be monotonic (no regen in Phase 1)
    assert np.all(np.diff(df["energy_kwh"]) >= -1e-12)


def test_downforce_increases_cornering_speed():
    """With aero, cornering speed must be higher than without aero."""
    base = dict(
        mass=MASS,
        tire=TireParams(1.5, 1.5, 0.0, MASS * G / 4.0, 0.0, 0.2286),
        powertrain=PowertrainParams((0, 8000), (240, 240), 3.8, 0.9, 80000.0, 8000),
        brakes=BrakeParams(max_force=1e6),
    )
    no_aero = Vehicle(name="no_aero", aero=AeroParams(0.0, 0.0), **base)
    with_aero = Vehicle(name="with_aero", aero=AeroParams(3.5, 1.4), **base)
    track = Track.from_segments(
        [{"type": "corner", "radius": 25, "angle_deg": 360, "direction": "left"}],
        name="circle", ds=0.25,
    )
    r_no = simulate_lap(no_aero, track)
    r_with = simulate_lap(with_aero, track)
    assert r_with.lap_time < r_no.lap_time


# ----------------------------------------------------------------------
# drivetrain architecture (drive_type)
# ----------------------------------------------------------------------
def _car_with_drive(drive_type: str) -> Vehicle:
    """Grip-limited car (huge torque) so the drive architecture matters."""
    return Vehicle(
        name=f"drive_{drive_type}",
        mass=MASS,
        tire=TireParams(1.5, 1.5, 0.0, MASS * G / 4.0, 0.0, 0.2286),
        aero=AeroParams(0.0, 0.0),
        powertrain=PowertrainParams(
            (0, 8000), (900, 900), 3.8, 0.9, 200000.0, 8000, drive_type=drive_type
        ),
        brakes=BrakeParams(max_force=1e6),
        wheelbase=1.55,
        weight_dist_front=0.45,  # 55% of the weight on the rear axle
    )


def test_awd_launches_harder_than_rwd():
    """With traction grip-limited, AWD (4 driven tires) beats RWD off the line."""
    track = Track.from_segments(
        [{"type": "straight", "length": 75}], name="launch", ds=0.5, closed=False,
    )
    t_rwd = simulate_lap(_car_with_drive("rwd"), track).lap_time
    t_awd = simulate_lap(_car_with_drive("awd"), track).lap_time
    assert t_awd < t_rwd
    # RWD grip cap: mu * 55% of the weight -> max accel ~ 0.825 g
    df = simulate_lap(_car_with_drive("rwd"), track).telemetry
    ax_max = df["ax_g"].max()
    assert ax_max == pytest.approx(MU * 0.55, rel=0.05)


def test_rwd_beats_fwd_with_rear_weight_bias():
    """45/55 weight split: the rear-driven car puts more power down."""
    track = Track.from_segments(
        [{"type": "straight", "length": 75}], name="launch", ds=0.5, closed=False,
    )
    t_rwd = simulate_lap(_car_with_drive("rwd"), track).lap_time
    t_fwd = simulate_lap(_car_with_drive("fwd"), track).lap_time
    assert t_rwd < t_fwd


def test_invalid_drive_type_raises():
    with pytest.raises(ValueError, match="drive_type"):
        PowertrainParams((0, 8000), (240, 240), 3.8, 0.9, 80000.0, 8000,
                         drive_type="hub4")
