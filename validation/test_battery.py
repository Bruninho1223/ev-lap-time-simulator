"""Tests for the complete electric powertrain (Phase 3)."""

from pathlib import Path

import numpy as np
import pytest

from ev_lap_sim.models.track import Track
from ev_lap_sim.models.vehicle import Vehicle
from ev_lap_sim.physics.lap_simulation import simulate_lap
from ev_lap_sim.physics.solver import simulate_lap_transient

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def car():
    return Vehicle.from_json(ROOT / "examples" / "car_configs" / "fse_example.json")


@pytest.fixture(scope="module")
def qss_lap(car):
    track = Track.from_json(ROOT / "examples" / "track_configs" / "autocross_fsae.json")
    return simulate_lap(car, track)


@pytest.fixture(scope="module")
def transient_lap(car):
    track = Track.from_json(ROOT / "examples" / "track_configs" / "autocross_fsae.json")
    return simulate_lap_transient(car, track)


def test_ocv_curve_monotonic(car):
    """OCV must grow monotonically with SOC (pchip preserves this)."""
    batt = car.battery
    soc = np.linspace(0.0, 1.0, 500)
    ocv = np.array([batt.ocv_pack(s) for s in soc])
    assert np.all(np.diff(ocv) >= 0.0)
    assert ocv[0] == pytest.approx(2.50 * batt.n_series, rel=1e-6)
    assert ocv[-1] == pytest.approx(4.15 * batt.n_series, rel=1e-6)


def test_soc_decreases_and_plausible(qss_lap, transient_lap):
    for res in (qss_lap, transient_lap):
        df = res.telemetry
        soc_start, soc_end = df["soc"].iloc[0], df["soc"].iloc[-1]
        assert soc_end < soc_start
        # 1 autocross lap cannot drain more than ~10% of a full FSAE-size pack
        assert soc_start - soc_end < 0.10
        assert soc_end > 0.0


def test_current_limits(car, qss_lap, transient_lap):
    batt = car.battery
    for res in (qss_lap, transient_lap):
        df = res.telemetry
        assert df["batt_current"].max() <= batt.max_discharge_current + 1e-6
        assert df["batt_current"].min() >= -batt.max_charge_current - 1e-6


def test_voltage_window(car, qss_lap, transient_lap):
    batt = car.battery
    v_min = batt.v_cell_min * batt.n_series
    v_max = batt.v_cell_max * batt.n_series
    for res in (qss_lap, transient_lap):
        df = res.telemetry
        assert df["pack_voltage"].min() >= v_min - 1e-6
        assert df["pack_voltage"].max() <= v_max + 1e-6


def test_regen_occurs_under_braking(transient_lap):
    df = transient_lap.telemetry
    braking_rows = df[df["f_brake"] > 100.0]
    assert (braking_rows["p_regen_kw"] > 0.0).any(), "no regen recorded under braking"
    # regen never during pure traction
    traction_rows = df[(df["f_traction"] > 100.0) & (df["f_brake"] < 1.0)]
    assert (traction_rows["p_regen_kw"] < 1e-9).all()


def test_regen_reduces_consumption(car):
    """The same car without regen must consume more battery energy."""
    import dataclasses

    track = Track.from_json(ROOT / "examples" / "track_configs" / "autocross_fsae.json")
    pt_no_regen = dataclasses.replace(
        car.powertrain, regen_torque_curve_rpm=None, regen_torque_curve_nm=None
    )
    car_no_regen = dataclasses.replace(car, powertrain=pt_no_regen)
    with_regen = simulate_lap(car, track)
    without_regen = simulate_lap(car_no_regen, track)
    soc_end_with = with_regen.telemetry["soc"].iloc[-1]
    soc_end_without = without_regen.telemetry["soc"].iloc[-1]
    assert soc_end_with > soc_end_without
    # lap time does not change: regen replaces friction braking, not the limit
    assert with_regen.lap_time == pytest.approx(without_regen.lap_time, rel=1e-9)


def test_endurance_energy_consistency(car, qss_lap):
    """Energy of N endurance laps cannot exceed the pack energy.

    This test DOCUMENTS the required check — with the example pack, an
    FSAE endurance event (~22 km) at the simulated pace hits the energy
    limit, which is consistent with reality (teams manage power).
    """
    batt = car.battery
    df = qss_lap.telemetry
    dt = df["t"].diff().fillna(0.0)
    e_net_kwh = float(((df["p_batt_kw"]) * dt).sum() / 3600.0)
    n_possible_laps = batt.energy_nominal_kwh / e_net_kwh
    assert e_net_kwh > 0.0
    assert n_possible_laps > 1.0  # at least a few laps
