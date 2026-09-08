"""Validation against known references.

Phase 1: order-of-magnitude checks typical of electric FSAE with the
example car. Once you have results from OptimumLap or your MATLAB
simulator for the SAME car/track, add the reference values here and
tighten the tolerances.
"""

from pathlib import Path

import pytest

from ev_lap_sim.models.track import Track
from ev_lap_sim.models.vehicle import Vehicle
from ev_lap_sim.physics.lap_simulation import simulate_lap

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def example_car():
    return Vehicle.from_json(ROOT / "examples" / "car_configs" / "fse_example.json")


def test_skidpad_order_of_magnitude(example_car):
    """Competitive FSAE skidpad times fall between ~4.5 and ~6 s per lap."""
    track = Track.from_json(ROOT / "examples" / "track_configs" / "skidpad.json")
    result = simulate_lap(example_car, track)
    assert 4.0 < result.lap_time < 6.5, f"skidpad out of range: {result.lap_time:.2f} s"


def test_autocross_order_of_magnitude(example_car):
    """~590 m autocross: expect roughly ~35 to ~60 s for an FSE car."""
    track = Track.from_json(ROOT / "examples" / "track_configs" / "autocross_fsae.json")
    result = simulate_lap(example_car, track)
    assert 30.0 < result.lap_time < 65.0, f"autocross out of range: {result.lap_time:.2f} s"
    # energy per lap plausible for a ~5-7 kWh pack
    assert 0.02 < result.energy_kwh < 0.5


def test_integration_step_convergence(example_car):
    """Refining the ds step must not change lap time by more than 1%."""
    segs = [
        {"type": "straight", "length": 100},
        {"type": "corner", "radius": 15, "angle_deg": 180, "direction": "left"},
        {"type": "straight", "length": 100},
        {"type": "corner", "radius": 15, "angle_deg": 180, "direction": "left"},
    ]
    t_coarse = simulate_lap(
        example_car, Track.from_segments(segs, name="oval", ds=1.0)
    ).lap_time
    t_fine = simulate_lap(
        example_car, Track.from_segments(segs, name="oval", ds=0.25)
    ).lap_time
    assert abs(t_fine - t_coarse) / t_fine < 0.01
