"""Tests for track layout import (Phase 4)."""

from pathlib import Path

import numpy as np
import pytest

from ev_lap_sim.io.track_import import import_track, latlon_to_xy, track_from_xy
from ev_lap_sim.models.track import Track
from ev_lap_sim.models.vehicle import G, Vehicle
from ev_lap_sim.physics.lap_simulation import simulate_lap

ROOT = Path(__file__).resolve().parents[1]


def _xy_to_latlon(x, y, lat0=-22.70, lon0=-47.63):
    """Approximate inverse of the equirectangular projection (to generate test files)."""
    r = 6371000.0
    lat = lat0 + np.rad2deg(y / r)
    lon = lon0 + np.rad2deg(x / (r * np.cos(np.deg2rad(lat0))))
    return lat, lon


def test_synthetic_circle_curvature(tmp_path):
    """A circle of radius R must reconstruct curvature ~1/R even with GPS noise."""
    R = 30.0
    rng = np.random.default_rng(42)
    theta = np.linspace(0.0, 2.0 * np.pi, 200, endpoint=False)
    x = R * np.cos(theta) + rng.normal(0.0, 0.05, len(theta))
    y = R * np.sin(theta) + rng.normal(0.0, 0.05, len(theta))
    track = track_from_xy(x, y, ds=0.5, smooth_window_m=12.0)
    assert track.closed
    assert track.length == pytest.approx(2.0 * np.pi * R, rel=0.02)
    kappa_median = float(np.median(track.curvature))
    assert abs(kappa_median) == pytest.approx(1.0 / R, rel=0.05)


def test_gpx_circle(tmp_path):
    """Round-trip: generate a GPX of a circle, import it and check curvature."""
    R = 25.0
    theta = np.linspace(0.0, 2.0 * np.pi, 300, endpoint=False)
    lat, lon = _xy_to_latlon(R * np.cos(theta), R * np.sin(theta))
    pts = "\n".join(
        f'      <trkpt lat="{la:.8f}" lon="{lo:.8f}"></trkpt>'
        for la, lo in zip(lat, lon)
    )
    gpx = (
        '<?xml version="1.0"?>\n<gpx version="1.1" xmlns="http://www.topografix.com/GPX/1/1">\n'
        f"  <trk><trkseg>\n{pts}\n  </trkseg></trk>\n</gpx>\n"
    )
    p = tmp_path / "circle.gpx"
    p.write_text(gpx, encoding="utf-8")
    track = import_track(p, ds=0.5)
    assert track.closed
    assert abs(float(np.median(track.curvature))) == pytest.approx(1.0 / R, rel=0.05)


def test_csv_xy_open_straight(tmp_path):
    """An x-y CSV of a straight line must yield curvature ~0 and an open track."""
    x = np.linspace(0.0, 500.0, 100)
    y = np.zeros_like(x)
    p = tmp_path / "straight.csv"
    p.write_text(
        "x,y\n" + "\n".join(f"{a},{b}" for a, b in zip(x, y)), encoding="utf-8"
    )
    track = import_track(p)
    assert not track.closed
    assert np.max(np.abs(track.curvature)) < 1e-6
    assert track.length == pytest.approx(500.0, rel=0.02)


def test_autocross_roundtrip(tmp_path):
    """Export the segment-based autocross as lat-long, reimport and compare.

    Smoothing rounds off the curvature steps of the segments, so the lap
    time may differ a bit — but no more than ~3%.
    """
    original = Track.from_json(ROOT / "examples" / "track_configs" / "autocross_fsae.json")
    x, y = original.xy()
    lat, lon = _xy_to_latlon(np.asarray(x), np.asarray(y))
    p = tmp_path / "autocross.csv"
    p.write_text(
        "lat,lon\n" + "\n".join(f"{a:.8f},{b:.8f}" for a, b in zip(lat, lon)),
        encoding="utf-8",
    )
    imported = import_track(p, ds=0.5, smooth_window_m=10.0)
    assert imported.closed
    assert imported.length == pytest.approx(original.length, rel=0.03)

    car = Vehicle.from_json(ROOT / "examples" / "car_configs" / "fse_example.json")
    t_orig = simulate_lap(car, original).lap_time
    t_imp = simulate_lap(car, imported).lap_time
    assert t_imp == pytest.approx(t_orig, rel=0.03)


def test_project_example_gpx():
    """The repository's example GPX must import and simulate without errors."""
    p = ROOT / "examples" / "track_configs" / "autocross_example.gpx"
    track = import_track(p)
    assert track.closed
    assert 400.0 < track.length < 800.0
    car = Vehicle.from_json(ROOT / "examples" / "car_configs" / "fse_example.json")
    res = simulate_lap(car, track)
    assert 20.0 < res.lap_time < 60.0
