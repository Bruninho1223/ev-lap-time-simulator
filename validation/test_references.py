"""Comparison against external references (OptimumLap / MATLAB simulator).

Fill in `validation/references.json` with your reference results and
activate each entry ("active": true). Inactive entries are skipped.
"""

import json
from pathlib import Path

import pytest

from ev_lap_sim.models.track import Track
from ev_lap_sim.models.vehicle import Vehicle
from ev_lap_sim.physics.lap_simulation import simulate_lap
from ev_lap_sim.physics.solver import simulate_lap_transient

ROOT = Path(__file__).resolve().parents[1]
REF_FILE = Path(__file__).parent / "references.json"


def _load_references():
    if not REF_FILE.exists():
        return []
    data = json.loads(REF_FILE.read_text(encoding="utf-8"))
    return data.get("references", [])


REFS = _load_references()
ACTIVE = [r for r in REFS if r.get("active")]


@pytest.mark.parametrize(
    "ref", ACTIVE or [None],
    ids=[r["description"] for r in ACTIVE] or ["no-active-references"],
)
def test_external_references(ref):
    if ref is None:
        pytest.skip(
            "no active reference in validation/references.json — "
            "fill it in with OptimumLap/MATLAB results and activate"
        )
    vehicle = Vehicle.from_json(ROOT / ref["car"])
    track = Track.from_json(ROOT / ref["track"])
    sim = simulate_lap_transient if ref["model"] == "transient" else simulate_lap
    res = sim(vehicle, track)
    assert res.lap_time == pytest.approx(
        ref["lap_time_s"], rel=ref.get("rel_tolerance", 0.05)
    ), f"{ref['description']}: simulated {res.lap_time:.3f} s vs ref {ref['lap_time_s']} s ({ref['source']})"
