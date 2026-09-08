"""Simulated telemetry export to CSV and Parquet.

CSV is Excel/MATLAB-compatible; Parquet preserves types and is more
compact for post-processing in Python/pandas.
"""

from __future__ import annotations

from pathlib import Path

from ..physics.lap_simulation import LapResult


def export_telemetry(
    result: LapResult,
    out_dir: str | Path,
    formats: tuple = ("csv", "parquet"),
    suffix: str = "",
) -> list[Path]:
    """Exports the telemetry of a lap. Returns the generated paths."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = f"{result.vehicle_name}_{result.track_name}{suffix}".replace(" ", "_")
    written = []
    if "csv" in formats:
        p = out_dir / f"{stem}.csv"
        result.telemetry.to_csv(p, index=False)
        written.append(p)
    if "parquet" in formats:
        p = out_dir / f"{stem}.parquet"
        result.telemetry.to_parquet(p, index=False)
        written.append(p)
    return written
