"""Converts a segment-list Excel (Type / Length / Radius) to the simulator's
track JSON format (same schema as `examples/track_configs/autocross_fsae.json`).

Expected Excel layout (no header, 3 columns):
    col 0: "Right" | "Left" | "Straight"
    col 1: segment length [m]
    col 2: corner radius [m] (0 for straights)

Usage:
    python -m ev_lap_sim.tools.convert_track_xlsx ^
        "examples/track_configs/ENDURANCE GERMANY.xlsx" ^
        --out examples/track_configs/endurance_germany.json ^
        --name Endurance_Germany --width 3.5 --ds 0.5
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import pandas as pd


def xlsx_to_segments(path: Path) -> list[dict]:
    df = pd.read_excel(path, header=None)
    if df.shape[1] < 3:
        raise ValueError(f"Excel needs 3 columns (type, length, radius); got {df.shape[1]}")
    df = df.iloc[:, :3]
    df.columns = ["type", "length", "radius"]
    df["type"] = df["type"].astype(str).str.strip().str.lower()
    df["length"] = pd.to_numeric(df["length"], errors="coerce").fillna(0.0)
    df["radius"] = pd.to_numeric(df["radius"], errors="coerce").fillna(0.0)

    segments: list[dict] = []
    for _, row in df.iterrows():
        length = float(row["length"])
        if length <= 0.0:
            continue
        t = row["type"]
        if t == "straight" or row["radius"] <= 0.0:
            segments.append({"type": "straight", "length": length})
        elif t in ("left", "right"):
            segments.append({
                "type": "corner",
                "radius": float(row["radius"]),
                "length": length,
                "direction": t,
            })
        else:
            raise ValueError(f"unknown segment type: {row['type']!r}")
    return segments


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("xlsx", help="input Excel file")
    p.add_argument("--out", required=True, help="output JSON path")
    p.add_argument("--name", default=None, help="track name (default: file stem)")
    p.add_argument("--width", type=float, default=3.5, help="track width [m]")
    p.add_argument("--ds", type=float, default=0.5, help="grid step [m]")
    p.add_argument("--open", action="store_true", help="mark as open lap (not closed)")
    args = p.parse_args()

    xlsx = Path(args.xlsx)
    out = Path(args.out)
    segments = xlsx_to_segments(xlsx)
    total = sum(s["length"] for s in segments)

    payload = {
        "_comment": f"Converted from {xlsx.name} ({len(segments)} segments, {total:.1f} m).",
        "name": args.name or xlsx.stem.replace(" ", "_"),
        "closed": not args.open,
        "width": args.width,
        "ds": args.ds,
        "segments": segments,
    }
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"Wrote {out} — {len(segments)} segments, total {total:.2f} m")


if __name__ == "__main__":
    main()
