"""Track — curvature as a function of traveled distance.

Phase 1: manual construction from segments (straights, constant-radius
corners and linear curvature transitions, i.e. simplified clothoids).
Importing real layouts (GPX/KML/CSV) comes in Phase 4.

Convention: curvature kappa = 1/R [1/m]. Positive sign = left-hand corner.
The QSS solver uses |kappa|, so the sign only matters for drawing the map.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class Track:
    name: str
    s: np.ndarray          # cumulative distance [m], uniform spacing
    curvature: np.ndarray  # kappa(s) [1/m]
    closed: bool = True    # closed lap (endurance) or open (acceleration)
    width: float | None = None  # track width [m] (informational in Phase 1)

    @property
    def length(self) -> float:
        return float(self.s[-1])

    @property
    def ds(self) -> float:
        return float(self.s[1] - self.s[0])

    def xy(self) -> tuple[np.ndarray, np.ndarray]:
        """Reconstructs the x,y coordinates of the layout by integrating the heading."""
        heading = np.concatenate(([0.0], np.cumsum(self.curvature[:-1] * np.diff(self.s))))
        x = np.concatenate(([0.0], np.cumsum(np.cos(heading[:-1]) * np.diff(self.s))))
        y = np.concatenate(([0.0], np.cumsum(np.sin(heading[:-1]) * np.diff(self.s))))
        return x, y

    # ------------------------------------------------------------------
    # Manual construction from segments
    # ------------------------------------------------------------------
    @classmethod
    def from_segments(
        cls,
        segments: list[dict],
        name: str = "track",
        ds: float = 1.0,
        closed: bool = True,
        width: float | None = None,
    ) -> "Track":
        """Builds the track from a list of segments.

        Each segment is a dict:
          {"type": "straight", "length": 50}
          {"type": "corner", "radius": 12, "angle_deg": 90, "direction": "left"}
          {"type": "corner", "radius": 12, "length": 18, "direction": "right"}
          {"type": "transition", "length": 10, "k_start": 0, "k_end": 0.08}
        """
        s_pieces: list[np.ndarray] = []
        k_pieces: list[np.ndarray] = []
        s0 = 0.0
        for seg in segments:
            kind = seg["type"]
            if kind == "straight":
                length = float(seg["length"])
                kappa_start = kappa_end = 0.0
            elif kind == "corner":
                radius = float(seg["radius"])
                if radius <= 0:
                    raise ValueError("corner radius must be positive")
                if "length" in seg:
                    length = float(seg["length"])
                else:
                    length = np.deg2rad(float(seg["angle_deg"])) * radius
                sign = -1.0 if seg.get("direction", "left") == "right" else 1.0
                kappa_start = kappa_end = sign / radius
            elif kind == "transition":
                length = float(seg["length"])
                kappa_start = float(seg["k_start"])
                kappa_end = float(seg["k_end"])
            else:
                raise ValueError(f"unknown segment type: {kind}")

            n = max(int(round(length / ds)), 2)
            s_local = np.linspace(0.0, length, n, endpoint=False)
            s_pieces.append(s0 + s_local)
            k_pieces.append(np.linspace(kappa_start, kappa_end, n, endpoint=False)
                            if kappa_start != kappa_end
                            else np.full(n, kappa_start))
            s0 += length

        s_raw = np.concatenate(s_pieces)
        k_raw = np.concatenate(k_pieces)
        # resample onto a uniform grid
        s_uniform = np.arange(0.0, s0, ds)
        k_uniform = np.interp(s_uniform, s_raw, k_raw)
        return cls(name=name, s=s_uniform, curvature=k_uniform, closed=closed, width=width)

    @classmethod
    def from_json(cls, path: str | Path, ds: float = 1.0) -> "Track":
        with open(path, encoding="utf-8-sig") as f:  # -sig: tolerates Windows BOM
            data = json.load(f)
        return cls.from_segments(
            data["segments"],
            name=data.get("name", Path(path).stem),
            ds=data.get("ds", ds),
            closed=data.get("closed", True),
            width=data.get("width"),
        )
