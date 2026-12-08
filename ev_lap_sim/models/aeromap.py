"""Ride-height-dependent aero map (CFD aeromap) + quasi-static aero platform.

The aeromap comes from STAR-CCM+ (FSE V9.4, 15 m/s): a quadratic surface in
front/rear ride height (floor height at each axle, mm):

    C = c0 + c1*x + c2*y + c3*x^2 + c4*y^2 + c5*x*y,   x = hF - h_ref, y = hR - h_ref

for SCz (downforce ClA), SCx (drag CdA) and SCzF (part of SCz on the front axle).
Outside the simulated range [h_lo, h_hi] the surface is extended LINEARLY from the
edge, so the quadratic term cannot blow up.

Platform: at each speed the car squats under its own downforce. Each axle is a
spring = 2 x (wheel rate in series with tire vertical stiffness). The equilibrium
ride heights are solved by relaxed fixed-point iteration (aero <-> ride height
feedback) and tabulated against speed once, so the lap solvers only interpolate.

Limitations (documented on purpose):
- quasi-static in speed only: pitch from longitudinal acceleration is NOT fed back
  into the ride heights (load transfer itself is still handled by the solvers);
- coefficients assumed Reynolds-independent (forces scale with v^2);
- floor cannot go below h_min (bump-stop / ground contact).
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class AeroMapModel:
    coef: dict                      # {"SCz": [6], "SCx": [6], "SCzF": [6]}
    h_front_static: float = 35.0    # static floor height at the front axle [mm]
    h_rear_static: float = 35.0     # static floor height at the rear axle [mm]
    k_axle_front: float = 50000.0   # axle vertical stiffness [N/m] (2 wheels, spring+tire in series)
    k_axle_rear: float = 55000.0
    rho: float = 1.225              # air density used by the lap model [kg/m^3]
    h_ref: float = 35.0             # aeromap reference height [mm]
    h_lo: float = 28.0              # simulated range [mm]
    h_hi: float = 42.0
    h_min: float = 15.0             # minimum floor height (bump stop) [mm]
    extrapolation: str = "linear"   # outside [h_lo, h_hi]: "linear" (gradient) or "clamp" (hold value)
    v_max: float = 45.0             # table range [m/s]
    _table: tuple = field(default=(), compare=False, repr=False)

    # ------------------------------------------------------------------
    @classmethod
    def from_config(cls, cfg: dict, base_dir: Path, k_axle_front: float, k_axle_rear: float,
                    rho: float) -> "AeroMapModel":
        cfg = {k: v for k, v in cfg.items() if not k.startswith("_")}
        if "coef_file" in cfg:
            with open(base_dir / cfg.pop("coef_file"), encoding="utf-8-sig") as f:
                coef = json.load(f)
        else:
            coef = cfg.pop("coef")
        return cls(coef=coef, k_axle_front=k_axle_front, k_axle_rear=k_axle_rear, rho=rho,
                   **cfg).build()

    def with_static_heights(self, h_front: float | None = None, h_rear: float | None = None):
        """Copy with new static ride heights (used by the setup sweep)."""
        import dataclasses
        return dataclasses.replace(
            self,
            h_front_static=self.h_front_static if h_front is None else h_front,
            h_rear_static=self.h_rear_static if h_rear is None else h_rear,
            _table=(),
        ).build()

    # ------------------------------------------------------------------
    def coeffs(self, hF: float, hR: float) -> tuple[float, float, float]:
        """(SCz, SCx, SCzF) at ride heights hF, hR [mm]."""
        cF = min(max(hF, self.h_lo), self.h_hi)
        cR = min(max(hR, self.h_lo), self.h_hi)
        x, y = cF - self.h_ref, cR - self.h_ref
        out = []
        for key in ("SCz", "SCx", "SCzF"):
            c = self.coef[key]
            z = c[0] + c[1] * x + c[2] * y + c[3] * x * x + c[4] * y * y + c[5] * x * y
            gx = c[1] + 2 * c[3] * x + c[5] * y
            gy = c[2] + 2 * c[4] * y + c[5] * x
            if self.extrapolation == "clamp":
                out.append(z)
            else:
                out.append(z + gx * (hF - cF) + gy * (hR - cR))
        return out[0], out[1], out[2]

    def equilibrium(self, v: float, it: int = 200, tol: float = 1e-4):
        """Ride heights [mm] and coefficients at speed v [m/s] (no longitudinal accel)."""
        q = 0.5 * self.rho * v * v
        hF, hR = self.h_front_static, self.h_rear_static
        for _ in range(it):
            scz, scx, sczf = self.coeffs(hF, hR)
            nF = self.h_front_static - 1000.0 * q * sczf / self.k_axle_front
            nR = self.h_rear_static - 1000.0 * q * (scz - sczf) / self.k_axle_rear
            nF, nR = max(nF, self.h_min), max(nR, self.h_min)
            if abs(nF - hF) < tol and abs(nR - hR) < tol:
                hF, hR = nF, nR
                break
            hF, hR = 0.3 * nF + 0.7 * hF, 0.3 * nR + 0.7 * hR
        scz, scx, sczf = self.coeffs(hF, hR)
        return hF, hR, scz, scx, sczf

    def build(self) -> "AeroMapModel":
        vs = np.linspace(0.0, self.v_max, int(self.v_max * 4) + 1)
        rows = np.array([self.equilibrium(v) for v in vs])
        object.__setattr__(self, "_table", (vs, rows))
        return self

    # ------------------------------------------------------------------
    def _interp(self, v: float, col: int) -> float:
        vs, rows = self._table
        return float(np.interp(abs(v), vs, rows[:, col]))

    def ride_heights(self, v: float) -> tuple[float, float]:
        return self._interp(v, 0), self._interp(v, 1)

    def cla(self, v: float) -> float:
        return self._interp(v, 2)

    def cda(self, v: float) -> float:
        return self._interp(v, 3)

    def balance_front(self, v: float) -> float:
        scz = self._interp(v, 2)
        return self._interp(v, 4) / scz if scz > 0 else 0.5
