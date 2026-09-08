"""Tire model.

Phase 1 — friction with vertical-load sensitivity:

    mu(Fz) = mu_nom * (1 - sens * (Fz - Fz_ref) / Fz_ref)

where Fz is the normal load PER TIRE.

Phase 2 — nonlinear lateral force vs slip angle (simplified Pacejka):

    Fy = D · sin(C · atan(B·alpha − E·(B·alpha − atan(B·alpha))))

with D = mu_lat(Fz)·Fz (the peak scales with load AND with load sensitivity).
The B, C, E factors default to typical FSAE slick values; replace them with
values fitted to TTC data when available.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class TireParams:
    mu_lat_nom: float          # peak lateral friction at the reference load
    mu_long_nom: float         # peak longitudinal friction at the reference load
    load_sensitivity: float    # relative drop in mu per unit of (Fz-Fz_ref)/Fz_ref
    fz_ref: float              # reference load per tire [N]
    rolling_resistance: float  # rolling resistance coefficient Crr [-]
    radius: float              # effective rolling radius [m]
    # --- Phase 2: shape of the Fy vs slip curve (simplified Pacejka) ---
    pacejka_b: float = 16.0    # stiffness factor (slip peak ~ 5-6 degrees)
    pacejka_c: float = 1.5     # shape factor
    pacejka_e: float = 0.6     # post-peak curvature factor
    # --- Phase 6: vertical dynamics ---
    vertical_stiffness: float = 100000.0  # tire vertical stiffness [N/m]

    def _scale(self, fz_per_tire: float) -> float:
        scale = 1.0 - self.load_sensitivity * (fz_per_tire - self.fz_ref) / self.fz_ref
        return max(scale, 0.2)  # avoids negative mu at absurd loads

    def mu_lat(self, fz_per_tire: float) -> float:
        return self.mu_lat_nom * self._scale(fz_per_tire)

    def mu_long(self, fz_per_tire: float) -> float:
        return self.mu_long_nom * self._scale(fz_per_tire)

    # ------------------------------------------------------------------
    # Phase 2
    # ------------------------------------------------------------------
    def fy_pure(self, alpha: float, fz_per_tire: float) -> float:
        """Pure lateral force of ONE tire [N] for slip angle alpha [rad].

        Convention: positive alpha produces a NEGATIVE (restoring) force, as in
        the classic definition alpha = atan(vy/vx) − delta.
        """
        if fz_per_tire <= 0.0:
            return 0.0
        d = self.mu_lat(fz_per_tire) * fz_per_tire
        b, c, e = self.pacejka_b, self.pacejka_c, self.pacejka_e
        ba = b * alpha
        return -d * np.sin(c * np.arctan(ba - e * (ba - np.arctan(ba))))

    def cornering_stiffness(self, fz_per_tire: float) -> float:
        """Cornering stiffness of one tire [N/rad] around alpha = 0."""
        d = self.mu_lat(fz_per_tire) * fz_per_tire
        return self.pacejka_b * self.pacejka_c * d

    @property
    def alpha_peak(self) -> float:
        """Slip angle at peak lateral force [rad] (approx. with E=0)."""
        return float(np.tan(np.pi / (2.0 * self.pacejka_c)) / self.pacejka_b)

    def max_long_force_tire(self, fz_per_tire: float) -> float:
        """Maximum longitudinal force of one tire [N]."""
        if fz_per_tire <= 0.0:
            return 0.0
        return self.mu_long(fz_per_tire) * fz_per_tire
