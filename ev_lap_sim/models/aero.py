"""Aerodynamic model.

Phase 1: constant coefficients (cla, cda).
Aeromap (optional): ride-height-dependent coefficients from CFD, see aeromap.py.
When `aeromap` is set, cla/cda are ignored and the coefficients (and the front
aero balance) vary with speed as the car squats under its own downforce.

Convention: ClA and CdA already include the reference area (Cl*A and Cd*A, in m^2).
Positive downforce = downward force (increases normal load).
"""

from __future__ import annotations

from dataclasses import dataclass, field

RHO_AR = 1.225  # kg/m^3, standard sea-level air


@dataclass(frozen=True)
class AeroParams:
    cla: float          # Cl * A [m^2] (downforce)
    cda: float          # Cd * A [m^2] (drag)
    rho: float = RHO_AR
    aeromap: object | None = field(default=None, compare=False)  # AeroMapModel

    def cla_at(self, v: float) -> float:
        return self.aeromap.cla(v) if self.aeromap is not None else self.cla

    def cda_at(self, v: float) -> float:
        return self.aeromap.cda(v) if self.aeromap is not None else self.cda

    def downforce(self, v: float) -> float:
        """Aerodynamic vertical force [N] at speed v [m/s]."""
        return 0.5 * self.rho * self.cla_at(v) * v * v

    def drag(self, v: float) -> float:
        """Drag force [N] at speed v [m/s]."""
        return 0.5 * self.rho * self.cda_at(v) * v * v

    def balance(self, v: float, default: float) -> float:
        """Front aero balance [-]: from the aeromap if present, else the fixed default."""
        return self.aeromap.balance_front(v) if self.aeromap is not None else default
