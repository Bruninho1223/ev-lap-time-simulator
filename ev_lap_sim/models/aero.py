"""Aerodynamic model — Phase 1: constant coefficients.

Convention: ClA and CdA already include the reference area (Cl*A and Cd*A, in m²).
Positive downforce = downward force (increases normal load).
"""

from dataclasses import dataclass

RHO_AR = 1.225  # kg/m³, standard sea-level air


@dataclass(frozen=True)
class AeroParams:
    cla: float          # Cl * A [m²] (downforce)
    cda: float          # Cd * A [m²] (drag)
    rho: float = RHO_AR

    def downforce(self, v: float) -> float:
        """Aerodynamic vertical force [N] at speed v [m/s]."""
        return 0.5 * self.rho * self.cla * v * v

    def drag(self, v: float) -> float:
        """Drag force [N] at speed v [m/s]."""
        return 0.5 * self.rho * self.cda * v * v
