"""Suspension — Phase 2: per-axle roll stiffness from spring + ARB + motion ratio.

Conventions:
- motion_ratio = spring travel / wheel travel (MR < 1 typical).
  Stiffness at the wheel (wheel rate) = k_spring · MR².
- Axle roll stiffness from springs: K_phi = wheel_rate · track² / 2 [Nm/rad].
- The ARB contribution is given directly as roll stiffness [Nm/rad]
  (value already referred to the wheel).
- Phase 2 roll damping is parametric (damping ratio zeta_roll) — real
  damper curves come in Phase 6.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class SuspensionParams:
    spring_rate_front: float       # front spring rate [N/m]
    spring_rate_rear: float        # rear spring rate [N/m]
    motion_ratio_front: float      # spring travel / wheel travel [-]
    motion_ratio_rear: float
    arb_roll_stiffness_front: float  # front ARB roll stiffness [Nm/rad]
    arb_roll_stiffness_rear: float   # rear ARB roll stiffness [Nm/rad]
    roll_center_height_front: float  # front roll center height [m]
    roll_center_height_rear: float   # rear roll center height [m]
    zeta_roll: float = 0.7           # roll damping ratio [-]
    tau_pitch: float = 0.08          # longitudinal load-transfer time constant [s]

    def wheel_rate_front(self) -> float:
        return self.spring_rate_front * self.motion_ratio_front**2

    def wheel_rate_rear(self) -> float:
        return self.spring_rate_rear * self.motion_ratio_rear**2

    def roll_stiffness_front(self, track_front: float) -> float:
        """Total front-axle roll stiffness [Nm/rad] (springs + ARB)."""
        return self.wheel_rate_front() * track_front**2 / 2.0 + self.arb_roll_stiffness_front

    def roll_stiffness_rear(self, track_rear: float) -> float:
        return self.wheel_rate_rear() * track_rear**2 / 2.0 + self.arb_roll_stiffness_rear

    def roll_axis_height_at_cg(self, weight_dist_front: float) -> float:
        """Roll axis height at the longitudinal position of the CG [m].

        Linear interpolation between the roll centers: the distance from the CG
        to the front axle is a = (1 − wdf)·L, so the fraction is (1 − wdf).
        """
        f = 1.0 - weight_dist_front
        return self.roll_center_height_front + f * (
            self.roll_center_height_rear - self.roll_center_height_front
        )

    def roll_damping(self, roll_stiffness_total: float, ixx: float) -> float:
        """Roll damping coefficient C_phi [Nm·s/rad]."""
        return 2.0 * self.zeta_roll * np.sqrt(roll_stiffness_total * ixx)
