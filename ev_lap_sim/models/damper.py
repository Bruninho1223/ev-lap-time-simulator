"""Damper — Phase 6: force × velocity curve in 4 regions.

Regions (velocity measured AT THE DAMPER):
    bump LS    (compression, |v| <= bypass_bump)    coef. c_ls_bump
    bump HS    (compression, |v| >  bypass_bump)    coef. c_hs_bump
    rebound LS (extension,   |v| <= bypass_rebound) coef. c_ls_rebound
    rebound HS (extension,   |v| >  bypass_rebound) coef. c_hs_rebound

The curve is continuous at the bypass (the HS region starts from the force
reached at the end of LS). Sign convention: v > 0 = EXTENSION (rebound); the
returned force has the same sign as v (resistive force; the caller applies
the sign in the equation).

Conversion to the wheel: v_damper = v_wheel · MR and F_wheel = F_damper · MR,
so the effective coefficient at the wheel is c_wheel = c_damper · MR².
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class DamperParams:
    c_ls_bump: float       # [N·s/m] low-speed compression
    c_hs_bump: float       # [N·s/m] high-speed compression
    c_ls_rebound: float    # [N·s/m] low-speed extension
    c_hs_rebound: float    # [N·s/m] high-speed extension
    bypass_bump: float = 0.05     # [m/s] LS->HS transition velocity (compression)
    bypass_rebound: float = 0.05  # [m/s] same (extension)

    def force(self, v: float) -> float:
        """Damper force [N] for velocity v [m/s] (>0 = extension)."""
        if v >= 0.0:  # rebound
            if v <= self.bypass_rebound:
                return self.c_ls_rebound * v
            return (self.c_ls_rebound * self.bypass_rebound
                    + self.c_hs_rebound * (v - self.bypass_rebound))
        # bump (v < 0)
        va = -v
        if va <= self.bypass_bump:
            return -self.c_ls_bump * va
        return -(self.c_ls_bump * self.bypass_bump
                 + self.c_hs_bump * (va - self.bypass_bump))

    @property
    def c_ls_mean(self) -> float:
        """Mean low-speed coefficient [N·s/m] (chassis control)."""
        return 0.5 * (self.c_ls_bump + self.c_ls_rebound)
