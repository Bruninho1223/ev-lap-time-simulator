"""Load transfer — Phase 2: normal loads per corner.

Decomposition of the lateral transfer per axle (standard in the literature):

1. **Elastic** — moment reacted by the springs/ARB, proportional to the
   roll angle (dynamic state phi) and its rate (damping):
       dFz_elastic = (K_phi_axle·phi + C_phi_axle·phi_dot) / track_width
2. **Geometric** — share transmitted directly through the roll center
   (instantaneous, does not go through the springs):
       dFz_geo = m_s_axle·ay·z_rc / track_width
3. **Unsprung** — unsprung mass with its CG at wheel-axle height:
       dFz_unsprung = m_u_axle·ay·r_tire / track_width

The longitudinal transfer uses a 1st-order lag (time constant tau_pitch)
on the steady-state value m·ax·h_cg/L, representing the pitch dynamics
without a full pitch DOF.
"""

from __future__ import annotations

from dataclasses import dataclass

from ..models.vehicle import G, Vehicle


@dataclass
class CornerLoads:
    fz_fl: float
    fz_fr: float
    fz_rl: float
    fz_rr: float

    @property
    def front(self) -> float:
        return self.fz_fl + self.fz_fr

    @property
    def rear(self) -> float:
        return self.fz_rl + self.fz_rr

    @property
    def total(self) -> float:
        return self.front + self.rear


def axle_static_loads(vehicle: Vehicle, v: float, dfz_long: float) -> tuple[float, float]:
    """Axle loads [N]: weight + downforce (with aero balance) ± longitudinal transfer.

    dfz_long > 0 means load moved TO THE REAR AXLE (acceleration).
    """
    df = vehicle.aero.downforce(v)
    ab = vehicle.aero.balance(v, vehicle.aero_balance_front)
    fz_f = vehicle.mass * G * vehicle.weight_dist_front + df * ab - dfz_long
    fz_r = vehicle.mass * G * (1.0 - vehicle.weight_dist_front) + df * (1.0 - ab) + dfz_long
    return max(fz_f, 0.0), max(fz_r, 0.0)


def roll_damping_split(vehicle: Vehicle, k_f: float, k_r: float) -> tuple[float, float]:
    """Roll damping per axle [Nm·s/rad].

    With dampers defined (Phase 6) uses the actual LOW-speed coefficients
    (roll is an LS motion): C_phi = c_ls·MR²·track_width²/2.
    Without dampers, uses the parametric damping ratio zeta_roll.
    """
    susp = vehicle.suspension
    if vehicle.damper_front is not None and vehicle.damper_rear is not None:
        c_wf = vehicle.damper_front.c_ls_mean * susp.motion_ratio_front**2
        c_wr = vehicle.damper_rear.c_ls_mean * susp.motion_ratio_rear**2
        return (
            c_wf * vehicle.track_front**2 / 2.0,
            c_wr * vehicle.track_rear**2 / 2.0,
        )
    c_total = susp.roll_damping(k_f + k_r, vehicle.ixx)
    c_f = c_total * k_f / (k_f + k_r)
    return c_f, c_total - c_f


def lateral_transfer_per_axle(
    vehicle: Vehicle, ay: float, phi: float, phi_dot: float
) -> tuple[float, float]:
    """Lateral transfer dFz (half the outer−inner difference) per axle [N]."""
    susp = vehicle.suspension
    k_f = susp.roll_stiffness_front(vehicle.track_front)
    k_r = susp.roll_stiffness_rear(vehicle.track_rear)
    c_f, c_r = roll_damping_split(vehicle, k_f, k_r)

    m_s = vehicle.sprung_mass
    m_s_f = m_s * vehicle.weight_dist_front
    m_s_r = m_s - m_s_f
    h_u = vehicle.tire.radius  # unsprung mass CG ~ wheel center

    dfz_f = (
        (k_f * phi + c_f * phi_dot) / vehicle.track_front
        + m_s_f * ay * susp.roll_center_height_front / vehicle.track_front
        + vehicle.unsprung_mass_front * ay * h_u / vehicle.track_front
    )
    dfz_r = (
        (k_r * phi + c_r * phi_dot) / vehicle.track_rear
        + m_s_r * ay * susp.roll_center_height_rear / vehicle.track_rear
        + vehicle.unsprung_mass_rear * ay * h_u / vehicle.track_rear
    )
    return dfz_f, dfz_r


def corner_loads(
    vehicle: Vehicle, v: float, ay: float, phi: float, phi_dot: float, dfz_long: float
) -> CornerLoads:
    """Normal loads at the 4 corners [N].

    ay > 0 (left-hand corner) loads the RIGHT (outer) side.
    """
    fz_f, fz_r = axle_static_loads(vehicle, v, dfz_long)
    dfz_f, dfz_r = lateral_transfer_per_axle(vehicle, ay, phi, phi_dot)
    return CornerLoads(
        fz_fl=max(fz_f / 2.0 - dfz_f, 0.0),
        fz_fr=max(fz_f / 2.0 + dfz_f, 0.0),
        fz_rl=max(fz_r / 2.0 - dfz_r, 0.0),
        fz_rr=max(fz_r / 2.0 + dfz_r, 0.0),
    )


def axle_lateral_capacity(vehicle: Vehicle, fz_inner: float, fz_outer: float) -> float:
    """Peak axle lateral force [N] summing both tires.

    With load sensitivity, mu(outer) < mu(inner) and the axle capacity
    drops with transfer — the central physical effect of Phase 2.
    """
    tire = vehicle.tire
    return tire.mu_lat(fz_inner) * fz_inner + tire.mu_lat(fz_outer) * fz_outer


def axle_longitudinal_capacity(vehicle: Vehicle, fz_inner: float, fz_outer: float) -> float:
    tire = vehicle.tire
    return tire.mu_long(fz_inner) * fz_inner + tire.mu_long(fz_outer) * fz_outer
