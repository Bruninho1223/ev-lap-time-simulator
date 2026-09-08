"""7-DOF vertical dynamics — Phase 6 (virtual "7-post rig").

Degrees of freedom (DEVIATION coordinates about the static equilibrium —
gravity cancels out and the static forces are added afterwards):

    z_s      sprung mass heave [m] (positive up)
    theta    pitch [rad] — positive = nose up
    phi      roll [rad] — positive = left side up
    z_u,i    vertical displacement of the 4 unsprung masses (fl, fr, rl, rr)

Each corner: spring (wheel rate) + nonlinear damper (4 regions) between
chassis and wheel; tire as a vertical spring between wheel and the
actuator ("post").

Excitation: function z_road(t) -> (z_fl, z_fr, z_rl, z_rr) — the rig's 4 posts.

Typical setup-analysis outputs:
- heave transmissibility (body/road) versus frequency;
- contact patch load variation (CPL) — relative standard deviation of the
  tire-to-ground force (less variation = more grip available);
- damper speed histogram.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pandas as pd

from ..models.vehicle import G, Vehicle

CORNERS = ("fl", "fr", "rl", "rr")


def _corner_geometry(vehicle: Vehicle):
    """Positions (x, y) of each corner relative to the CG and per-corner parameters."""
    a = vehicle.dist_cg_front_axle
    b = vehicle.dist_cg_rear_axle
    tf, tr = vehicle.track_front / 2.0, vehicle.track_rear / 2.0
    x = np.array([a, a, -b, -b])
    y = np.array([tf, -tf, tr, -tr])
    susp = vehicle.suspension
    k_w = np.array([
        susp.wheel_rate_front(), susp.wheel_rate_front(),
        susp.wheel_rate_rear(), susp.wheel_rate_rear(),
    ])
    m_u = np.array([
        vehicle.unsprung_mass_front / 2.0, vehicle.unsprung_mass_front / 2.0,
        vehicle.unsprung_mass_rear / 2.0, vehicle.unsprung_mass_rear / 2.0,
    ])
    mr = np.array([
        susp.motion_ratio_front, susp.motion_ratio_front,
        susp.motion_ratio_rear, susp.motion_ratio_rear,
    ])
    dampers = (vehicle.damper_front, vehicle.damper_front,
               vehicle.damper_rear, vehicle.damper_rear)
    fz_static = np.array([
        vehicle.mass * G * vehicle.weight_dist_front / 2.0,
        vehicle.mass * G * vehicle.weight_dist_front / 2.0,
        vehicle.mass * G * (1.0 - vehicle.weight_dist_front) / 2.0,
        vehicle.mass * G * (1.0 - vehicle.weight_dist_front) / 2.0,
    ])
    return x, y, k_w, m_u, mr, dampers, fz_static


@dataclass
class SevenPostResult:
    time_history: pd.DataFrame     # time-domain channels
    cpl_rel_std: np.ndarray        # relative contact patch load variation per corner
    damper_speeds: np.ndarray      # damper velocities [4 x n] (at the damper)


def simulate_seven_post(
    vehicle: Vehicle,
    z_road_fn,
    t_end: float = 4.0,
    dt: float = 5e-4,
    settle: float = 0.5,
) -> SevenPostResult:
    """Integrates the 7-DOF model with excitation z_road_fn(t) -> array(4) [m].

    `settle` [s] is discarded from the start (settling transient).
    """
    if not vehicle.has_phase2_params() or vehicle.iyy is None:
        raise ValueError("7-post requires the transient-model parameters + iyy in the car JSON.")
    if vehicle.damper_front is None or vehicle.damper_rear is None:
        raise ValueError("7-post requires damper_front and damper_rear in the car JSON.")

    x, y, k_w, m_u, mr, dampers, fz_static = _corner_geometry(vehicle)
    k_t = vehicle.tire.vertical_stiffness
    m_s = vehicle.sprung_mass
    ixx, iyy = vehicle.ixx, vehicle.iyy

    # states: [z_s, th, ph, vz_s, vth, vph, z_u(4), vz_u(4)]
    yv = np.zeros(14)

    def deriv(yv: np.ndarray, zr: np.ndarray) -> np.ndarray:
        z_s, th, ph, vz, vth, vph = yv[:6]
        z_u = yv[6:10]
        vz_u = yv[10:14]
        z_c = z_s + x * th + y * ph          # heave of each chassis corner
        vz_c = vz + x * vth + y * vph
        d = z_c - z_u                        # deflection (positive = extension)
        vd = vz_c - vz_u
        f_damp = np.array([
            dampers[i].force(vd[i] * mr[i]) * mr[i] for i in range(4)
        ])
        f_susp = -k_w * d - f_damp           # force on the sprung mass (per corner)
        f_tire = k_t * (zr - z_u)            # tire force on the wheel (deviation)

        az_s = float(np.sum(f_susp)) / m_s
        ath = float(np.sum(x * f_susp)) / iyy
        aph = float(np.sum(y * f_susp)) / ixx
        az_u = (-f_susp + f_tire) / m_u
        return np.concatenate([[vz, vth, vph, az_s, ath, aph], vz_u, az_u])

    n = int(t_end / dt)
    rows = []
    t = 0.0
    for _ in range(n):
        zr = np.asarray(z_road_fn(t), float)
        k1 = deriv(yv, zr)
        k2 = deriv(yv + 0.5 * dt * k1, np.asarray(z_road_fn(t + 0.5 * dt), float))
        k3 = deriv(yv + 0.5 * dt * k2, np.asarray(z_road_fn(t + 0.5 * dt), float))
        k4 = deriv(yv + dt * k3, np.asarray(z_road_fn(t + dt), float))
        yv = yv + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)
        t += dt

        z_s, th, ph = yv[0], yv[1], yv[2]
        z_u = yv[6:10]
        vz_c = yv[3] + x * yv[4] + y * yv[5]
        vd = (vz_c - yv[10:14])
        f_contact = fz_static + vehicle.tire.vertical_stiffness * (zr - z_u)
        rows.append([t, z_s, th, ph, *z_u, *(vd * mr), *f_contact, *zr])

    cols = (
        ["t", "z_s", "pitch", "roll"]
        + [f"z_u_{c}" for c in CORNERS]
        + [f"v_damper_{c}" for c in CORNERS]
        + [f"f_contact_{c}" for c in CORNERS]
        + [f"z_road_{c}" for c in CORNERS]
    )
    df = pd.DataFrame(rows, columns=cols)
    df = df[df["t"] >= settle].reset_index(drop=True)

    f_cols = [f"f_contact_{c}" for c in CORNERS]
    cpl = df[f_cols].std().to_numpy() / fz_static
    vdmp = df[[f"v_damper_{c}" for c in CORNERS]].to_numpy().T
    return SevenPostResult(time_history=df, cpl_rel_std=cpl, damper_speeds=vdmp)


def heave_sweep(
    vehicle: Vehicle,
    freqs: np.ndarray,
    amplitude: float = 0.005,
    dt: float = 5e-4,
) -> pd.DataFrame:
    """Frequency sweep in pure heave (4 posts in phase).

    Returns a DataFrame with: freq, heave transmissibility (body amplitude /
    road amplitude) and mean CPL (relative contact patch load variation) —
    the two classic damper-evaluation metrics.
    """
    out = []
    for f in freqs:
        period = 1.0 / f
        t_end = max(6.0 * period, 1.5) + 0.5
        settle = max(3.0 * period, 0.5)

        def road(t, _f=f):
            z = amplitude * np.sin(2.0 * np.pi * _f * t)
            return (z, z, z, z)

        res = simulate_seven_post(vehicle, road, t_end=t_end, dt=dt, settle=settle)
        df = res.time_history
        transmissibility = (df["z_s"].max() - df["z_s"].min()) / (2.0 * amplitude)
        out.append([f, transmissibility, float(np.mean(res.cpl_rel_std))])
    return pd.DataFrame(out, columns=["freq_hz", "transmissibility", "cpl_rel"])


def shock_speed_histogram(result: SevenPostResult, bins: int = 41) -> pd.DataFrame:
    """Damper speed histogram (classic rig format)."""
    edges = np.linspace(-0.25, 0.25, bins + 1)
    data = {}
    for i, c in enumerate(CORNERS):
        hist, _ = np.histogram(result.damper_speeds[i], bins=edges, density=True)
        data[c] = hist
    centers = 0.5 * (edges[:-1] + edges[1:])
    df = pd.DataFrame(data)
    df.insert(0, "v_damper", centers)
    return df
