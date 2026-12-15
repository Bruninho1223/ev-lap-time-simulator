"""Transient 4-DOF solver (bicycle + roll, ChassisSim-inspired) — Phase 2.

Bicycle model with 3 chassis degrees of freedom (longitudinal, lateral,
yaw) + 1 roll DOF, integrated in the TIME domain in curvilinear Frenet
coordinates (s, n, epsi) relative to the track centerline.

States (9):
    s        distance along the centerline [m]
    n        lateral deviation from the centerline [m]
    epsi     heading error relative to the track tangent [rad]
    vx, vy   velocities in the chassis frame [m/s]
    r        yaw rate [rad/s]
    phi      roll angle [rad]
    phi_dot  roll rate [rad/s]
    dfz_long longitudinal load transfer (1st-order lag) [N]

Driver:
    - Steering: curvature feedforward with lookahead + feedback on
      lateral deviation and heading error.
    - Pedals: tracks the target speed profile from the Phase 1 QSS solver
      (with a configurable margin, since the point-mass QSS overestimates
      grip by ignoring load transfer).

Integration: fixed-step RK4. Chosen over solve_ivp because the driver
inputs are discontinuous (brake/throttle switching) and the fixed step
gives deterministic cost and robustness without sophisticated error control.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pandas as pd

from ..models.track import Track
from ..models.vehicle import G, Vehicle
from .battery_sim import regen_electrical_power_available
from .lap_simulation import LapResult, _backward_pass, _forward_pass
from .load_transfer import (
    axle_lateral_capacity,
    axle_longitudinal_capacity,
    corner_loads,
    roll_damping_split,
)

_VX_MIN = 3.0  # m/s — below this the slip angles degenerate


def _roll_moment_arm(vehicle: Vehicle) -> float:
    """Moment arm of the sprung-mass lateral force about the roll axis [m].

    Uses the SPRUNG-mass CG height (derived, see Vehicle.sprung_cg_height), not
    the combined cg_height. With sprung_cg_height the elastic + geometric +
    unsprung decomposition closes the lateral load-transfer moment balance
    exactly; using the combined cg_height left a systematic ~2.6% under-predict
    (found by audit, see validation/test_transient.py::test_lateral_transfer_*).
    """
    susp = vehicle.suspension
    return vehicle.sprung_cg_height - susp.roll_axis_height_at_cg(
        vehicle.weight_dist_front
    )


def _steady_state_roll(vehicle: Vehicle, ay: float) -> float:
    """Steady-state roll angle [rad] for a given ay."""
    susp = vehicle.suspension
    k_phi = susp.roll_stiffness_front(vehicle.track_front) + susp.roll_stiffness_rear(
        vehicle.track_rear
    )
    return vehicle.sprung_mass * ay * _roll_moment_arm(vehicle) / k_phi


def _corner_speed_limit_axle_aware(
    vehicle: Vehicle, kappa: np.ndarray, v_cap: float
) -> np.ndarray:
    """Corner limit with steady-state lateral load transfer.

    Unlike the point mass (Phase 1), the limit is set by the FIRST axle to
    saturate: in steady state, the front axle needs m·ay·(b/L) and the rear
    m·ay·(a/L). With load transfer + load sensitivity, the axle with less
    capacity relative to its demand sets the balance (under/oversteer).
    """
    k = np.abs(kappa)
    v = np.full_like(k, v_cap)
    m = vehicle.mass
    frac_f = vehicle.dist_cg_rear_axle / vehicle.wheelbase  # front demand
    frac_r = 1.0 - frac_f
    for i in range(len(k)):
        if k[i] < 1e-6:
            continue
        vi = min(np.sqrt(vehicle.max_lat_force(10.0) / (m * k[i])), v_cap)
        for _ in range(40):
            ay = vi * vi * k[i]
            phi = _steady_state_roll(vehicle, ay)
            loads = corner_loads(vehicle, vi, ay, phi, 0.0, 0.0)
            cap_f = axle_lateral_capacity(vehicle, loads.fz_fl, loads.fz_fr)
            cap_r = axle_lateral_capacity(vehicle, loads.fz_rl, loads.fz_rr)
            cap = min(cap_f / frac_f, cap_r / frac_r)
            v_new = min(np.sqrt(cap / (m * k[i])), v_cap)
            if abs(v_new - vi) < 1e-4:
                vi = v_new
                break
            vi = 0.5 * (vi + v_new)
        v[i] = max(vi, _VX_MIN)
    return v


@dataclass(frozen=True)
class DriverParams:
    lookahead_time: float = 0.20     # steering lookahead [s]
    k_n: float = 0.12                # lateral deviation gain [rad/m]
    k_epsi: float = 1.2              # heading error gain [rad/rad]
    k_yaw: float = 0.25              # yaw damping [rad/(rad/s)]
    max_steer_rate: float = 4.0      # maximum steering rate at the wheel [rad/s]
    speed_lookahead_time: float = 0.30  # speed control lookahead [s]
    k_speed: float = 1.5             # proportional speed gain [1/s]
    speed_margin: float = 0.96       # safety margin over the target [-]


@dataclass
class _Forces:
    """Forces and quantities computed at one instant (for telemetry)."""
    fx_f: float = 0.0
    fx_r: float = 0.0
    fy_f: float = 0.0
    fy_r: float = 0.0
    delta: float = 0.0
    loads: object = None
    alpha_f: float = 0.0
    alpha_r: float = 0.0
    p_elec: float = 0.0
    ay_est: float = 0.0


def _vehicle_forces(
    vehicle: Vehicle,
    y: np.ndarray,
    delta: float,
    fx_drive_req: float,
    fx_brake_req: float,
    p_elec_avail: float | None = None,
) -> _Forces:
    """Axle forces given the states and driver commands."""
    _, _, _, vx, vy, r, phi, phi_dot, dfz_long = y
    vx = max(vx, _VX_MIN)
    out = _Forces(delta=delta)

    # ay estimate for the geometric/unsprung load-transfer terms.
    # Deliberately the centripetal term only (vx·r), NOT the full chassis
    # ay = vy_dot + vx·r: vy_dot depends on the tire forces, which depend on
    # the corner loads, which depend on ay — an algebraic loop. vx·r breaks it
    # without an implicit solve per RK4 stage. In steady state the two agree;
    # in fast transitions the geometric/unsprung parts lag slightly, while the
    # dominant elastic part still tracks the accurate ay through the roll state
    # phi (whose derivative in _derivatives DOES use the full chassis ay).
    ay_est = vx * r
    out.ay_est = ay_est
    loads = corner_loads(vehicle, vx, ay_est, phi, phi_dot, dfz_long)
    out.loads = loads

    # --- slip angles ---------------------------------------------------
    a = vehicle.dist_cg_front_axle
    b = vehicle.dist_cg_rear_axle
    alpha_f = np.arctan2(vy + a * r, vx) - delta
    alpha_r = np.arctan2(vy - b * r, vx)
    out.alpha_f, out.alpha_r = alpha_f, alpha_r

    # --- pure lateral force per axle (2 tires with distinct loads) ----
    tire = vehicle.tire
    fy_f_pure = tire.fy_pure(alpha_f, loads.fz_fl) + tire.fy_pure(alpha_f, loads.fz_fr)
    fy_r_pure = tire.fy_pure(alpha_r, loads.fz_rl) + tire.fy_pure(alpha_r, loads.fz_rr)

    # --- longitudinal: traction on the driven axle, braking on both ---
    cap_x_f = axle_longitudinal_capacity(vehicle, loads.fz_fl, loads.fz_fr)
    cap_x_r = axle_longitudinal_capacity(vehicle, loads.fz_rl, loads.fz_rr)

    if fx_drive_req > 0.0:  # traction on the driven axle(s) (drive_type)
        fx_pt = vehicle.powertrain.max_wheel_force(vx, tire.radius, p_elec_avail)
        drive = vehicle.powertrain.drive_type
        if drive == "rwd":
            fx_r_cmd = min(fx_drive_req, fx_pt, cap_x_r)
            fx_f_cmd = 0.0
        elif drive == "fwd":
            fx_f_cmd = min(fx_drive_req, fx_pt, cap_x_f)
            fx_r_cmd = 0.0
        else:  # awd: split proportionally to each axle's available grip
            cap_total = max(cap_x_f + cap_x_r, 1e-6)
            fx_total = min(fx_drive_req, fx_pt, cap_total)
            fx_f_cmd = fx_total * cap_x_f / cap_total
            fx_r_cmd = fx_total * cap_x_r / cap_total
        out.p_elec = vehicle.powertrain.electrical_power(fx_f_cmd + fx_r_cmd, vx)
    else:  # braking with F/R balance
        fx_total = min(fx_brake_req, vehicle.brakes.max_force)
        bb = vehicle.brake_balance_front
        fx_f_cmd = -min(fx_total * bb, cap_x_f)
        fx_r_cmd = -min(fx_total * (1.0 - bb), cap_x_r)

    # --- friction-ellipse coupling (reduces Fy when Fx is applied) -----
    def ellipse_scale(fx: float, cap: float) -> float:
        if cap <= 0.0:
            return 0.0
        ratio = min(abs(fx) / cap, 1.0)
        return float(np.sqrt(1.0 - ratio * ratio))

    out.fy_f = fy_f_pure * ellipse_scale(fx_f_cmd, cap_x_f)
    out.fy_r = fy_r_pure * ellipse_scale(fx_r_cmd, cap_x_r)
    out.fx_f = fx_f_cmd
    out.fx_r = fx_r_cmd
    return out


def _derivatives(
    vehicle: Vehicle,
    y: np.ndarray,
    kappa_s: float,
    forces: _Forces,
) -> np.ndarray:
    s, n, epsi, vx, vy, r, phi, phi_dot, dfz_long = y
    vx = max(vx, _VX_MIN)
    m = vehicle.mass
    susp = vehicle.suspension

    delta = forces.delta
    cos_d, sin_d = np.cos(delta), np.sin(delta)

    # front-axle forces in the chassis frame
    fx_f_body = forces.fx_f * cos_d - forces.fy_f * sin_d
    fy_f_body = forces.fy_f * cos_d + forces.fx_f * sin_d

    f_res = vehicle.resistive_force(vx)
    sum_fx = fx_f_body + forces.fx_r - f_res
    sum_fy = fy_f_body + forces.fy_r

    vx_dot = sum_fx / m + r * vy
    vy_dot = sum_fy / m - r * vx
    a = vehicle.dist_cg_front_axle
    b = vehicle.dist_cg_rear_axle
    r_dot = (a * fy_f_body - b * forces.fy_r) / vehicle.izz

    # --- roll (1 DOF): moment from the chassis lateral acceleration ---
    # Full chassis ay here (vy_dot is already known at this point), unlike the
    # geometric/unsprung load-transfer terms in _vehicle_forces which use vx·r
    # to avoid an algebraic loop.
    ay_chassis = vy_dot + r * vx
    k_f = susp.roll_stiffness_front(vehicle.track_front)
    k_r = susp.roll_stiffness_rear(vehicle.track_rear)
    k_phi = k_f + k_r
    c_phi = sum(roll_damping_split(vehicle, k_f, k_r))
    h_arm = _roll_moment_arm(vehicle)
    m_s = vehicle.sprung_mass
    phi_dd = (m_s * ay_chassis * h_arm - k_phi * phi - c_phi * phi_dot) / vehicle.ixx

    # --- longitudinal transfer with 1st-order lag ----------------------
    fx_total_tires = fx_f_body + forces.fx_r
    dfz_long_target = fx_total_tires * vehicle.cg_height / vehicle.wheelbase
    dfz_long_dot = (dfz_long_target - dfz_long) / susp.tau_pitch

    # --- Frenet kinematics ---------------------------------------------
    denom = max(1.0 - n * kappa_s, 0.2)
    s_dot = (vx * np.cos(epsi) - vy * np.sin(epsi)) / denom
    n_dot = vx * np.sin(epsi) + vy * np.cos(epsi)
    epsi_dot = r - kappa_s * s_dot

    return np.array(
        [s_dot, n_dot, epsi_dot, vx_dot, vy_dot, r_dot, phi_dot, phi_dd, dfz_long_dot]
    )


def simulate_lap_transient(
    vehicle: Vehicle,
    track: Track,
    driver: DriverParams | None = None,
    dt: float = 0.001,
    max_time: float = 300.0,
) -> LapResult:
    """Simulates a flying lap with the transient 4-DOF model."""
    if not vehicle.has_phase2_params():
        raise ValueError(
            "Car config is missing the transient-model parameters "
            "(wheelbase, track widths, cg_height, izz, ixx, unsprung masses, suspension)."
        )
    driver = driver or DriverParams()

    # target speed profile: QSS with a load-transfer-AWARE corner limit
    # (otherwise the driver enters too fast and spins)
    s_grid = track.s
    kappa_grid = track.curvature
    length = track.length
    v_top = vehicle.powertrain.top_speed(vehicle.tire.radius)
    v_lim = _corner_speed_limit_axle_aware(vehicle, kappa_grid, v_top)
    v_fwd = _forward_pass(vehicle, track, v_lim)
    v_qss = np.minimum(_backward_pass(vehicle, track, np.minimum(v_fwd, v_lim)), v_fwd)
    v_target_grid = v_qss * driver.speed_margin

    def interp_wrap(s_query: float, grid_vals: np.ndarray) -> float:
        s_mod = s_query % length if track.closed else min(s_query, s_grid[-1])
        return float(np.interp(s_mod, s_grid, grid_vals))

    # --- initial condition: steady state at the s=0 curvature ---------
    v0 = interp_wrap(0.0, v_target_grid)
    k0 = interp_wrap(0.0, kappa_grid)
    ay0 = v0 * v0 * k0
    phi0 = _steady_state_roll(vehicle, ay0)
    y = np.array([0.0, 0.0, 0.0, v0, 0.0, v0 * k0, phi0, 0.0, 0.0])

    max_steer = np.deg2rad(vehicle.max_steer_deg)
    n_steps = int(max_time / dt)
    rec: list[list[float]] = []
    energy_j = 0.0
    t = 0.0
    lap_time = None
    delta_prev = vehicle.wheelbase * k0
    alpha_r_last = 0.0
    alpha_pk = vehicle.tire.alpha_peak

    # --- battery (Phase 3) ----------------------------------------------
    batt = vehicle.battery
    soc = batt.soc_init if batt is not None else None
    p_regen_now = 0.0
    batt_current_now = 0.0
    pack_voltage_now = batt.ocv_pack(soc) if batt is not None else 0.0

    for step in range(n_steps):
        s, n, epsi, vx, vy, r_yaw, phi, phi_dot, dfz_long = y
        vx = max(vx, _VX_MIN)
        kappa_here = interp_wrap(s, kappa_grid)

        # ----- driver: steering --------------------------------------
        la = max(vx * driver.lookahead_time, 2.0)
        kappa_la = interp_wrap(s + la, kappa_grid)
        # feedforward: Ackermann + slip term (under/oversteer)
        ay_ff = vx * vx * kappa_la
        loads_ff = corner_loads(
            vehicle, vx, ay_ff, _steady_state_roll(vehicle, ay_ff), 0.0, dfz_long
        )
        c_f = vehicle.tire.cornering_stiffness(
            loads_ff.fz_fl
        ) + vehicle.tire.cornering_stiffness(loads_ff.fz_fr)
        c_r = vehicle.tire.cornering_stiffness(
            loads_ff.fz_rl
        ) + vehicle.tire.cornering_stiffness(loads_ff.fz_rr)
        m = vehicle.mass
        fy_f_req = m * ay_ff * vehicle.dist_cg_rear_axle / vehicle.wheelbase
        fy_r_req = m * ay_ff * vehicle.dist_cg_front_axle / vehicle.wheelbase
        delta_slip = fy_f_req / max(c_f, 1.0) - fy_r_req / max(c_r, 1.0)
        delta_cmd = (
            vehicle.wheelbase * kappa_la
            + delta_slip
            - driver.k_n * n
            - driver.k_epsi * epsi
            - driver.k_yaw * (r_yaw - kappa_here * vx)  # damps yaw
        )
        delta_cmd = float(np.clip(delta_cmd, -max_steer, max_steer))
        # rate-limited steering (driver does not apply a step steer input)
        d_max = driver.max_steer_rate * dt
        delta = float(np.clip(delta_cmd, delta_prev - d_max, delta_prev + d_max))
        delta_prev = delta

        # ----- driver: pedals ----------------------------------------
        la_v = max(vx * driver.speed_lookahead_time, 2.0)
        v_t_ahead = interp_wrap(s + la_v, v_target_grid)
        v_t_here = interp_wrap(s, v_target_grid)
        a_req = (v_t_ahead**2 - vx**2) / (2.0 * la_v) + driver.k_speed * (v_t_here - vx)
        f_req = vehicle.mass * a_req + vehicle.resistive_force(vx)
        if f_req >= 0.0:
            # driver "traction control": backs off if the rear slides
            excess = abs(alpha_r_last) - alpha_pk
            tc = float(np.clip(1.0 - 2.0 * excess / alpha_pk, 0.0, 1.0)) if excess > 0 else 1.0
            fx_drive_req, fx_brake_req = f_req * tc, 0.0
        else:
            fx_drive_req, fx_brake_req = 0.0, -f_req

        # ----- dynamics: RK4 with commands frozen over the step ------
        p_avail = batt.max_discharge_power(soc) if batt is not None else None

        def f(yv: np.ndarray) -> tuple[np.ndarray, _Forces]:
            forces = _vehicle_forces(
                vehicle, yv, delta, fx_drive_req, fx_brake_req, p_avail
            )
            return _derivatives(vehicle, yv, interp_wrap(yv[0], kappa_grid), forces), forces

        k1, forces1 = f(y)
        k2, _ = f(y + 0.5 * dt * k1)
        k3, _ = f(y + 0.5 * dt * k2)
        k4, _ = f(y + dt * k3)
        y = y + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        t += dt
        alpha_r_last = forces1.alpha_r

        # ----- battery: regen + SOC ----------------------------------
        if batt is not None:
            # only braking force on the DRIVEN axle(s) can be regenerated
            drive = vehicle.powertrain.drive_type
            if drive == "rwd":
                f_brake_driven = max(-forces1.fx_r, 0.0)
            elif drive == "fwd":
                f_brake_driven = max(-forces1.fx_f, 0.0)
            else:  # awd
                f_brake_driven = max(-(forces1.fx_f + forces1.fx_r), 0.0)
            p_regen_now = regen_electrical_power_available(
                vehicle, vx, f_brake_driven, soc
            )
            p_net = forces1.p_elec - p_regen_now
            batt_current_now = batt.current_for_power(p_net, soc)
            pack_voltage_now = batt.terminal_voltage(batt_current_now, soc)
            soc = float(np.clip(soc + batt.soc_derivative(batt_current_now) * dt, 0.0, 1.0))
            energy_j += p_net * dt
        else:
            energy_j += forces1.p_elec * dt

        # ----- logging -----------------------------------------------
        if step % 10 == 0:  # decimate to ~100 Hz
            loads = forces1.loads
            ax_val = k1[3] - r_yaw * vy  # felt longitudinal acceleration
            ay_val = k1[4] + r_yaw * vx
            rec.append([
                t, y[0], n, epsi, vx, vy, r_yaw, np.rad2deg(delta),
                np.rad2deg(phi), ax_val, ay_val,
                loads.fz_fl, loads.fz_fr, loads.fz_rl, loads.fz_rr,
                # traction = total driven-tire force (fx_f for FWD, fx_r for RWD,
                # both for AWD); was fx_r only, which logged 0 for FWD/AWD.
                max(forces1.fx_f + forces1.fx_r, 0.0),
                max(-(forces1.fx_f + forces1.fx_r), 0.0),
                forces1.p_elec / 1000.0, energy_j / 3.6e6,
                np.rad2deg(forces1.alpha_f), np.rad2deg(forces1.alpha_r),
                kappa_here,
                soc if batt is not None else np.nan,
                pack_voltage_now if batt is not None else np.nan,
                batt_current_now if batt is not None else np.nan,
                p_regen_now / 1000.0 if batt is not None else np.nan,
                forces1.fy_f, forces1.fy_r,
            ])

        if y[0] >= length:
            # interpolate the exact line-crossing instant
            s_prev = s
            frac = (length - s_prev) / max(y[0] - s_prev, 1e-9)
            lap_time = t - dt + frac * dt
            break

    if lap_time is None:
        raise RuntimeError(
            f"Lap not completed within {max_time:.0f} s — check driver gains/stability."
        )

    cols = [
        "t", "s", "n", "epsi", "v", "vy", "yaw_rate", "steer_deg", "roll_deg",
        "ax", "ay", "fz_fl", "fz_fr", "fz_rl", "fz_rr",
        "f_traction", "f_brake", "p_elec_kw", "energy_kwh",
        "alpha_f_deg", "alpha_r_deg", "curvature",
        "soc", "pack_voltage", "batt_current", "p_regen_kw",
        "fy_f", "fy_r",
    ]
    df = pd.DataFrame(rec, columns=cols)
    if batt is None:
        df = df.drop(columns=["soc", "pack_voltage", "batt_current", "p_regen_kw"])
    else:
        df["p_batt_kw"] = df["pack_voltage"] * df["batt_current"] / 1000.0
    df["v_kmh"] = df["v"] * 3.6
    df["ax_g"] = df["ax"] / G
    df["ay_g"] = df["ay"] / G
    pt = vehicle.powertrain
    df["motor_rpm"] = df["v"] / vehicle.tire.radius * pt.gear_ratio * 60.0 / (2.0 * np.pi)
    df["motor_torque"] = np.where(
        df["f_traction"] > 0,
        df["f_traction"] * vehicle.tire.radius / (pt.gear_ratio * pt.drivetrain_efficiency),
        0.0,
    )
    df["fz_total"] = df[["fz_fl", "fz_fr", "fz_rl", "fz_rr"]].sum(axis=1)
    # slip-angle diagnostics (dashboard "SLIP ANGLE" section)
    df["alpha_peak_deg"] = np.rad2deg(vehicle.tire.alpha_peak)
    df["slip_balance_deg"] = df["alpha_f_deg"].abs() - df["alpha_r_deg"].abs()
    df["mu_y_f"] = -df["fy_f"] / (df["fz_fl"] + df["fz_fr"]).clip(lower=1.0)
    df["mu_y_r"] = -df["fy_r"] / (df["fz_rl"] + df["fz_rr"]).clip(lower=1.0)
    # x-y position on track (centerline + lateral deviation n)
    xc, yc = track.xy()
    heading = np.concatenate(([0.0], np.cumsum(track.curvature[:-1] * np.diff(track.s))))
    s_mod = np.mod(df["s"].to_numpy(), length)
    psi_c = np.interp(s_mod, track.s, heading)
    df["x"] = np.interp(s_mod, track.s, xc) - df["n"] * np.sin(psi_c)
    df["y"] = np.interp(s_mod, track.s, yc) + df["n"] * np.cos(psi_c)

    return LapResult(
        vehicle_name=vehicle.name,
        track_name=track.name,
        lap_time=lap_time,
        telemetry=df,
        energy_kwh=energy_j / 3.6e6,
    )
