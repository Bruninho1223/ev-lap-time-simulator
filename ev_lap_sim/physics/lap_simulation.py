"""Quasi-steady-state (QSS) point-mass solver — Phase 1.

Classic 3-pass algorithm in the distance domain:

1. **Corner limit**: for each point, the highest speed at which the
   lateral demand m·v²·|k| does not exceed the available lateral grip
   (which depends on v via downforce and tire load sensitivity) —
   solved by fixed-point iteration.
2. **Acceleration pass** (forward): starting from the apices, integrates
   v²(s) with the available tractive force = min(grip via friction
   ellipse, powertrain envelope) − resistances.
3. **Braking pass** (backward): same with braking force =
   min(grip via ellipse, brake capacity) + resistances.

The final profile is the point-wise minimum. For closed tracks the passes
go around the lap twice to guarantee periodicity of the initial condition.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pandas as pd

from ..models.track import Track
from ..models.vehicle import G, Vehicle

_V_MIN = 0.5  # m/s — numerical floor to avoid division by zero


@dataclass
class LapResult:
    vehicle_name: str
    track_name: str
    lap_time: float          # [s]
    telemetry: pd.DataFrame  # channels per distance point
    energy_kwh: float        # electrical energy consumed over the lap

    def summary(self) -> str:
        df = self.telemetry
        txt = (
            f"Car:    {self.vehicle_name}\n"
            f"Track:  {self.track_name}  ({df['s'].iloc[-1]:.0f} m)\n"
            f"Lap time: {self.lap_time:.3f} s\n"
            f"Avg speed:  {df['v'].mean() * 3.6:.1f} km/h | "
            f"max: {df['v'].max() * 3.6:.1f} km/h | "
            f"min: {df['v'].min() * 3.6:.1f} km/h\n"
            f"Max lat accel:  {df['ay'].abs().max() / G:.2f} g | "
            f"long: +{df['ax'].max() / G:.2f} / {df['ax'].min() / G:.2f} g\n"
            f"Energy used (net of regen): {self.energy_kwh:.3f} kWh"
        )
        if "soc" in df.columns:
            e_regen = float((df["p_regen_kw"] * df["t"].diff().fillna(0.0)).sum() / 3600.0)
            txt += (
                f"\nBattery: SOC {df['soc'].iloc[0] * 100:.1f}% -> "
                f"{df['soc'].iloc[-1] * 100:.1f}% | "
                f"V: {df['pack_voltage'].min():.0f}-{df['pack_voltage'].max():.0f} V | "
                f"max I: {df['batt_current'].max():.0f} A | "
                f"regen: {e_regen:.3f} kWh"
            )
        return txt


# ----------------------------------------------------------------------
# 1) corner speed limit
# ----------------------------------------------------------------------
def _corner_speed_limit(vehicle: Vehicle, kappa: np.ndarray, v_cap: float) -> np.ndarray:
    """Maximum steady-state sustainable speed at each point."""
    k = np.abs(kappa)
    v = np.full_like(k, v_cap)
    mask = k > 1e-6
    if not mask.any():
        return v
    # fixed point: v² = Fy_max(v) / (m·k)
    v_it = np.sqrt(vehicle.max_lat_force(0.0) / (vehicle.mass * k[mask]))
    for _ in range(50):
        fy_max = np.array([vehicle.max_lat_force(vi) for vi in v_it])
        v_new = np.sqrt(fy_max / (vehicle.mass * k[mask]))
        v_new = np.minimum(v_new, v_cap)
        if np.max(np.abs(v_new - v_it)) < 1e-4:
            v_it = v_new
            break
        v_it = 0.5 * (v_it + v_new)  # relaxation to guarantee convergence
    v[mask] = v_it
    return np.maximum(v, _V_MIN)


# ----------------------------------------------------------------------
# 2) and 3) longitudinal passes
# ----------------------------------------------------------------------
def _ellipse_fraction(vehicle: Vehicle, v: float, kappa_abs: float) -> float:
    """Fraction of longitudinal grip available per the friction ellipse."""
    fy_req = vehicle.mass * v * v * kappa_abs
    fy_max = vehicle.max_lat_force(v)
    if fy_req >= fy_max:
        return 0.0
    return float(np.sqrt(1.0 - (fy_req / fy_max) ** 2))


def _forward_pass(vehicle: Vehicle, track: Track, v_lim: np.ndarray) -> np.ndarray:
    n = len(v_lim)
    ds = track.ds
    k = np.abs(track.curvature)
    v = v_lim.copy()

    if track.closed:
        start = int(np.argmin(v_lim))
        steps = 2 * n  # two laps to converge the periodic initial condition
    else:
        v[0] = _V_MIN  # standing start (e.g. acceleration event)
        start = 0
        steps = n - 1

    for j in range(steps):
        i = (start + j) % n
        i_next = (i + 1) % n
        vi = v[i]
        frac = _ellipse_fraction(vehicle, vi, k[i])
        # traction grip: only the driven axle(s) can put power down (drive_type)
        f_grip = vehicle.max_traction_force(vi) * frac
        f_pt = vehicle.powertrain.max_wheel_force(vi, vehicle.tire.radius)
        f_net = min(f_grip, f_pt) - vehicle.resistive_force(vi)
        v_next_sq = vi * vi + 2.0 * (f_net / vehicle.mass) * ds
        v_next = np.sqrt(max(v_next_sq, _V_MIN**2))
        if v_next < v[i_next]:
            v[i_next] = v_next
    return v


def _backward_pass(vehicle: Vehicle, track: Track, v_lim: np.ndarray) -> np.ndarray:
    n = len(v_lim)
    ds = track.ds
    k = np.abs(track.curvature)
    v = v_lim.copy()

    if track.closed:
        start = int(np.argmin(v_lim))
        steps = 2 * n
    else:
        start = n - 1
        steps = n - 1

    for j in range(steps):
        i = (start - j) % n
        i_prev = (i - 1) % n
        if not track.closed and i == 0:
            break
        vi = v[i]
        frac = _ellipse_fraction(vehicle, vi, k[i])
        f_grip = vehicle.max_long_force(vi) * frac
        f_brake = min(f_grip, vehicle.brakes.max_force)
        f_total = f_brake + vehicle.resistive_force(vi)
        v_prev_sq = vi * vi + 2.0 * (f_total / vehicle.mass) * ds
        v_prev = np.sqrt(max(v_prev_sq, _V_MIN**2))
        if v_prev < v[i_prev]:
            v[i_prev] = v_prev
    return v


# ----------------------------------------------------------------------
# main
# ----------------------------------------------------------------------
def simulate_lap(vehicle: Vehicle, track: Track) -> LapResult:
    k = track.curvature
    k_abs = np.abs(k)
    n = len(track.s)
    ds = track.ds

    v_top = vehicle.powertrain.top_speed(vehicle.tire.radius)
    v_lim = _corner_speed_limit(vehicle, k, v_top)
    v_fwd = _forward_pass(vehicle, track, v_lim)
    v = _backward_pass(vehicle, track, np.minimum(v_fwd, v_lim))
    v = np.minimum(v, v_fwd)

    # --- telemetry channels -------------------------------------------
    if track.closed:
        v_next = np.roll(v, -1)
    else:
        v_next = np.concatenate([v[1:], v[-1:]])
    ax = (v_next**2 - v**2) / (2.0 * ds)
    ay = v**2 * k  # signed (left positive)

    f_needed = vehicle.mass * ax  # net force
    f_res = np.array([vehicle.resistive_force(vi) for vi in v])
    f_wheel = f_needed + f_res  # force at the tire-ground contact (+ traction, − brake)

    f_trac = np.clip(f_wheel, 0.0, None)
    f_brake = np.clip(-f_wheel, 0.0, None)

    p_elec = np.array(
        [vehicle.powertrain.electrical_power(ft, vi) for ft, vi in zip(f_trac, v)]
    )
    dt = ds / np.maximum(v, _V_MIN)
    t = np.concatenate([[0.0], np.cumsum(dt[:-1])])
    energy_j = float(np.sum(p_elec * dt))

    rpm = np.array([vehicle.powertrain.motor_rpm(vi, vehicle.tire.radius) for vi in v])
    torque_motor = np.where(
        f_trac > 0,
        f_trac * vehicle.tire.radius
        / (vehicle.powertrain.gear_ratio * vehicle.powertrain.drivetrain_efficiency),
        0.0,
    )
    x, y = track.xy()

    telemetry = pd.DataFrame(
        {
            "s": track.s,
            "t": t,
            "x": x,
            "y": y,
            "v": v,
            "v_kmh": v * 3.6,
            "v_lim_corner": v_lim,
            "curvature": k,
            "ax": ax,
            "ay": ay,
            "ax_g": ax / G,
            "ay_g": ay / G,
            "f_traction": f_trac,
            "f_brake": f_brake,
            "f_drag": np.array([vehicle.aero.drag(vi) for vi in v]),
            "downforce": np.array([vehicle.aero.downforce(vi) for vi in v]),
            "motor_rpm": rpm,
            "motor_torque": torque_motor,
            "p_elec_kw": p_elec / 1000.0,
            "energy_kwh": np.cumsum(p_elec * dt) / 3.6e6,
            "throttle": np.where(f_trac > 1.0, 1.0, 0.0),
            "brake": np.where(f_brake > 1.0, 1.0, 0.0),
        }
    )

    if vehicle.wheelbase is not None:
        # kinematic (Ackermann) steering estimate: delta = L * kappa.
        # The point mass has no yaw DOF — this is a geometric reference only,
        # without the slip-angle (under/oversteer) contribution.
        telemetry["steer_deg"] = np.degrees(vehicle.wheelbase * k)

    if vehicle.battery is not None:
        from .battery_sim import battery_postprocess

        telemetry = battery_postprocess(telemetry, vehicle)
        # Report NET battery energy (gross traction − regenerated), consistent
        # with the transient solver and with an endurance energy budget. Without
        # a battery there is no regen, so gross == net and this is skipped.
        p_net = p_elec - telemetry["p_regen_kw"].to_numpy() * 1000.0
        energy_j = float(np.sum(p_net * dt))
        telemetry["energy_kwh"] = np.cumsum(p_net * dt) / 3.6e6

    lap_time = float(np.sum(dt))
    return LapResult(
        vehicle_name=vehicle.name,
        track_name=track.name,
        lap_time=lap_time,
        telemetry=telemetry,
        energy_kwh=energy_j / 3.6e6,
    )
