"""Battery integration over the lap — Phase 3.

For the QSS solver the battery is integrated in post-processing over the
telemetry (battery dynamics are slow compared with the solver step).
In the transient solver the SOC is integrated inside the main loop and
feeds back into the available power limit.

Regenerative braking: the REAR share of the braking force can be supplied
by the motor up to the minimum of (a) the regen torque envelope and
(b) the battery CHARGE power/current limit. The remainder is friction
braking (dissipated energy).
"""

from __future__ import annotations

import numpy as np
import pandas as pd

from ..models.vehicle import Vehicle


def regen_electrical_power_available(
    vehicle: Vehicle, v: float, f_brake_rear: float, soc: float
) -> float:
    """Regen electrical power [W] effectively returned to the battery."""
    pt = vehicle.powertrain
    if not pt.has_regen or vehicle.battery is None:
        return 0.0
    f_regen = min(f_brake_rear, pt.max_regen_wheel_force(v, vehicle.tire.radius))
    p_elec = pt.regen_electrical_power(f_regen, v)
    return min(p_elec, vehicle.battery.max_regen_power(soc))


def battery_postprocess(telemetry: pd.DataFrame, vehicle: Vehicle) -> pd.DataFrame:
    """Adds battery channels (soc, voltage, current, regen) to the telemetry.

    Requires columns: t, v, f_brake, p_elec_kw. Modifies and returns the DataFrame.
    """
    batt = vehicle.battery
    if batt is None:
        return telemetry

    t = telemetry["t"].to_numpy()
    dt = np.diff(t, append=t[-1] + (t[-1] - t[-2] if len(t) > 1 else 0.0))
    v = telemetry["v"].to_numpy()
    f_brake = telemetry["f_brake"].to_numpy()
    p_trac = telemetry["p_elec_kw"].to_numpy() * 1000.0

    n = len(t)
    soc_a = np.empty(n)
    volt_a = np.empty(n)
    cur_a = np.empty(n)
    p_regen_a = np.empty(n)
    soc = batt.soc_init

    driven_share = vehicle.driven_brake_share()  # only the driven axle(s) regen
    for i in range(n):
        p_regen = regen_electrical_power_available(
            vehicle, v[i], f_brake[i] * driven_share, soc
        )
        p_net = p_trac[i] - p_regen
        cur = batt.current_for_power(p_net, soc)
        soc_a[i] = soc
        volt_a[i] = batt.terminal_voltage(cur, soc)
        cur_a[i] = cur
        p_regen_a[i] = p_regen / 1000.0
        soc = float(np.clip(soc + batt.soc_derivative(cur) * dt[i], 0.0, 1.0))

    telemetry["soc"] = soc_a
    telemetry["pack_voltage"] = volt_a
    telemetry["batt_current"] = cur_a
    telemetry["p_regen_kw"] = p_regen_a
    telemetry["p_batt_kw"] = volt_a * cur_a / 1000.0
    return telemetry
