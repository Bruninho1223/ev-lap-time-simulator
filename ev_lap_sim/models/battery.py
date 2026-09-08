"""Battery model — Phase 3.

First-order equivalent-circuit model (OCV + internal resistance):

    V_terminal = OCV(SOC) − I·R_pack        (I > 0 = discharge)
    P_electrical = V_terminal · I

The CELL OCV-SOC curve is interpolated with PCHIP (scipy.interpolate.
PchipInterpolator — same algorithm as MATLAB's `pchip`, monotonic and without
overshoot), consistent with the flow already validated in the `fsgmatlab_v2`
project.

Conventions:
    SOC as a fraction [0..1]; PACK current in A (discharge positive).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.interpolate import PchipInterpolator


@dataclass(frozen=True)
class BatteryParams:
    n_series: int                  # cells in series in the pack
    n_parallel: int                # cells in parallel
    capacity_cell_ah: float        # nominal cell capacity [Ah]
    r_cell_ohm: float              # DC internal resistance per cell [ohm]
    ocv_soc: tuple                 # SOC points [0..1] of the OCV curve
    ocv_v: tuple                   # corresponding cell voltage [V]
    v_cell_min: float = 2.5        # minimum cell voltage under load [V]
    v_cell_max: float = 4.2        # maximum cell voltage (charge limit) [V]
    max_discharge_current: float = 400.0  # max pack discharge current [A]
    max_charge_current: float = 40.0      # max pack CHARGE (regen) current [A]
    soc_init: float = 1.0          # SOC at the start of the lap [-]
    _ocv_interp: PchipInterpolator = field(init=False, repr=False, compare=False)

    def __post_init__(self):
        if len(self.ocv_soc) != len(self.ocv_v):
            raise ValueError("ocv_soc and ocv_v must have the same length")
        interp = PchipInterpolator(np.asarray(self.ocv_soc), np.asarray(self.ocv_v))
        object.__setattr__(self, "_ocv_interp", interp)

    # ------------------------------------------------------------------
    # Pack quantities
    # ------------------------------------------------------------------
    @property
    def capacity_pack_ah(self) -> float:
        return self.capacity_cell_ah * self.n_parallel

    @property
    def r_pack(self) -> float:
        return self.r_cell_ohm * self.n_series / self.n_parallel

    @property
    def energy_nominal_kwh(self) -> float:
        """Approximate nominal pack energy [kWh] (integral of the OCV)."""
        soc = np.linspace(0.0, 1.0, 200)
        v_mean = float(np.trapezoid(self._ocv_interp(soc), soc))
        return v_mean * self.n_series * self.capacity_pack_ah / 1000.0

    def ocv_pack(self, soc: float) -> float:
        """Pack open-circuit voltage [V]."""
        soc = float(np.clip(soc, 0.0, 1.0))
        return float(self._ocv_interp(soc)) * self.n_series

    # ------------------------------------------------------------------
    # Current / power
    # ------------------------------------------------------------------
    def current_for_power(self, p_elec: float, soc: float) -> float:
        """Pack current [A] for a given electrical power [W].

        p_elec > 0 = discharge (traction); p_elec < 0 = charge (regen).
        Solves P = (OCV − I·R)·I and applies the current limits.
        """
        ocv = self.ocv_pack(soc)
        r = self.r_pack
        if abs(p_elec) < 1e-9:
            return 0.0
        if p_elec > 0.0:
            disc = ocv * ocv - 4.0 * r * p_elec
            if disc <= 0.0:  # power above capability — saturates
                i = ocv / (2.0 * r)
            else:
                i = (ocv - np.sqrt(disc)) / (2.0 * r)
            return float(min(i, self.max_discharge_current))
        # charging: I negative, V_t = OCV − I·R > OCV
        disc = ocv * ocv + 4.0 * r * abs(p_elec)
        i = (ocv - np.sqrt(disc)) / (2.0 * r)  # negative
        i_vmax = (ocv - self.v_cell_max * self.n_series) / r  # voltage window
        return float(max(i, i_vmax, -self.max_charge_current))

    def terminal_voltage(self, current: float, soc: float) -> float:
        return self.ocv_pack(soc) - current * self.r_pack

    def max_discharge_power(self, soc: float) -> float:
        """Maximum electrical discharge power [W] respecting I_max and V_min."""
        ocv = self.ocv_pack(soc)
        r = self.r_pack
        v_min = self.v_cell_min * self.n_series
        i_vmin = max((ocv - v_min) / r, 0.0)
        i = min(self.max_discharge_current, i_vmin)
        return float((ocv - i * r) * i)

    def max_regen_power(self, soc: float) -> float:
        """Maximum electrical CHARGE power [W] respecting I_charge and V_max."""
        if soc >= 1.0:
            return 0.0
        ocv = self.ocv_pack(soc)
        r = self.r_pack
        v_max = self.v_cell_max * self.n_series
        i_vmax = max((v_max - ocv) / r, 0.0)
        i = min(self.max_charge_current, i_vmax)
        return float((ocv + i * r) * i)

    def soc_derivative(self, current: float) -> float:
        """dSOC/dt [1/s] for a pack current [A] (discharge positive)."""
        return -current / (3600.0 * self.capacity_pack_ah)
