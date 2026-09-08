"""Electric powertrain — Phase 1: torque×rpm envelope + power limit.

Phase 1 models only the tractive-force envelope available at the wheel and
the overall efficiency (motor + inverter + transmission) to account for the
electrical energy consumed. The battery model with dynamic SOC and
regenerative braking come in Phase 3.
"""

from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class PowertrainParams:
    torque_curve_rpm: tuple      # rpm points of the peak-torque curve
    torque_curve_nm: tuple       # peak motor torque [Nm] (total, all motors)
    gear_ratio: float            # total transmission ratio (motor -> wheel)
    drivetrain_efficiency: float # overall motor+inverter+transmission efficiency [-]
    power_limit_w: float         # electrical power limit (e.g. 80 kW FS rules)
    max_rpm: float               # maximum motor speed
    # --- Phase 3: regenerative braking (optional) ----------------------
    regen_torque_curve_rpm: tuple | None = None  # rpm points of the regen torque curve
    regen_torque_curve_nm: tuple | None = None   # regen torque at the motor [Nm]
    # --- drivetrain architecture ---------------------------------------
    # "rwd": single motor (or twin) driving the REAR axle through a diff/gearbox
    # "fwd": front axle driven
    # "awd": hub motors on all four wheels (drive split between both axles)
    # torque_curve_nm is always the TOTAL of all motors combined.
    drive_type: str = "rwd"

    def __post_init__(self):
        if len(self.torque_curve_rpm) != len(self.torque_curve_nm):
            raise ValueError("torque_curve_rpm and torque_curve_nm must have the same length")
        if self.drive_type not in ("rwd", "fwd", "awd"):
            raise ValueError(f"drive_type must be 'rwd', 'fwd' or 'awd', got: {self.drive_type!r}")
        has_rpm = self.regen_torque_curve_rpm is not None
        has_nm = self.regen_torque_curve_nm is not None
        if has_rpm != has_nm:
            raise ValueError("regen curve requires BOTH rpm and torque")
        if has_rpm and len(self.regen_torque_curve_rpm) != len(self.regen_torque_curve_nm):
            raise ValueError("regen curve: rpm and torque have different lengths")

    @property
    def has_regen(self) -> bool:
        return self.regen_torque_curve_rpm is not None

    def motor_rpm(self, v: float, wheel_radius: float) -> float:
        """Motor speed [rpm] for vehicle speed v [m/s]."""
        return v / wheel_radius * self.gear_ratio * 60.0 / (2.0 * np.pi)

    def peak_torque(self, rpm: float) -> float:
        """Peak torque available at the motor shaft [Nm] at a given speed."""
        rpm = np.clip(rpm, 0.0, self.max_rpm)
        return float(np.interp(rpm, self.torque_curve_rpm, self.torque_curve_nm))

    def max_wheel_force(
        self, v: float, wheel_radius: float, p_elec_avail: float | None = None
    ) -> float:
        """Maximum tractive force at the wheel [N], limited by torque and power.

        The power limit is applied to the ELECTRICAL power:
        P_mech_max = P_elec_limit * efficiency. `p_elec_avail` allows the limit
        to be reduced dynamically (e.g. battery at low SOC — Phase 3).
        """
        rpm = self.motor_rpm(v, wheel_radius)
        if rpm >= self.max_rpm:
            return 0.0
        f_torque = self.peak_torque(rpm) * self.gear_ratio / wheel_radius
        f_torque *= self.drivetrain_efficiency
        if v < 0.1:
            return f_torque
        p_limit = self.power_limit_w if p_elec_avail is None else min(
            self.power_limit_w, p_elec_avail
        )
        f_power = p_limit * self.drivetrain_efficiency / v
        return min(f_torque, f_power)

    def max_regen_wheel_force(self, v: float, wheel_radius: float) -> float:
        """Maximum braking force at the wheel via regen [N] (0 if no regen)."""
        if not self.has_regen:
            return 0.0
        rpm = np.clip(self.motor_rpm(v, wheel_radius), 0.0, self.max_rpm)
        torque = float(
            np.interp(rpm, self.regen_torque_curve_rpm, self.regen_torque_curve_nm)
        )
        return torque * self.gear_ratio / wheel_radius

    def regen_electrical_power(self, wheel_force: float, v: float) -> float:
        """Electrical power returned to the battery [W] by a regen force at the wheel.

        During regen the efficiency acts in the wheel's favor: P_elec = P_mech · eff.
        """
        return wheel_force * v * self.drivetrain_efficiency

    def electrical_power(self, wheel_force: float, v: float) -> float:
        """Electrical power drawn from the battery [W] for a force at the wheel."""
        if wheel_force <= 0.0:
            return 0.0
        return wheel_force * v / self.drivetrain_efficiency

    def top_speed(self, wheel_radius: float) -> float:
        """Speed at which the motor reaches its maximum rpm [m/s]."""
        return self.max_rpm * 2.0 * np.pi / 60.0 * wheel_radius / self.gear_ratio
