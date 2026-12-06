"""Complete vehicle — aggregates mass, tire, aero, powertrain and brakes.

Phase 1 (QSS point mass): only total mass, tire, aero, powertrain and brakes
are used by the physics. The geometry/suspension fields already exist in the
schema for Phases 2+ (dynamic load transfer), but they are optional.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

from .aero import AeroParams
from .battery import BatteryParams
from .damper import DamperParams
from .powertrain import PowertrainParams
from .suspension import SuspensionParams
from .tire import TireParams

G = 9.80665  # m/s²


@dataclass(frozen=True)
class BrakeParams:
    max_force: float  # maximum hydraulic braking force at the track surface [N]


@dataclass(frozen=True)
class Vehicle:
    name: str
    mass: float                  # total mass incl. driver [kg]
    tire: TireParams
    aero: AeroParams
    powertrain: PowertrainParams
    brakes: BrakeParams
    # --- Phase 2+ (optional in Phase 1) ---
    wheelbase: float | None = None       # wheelbase [m]
    track_front: float | None = None     # front track width [m]
    track_rear: float | None = None      # rear track width [m]
    cg_height: float | None = None       # CG height [m]
    weight_dist_front: float | None = None  # weight fraction on the front axle [-]
    izz: float | None = None             # yaw moment of inertia [kg·m²]
    ixx: float | None = None             # roll moment of inertia [kg·m²]
    unsprung_mass_front: float | None = None  # front-axle unsprung mass [kg]
    unsprung_mass_rear: float | None = None   # rear-axle unsprung mass [kg]
    aero_balance_front: float = 0.5      # downforce fraction on the front axle [-]
    brake_balance_front: float = 0.6     # braking-force fraction on the front axle [-]
    max_steer_deg: float = 25.0          # maximum steering angle at the wheel [deg]
    suspension: SuspensionParams | None = None
    battery: BatteryParams | None = None  # Phase 3 (optional)
    # --- Phase 6 (optional) ---
    iyy: float | None = None             # pitch moment of inertia [kg·m²]
    damper_front: DamperParams | None = None
    damper_rear: DamperParams | None = None

    # ------------------------------------------------------------------
    # Derived quantities (Phase 2)
    # ------------------------------------------------------------------
    @property
    def sprung_mass(self) -> float:
        return self.mass - (self.unsprung_mass_front or 0.0) - (self.unsprung_mass_rear or 0.0)

    @property
    def sprung_cg_height(self) -> float:
        """CG height of the SPRUNG mass alone [m].

        Derived from the parameters, not a free input: the total roll moment
        m·g·cg_height must equal the sum of the sprung and unsprung
        contributions,

            mass·cg_height = sprung_mass·h_sprung + m_unsprung·h_unsprung

        with the unsprung CG at wheel-centre height (= tire radius), matching
        the unsprung term in load_transfer.lateral_transfer_per_axle. Using the
        combined cg_height as the sprung-mass moment arm under-predicts lateral
        load transfer, because the sprung mass sits slightly higher than the
        combined CG whenever the unsprung mass is lower (the usual case).
        """
        h_u = self.tire.radius
        m_u = (self.unsprung_mass_front or 0.0) + (self.unsprung_mass_rear or 0.0)
        return (self.mass * self.cg_height - m_u * h_u) / self.sprung_mass

    @property
    def dist_cg_front_axle(self) -> float:
        """Distance from the CG to the front axle, a [m]."""
        return self.wheelbase * (1.0 - self.weight_dist_front)

    @property
    def dist_cg_rear_axle(self) -> float:
        """Distance from the CG to the rear axle, b [m]."""
        return self.wheelbase * self.weight_dist_front

    def has_phase2_params(self) -> bool:
        required = (
            self.wheelbase, self.track_front, self.track_rear, self.cg_height,
            self.weight_dist_front, self.izz, self.ixx,
            self.unsprung_mass_front, self.unsprung_mass_rear, self.suspension,
        )
        return all(p is not None for p in required)

    # ------------------------------------------------------------------
    # Loads and grip limits (point mass, equal load on all 4 tires)
    # ------------------------------------------------------------------
    def normal_load(self, v: float) -> float:
        """Total normal load [N]: weight + downforce."""
        return self.mass * G + self.aero.downforce(v)

    def max_lat_force(self, v: float) -> float:
        """Maximum lateral force of the tire set [N]."""
        fz = self.normal_load(v)
        return self.tire.mu_lat(fz / 4.0) * fz

    def max_long_force(self, v: float) -> float:
        """Maximum grip-limited longitudinal force [N] (no lateral usage).

        Uses ALL four tires — valid for braking (all wheels braked).
        """
        fz = self.normal_load(v)
        return self.tire.mu_long(fz / 4.0) * fz

    def driven_load_fraction(self, v: float) -> float:
        """Fraction of the total normal load carried by the DRIVEN axle(s).

        Falls back to 1.0 (all-wheel assumption) when the axle geometry is
        not defined in the config (minimal Phase-1 car).
        """
        drive = self.powertrain.drive_type
        if drive == "awd" or self.weight_dist_front is None:
            return 1.0
        w = self.mass * G
        df = self.aero.downforce(v)
        ab = self.aero.balance(v, self.aero_balance_front)
        front = (w * self.weight_dist_front + df * ab) / (w + df)
        return front if drive == "fwd" else 1.0 - front

    def max_traction_force(self, v: float) -> float:
        """Grip-limited TRACTION force [N] — only the driven axle(s) count.

        Note (point-mass simplification): uses the static + aero load share of
        the driven axle, without longitudinal weight transfer. The transient
        model handles the transfer dynamically per axle.
        """
        frac = self.driven_load_fraction(v)
        fz_driven = self.normal_load(v) * frac
        n_tires = 4 if frac >= 1.0 else 2
        return self.tire.mu_long(fz_driven / n_tires) * fz_driven

    def driven_brake_share(self) -> float:
        """Fraction of total braking force the driven axle(s) can regen."""
        drive = self.powertrain.drive_type
        if drive == "awd":
            return 1.0
        return self.brake_balance_front if drive == "fwd" else 1.0 - self.brake_balance_front

    def resistive_force(self, v: float) -> float:
        """Aero drag + rolling resistance [N]."""
        return self.aero.drag(v) + self.tire.rolling_resistance * self.mass * G

    # ------------------------------------------------------------------
    # Serialization
    # ------------------------------------------------------------------
    @classmethod
    def from_json(cls, path: str | Path) -> "Vehicle":
        with open(path, encoding="utf-8-sig") as f:  # -sig: tolerates Windows BOM
            data = json.load(f)

        def clean(block: dict) -> dict:
            return {k: v for k, v in block.items() if not k.startswith("_")}

        pt = data["powertrain"]
        batt = data.get("battery")
        return cls(
            name=data["name"],
            mass=data["mass"],
            tire=TireParams(**clean(data["tire"])),
            aero=_build_aero(data, Path(path).parent),
            powertrain=PowertrainParams(
                torque_curve_rpm=tuple(pt["torque_curve_rpm"]),
                torque_curve_nm=tuple(pt["torque_curve_nm"]),
                gear_ratio=pt["gear_ratio"],
                drivetrain_efficiency=pt["drivetrain_efficiency"],
                power_limit_w=pt["power_limit_w"],
                max_rpm=pt["max_rpm"],
                drive_type=pt.get("drive_type", "rwd"),
                regen_torque_curve_rpm=(
                    tuple(pt["regen_torque_curve_rpm"])
                    if "regen_torque_curve_rpm" in pt else None
                ),
                regen_torque_curve_nm=(
                    tuple(pt["regen_torque_curve_nm"])
                    if "regen_torque_curve_nm" in pt else None
                ),
            ),
            brakes=BrakeParams(**clean(data["brakes"])),
            wheelbase=data.get("wheelbase"),
            track_front=data.get("track_front"),
            track_rear=data.get("track_rear"),
            cg_height=data.get("cg_height"),
            weight_dist_front=data.get("weight_dist_front"),
            izz=data.get("izz"),
            ixx=data.get("ixx"),
            unsprung_mass_front=data.get("unsprung_mass_front"),
            unsprung_mass_rear=data.get("unsprung_mass_rear"),
            aero_balance_front=data.get("aero_balance_front", 0.5),
            brake_balance_front=data.get("brake_balance_front", 0.6),
            max_steer_deg=data.get("max_steer_deg", 25.0),
            suspension=(
                SuspensionParams(**clean(data["suspension"]))
                if "suspension" in data
                else None
            ),
            battery=(
                BatteryParams(**{
                    **clean(batt),
                    "ocv_soc": tuple(batt["ocv_soc"]),
                    "ocv_v": tuple(batt["ocv_v"]),
                })
                if batt
                else None
            ),
            iyy=data.get("iyy"),
            damper_front=(
                DamperParams(**clean(data["damper_front"]))
                if "damper_front" in data else None
            ),
            damper_rear=(
                DamperParams(**clean(data["damper_rear"]))
                if "damper_rear" in data else None
            ),
        )


def _build_aero(data: dict, base_dir: Path) -> AeroParams:
    """Constant cla/cda, or a CFD aeromap when the "aero" block has an "aeromap" entry.

    The aeromap needs each axle's vertical stiffness: 2 x (wheel rate in series with
    the tire vertical stiffness), taken from the "suspension" and "tire" blocks.
    """
    block = {k: val for k, val in data["aero"].items() if not k.startswith("_")}
    amap_cfg = block.pop("aeromap", None)
    aero = AeroParams(**block)
    if amap_cfg is None:
        return aero
    from .aeromap import AeroMapModel

    kt = data["tire"].get("vertical_stiffness", 100000.0)
    susp = data.get("suspension", {})

    def k_axle(spring: float, mr: float) -> float:
        kw = spring * mr * mr
        return 2.0 / (1.0 / kw + 1.0 / kt)

    kf = k_axle(susp["spring_rate_front"], susp["motion_ratio_front"])
    kr = k_axle(susp["spring_rate_rear"], susp["motion_ratio_rear"])
    amap = AeroMapModel.from_config(amap_cfg, base_dir, kf, kr, aero.rho)
    return AeroParams(cla=aero.cla, cda=aero.cda, rho=aero.rho, aeromap=amap)
