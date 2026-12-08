"""Ride height / rake optimisation on FS POINTS (CFD aeromap -> lap sim -> FS scoring).

For every static setup (hF0, hR0) the dynamic disciplines are simulated (manual EV):
  acceleration (75 m, standing start), skidpad (one 9.125 m circle; left = right by
  symmetry, so the run time is one lap), autocross (one lap) and endurance (N laps
  of the endurance track with the endurance power limit) + efficiency.
Points follow FS Rules 2026 D9.1.1 / D9.4:
  SCORE = (Pmax - Pmin) * ((Tmax - Tteam) / (Tmax - Tmin))^2 + Pmin,  Tteam capped at Tmax
  EFFICIENCY = Pmax * ((EFmax - EF) / (EFmax - EFmin))^2,  EF = T^2 * E,  EFmax = 2 EFmin

Calibration of Tmin: the simulator is not correlated in absolute terms and the autocross /
endurance layouts differ from the FSG 2026 ones, so the baseline car (35/35 mm) is placed
at a chosen position of the FSG 2026 field: Tmin_sim = T_sim_baseline / (T_ref / T_winner).
Default ratios = median classified team at FSG 2026 (manual EV results, formulastudent.de):
  acceleration 3.810 / 3.369 s  = 1.131   (rank 30 of 58)
  skidpad      5.302 / 4.678 s  = 1.133   (rank 25 of 50)
  autocross    87.099 / 72.925 s = 1.194  (rank 30 of 61)
  endurance    ~1673 / 1325.67 s = 1.262  (rank ~17 of 35 with a time)
  efficiency   EF 11.04e6 / 8.73e6 = 1.266 (rank 15)

Constraints: static ground clearance >= 30 mm (T2.2.1) and aero balance at 15 m/s (mean endurance speed)
no further forward than the baseline + bal_window (high-speed oversteer) and no further back than the static front weight fraction - 5 points.
"""
from __future__ import annotations

import argparse
import time
from pathlib import Path

import pandas as pd

from ..models.track import Track
from ..models.vehicle import Vehicle
from ..physics.lap_simulation import simulate_lap
from .ride_height_opt import MIN_STATIC_MM, _rng, _with_setup, static_min_height

# FS Rules 2026: table 3 (Pmax) and table 11 (Tmax/Tmin, Pmin/Pmax)
RULES = {
    "acceleration": dict(pmax=50.0, tmax=1.7, pmin=0.05),
    "skidpad": dict(pmax=50.0, tmax=1.35, pmin=0.05),
    "autocross": dict(pmax=100.0, tmax=1.4, pmin=0.1),
    "endurance": dict(pmax=250.0, tmax=1.5, pmin=0.1),
}
EFF_PMAX = 75.0
DEFAULT_RATIO = "1.131,1.133,1.194,1.262,1.266"


def score(t: float, tmin: float, ev: str) -> float:
    r = RULES[ev]
    pmax, pmin, tmax = r["pmax"], r["pmin"] * r["pmax"], r["tmax"] * tmin
    t = min(max(t, tmin), tmax)
    return (pmax - pmin) * ((tmax - t) / (tmax - tmin)) ** 2 + pmin


def eff_score(ef: float, efmin: float) -> float:
    efmax = 2.0 * efmin
    ef = min(max(ef, efmin), efmax)
    return EFF_PMAX * ((efmax - ef) / (efmax - efmin)) ** 2


def run_setup(full: Vehicle, endu: Vehicle, tr: dict, hF0, hR0, k, n_laps) -> dict:
    car = _with_setup(full, hF0, hR0, k)
    car_e = _with_setup(endu, hF0, hR0, k)
    am = car.aero.aeromap
    row = {"hF0": hF0, "hR0": hR0, "z_min_static": static_min_height(hF0, hR0)}
    for v in (15.0, 20.0, 25.0):
        hF, hR = am.ride_heights(v)
        row[f"hF@{v:.0f}"], row[f"hR@{v:.0f}"] = round(hF, 1), round(hR, 1)
        row[f"bal@{v:.0f}"] = round(100 * am.balance_front(v), 1)
        row[f"ClA@{v:.0f}"] = round(am.cla(v), 3)
        row[f"CdA@{v:.0f}"] = round(am.cda(v), 3)
    row["t_acceleration"] = simulate_lap(car, tr["acceleration"]).lap_time
    row["t_skidpad"] = simulate_lap(car, tr["skidpad"]).lap_time
    row["t_autocross"] = simulate_lap(car, tr["autocross"]).lap_time
    re = simulate_lap(car_e, tr["endurance"])
    row["t_endurance_lap"] = re.lap_time
    row["t_endurance"] = re.lap_time * n_laps
    row["E_endurance_kwh"] = re.energy_kwh * n_laps
    return row


def add_points(row: dict, tmin: dict, efmin: float) -> None:
    tot = 0.0
    for ev in RULES:
        row[f"P_{ev}"] = score(row[f"t_{ev}"], tmin[ev], ev)
        tot += row[f"P_{ev}"]
    row["EF"] = row["t_endurance"] ** 2 * row["E_endurance_kwh"]
    row["P_efficiency"] = eff_score(row["EF"], efmin)
    row["P_total"] = tot + row["P_efficiency"]


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("car_full", help="car JSON (full power): accel, skidpad, autocross")
    p.add_argument("car_endurance", help="car JSON with the endurance power limit")
    p.add_argument("--acceleration", default="examples/track_configs/acceleration.json")
    p.add_argument("--skidpad", default="examples/track_configs/skidpad.json")
    p.add_argument("--autocross", default="examples/track_configs/autocross_germany_2012.json")
    p.add_argument("--endurance", default="examples/track_configs/endurance_germany.json")
    p.add_argument("--endurance-km", type=float, default=22.0)
    p.add_argument("--front", default="30:50:2")
    p.add_argument("--rear", default="30:50:2")
    p.add_argument("--spring-scale", type=float, default=1.0)
    p.add_argument("--baseline", default="35,35", help="hF0,hR0 placed at the reference rank")
    p.add_argument("--ratio", default=DEFAULT_RATIO,
                   help="T_ref/T_winner for accel,skidpad,autocross,endurance and EF ratio")
    p.add_argument("--bal-window", type=float, default=4.0,
                   help="max forward shift [%%] of the aero balance @20 m/s vs the baseline; lower bound = static front weight - 5")
    p.add_argument("--bal-speed", type=float, default=15.0, help="speed [m/s] of the balance check (15, 20 or 25)")
    p.add_argument("--out", default="output/event_scoring")
    a = p.parse_args()

    full, endu = Vehicle.from_json(a.car_full), Vehicle.from_json(a.car_endurance)
    tr = {k: Track.from_json(getattr(a, k)) for k in ("acceleration", "skidpad", "autocross", "endurance")}
    lap_m = float(tr["endurance"].s[-1] - tr["endurance"].s[0])
    n_laps = max(1, round(a.endurance_km * 1000.0 / lap_m))

    hb = [float(x) for x in a.baseline.split(",")]
    base = run_setup(full, endu, tr, hb[0], hb[1], a.spring_scale, n_laps)
    rr = [float(x) for x in a.ratio.split(",")]
    tmin = {ev: base[f"t_{ev}"] / r for ev, r in zip(RULES, rr[:4])}
    efmin = base["t_endurance"] ** 2 * base["E_endurance_kwh"] / rr[4]
    print(f"endurance: {n_laps} laps of {lap_m:.0f} m | Tmin(sim): "
          + ", ".join(f"{k} {v:.3f}s" for k, v in tmin.items()) + f" | EFmin {efmin:.4g}")

    rows = []
    for hF0 in _rng(a.front):
        for hR0 in _rng(a.rear):
            t0 = time.perf_counter()
            row = run_setup(full, endu, tr, hF0, hR0, a.spring_scale, n_laps)
            row["legal_clearance"] = bool(row["z_min_static"] >= MIN_STATIC_MM - 1e-9)
            bk = f"bal@{a.bal_speed:.0f}"
            row["legal_balance"] = bool(100.0 * full.weight_dist_front - 5.0 <= row[bk] <= base[bk] + a.bal_window)
            row["legal"] = row["legal_clearance"] and row["legal_balance"]
            add_points(row, tmin, efmin)
            rows.append(row)
            print(f"{hF0:4.1f}/{hR0:4.1f} legal={row['legal']!s:5} acc {row['t_acceleration']:.3f} "
                  f"skid {row['t_skidpad']:.3f} ax {row['t_autocross']:.3f} "
                  f"endu {row['t_endurance_lap']:.3f} E {row['E_endurance_kwh']:.2f} kWh "
                  f"-> {row['P_total']:.2f} pts ({time.perf_counter() - t0:.1f}s)", flush=True)
    df = pd.DataFrame(rows)
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    f = out / f"event_scoring_k{a.spring_scale:g}.csv"
    df.to_csv(f, index=False)
    lg = df[df["legal"]]
    b = lg.loc[lg["P_total"].idxmax()]
    bs = df[(df.hF0 == hb[0]) & (df.hR0 == hb[1])]
    print(f"\nBest legal setup: hF0={b.hF0} hR0={b.hR0} -> {b.P_total:.2f} pts"
          + (f" (baseline {bs.P_total.iloc[0]:.2f})" if len(bs) else ""))
    for ev in list(RULES) + ["efficiency"]:
        c = f"P_{ev}"
        bb = lg.loc[lg[c].idxmax()]
        print(f"  best for {ev:12s}: {bb.hF0}/{bb.hR0} ({bb[c]:.2f} pts)")
    print(f"Saved: {f}")


if __name__ == "__main__":
    main()
