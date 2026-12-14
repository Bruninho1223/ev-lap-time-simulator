# User Guide — EV Lap Sim (Formula Student Electric)

Practical guide for USING the simulator (for the internal architecture and
the physics of each phase, see `README.md`).

---

## 1. Installation

Requirements: **Python 3.11+** (tested on 3.12) on Windows, Linux or Mac.

```
pip install -r requirements.txt
```

Quick check that everything works (should end with `48 passed, 1 skipped` —
the one skip is the external-reference test, which has no active reference yet):

```
python -m pytest validation -q
```

---

## 2. Running a simulation (command line)

Always run from the **project root folder** (the one containing `ev_lap_sim/`).

```
# fast point-mass model (QSS) — ~1 s
python -m ev_lap_sim.run examples/car_configs/fse_example.json examples/track_configs/autocross_fsae.json

# transient 3-DOF model (ChassisSim-style) — ~10-15 s
python -m ev_lap_sim.run examples/car_configs/fse_example.json examples/track_configs/autocross_fsae.json --model transient

# GPS-imported track
python -m ev_lap_sim.run examples/car_configs/fse_example.json examples/track_configs/autocross_example.gpx --model transient
```

Options: `--out folder` (telemetry destination, default `output/`) and
`--no-export` (print the summary only).

**Which model should I use?**
- `qss`: quick concept comparisons (power, mass, aero), large sweeps,
  validation against OptimumLap. Ignores suspension.
- `transient`: effect of ARBs/springs/dampers/balance, corner-transition
  phases, realistic telemetry. This is the "setup engineering" mode.

---

## 3. Dashboard (graphical interface)

```
python -m ev_lap_sim.dashboard.app
```

Open http://127.0.0.1:8050. Workflow:

1. In the **LAP A** panel (cyan): choose car, track and model → **RUN**.
2. Optional: run **LAP B** (magenta) with another setup/track/model.
3. With both A and B run, the **delta time** chart compares them.

Main sections: speed, delta time, steering, **slip angle**, G-G, track map,
powertrain and battery.

The **SLIP ANGLE** section needs the *Transient 3-DOF* model (the QSS point
mass has no slip angle). It shows:

- front (solid) and rear (dotted) axle slip angle vs distance, with the tyre's
  peak-Fy slip angle (`tan(π/2C)/B` from the Pacejka B, C factors) as yellow
  dashed lines: past them the axle is on the falling side of the tyre curve;
- the balance `|α_f| − |α_r|` (positive = understeer, negative = oversteer);
- Fy/Fz of each axle vs its slip angle, i.e. which part of the tyre curve the
  lap actually uses (the spread below the curve is the friction-ellipse
  reduction under braking/traction).

Slip angles are per axle (bicycle model): left and right tyres of an axle
share the same angle; their loads and forces differ.

To let the team access it from your PC over the local network:

```
python -m ev_lap_sim.dashboard.app --host 0.0.0.0
```

and others open `http://YOUR_IP:8050` (find your IP with `ipconfig`).

---

## 4. Creating/editing a car

Copy `examples/car_configs/fse_example.json`, rename and edit. The new file
automatically shows up in the dashboard dropdown. **Everything in SI
units.** Fields starting with `_` are comments and are ignored.

| Block | Field | Unit | Meaning |
|---|---|---|---|
| root | `mass` | kg | total mass INCLUDING driver |
| root | `wheelbase`, `track_front/rear` | m | wheelbase and track widths |
| root | `cg_height`, `weight_dist_front` | m, – | CG height and front weight fraction |
| root | `izz`, `ixx`, `iyy` | kg·m² | yaw, roll, pitch inertias |
| root | `unsprung_mass_front/rear` | kg | unsprung mass PER AXLE |
| root | `aero_balance_front` | – | downforce fraction on the front axle |
| root | `brake_balance_front` | – | braking fraction at the front |
| `tire` | `mu_lat_nom`, `mu_long_nom` | – | peak friction at load `fz_ref` |
| `tire` | `load_sensitivity` | – | mu drop with load (see README) |
| `tire` | `fz_ref` | N | PER-TIRE load where mu was measured |
| `tire` | `radius` | m | effective rolling radius |
| `tire` | `pacejka_b/c/e` | – | Fy×slip curve shape (tune with TTC data) |
| `tire` | `vertical_stiffness` | N/m | vertical stiffness (7-post only) |
| `aero` | `cla`, `cda` | m² | Cl·A and Cd·A |
| `powertrain` | `drive_type` | – | `"rwd"` single motor on the rear axle (default), `"fwd"`, or `"awd"` (hub motor on every wheel) |
| `powertrain` | `torque_curve_rpm/nm` | rpm, Nm | TOTAL peak curve (sum of motors) |
| `powertrain` | `gear_ratio`, `drivetrain_efficiency` | –, – | total reduction and overall efficiency |
| `powertrain` | `power_limit_w` | W | electrical limit (80000 = FS rules) |
| `powertrain` | `regen_torque_curve_rpm/nm` | rpm, Nm | regen envelope (remove to disable regen) |
| `brakes` | `max_force` | N | maximum hydraulic braking force |
| `suspension` | `spring_rate_front/rear` | N/m | spring rates |
| `suspension` | `motion_ratio_front/rear` | – | spring travel / wheel travel |
| `suspension` | `arb_roll_stiffness_front/rear` | Nm/rad | ARB roll stiffness |
| `suspension` | `roll_center_height_front/rear` | m | roll centers |
| `suspension` | `zeta_roll`, `tau_pitch` | –, s | parametric damping (fallback) |
| `damper_front/rear` | `c_ls/hs_bump`, `c_ls/hs_rebound` | N·s/m | 4-region curve AT the damper |
| `damper_front/rear` | `bypass_bump/rebound` | m/s | LS→HS transition speed |
| `battery` | `n_series`, `n_parallel` | – | pack architecture (cells in series / parallel) |
| `battery` | `capacity_cell_ah`, `r_cell_ohm` | Ah, Ω | cell |
| `battery` | `ocv_soc`, `ocv_v` | –, V | cell OCV-SOC curve (pchip) |
| `battery` | `max_discharge/charge_current` | A | pack current limits |
| `battery` | `v_cell_min/max`, `soc_init` | V, – | voltage window and initial SOC |

Optional blocks: without `battery` the simulator runs without electrical
channels; without `suspension` etc. only `qss` mode works; without
`damper_*` the transient model uses `zeta_roll` and the 7-post is
unavailable.

## 5. Creating/editing a track

**Option A — segments** (JSON): copy one from `examples/track_configs/`.

```json
{"type": "straight",   "length": 50}
{"type": "corner",     "radius": 12, "angle_deg": 90, "direction": "left"}
{"type": "transition", "length": 10, "k_start": 0.0, "k_end": 0.08}
```

For a closed circuit: angles summing to ±360° AND the trace returning to
the start point (check the map in the dashboard).

**Option B — real trace**: save the layout as `.gpx` (GPS/Strava apps),
`.kml` (Google Earth: draw a path over the kart track and export) or `.csv`
with `lat,lon` or `x,y` columns. Use it directly in the CLI/dashboard.
Noisy GPS? Increase `smooth_window_m` by calling `import_track()` in Python.

## 6. Engineering tools

```
# setup sweep (1 or 2 parameters x lap time)
python -m ev_lap_sim.tools.sweep <car> <track> --param arb_front --values 0,8000,16000 --model transient

# virtual 7-post rig (transmissibility, contact patch load, histogram)
python -m ev_lap_sim.tools.seven_post <car> --n 25
```

Results in `output/` (CSV + interactive HTML — open in a browser).

## 7. Telemetry

Every simulation exports `output/*.csv` (opens in Excel/MATLAB) and
`*.parquet` (pandas). The full channel list is in `README.md`. In MATLAB:
`readtable('file.csv')`.

---

## 8. Understanding the G-G diagram (why isn't it a circle?)

The G-G of a real car — and this also holds in ChassisSim/MoTeC — **is not
a circle**, for four physical reasons the simulator reproduces:

1. **Positive acceleration is powertrain-limited, not tire-limited**: above
   ~30 km/h the 80 kW hold the car at ~+0.5-1.1 g, so the TOP of the
   diagram is "cut off" well below the grip limit.
2. **Braking and cornering grow with speed** (downforce): −2.5 g of braking
   at 120 km/h, but only ~−1.6 g at 40 km/h. Since every point of the lap
   is at a different speed, the "edge" becomes a CLOUD of overlapping
   envelopes, not a single line.
3. **Ellipse ≠ circle**: lateral mu (1.6) ≠ longitudinal mu (1.5), and load
   sensitivity flattens the combined envelope even more.
4. **Interior points are normal**: straights (ay≈0) and below-limit
   sections populate the interior. In QSS almost everything sticks to the
   edge (the model assumes the car is always at the limit); in the
   transient model more interior points appear — the real transition
   phases.

How to verify it is correct: the lower corners (braking + turning) should
approach an ellipse at the corresponding speed, and the
`test_elipse_de_atrito` test confirms no point violates the envelope. If a
G-G ever looks PERFECTLY circular in some software, it is because that car
has mu_x = mu_y, no aero and no power limit — not our case.

---

## 9. Validation against other software

1. Model the SAME car/track in OptimumLap (or another reference lap-time tool).
2. Note the lap time and fill in `validation/references.json`
   (set `"active": true` on the entry to activate it).
3. `python -m pytest validation/test_references.py -v`

Compare `qss` with OptimumLap (same philosophy). The `transient` model
should be 3-8% slower than QSS — that is the real load-transfer effect.

---

## 10. Sharing with the team

**Simple way (zip):** compress the project folder WITHOUT `output/`,
`__pycache__/` and `.pytest_cache/`. Whoever receives it: installs Python
3.11+, runs `pip install -r requirements.txt`, done.

**Recommended way (GitHub):** the project ships with a ready `.gitignore`.

```
git init
git add .
git commit -m "EV Lap Sim v0.1"
```

Create a (private) repository in the team's GitHub and follow the push
instructions. Benefits: setup history, issues, and every member updates
with `git pull`.

**As a Python package:** the project has a `pyproject.toml`, so it can be
installed in any environment with:

```
pip install path/to/LapTimeSimu
```

after which `python -m ev_lap_sim.run ...` works from any folder (the
example paths remain relative to the project folder).

**Dashboard for non-programmers:** run it on your PC with
`--host 0.0.0.0` and share the link `http://YOUR_IP:8050` — on the local
network, they only need a browser (works in the workshop LAN).
