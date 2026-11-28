# Flipper pressure-sensing study: handoff

> **Superseded:** the study is finished; see [PRESSURE_STUDY.md](PRESSURE_STUDY.md) for the
> results. These notes are kept as the record of the hand-off state.

**Question from the team.** Would pressure sensors built into the front flippers let the
sea-turtle robot swim or behave better? Answer it as far as simulation can, and be explicit
about what it can't answer.

## Where things stand
- **Branch:** `claude/optimistic-einstein-csacms` in `mujoco_mpc_cyphilab` (keep committing
  here; no PR unless asked).
- **Code:** `mjpc/tasks/turtle_compliant_swimming/`
  - `pressure_sensors.py`
  - `pressure_estimation.py`
  - `pressure_control.py`
- **Simulator:** the turtle_simulator repo (needed for the gait tables) is expected at
  `../../../../turtle_simulator`, i.e. `/home/user/turtle_simulator`.
- **The study builds on the design-study harness:**
  - `design_study.py`: `build`, `make_model`, `Envelope`, `MOTORS`, `DESIGNS`
  - `gait_study.py`: biological gait table
  - Saved gaits in `results/design_study/*.json`
- **Model, design study and Python versions:**
  - Base model: `turtle_compliant_mjpc.xml`. It has an 8-segment spanwise silicone blade
    (`shoulder{L,R}3_blade1..8`) plus a rigid tip insert. The fluid model is MuJoCo's
    ellipsoid model, with gravity off.
  - The design study's context is in `DESIGN_STUDY.md`.
  - MuJoCo 3.3.7 in Python; scikit-learn was pip-installed for this work.

### Phase 0 — done: virtual sensors and signal size
**Port.** `pressure_sensors.py check` passes. The numpy port of MuJoCo's per-geom fluid force
reproduces `qfrc_fluid` to 1e-15. Body `fr13_h105k` has mass but no ellipsoid geom, so MuJoCo
gives it the inertia-box model; the port includes that.

**Sites.** There are 54 sites: 2 sides × 9 segments × 3 chord positions, anterior / mid /
posterior.
- Segment-mean Δp is the segment's normal force divided by its planform area.
- The chordwise shape is assumed: thin-airfoil when attached, uniform when separated. The sim
  has no chordwise information, and angles of attack mostly sit at 40–85°, so A/M/P are nearly
  identical.

**Sensor types.** `ideal`, `diff`, `abs2` (two MS5837-class absolute sensors, one per face)
and `abs1` (one face only).
- Absolute types subtract hydrostatic head using the robot's own pose estimate: depth sensor,
  IMU with 0.5° bias, encoders, and a static spring-chain prior for the passive blade twist.
- That correction is time-aligned with the sensor's filter and sampling.

**Findings** (`results/pressure/signal_*.json`):
- **Signal size.** At the 0.12 m/s cruise gait, Δp runs 200 Pa peak-to-peak at the root to
  1200 Pa at the tip.
- **Sensitivity to speed through the water** is about 250–480 Pa per m/s, measured with an
  external drag/tow force.
- **A steady uniform current changes nothing a body-mounted sensor sees** (3e-12 Pa, Galilean
  invariance). The current is only measurable with a ground-speed reference, as v_ground −
  v_water, or during gust transients.
- **Sensor errors (rms):**
  - `diff`: 3–6 Pa;
  - `abs2`: 9–45 Pa, mostly from 50 Hz sampling of a fast signal;
  - `abs1`: 20–60 Pa, mostly from the attitude bias.
- **Blade-twist uncertainty barely matters** for the hydrostatic correction.

### Phase 1 — data done, ridge fit done
**Dataset.** `pressure_estimation.py data` generated train (400 episodes, 2800 strokes), test
(100) and out-of-distribution (60, with blade stiffness and shell drag outside the training
range). The `.npz` files are gitignored (95 MB); regenerating them takes about 15 min on 4
cores:

```bash
python pressure_estimation.py data --episodes 400 --split train --strokes 10
```

```bash
python pressure_estimation.py data --episodes 100 --split test --strokes 10
```

```bash
python pressure_estimation.py data --episodes 60 --split ood --strokes 10
```

**Ridge results** (`results/pressure/estimation.json`; test R², with the out-of-distribution
value in brackets). "proprio" means encoders, motor current, IMU and depth:

| Target | proprio | proprio + diff |
|---|---|---|
| speed through water | 0.97 (0.95), RMSE 5.5 mm/s | 0.99 (0.99), RMSE 3.1 mm/s |
| lateral water velocity | 0.80 | 0.90 |
| blade thrust and load | 1.00 already (motor current ≈ blade load) | — |
| blade stiffness, log k | 0.60 (0.76) | 0.69 (0.85) |
| shell drag | 0.80 (0.91) | 0.91 (0.95) |

`abs1` gives log k R² 0.91. That is probably real information rather than a bug: the
single-face hydrostatic residual depends on the true blade shape, so it acts as a deflection
sensor. **Verify this before claiming it.**

**Takeaway so far:** pressure sensing improves estimates modestly, because proprioception
already captures most of it. The biggest relative gains are lateral flow, drag and stiffness.

## What remains (plan: /root/.claude/plans/quizzical-kindling-llama.md, if present)
1. **Finish Phase 1.**
   - `python pressure_estimation.py fit` runs ridge plus the MLP; it has not been run with the
     MLP yet.
   - `python pressure_estimation.py placement` runs greedy site selection. Also report the
     single-site R² along the span.
   - Check the abs1 / log k effect.
2. **Phase 2, closed loop.** `pressure_control.py` is written but **never run**, so expect
   bugs. Smoke-test each command with `--episodes 1 --strokes 6` first.
   - `speed`: per-stroke cadence integral control to hold 0.12 m/s through the water, under
     out-of-distribution drag, side force and gusts.
   - `twist-table`, then `feather`: choose the twist scale from estimated blade stiffness
     using the table.
   - `heading`: run in yaw mode with one blade 2–4× stiffer. A PI loop on IMU heading, plus a
     feedforward from the estimated left/right thrust asymmetry. The calibrated sign and gain
     are in the class docstring.

   Four sensing conditions: open, proprio, pressure, oracle. Use at least 10 episodes per
   condition and report mean ± sd. Note that the thrust estimators were trained in locked mode
   with symmetric blades.
3. **Phase 3, robustness.**
   - Re-run the headline estimation numbers with `make_model(..., fluid_scale={...})` at ±50%
     on the kutta / blunt / slender coefficients.
   - Optionally add a stall-capped lift correction.
   - Flag any conclusion that flips.
4. **Write-up.**
   - Write `pressure_plots.py` with figures for signal traces and spanwise profiles, R² by
     feature set, placement curves, and closed-loop metrics. Reuse `design_plots.style()` and
     its colours.
   - Write `PRESSURE_STUDY.md` next to `DESIGN_STUDY.md`. It needs an answer first, what the
     sim can't tell, a recommended tank experiment (one flipper on a load cell, 2–4 sensors,
     flume or tow), and reproduce commands.
   - Link it from `README.md`.
   - Commit and push.

## Rules
- Don't modify the baseline model XMLs. Disturbances, current and sensors are all applied at
  runtime.
- Keep joint and actuator names stable.
- No CAD or Onshape tools, and don't touch `.env` or API keys.
- No PR unless the user asks.
- Don't put model identifiers in commits.
- Run long jobs with `setsid nohup ... &` and a log file (the container can restart). There
  are 4 cores and 15 GB of RAM.
