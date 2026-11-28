# TurtleCompliantSwimming: flipper pressure sensing (Nov 2026)

Would pressure sensors built into the compliant front flippers make the sea-turtle robot swim
or behave better than it already can with its existing sensors: motor encoders, motor current,
IMU and depth sensor? This study answers that as far as a MuJoCo simulation can. It builds on
the design-study harness ([DESIGN_STUDY.md](DESIGN_STUDY.md)), using the baseline robot
(XW540-T260, 3S, serial shoulder) at its efficient 0.12 m/s cruise gait. No model XML was
changed: sensors, disturbances and currents are all applied at runtime.

## Answer

**In this simulation, only modestly, and for one job: knowing speed through the water. Most of
what flipper pressure says, the robot already knows from motor current.** The simulator omits
the flow physics where pressure sensing should matter most (stall, vortices, wakes; see
*What the simulation can't tell you*). So treat this as a lower bound and settle it with a
one-flipper tank test before building anything into the blades.

* **Speed through the water: a real but small gain.** Per-stroke estimation error drops from
  5.5 to 3.1 mm/s (R² 0.97 → 0.99) with differential sensors. Holding 0.12 m/s through the
  water against unknown drag, push and gusts, closed-loop error is 23.6 mm/s rms open loop,
  **6.9 with the existing sensors, 4.8 with pressure added**, and 3.6 with perfect knowledge
  (20 paired episodes: −2.1 ± 0.6 mm/s, better on 16 of 20). Pressure closes about 60 % of
  the remaining gap to perfect knowledge. That gap is only 3 % of the target speed.
* **One sensor pair is enough, and it belongs at the blade root.** In greedy placement, a single
  mirrored pair at segment 1 gives almost all of the speed gain (R² 0.924 → 0.978; three more
  pairs reach 0.984) and the largest gain for shell drag. The root has the smallest signal
  (200 Pa peak-to-peak vs 1200 Pa at the tip), but there it is dominated by the free stream
  rather than by the blade's own motion. Chordwise position makes no difference in this model,
  which by construction has no chordwise physics.
* **Blade thrust and load: nothing to gain.** Motor current already gives R² ≥ 0.996.
* **Heading hold: no reliable gain over the IMU.** With one blade 2–4× stiffer than the other,
  a PI loop on IMU heading holds 0.66° rms (open loop: 9.2°). Adding a feedforward from
  pressure-estimated left/right thrust gives 0.72° (no better: 9 of 20 episodes). A
  feedforward from current-based thrust estimates makes things *worse* (1.17°). Perfect thrust
  knowledge reaches 0.50°. In the five fluid variants, pressure vs IMU-only ranges from 0.23°
  better to 0.32° worse, so the sign depends on the fluid model.
* **Adapting the gait to blade stiffness: nothing to adapt.** With the twist motor driving the
  blade, the best twist scale is 1.0 at every blade stiffness from 0.35× to 2.8×. Speed varies
  by < 2 % across that range, and the passive tip twist (~100° peak-to-peak) is set by the
  spring-chain geometry, not by the water load. Closed loop, every sensing condition gives the
  same energy per metre (50.0–50.2 J/m).
* **A single absolute sensor "measures stiffness", but it is really a deflection sensor.** The
  one-face MS5837 sensor estimates blade stiffness well (R² 0.91–0.93 vs 0.47–0.69 for the
  differential). The information comes from the hydrostatic term ρg·z of the blade's true,
  deflected position. Give the robot's hydrostatic correction the true blade shape and it drops
  to the differential's level (0.42). A directly measured blade twist gives the same 0.91. It
  survives a 2° IMU bias. It also costs accuracy on lateral flow (R² 0.38 vs 0.63). This is
  physically real, but a twist or strain sensor is the cleaner way to get it, and stiffness
  wasn't worth knowing anyway (previous point).
* **Fluid-model uncertainty (±50 % on lift and drag coefficients).** Calibrated in the fluid
  it runs in, pressure still improves speed estimation in 3 of 4 variants (R² +0.07 to
  +0.13). In the high-lift / low-drag variant, current alone already gives 0.99, and pressure
  makes lateral-flow and drag estimates slightly *worse*. **Flipped conclusion:** trained in
  the nominal fluid and run in a scaled one, both estimators fail (speed bias 45–170 mm/s on a
  ~120 mm/s signal), and closed-loop speed control does *worse than open loop* in 3 of 4
  variants. Pressure is the better hedge: it is never meaningfully worse than proprio, and in the high-lift
  fluid it holds 17 mm/s where proprio gives 162. But it is not a substitute for calibration.
  Whatever estimator the robot uses must be calibrated in real water.
* **The current itself is invisible.** A steady uniform current changes nothing a
  body-mounted sensor measures (3e-12 Pa; Galilean invariance). It can only be inferred as
  ground speed minus water speed, which needs a ground reference (DVL, visual odometry, GPS at
  the surface).
* **What the robot has now is a strong baseline.** Learned per-stroke estimators from encoders,
  current, IMU and depth already reach R² 0.97 for speed through water, 0.80 for lateral flow
  and 0.80 for shell drag. A tuned MLP did not beat linear ridge regression on any target
  (2,800 training strokes); all results use ridge.

**Recommendation.** Don't build sensors into both blades yet. Run the one-flipper tank test
below. Build it in only if real pressure improves the per-stroke speed estimate well beyond the
predicted ~2.5 mm/s, or shows stall or vortex events that motor current misses. If it does,
start with one differential port per flipper at the root, anterior.

## Setup

* **Virtual sensors** (`pressure_sensors.py`). There are 54 sites: 2 flippers × 9 spanwise
  segments (8 silicone strips plus the tip insert) × anterior / mid / posterior chord. Segment
  Δp is the strip's normal fluid force divided by its planform area, taken from a numpy port of
  MuJoCo's ellipsoid fluid model that reproduces `qfrc_fluid` to 1e-15. The chordwise shape is
  assumed: thin-airfoil when attached, uniform when separated. Four sensor types:
  * `ideal`;
  * `diff`, a wet/wet differential transducer: 3 Pa noise, 200 Hz;
  * `abs2`, two absolute MS5837-class sensors, one per face: 2.5 Pa, 50 Hz;
  * `abs1`, one absolute sensor on one face only.

  The absolute types subtract hydrostatic head using the robot's own pose estimate: depth
  sensor, IMU with 0.5° bias, encoders, and a static spring-chain prior for the passive blade
  twist. Error rms: `diff` 3–6 Pa, `abs2` 9–45 Pa, `abs1` 20–60 Pa, against a signal of
  200–1200 Pa peak-to-peak and a sensitivity of about 250–480 Pa per m/s of water speed.
* **Phase 1, estimation** (`pressure_estimation.py`). The data are randomized episodes of the
  attitude-locked robot. Randomized: gait knobs, blade stiffness (0.6–1.6×), shell drag
  (0.75–1.4×), an unknown push, and a current with gusts. Train: 400 episodes / 2,800 strokes;
  test: 100; out-of-distribution (OOD): 60, with stiffness 0.35–0.6 / 1.6–2.5× and drag
  0.55–0.75 / 1.4–1.9×. Each stroke becomes 32 phase bins of every signal, with realistic
  noise on the proprioceptive sensors too.
* **Phase 2, closed loop** (`pressure_control.py`). The Phase 1 ridge estimators drive
  per-stroke controllers. Every sensing condition sees the same randomized disturbance for a
  given seed (paired design), with 20 episodes × 16 strokes per condition.
  * **Speed:** integral control of cadence; drag and stiffness come from the OOD ranges.
  * **Feather:** twist scale from estimated stiffness, using the twist table.
  * **Heading:** yaw-free shell, one blade 2–4× stiffer or softer, plus gusts. PI on IMU
    heading, with or without a thrust-asymmetry feedforward. The `proprio` condition uses the
    same feedforward from its own thrust estimates; otherwise the comparison would favour
    pressure.
* **Phase 3, robustness.** MuJoCo's fluid coefficients scaled: all ×0.5 and ×1.5; less lift /
  more drag (Kutta ×0.5, blunt and slender drag ×1.5); and the reverse. Each variant has
  200 train and 60 test episodes, and 20 closed-loop episodes per condition.

## Results

### Signal

![signal](results/pressure/signal.png)

The tip sees 6× the root's pressure swing, but most of it is the blade's own motion. The
sensitivity to speed through the water (green) is nearly flat along the span. Sensor error
grows toward the tip because the signal there is faster (50 Hz sampling of the absolute types)
and moves further vertically (hydrostatic correction).

### Estimation

![estimation](results/pressure/estimation.png)

Test R², with the OOD value in brackets, ridge:

| target | proprio | + diff | + abs2 | + abs1 | diff only (+ gait cmd) |
|---|---|---|---|---|---|
| speed through water | 0.97 (0.95), 5.5 mm/s | **0.99 (0.99), 3.1 mm/s** | 0.99 (0.99) | 0.98 (0.98) | 0.99 (0.98) |
| lateral water velocity | 0.80 (0.81) | **0.90 (0.91)** | 0.85 (0.86) | 0.64 (0.65) | 0.92 (0.92) |
| end-of-stroke speed (gusts) | 0.93 (0.94) | 0.95 (0.97) | 0.95 (0.97) | 0.95 (0.97) | 0.95 (0.97) |
| blade thrust / load | 1.00 | 1.00 | 1.00 | 1.00 | 0.99 |
| blade stiffness (log) | 0.60 (0.76) | 0.69 (0.85) | 0.72 (0.86) | **0.91 (0.87)** | 0.67 (0.78) |
| shell drag (log) | 0.80 (0.91) | **0.91 (0.95)** | 0.89 (0.95) | 0.86 (0.94) | 0.80 (0.90) |

* **Pressure alone (plus the gait commands) is about as good as pressure plus proprioception
  for flow quantities.** It is worse for thrust (0.99 vs 1.00) and drag (0.80 vs 0.91).
* **The MLP** (PCA + 2-layer MLP; five settings of width, PCA size and L2 tried) was worse than
  ridge for every target and feature set. At best it reached R² 0.96 for speed and ≤ 0.07 for
  lateral flow and stiffness. With 2,800 strokes and a nearly linear relationship, there is
  nothing for it to find.

### Placement

![placement](results/pressure/placement.png)

Greedy forward selection, differential type. A choice adds the same site on both flippers.
Ridge uses a fixed α = 100, so its absolute R² sits a little below the cross-validated fit.

| target | proprio | +1 pair | +2 | +3 | +4 | sites in order |
|---|---|---|---|---|---|---|
| speed through water | 0.924 | 0.978 | 0.981 | 0.983 | 0.984 | 1A, 1M, 6A, 1P |
| blade thrust (L) | 0.996 | 0.996 | 0.997 | 0.997 | 0.997 | 7A, 7M, 1A, 1P |
| blade stiffness (log) | 0.461 | 0.504 | 0.523 | 0.542 | 0.562 | 5M, 6P, 9A, 1A |
| shell drag (log) | 0.595 | 0.762 | 0.788 | 0.800 | 0.810 | 1A, 7A, 1M, 6A |

A single pair's value falls monotonically from root to tip for speed and drag. Stiffness is
best read mid-span (segments 5–6); root sensors carry no stiffness information.

### The single absolute sensor and blade stiffness

![abs1](results/pressure/abs1check.png)

`pressure_estimation.py abs1check` uses 260 new episodes (200 train / 60 test). Each was
simulated three times with identical conditions and noise, changing only the hydrostatic
correction. The smaller training set lowers the proprio baseline here, so compare within the
table.

| features | blade stiffness R² | lateral flow R² |
|---|---|---|
| proprio | −0.08 | 0.63 |
| + diff | 0.47 | 0.79 |
| + abs1 | **0.93** | 0.38 |
| + abs1, hydrostatic correction knows the true blade shape | 0.42 | 0.25 |
| + abs1, IMU attitude bias 2° instead of 0.5° | 0.92 | 0.48 |
| + measured blade twist (0.5° noise, no pressure) | 0.91 | 0.64 |

The effect is real in the sense that it is physics, not a bug. A face's absolute pressure
includes ρg times its true depth, and the robot can only subtract ρg times its *estimated*
depth. The residual (≈ 10 Pa per mm) tracks how far the loaded blade has twisted away from the
unloaded prior. When the correction is given the true shape, the advantage disappears. A
direct twist measurement gives the same information. Caveat: the real blade also bends
spanwise, which the sim lacks, so a real single absolute sensor would mix both.

### Closed loop

![control](results/pressure/control.png)

| task (20 paired episodes) | open | IMU only | proprio | pressure | oracle | pressure − proprio (paired) |
|---|---|---|---|---|---|---|
| speed hold, error rms (mm/s) | 23.6 ± 5.3 | – | 6.9 ± 4.2 | **4.8 ± 2.9** | 3.6 ± 3.1 | −2.1 ± 0.6 (16/20 better) |
| feather, energy per metre (J/m) | 50.04 | – | 50.16 | 50.16 | 50.16 | 0.00 ± 0.00 |
| heading hold, yaw rms (°) | 9.2 ± 2.3 | **0.66 ± 0.19** | 1.17 ± 0.37 | 0.72 ± 0.20 | 0.50 ± 0.17 | −0.45 ± 0.06; vs IMU only +0.06 ± 0.06 |

(The ± after a mean is the episode sd; after a paired difference it is the standard error.)

* **Speed hold.** Cadence is the only actuator. Electrical power rises with tighter speed
  holding: 5.6 W open loop, 6.4–6.9 W closed loop, because the controller speeds up against
  extra drag.
* **Feather.** The stiffness estimate improves with pressure (mean |log k error| 0.18 → 0.13),
  but the twist policy is flat, so the estimate has no use.
* **Heading.** The thrust estimators were trained with symmetric blades and the shell locked,
  so with one stiff blade and a free yaw they extrapolate. Current-based thrust estimates are
  thrown off more than pressure-based ones. Heading feedback alone is the robust choice.

### Robustness: fluid coefficients ±50 %

![robustness](results/pressure/robustness.png)

MuJoCo's fluid coefficients are untuned for this robot, so the headline numbers were re-run
with them scaled. `all0.5` / `all1.5` scale lift (Kutta) and drag (blunt, slender) together.
`lift0.5` is less lift with more drag (stall-like); `lift1.5` is the reverse. Each variant has
its own 200-episode training set; the nominal reference below is subsampled to 200 episodes to
match.

**Estimation, trained and tested in the same fluid** (ridge test R², proprio → + differential):

| fluid | speed through water | lateral flow | blade stiffness | shell drag |
|---|---|---|---|---|
| nominal (200 ep) | 0.91 → 0.97 | 0.65 → 0.77 | 0.34 → 0.46 | 0.51 → 0.60 |
| all0.5 | 0.88 → 0.97 | 0.64 → 0.83 | 0.25 → 0.69 | 0.16 → 0.49 |
| all1.5 | 0.90 → 0.97 | 0.63 → 0.70 | 0.05 → 0.11 | 0.58 → 0.78 |
| lift0.5 | 0.68 → 0.81 | 0.69 → 0.79 | 0.23 → 0.39 | 0.94 → 0.96 |
| lift1.5 | 0.99 → 0.99 | **0.30 → 0.19** | −0.25 → 0.13 | **0.66 → 0.62** |

**Speed hold** (error rms, mm/s, 20 paired episodes per condition). "Calibrated" means the
estimators were retrained in that fluid; "uncalibrated" means they were trained on the nominal
fluid:

| fluid | estimators | open | proprio | pressure | oracle | pressure − proprio (paired) |
|---|---|---|---|---|---|---|
| nominal | – | 23.6 | 6.9 | 4.8 | 3.6 | −2.1 ± 0.6 (16/20) |
| all0.5 | calibrated | 23.8 | 8.8 | 5.1 | 3.3 | −3.7 ± 0.8 (17/20) |
| all1.5 | calibrated | 23.3 | 8.4 | 4.9 | 4.5 | −3.6 ± 0.3 (20/20) |
| lift0.5 | calibrated | 78.1 | 72.2 | 71.8 | 72.1 | −0.4 ± 0.1 (target out of reach) |
| lift1.5 | calibrated | 103.7 | 6.5 | 5.7 | 2.5 | −0.9 ± 0.9 (10/20) |
| all0.5 | uncalibrated | 23.8 | **46.3** | **46.5** | 3.3 | +0.2 ± 0.3 |
| all1.5 | uncalibrated | 23.3 | **49.9** | **43.3** | 4.5 | −6.6 ± 2.4 |
| lift0.5 | uncalibrated | 78.1 | 86.8 | 68.8 | 72.1 | −18.1 ± 0.9 |
| lift1.5 | uncalibrated | 103.7 | **161.5** | 17.4 | 2.5 | −144 ± 2 |

**Heading hold** (yaw rms, °; nominal-trained estimators):

| fluid | open | IMU only | proprio | pressure | oracle | pressure − IMU only (paired) |
|---|---|---|---|---|---|---|
| nominal | 9.17 | 0.66 | 1.17 | 0.72 | 0.50 | +0.06 ± 0.06 (9/20 better) |
| all0.5 | 10.93 | 0.97 | 4.27 | 0.80 | 0.82 | −0.16 ± 0.08 (12/20) |
| all1.5 | 7.66 | 0.63 | 0.78 | 0.59 | 0.46 | −0.04 ± 0.05 (10/20) |
| lift0.5 | 3.10 | 1.38 | 0.86 | 1.15 | 1.08 | −0.23 ± 0.05 (18/20) |
| lift1.5 | 12.65 | 0.66 | 1.25 | 0.99 | 0.63 | +0.32 ± 0.08 (4/20) |

**Conclusions that flip or weaken:**

1. **Closed-loop speed control with sim-trained estimators.** It helps in the nominal fluid but is
   *worse than open loop* in 3 of 4 scaled fluids, with or without pressure. Calibrated in the
   fluid it runs in, the pressure advantage is back and slightly larger (−3.6 to −3.7 mm/s in
   `all0.5` / `all1.5`).
2. **Pressure vs IMU-only for heading.** The sign changes with the fluid model: it ranges from
   0.23° better to 0.32° worse. Read as "no reliable gain".
3. **Lateral flow and drag in the high-lift fluid.** Pressure makes these estimates slightly
   worse (0.30 → 0.19 and 0.66 → 0.62). Its speed gain there is nil because current alone
   already reaches R² 0.99.
4. **Unchanged:** speed through water is the one quantity where calibrated pressure sensing
   consistently helps; thrust and load gain nothing; stiffness / feathering is not worth doing.

## What the simulation can't tell you

The answer above holds only within this list. Most of the things that make a pressure sensor
valuable on a real fin are things this simulator doesn't model.

* **The fluid model is quasi-steady, one force per strip.** MuJoCo's ellipsoid model gives each
  blade strip a drag, a Kutta-lift and an added-mass force computed from that strip's own
  velocity. It has no wake, no shed vorticity, no leading-edge vortex, no dynamic stall, no
  delay in lift building up (Wagner effect), and no interaction between strips or between the
  two flippers. Flow separation, stall and vortex capture are what an onboard pressure sensor
  would see first and what proprioception would miss. They are absent here, so **the sim most
  likely underestimates what pressure sensing adds.**
* **Lift isn't capped at stall.** The Kutta term keeps growing up to 90° angle of attack. At the
  cruise gait most strips sit at 40–85°, where a real blade is stalled.
* **The chordwise distribution is assumed.** Thin-airfoil when the flow is attached, uniform when
  it has separated (`pressure_sensors.py`). Spanwise conclusions come from the sim; chordwise
  ones (anterior / mid / posterior) don't.
* **There is no common-mode dynamic pressure.** The two faces are modelled as ±Δp/2. A real
  absolute sensor also sees stagnation and suction pressure (½ρv²), which this model leaves out.
* **Water only ever moves as a uniform current.** Currents and gusts are spatially uniform, so
  there are no gradients, wakes, waves, walls or free surface. A steady uniform current is
  invisible to any body-mounted sensor (Galilean invariance), in reality as well.
* **Hydrostatics are added synthetically** (gravity is off; the robot is neutrally buoyant).
  The absolute-sensor results depend on that term being right. It is basic physics, but the
  blade's real deflection has more degrees of freedom than the sim's 8 twist springs: there is
  no spanwise bending.
* **The sensors are idealised.** Noise, quantisation, bandwidth and sampling rate are modelled.
  Drift, temperature, biofouling, membrane inertia, port clogging, wiring through a flexing
  silicone blade, and the stiffening a sensor adds to that blade are not.
* **Estimators and attitude.** The estimators are linear (ridge) per stroke. The shell is
  attitude-locked except in the heading task, where only yaw is free.
* **Fluid coefficients.** MuJoCo's defaults are untuned against this robot. The ±50 % check
  below covers part of that uncertainty, not all of it.

## Recommended tank experiment

Its aim is to measure the two numbers this study depends on, not to build the full system:
(1) how much a few blade pressure sensors improve per-stroke estimates of speed through water
and of blade load *beyond motor current*, and (2) what the unmodelled flow events (stall,
vortex shedding) look like in the pressure signal.

1. **Rig.** One front flipper (the real compliant blade) on its own shoulder motors. Mount it
   on a 6-axis load cell (ATI Mini40 / Nano43 class) in a flume or on a tow carriage. Log the
   motor current and encoders as the robot does.
2. **Sensors: 2–4 ports.** Fit one wet/wet differential transducer at **segment 1 (root),
   anterior**, the greedy-first choice for speed. Fit a second at **segment 7, anterior**, the
   best place for blade load. Optionally add one single-face absolute sensor (MS5837-02BA) at
   the tip, mid-chord, and a second differential port at the same segment but posterior to
   see the chordwise shape. Route the tubing or wiring along the leading edge, then compare the
   blade's twist with and without sensors.
3. **Conditions.** Flow / tow speeds 0, 0.06, 0.12, 0.18 m/s. Cadence 0.6–1.6× and twist scale
   0.6–1.4× around the cruise gait. Two blade stiffnesses (two silicone durometers). About 20
   strokes per cell.
4. **Measurements and decision.**
   * Per stroke, regress tow speed and load-cell thrust on (a) motor current + encoders and
     (b) the same plus the pressure ports. The sim predicts that pressure cuts the speed RMSE
     from about 5.5 to 3 mm/s and adds nothing for thrust. If the real gain is several times
     larger, the unmodelled flow physics matters and closed-loop work is justified.
   * Film the blade from the side (≥ 120 fps) to measure its twist. Check whether the
     single-face absolute sensor's hydrostatic residual tracks the twist, which this study
     predicts.
   * Look for stall / shedding signatures in the high-rate Δp (spikes or plateaus around stroke
     reversal) that the load cell or current don't show.
   * Leave the sensors in the water for several hours and log their zero drift. Absolute sensors
     drift by tens of Pa, about the size of the signal at the blade root.

## Reproduce

Run from `mjpc/tasks/turtle_compliant_swimming/`, with `turtle_simulator` checked out at
`../../../../turtle_simulator` (`/home/user/turtle_simulator`). It needs Python with MuJoCo
3.3.7, numpy, scipy, scikit-learn, matplotlib and transforms3d. The times below are on 4 cores.

```bash
python pressure_sensors.py check                     # fluid port == MuJoCo (1e-15)
python pressure_sensors.py signal --gait xw540_3s_e0.12
# Phase 1 datasets (gitignored, about 15 min in total)
python pressure_estimation.py data --episodes 400 --split train --strokes 10
python pressure_estimation.py data --episodes 100 --split test --strokes 10
python pressure_estimation.py data --episodes 60 --split ood --strokes 10
python pressure_estimation.py fit                    # ridge + MLP, all feature sets
python pressure_estimation.py placement              # greedy sites (about 20 min)
python pressure_estimation.py abs1check              # abs1 / stiffness check (about 15 min)
# Phase 2, closed loop (20 paired episodes per condition)
python pressure_control.py twist-table
python pressure_control.py speed --episodes 20
python pressure_control.py feather --episodes 20
python pressure_control.py heading --episodes 20
# Phase 3, fluid coefficients +-50 %
for f in all0.5 all1.5 lift0.5 lift1.5; do
  python pressure_estimation.py data --episodes 200 --split train --strokes 10 --fluid $f
  python pressure_estimation.py data --episodes 60 --split test --strokes 10 --fluid $f
  python pressure_control.py speed --episodes 20 --fluid $f
  python pressure_control.py heading --episodes 20 --fluid $f
  python pressure_control.py speed --episodes 20 --fluid $f --train train_$f   # calibrated
done
python pressure_estimation.py robust
python pressure_plots.py                             # figures + results/pressure/summary.md
```

