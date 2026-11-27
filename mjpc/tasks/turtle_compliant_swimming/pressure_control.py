#!/usr/bin/env python3
"""Phase 2: is the information from flipper pressure sensors worth anything in closed loop?

  python pressure_control.py speed      # hold speed through the water under unknown drag / gusts
  python pressure_control.py twist-table  # optimal feathering (twist) vs blade stiffness
  python pressure_control.py feather    # adapt twist to the (unknown) blade stiffness
  python pressure_control.py heading    # hold heading with one flipper stiffer than the other

Every behaviour runs the same randomized disturbances under four sensing conditions:
  open      no feedback (nominal gait)
  proprio   per-stroke estimate from the robot's own sensors (encoders, motor current, IMU, depth)
  pressure  the same plus flipper pressure sensors (differential transducers; --ptype)
  oracle    the true value of the estimated quantity
The estimators are the Phase 1 ridge models (pressure_estimation.py), retrained here from the
saved dataset, applied to the last stroke's 32-bin features (with the same sensor noise).
Controllers act once per stroke on the gait knobs (cadence, twist scale, left/right asymmetry).
"""
import argparse
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import design_study as ds  # noqa: E402
import gait_study as gs  # noqa: E402
import pressure_estimation as pe  # noqa: E402
import pressure_sensors as ps  # noqa: E402

OUT = ps.OUT
CONDITIONS = ["open", "proprio", "pressure", "oracle"]
GAIT = "xw540_3s_e0.12"  # baseline robot at its efficient cruise gait (0.12 m/s)

# ----------------------------------------------------------------------------------------------
# Estimators from the Phase 1 dataset
# ----------------------------------------------------------------------------------------------
_EST = {}
TRAIN = "train"   # dataset the estimators are fit on (--train)
FLUID = None      # pe.FLUID key: fluid coefficients of the closed-loop sim (--fluid)


def estimator(target, kind, ptype):
  key = (target, kind, ptype)
  if key not in _EST:
    tr = pe.load(TRAIN)
    X = pe.features(tr, kind, ptype)
    y = tr["tgt"][:, pe.TARGETS.index(target)]
    _EST[key] = pe.ridge_fit(X, y[:, None])
  return _EST[key]


def stroke_features(rec, stroke, rng, ptype):
  """32-bin features of the stroke that just ended (same layout and noise as Phase 1)."""
  r = rec.rows
  ph = np.asarray(r["phase"])
  m = (ph >= stroke - 1) & (ph < stroke)
  T = int(m.sum())
  q = np.asarray(r["q"])[m] + pe.NOISE["q"] * rng.standard_normal((T, 10))
  tau = np.asarray(r["tau"])[m] + pe.NOISE["tau"] * rng.standard_normal((T, 10))
  acc = np.asarray(r["acc"])[m] + pe.NOISE["acc"] * rng.standard_normal((T, 3))
  depth = np.asarray(r["pos"])[m][:, 2:3] + pe.NOISE["depth"] * rng.standard_normal((T, 1))
  P = ps.stroke_bins(ph[m] - (stroke - 1), np.concatenate([q, tau, acc, depth], 1), pe.NB)
  X = ps.stroke_bins(ph[m] - (stroke - 1), np.asarray(rec.meas[ptype])[m], pe.NB)
  return P, X


def predict(target, cond, rec, stroke, knobs, rng, ptype):
  P, X = stroke_features(rec, stroke, rng, ptype)
  cmd = np.array([[knobs.get(k, 0.0) for k in pe.KNOBS]])
  # the estimators were trained on the gait knobs as commanded; fold the scales in
  cmd[0, pe.KNOBS.index("twist")] *= knobs.get("twist_scale", 1.0)
  cmd[0, pe.KNOBS.index("roll")] *= knobs.get("roll_scale", 1.0)
  D = {"P": P, "cmd": cmd, f"X_{ptype}": X}
  kind = "proprio" if cond == "proprio" else "both"
  return float(np.ravel(estimator(target, kind, ptype).predict(pe.features(D, kind, ptype)))[0])


def truth(rec, stroke, what):
  r = rec.rows
  ph = np.asarray(r["phase"])
  m = (ph >= stroke - 1) & (ph < stroke)
  v = np.asarray(r["vel"])[m] - np.asarray(r["wind"])[m]
  if what == "v_water":
    return float(-v[:, 1].mean())
  if what == "yaw":
    return float(np.asarray(r["heading"])[m][-1])
  raise KeyError(what)


def elec_power(res, acts):
  """Mean electrical power over strokes >= start (motor model of design_study.simulate)."""
  km = np.array([ds.MOTORS[a["motor"]]["km"] for a in acts])
  eta = np.array([a["eta"] for a in acts])
  cmat = np.array([a["coef"] for a in acts])  # actuator length = coef . joint q
  tau, w = res["tau"], res["dq"] @ cmat.T     # motor torque, actuator velocity
  F = tau * eta
  pm = np.where(F * w > 0, F * w / eta, F * w * eta)
  return np.clip(pm + (tau / km)**2, 0, None).sum(1)


# ----------------------------------------------------------------------------------------------
# a. speed through the water
# ----------------------------------------------------------------------------------------------
class SpeedHold:
  def __init__(self, cond, target, ptype, rng, gain=3.0):
    self.cond, self.target, self.ptype, self.rng, self.gain = cond, target, ptype, rng, gain
    self.log = []

  def __call__(self, rec, stroke, gait):
    k = dict(gait.knobs)
    vt = truth(rec, stroke, "v_water")
    if self.cond == "open" or stroke < 2:
      self.log.append((stroke, vt, np.nan, k["cadence"]))
      return None
    vh = vt if self.cond == "oracle" else predict("v_water", self.cond, rec, stroke, k, self.rng, self.ptype)
    k["cadence"] = float(np.clip(k["cadence"] + self.gain * (self.target - vh), 0.4, 2.0))
    self.log.append((stroke, vt, vh, k["cadence"]))
    return k


def disturbance(rng, mild=False):
  """Unknown conditions for a closed-loop episode (wider than the Phase 1 training ranges)."""
  c = pe.sample_condition(rng, "ood" if not mild else "test")
  return c


def speed_episode(job):
  cond, seed, strokes, ptype = job
  rng = np.random.default_rng(seed)
  c = disturbance(rng)
  model, acts, d = ps.make_model("xw540_3s", "locked", blade_scale=float(np.exp(c["log_k"])),
                                 fluid_scale=pe.FLUID.get(FLUID))
  pe.scale_shell_drag(model, float(np.exp(c["log_drag"])))
  knobs = ps.best_gait(GAIT)
  target = 0.12
  ctl = SpeedHold(cond, target, ptype, np.random.default_rng(seed + 1))
  period = gs.BASE_PERIOD / knobs["cadence"]
  dur = strokes * period * 1.6  # cadence may drop
  # stop after `strokes` strokes
  res = ps.run(model, acts, d, knobs, dur, wind=pe.wind_fn(c), push=np.array(c["push"]), seed=seed,
               controller=ctl, specs=["ideal", ptype] if ptype != "ideal" else ["ideal"],
               max_strokes=strokes)
  if res is None:
    return None
  log = np.array(ctl.log)
  late = log[log[:, 0] >= 6]
  err = late[:, 1] - target
  P = elec_power(res, acts)
  keep = res["phase"] >= 6
  dist = -(res["pos"][keep][-1, 1] - res["pos"][keep][0, 1])
  T = res["t"][keep][-1] - res["t"][keep][0]
  return dict(cond=cond, seed=seed, rms=float(np.sqrt((err**2).mean())), bias=float(err.mean()),
              power=float(P[keep].mean()), ground_speed=float(dist / T), log=log.tolist(),
              cond_params=dict(log_k=c["log_k"], log_drag=c["log_drag"], push=c["push"]))


# ----------------------------------------------------------------------------------------------
# b. feathering (twist) vs blade stiffness
# ----------------------------------------------------------------------------------------------
TWIST_SCALES = [0.4, 0.6, 0.8, 1.0, 1.2, 1.4, 1.6]
BLADE_SCALES = [0.35, 0.5, 0.7, 1.0, 1.4, 2.0, 2.8]


def twist_cell(job):
  bs, tsc, strokes = job
  model, acts, d = ps.make_model("xw540_3s", "locked", blade_scale=bs)
  knobs = dict(ps.best_gait(GAIT), twist_scale=tsc)
  period = gs.BASE_PERIOD / knobs["cadence"]
  res = ps.run(model, acts, d, knobs, strokes * period, sensors=False)
  if res is None:
    return dict(bs=bs, tsc=tsc, speed=np.nan, power=np.nan)
  keep = res["phase"] >= 2
  v = -(res["vel"][keep, 1]).mean()
  P = elec_power(res, acts)[keep].mean()
  return dict(bs=bs, tsc=tsc, speed=float(v), power=float(P), jpm=float(P / max(v, 1e-6)))


def cmd_twist_table(args):
  jobs = [(bs, t, args.strokes) for bs in BLADE_SCALES for t in TWIST_SCALES]
  with ProcessPoolExecutor(args.processes) as ex:
    rows = list(ex.map(twist_cell, jobs))
  (OUT / "twist_table.json").write_text(json.dumps(rows, indent=1))
  print(f"{'blade':>6s} " + " ".join(f"{t:>11.1f}" for t in TWIST_SCALES) + "   (speed m/s / J per m)")
  for bs in BLADE_SCALES:
    rr = [r for r in rows if r["bs"] == bs]
    print(f"{bs:6.2f} " + " ".join(f"{r['speed']:.3f}/{r.get('jpm', np.nan):5.1f}" for r in rr))


def twist_policy():
  """Best twist scale vs log blade stiffness (max speed at the cruise cadence), interpolated."""
  rows = json.loads((OUT / "twist_table.json").read_text())
  lk, best = [], []
  for bs in BLADE_SCALES:
    rr = [r for r in rows if r["bs"] == bs and np.isfinite(r["speed"])]
    t = np.array([r["tsc"] for r in rr])
    v = np.array([r["speed"] for r in rr])
    i = int(np.argmax(v))
    # parabolic refinement around the best grid point
    if 0 < i < len(t) - 1:
      a, b, c = np.polyfit(t[i - 1:i + 2], v[i - 1:i + 2], 2)
      tb = float(np.clip(-b / (2 * a), t[i - 1], t[i + 1])) if a < 0 else t[i]
    else:
      tb = float(t[i])
    lk.append(np.log(bs))
    best.append(tb)
  return lambda x: float(np.interp(x, lk, best))


class Feather:
  def __init__(self, cond, ptype, rng, true_lk, policy, smooth=0.5):
    self.cond, self.ptype, self.rng, self.true_lk, self.policy = cond, ptype, rng, true_lk, policy
    self.smooth = smooth
    self.lk_hat = 0.0
    self.log = []

  def __call__(self, rec, stroke, gait):
    k = dict(gait.knobs)
    vt = truth(rec, stroke, "v_water")
    if self.cond == "open" or stroke < 2:
      self.log.append((stroke, vt, np.nan, k.get("twist_scale", 1.0)))
      return None
    if self.cond == "oracle":
      self.lk_hat = self.true_lk
    else:
      lk = predict("log_k", self.cond, rec, stroke, k, self.rng, self.ptype)
      self.lk_hat = (1 - self.smooth) * self.lk_hat + self.smooth * lk
    k["twist_scale"] = self.policy(self.lk_hat)
    self.log.append((stroke, vt, self.lk_hat, k["twist_scale"]))
    return k


def feather_episode(job):
  cond, seed, strokes, ptype = job
  rng = np.random.default_rng(seed)
  c = disturbance(rng)
  # stiffness spread over the whole table range; the other disturbances as in `speed`
  c["log_k"] = float(rng.uniform(np.log(BLADE_SCALES[0]), np.log(BLADE_SCALES[-1])))
  model, acts, d = ps.make_model("xw540_3s", "locked", blade_scale=float(np.exp(c["log_k"])),
                                 fluid_scale=pe.FLUID.get(FLUID))
  pe.scale_shell_drag(model, float(np.exp(c["log_drag"])))
  knobs = ps.best_gait(GAIT)
  ctl = Feather(cond, ptype, np.random.default_rng(seed + 1), c["log_k"], twist_policy())
  period = gs.BASE_PERIOD / knobs["cadence"]
  res = ps.run(model, acts, d, knobs, strokes * period, wind=pe.wind_fn(c), push=np.array(c["push"]),
               seed=seed, controller=ctl, specs=["ideal", ptype] if ptype != "ideal" else ["ideal"])
  if res is None:
    return None
  log = np.array(ctl.log)
  keep = res["phase"] >= 6
  v = float(-(res["vel"][keep, 1] - res["wind"][keep, 1]).mean())
  P = float(elec_power(res, acts)[keep].mean())
  return dict(cond=cond, seed=seed, log_k=c["log_k"], speed=v, power=P, jpm=P / max(v, 1e-6),
              lk_err=float(np.nanmean(np.abs(log[log[:, 0] >= 6, 2] - c["log_k"]))) if cond != "open" else None,
              log=log.tolist())


# ----------------------------------------------------------------------------------------------
# c. heading hold with asymmetric flippers
# ----------------------------------------------------------------------------------------------
class HeadingHold:
  """turn (L/R stroke asymmetry) per stroke. Every condition except `open` runs a PI loop on the
  IMU heading (`imu` is that alone). `proprio`, `pressure` and `oracle` add a feedforward from
  the left/right blade thrust asymmetry (estimated from motor current etc. / plus pressure /
  true): the part of the asymmetry the turn command does not explain (asym ~ 1.25 turn) is the
  disturbance, and is cancelled before it turns the robot. Giving `proprio` the feedforward too
  keeps the comparison fair: Phase 1 found motor current alone estimates blade thrust well."""

  # calibration (open loop, cruise gait, turn = 0.2 for 4 strokes): heading -61 deg, blade
  # thrust L/R 1.35 / 0.82 N -> +turn yaws negative at ~1.3 rad per stroke per unit turn, and the
  # thrust asymmetry (L-R)/(L+R) is ~1.25 turn
  SIGN = -1.0
  ASYM_GAIN = 1.25

  def __init__(self, cond, ptype, rng, kp=0.35, ki=0.1, smooth=0.5):
    self.cond, self.ptype, self.rng = cond, ptype, rng
    self.kp, self.ki, self.smooth = kp, ki, smooth
    self.integ = 0.0
    self.ff = 0.0
    self.log = []

  def __call__(self, rec, stroke, gait):
    k = dict(gait.knobs)
    yaw = truth(rec, stroke, "yaw")
    if self.cond == "open" or stroke < 1:
      self.log.append((stroke, yaw, np.nan, k.get("turn", 0.0)))
      return None
    yaw_m = yaw + np.radians(0.5) * self.rng.standard_normal()  # IMU heading noise
    self.integ += yaw_m
    asym = np.nan
    if self.cond in ("proprio", "pressure", "oracle"):
      if self.cond == "oracle":
        r = rec.rows
        ph = np.asarray(r["phase"])
        m = (ph >= stroke - 1) & (ph < stroke)
        th = np.asarray(r["thrust"])[m]
        tl, tr = -th[:, 1].mean(), -th[:, 4].mean()
      else:
        tl = predict("thrust_L", self.cond, rec, stroke, k, self.rng, self.ptype)
        tr = predict("thrust_R", self.cond, rec, stroke, k, self.rng, self.ptype)
      asym = (tl - tr) / max(1e-6, abs(tl) + abs(tr))
      dist = asym - self.ASYM_GAIN * k.get("turn", 0.0)
      self.ff = (1 - self.smooth) * self.ff + self.smooth * (-dist / self.ASYM_GAIN)
    u = -self.SIGN * (self.kp * yaw_m + self.ki * self.integ) + self.ff
    k["turn"] = float(np.clip(u, -0.4, 0.4))
    self.log.append((stroke, yaw, asym, k["turn"]))
    return k


def heading_episode(job):
  cond, seed, strokes, ptype = job
  rng = np.random.default_rng(seed)
  # one blade 2-4x stiffer or softer than the other (damage, moulding variation), plus gusts
  ratio = float(np.exp(rng.uniform(np.log(2), np.log(4)) * rng.choice([-1, 1])))
  c = disturbance(rng, mild=True)
  model, acts, d = ps.make_model("xw540_3s", "yaw", fluid_scale=pe.FLUID.get(FLUID))
  _scale_one_blade(model, "R", ratio)
  knobs = ps.best_gait(GAIT)
  ctl = HeadingHold(cond, ptype, np.random.default_rng(seed + 1))
  period = gs.BASE_PERIOD / knobs["cadence"]
  res = ps.run(model, acts, d, knobs, strokes * period, wind=pe.wind_fn(c), seed=seed,
               controller=ctl, specs=["ideal", ptype] if ptype != "ideal" else ["ideal"])
  if res is None:
    return None
  log = np.array(ctl.log)
  yaw = np.degrees(log[:, 1])
  pos = res["pos"]
  # cross-track drift relative to the initial heading after the run
  late = log[:, 0] >= 4
  # water-relative cross-track drift (the current's drift is not the controller's to fix)
  vx_w = res["vel"][:, 0] - res["wind"][:, 0]
  xt_w = float(np.sum(vx_w) * model.opt.timestep)
  return dict(cond=cond, seed=seed, ratio=ratio, yaw_rms=float(np.sqrt((yaw[late]**2).mean())),
              yaw_max=float(np.abs(yaw).max()), cross_track=float(pos[-1, 0] - pos[0, 0]),
              cross_track_water=xt_w, log=log.tolist())


def _scale_one_blade(model, side, ratio):
  for i in range(1, 9):
    j = model.joint(f"shoulder{side}3_twist{i}").id
    model.jnt_stiffness[j] *= ratio
    model.dof_damping[model.jnt_dofadr[j]] *= ratio
  for t in range(model.ntendon):
    if f"{side}3" in (model.tendon(t).name or ""):
      model.tendon_stiffness[t] *= ratio
      model.tendon_damping[t] *= ratio


# ----------------------------------------------------------------------------------------------
def run_jobs(fn, args, name, conditions=CONDITIONS):
  jobs = [(c, 1000 + i, args.strokes, args.ptype) for i in range(args.episodes) for c in conditions]
  # warm the estimator cache in the parent so forked workers share it
  for t in ("v_water", "log_k", "thrust_L", "thrust_R"):
    for kind in ("proprio", "both"):
      estimator(t, kind, args.ptype)
  with ProcessPoolExecutor(args.processes) as ex:
    rows = [r for r in ex.map(fn, jobs) if r is not None]
  tag = "".join(f"_{x}" for x in (FLUID, None if TRAIN == "train" else TRAIN) if x)
  path = OUT / f"control_{name}_{args.ptype}{tag}.json"
  path.write_text(json.dumps(rows))
  return rows


def summarize(rows, keys, conditions=CONDITIONS):
  out = {}
  for c in conditions:
    rr = [r for r in rows if r["cond"] == c]
    out[c] = {k: (float(np.mean([r[k] for r in rr])), float(np.std([r[k] for r in rr]))) for k in keys}
    out[c]["n"] = len(rr)
    print(f"{c:9s} n={len(rr):3d} " + " ".join(f"{k}={v[0]:.4g}±{v[1]:.2g}" for k, v in out[c].items() if k != "n"))
  return out


def cmd_speed(args):
  rows = run_jobs(speed_episode, args, "speed")
  summarize(rows, ["rms", "bias", "power", "ground_speed"])


def cmd_feather(args):
  rows = run_jobs(feather_episode, args, "feather")
  summarize(rows, ["speed", "power", "jpm"])


def cmd_heading(args):
  conds = ["open", "imu"] + CONDITIONS[1:]
  rows = run_jobs(heading_episode, args, "heading", conds)
  summarize(rows, ["yaw_rms", "yaw_max", "cross_track", "cross_track_water"], conds)


def main():
  p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  p.add_argument("--processes", type=int, default=os.cpu_count())
  sub = p.add_subparsers(dest="cmd", required=True)
  for name in ("speed", "feather", "heading"):
    s = sub.add_parser(name)
    s.add_argument("--episodes", type=int, default=12)
    s.add_argument("--strokes", type=int, default=16)
    s.add_argument("--ptype", default="diff")
    s.add_argument("--fluid", choices=list(pe.FLUID), default=None,
                   help="scale the sim's fluid coefficients (estimators stay as trained)")
    s.add_argument("--train", default="train", help="dataset to fit the estimators on")
  s = sub.add_parser("twist-table")
  s.add_argument("--strokes", type=int, default=6)
  args = p.parse_args()
  global TRAIN, FLUID
  TRAIN, FLUID = getattr(args, "train", "train"), getattr(args, "fluid", None)
  {"speed": cmd_speed, "feather": cmd_feather, "heading": cmd_heading,
   "twist-table": cmd_twist_table}[args.cmd](args)


if __name__ == "__main__":
  main()
