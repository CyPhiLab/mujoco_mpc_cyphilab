#!/usr/bin/env python3
"""Phase 1: what do flipper pressure sensors tell the robot that it does not already know?

  python pressure_estimation.py data --episodes 400 --split train
  python pressure_estimation.py data --episodes 100 --split test
  python pressure_estimation.py data --episodes 60  --split ood
  python pressure_estimation.py fit          # feature-set x sensor-type comparison
  python pressure_estimation.py placement    # greedy sensor placement, spanwise / chordwise

Randomized episodes of the attitude-locked robot (the shell translates freely): gait knobs, the
silicone stiffness (blade_scale, the least known model parameter), shell drag (payload,
fouling), an unknown constant side / fore-aft force (tether, payload), and a water current with
random gusts. Every sim step logs the robot's own sensors (motor encoders, motor current ~
torque, IMU accelerometer, body depth sensor; with noise) and the four pressure sensor types at
all 54 blade sites. Each stroke becomes one sample: every signal averaged into 32 stroke-phase
bins. Targets per stroke:

  v_water     stroke-mean speed through the water (forward), and lateral
  v_end       water-relative forward speed at the end of the stroke (gust transients)
  thrust_L/R  stroke-mean hydrodynamic force on each blade along the swim direction
  load_L/R    stroke-mean |normal force| on each blade
  log_k       log blade stiffness scale
  log_drag    log shell drag scale

A steady uniform current changes nothing a body-mounted flow sensor can see (Galilean
invariance, see pressure_sensors.py signal), so the current itself is not a target: with a
ground-speed reference (GPS at the surface, DVL, visual odometry) the current is
v_ground - v_water, so its accuracy is the v_water accuracy.

Estimators: ridge regression (cross-validated) and a small MLP on standardized features.
Feature sets: proprio (+ gait commands), proprio + pressure, pressure only.
"""
import argparse
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import design_study as ds  # noqa: E402
import gait_study as gs  # noqa: E402
import pressure_sensors as ps  # noqa: E402

OUT = ps.OUT
DATA = OUT / "data"
NB = 32
SKIP = 2  # start-up strokes dropped
TYPES = list(ps.SENSORS)
# proprioceptive noise (per 5 ms sample)
NOISE = dict(q=0.0015,       # rad, 12-bit encoder
             tau=0.03,       # N m, motor-current torque estimate
             acc=0.02,       # m/s^2, MEMS accelerometer
             depth=0.0003)   # m, body depth sensor
TARGETS = ["v_water", "v_lat", "v_end", "thrust_L", "thrust_R", "load_L", "load_R", "log_k", "log_drag"]
KNOBS = ["cadence", "roll", "twist", "yaw", "shift"]

# condition ranges: (train / test) and out-of-distribution
RANGES = dict(
    cadence=(0.6, 1.6), roll=(0.6, 1.2), twist=(0.4, 1.6), yaw=(0.0, 0.3), shift=(-0.1, 0.1),
    log_k=(np.log(0.6), np.log(1.6)), log_drag=(np.log(0.75), np.log(1.4)),
    push_y=(-0.25, 0.25), push_x=(-0.15, 0.15), current=(0.0, 0.15), gust=(0.0, 0.08),
)
OOD = dict(log_k=[(np.log(0.35), np.log(0.6)), (np.log(1.6), np.log(2.5))],
           log_drag=[(np.log(0.55), np.log(0.75)), (np.log(1.4), np.log(1.9))])


def sample_condition(rng, split):
  u = lambda k: rng.uniform(*RANGES[k])  # noqa: E731
  c = {k: u(k) for k in KNOBS}
  if split == "ood":
    for k, opts in OOD.items():
      c[k] = rng.uniform(*opts[rng.integers(len(opts))])
  else:
    c["log_k"], c["log_drag"] = u("log_k"), u("log_drag")
  c["push"] = [u("push_x"), u("push_y"), 0.0]
  ang = rng.uniform(0, 2 * np.pi)
  c["current"] = (u("current") * np.array([np.cos(ang), np.sin(ang), 0.0])).tolist()
  # gusts: 3 random steps of the current, each ramped over 0.5 s
  c["gusts"] = [(float(rng.uniform(3, 20)), (rng.normal(0, 1, 2) * u("gust")).tolist()) for _ in range(3)]
  return c


def wind_fn(c):
  base = np.array(c["current"])
  gusts = sorted(c["gusts"])

  def f(t):
    w = base.copy()
    for t0, dv in gusts:
      w[:2] += np.array(dv) * np.clip((t - t0) / 0.5, 0, 1)
    return w
  return f


# Phase 3 robustness: MuJoCo's fluid coefficients scaled +-50 % (make_model fluid_scale).
# "kutta" is the lift term, "blunt"/"slender" the drag terms.
FLUID = {
    "all0.5": dict(kutta=0.5, blunt=0.5, slender=0.5),
    "all1.5": dict(kutta=1.5, blunt=1.5, slender=1.5),
    "lift0.5": dict(kutta=0.5, blunt=1.5, slender=1.5),   # less lift, more drag (stall-like)
    "lift1.5": dict(kutta=1.5, blunt=0.5, slender=0.5),   # more lift, less drag
}


def scale_shell_drag(model, s):
  root = model.body(ds.ROOT).id
  g = [i for i in range(model.ngeom) if model.geom_bodyid[i] == root and model.geom_fluid[i, 0] > 0]
  model.geom_fluid[g, 1] *= s  # blunt
  model.geom_fluid[g, 2] *= s  # slender


def episode(args):
  """Simulate one condition; return stroke-binned features and targets."""
  c, seed, strokes = args[:3]
  opts = args[3] if len(args) > 3 else {}  # abs1check: est (Estimation kwargs), specs, twist
  types = opts.get("specs", TYPES)
  est = ps.Estimation(**opts["est"]) if "est" in opts else None
  rng = np.random.default_rng(seed + 7)
  model, acts, d = ps.make_model("xw540_3s", "locked", blade_scale=float(np.exp(c["log_k"])),
                                 fluid_scale=FLUID.get(c.get("fluid")))
  scale_shell_drag(model, float(np.exp(c["log_drag"])))
  knobs = {k: c[k] for k in KNOBS}
  period = gs.BASE_PERIOD / knobs["cadence"]
  r = ps.run(model, acts, d, knobs, strokes * period, wind=wind_fn(c), push=np.array(c["push"]), seed=seed,
             est=est, specs=None if "specs" not in opts else types)
  if r is None:
    return None
  T = len(r["t"])
  # proprioception with noise
  q = r["q"] + NOISE["q"] * rng.standard_normal(r["q"].shape)
  tau = r["tau"] + NOISE["tau"] * rng.standard_normal(r["tau"].shape)
  acc = r["acc"] + NOISE["acc"] * rng.standard_normal(r["acc"].shape)
  depth = r["pos"][:, 2:3] + NOISE["depth"] * rng.standard_normal((T, 1))
  proprio = np.concatenate([q, tau, acc, depth], 1)
  vrel = r["vel"] - r["wind"]
  fwd = -vrel[:, 1]
  lat = vrel[:, 0]
  thrust = np.stack([-r["thrust"][:, 1], -r["thrust"][:, 4]], 1)
  # blade load: |normal force| summed over the blade's 9 segments (mean dp x area)
  n = len(r["names"])
  area = np.array(_AREA)
  fn = np.abs(r["dp_mean"] * area)  # T x 54 (3 chord sites share a segment: take one per segment)
  seg = np.arange(0, n, 3)
  load = np.stack([fn[:, seg[:9]].sum(1), fn[:, seg[9:]].sum(1)], 1)
  ph = r["phase"]
  ns = int(np.floor(ph.max()))
  keep = (ph >= SKIP) & (ph < ns)
  P = ps.stroke_bins(ph[keep] - SKIP, proprio[keep], NB)
  press = {t: ps.stroke_bins(ph[keep] - SKIP, r[f"meas_{t}"][keep], NB) for t in types}
  if opts.get("twist"):  # measured passive blade twist (e.g. a hall / strain sensor), 0.5 deg noise
    tw = r["twist"] + np.radians(0.5) * rng.standard_normal(r["twist"].shape)
    press["twist"] = ps.stroke_bins(ph[keep] - SKIP, tw[keep], NB)
  S = P.shape[0]
  si = np.floor(ph[keep] - SKIP).astype(int)
  tgt = np.zeros((S, len(TARGETS)))
  for s in range(S):
    m = si == s
    idx = np.where(m)[0]
    tgt[s] = [fwd[keep][m].mean(), lat[keep][m].mean(), fwd[keep][idx[-1]],
              thrust[keep][m, 0].mean(), thrust[keep][m, 1].mean(),
              load[keep][m, 0].mean(), load[keep][m, 1].mean(), c["log_k"], c["log_drag"]]
  cmd = np.tile([c[k] for k in KNOBS], (S, 1))
  ok = np.isfinite(P).all((1, 2)) & np.all([np.isfinite(press[t]).all((1, 2)) for t in press], 0)
  return dict(P=P[ok].astype(np.float32), cmd=cmd[ok], tgt=tgt[ok],
              **{f"X_{t}": press[t][ok].astype(np.float32) for t in press})


_AREA = None


def _init_area():
  global _AREA
  model, _, _ = ps.make_model("xw540_3s", "locked")
  bl = ps.Blades(model, ps.FluidPort(model))
  _AREA = bl.area.tolist()
  return bl.names


def cmd_data(args):
  DATA.mkdir(parents=True, exist_ok=True)
  names = _init_area()
  seed0 = {"train": 0, "test": 100000, "ood": 200000}[args.split]
  rng = np.random.default_rng(seed0)
  conds = [sample_condition(rng, args.split) for _ in range(args.episodes)]
  name = args.split
  if args.fluid:
    for c in conds:
      c["fluid"] = args.fluid
    name = f"{args.split}_{args.fluid}"
  jobs = [(c, seed0 + i, args.strokes) for i, c in enumerate(conds)]
  t0 = time.time()
  res = []
  with ProcessPoolExecutor(args.processes) as ex:
    for i, r in enumerate(ex.map(episode, jobs, chunksize=2)):
      res.append(r)
      if (i + 1) % 20 == 0:
        print(f"{args.split}: {i + 1}/{len(jobs)} episodes, {time.time() - t0:.0f} s", flush=True)
  good = [(i, r) for i, r in enumerate(res) if r is not None and len(r["tgt"])]
  print(f"{len(good)}/{len(res)} episodes usable")
  out = {k: np.concatenate([r[k] for _, r in good]) for k in good[0][1]}
  out["group"] = np.concatenate([np.full(len(r["tgt"]), i) for i, r in good])
  np.savez_compressed(DATA / f"{name}.npz", names=names, **out)
  (DATA / f"{name}_conditions.json").write_text(json.dumps(conds))
  print(f"wrote {DATA / (name + '.npz')}: {len(out['tgt'])} strokes")


# ----------------------------------------------------------------------------------------------
# Fitting
# ----------------------------------------------------------------------------------------------
def load(split):
  z = np.load(DATA / f"{split}.npz", allow_pickle=True)
  return {k: z[k] for k in z.files}


def features(D, kind, ptype=None, sites=None, bins=NB):
  """kind: proprio | press | both. Pressure sites: list of site indices (default all)."""
  parts = []
  if kind in ("proprio", "both"):
    parts += [D["P"].reshape(len(D["P"]), -1), D["cmd"]]
  if kind in ("press", "both"):
    X = D[f"X_{ptype}"]
    if sites is not None:
      X = X[:, :, sites]
    parts += [X.reshape(len(X), -1)]
    if kind == "press":
      parts += [D["cmd"]]  # the robot always knows its own gait commands
  return np.concatenate(parts, 1).astype(np.float64)


def ridge_fit(Xtr, Ytr, alphas=None):
  from sklearn.linear_model import RidgeCV
  from sklearn.pipeline import make_pipeline
  from sklearn.preprocessing import StandardScaler
  alphas = alphas if alphas is not None else np.logspace(-2, 5, 15)
  mdl = make_pipeline(StandardScaler(), RidgeCV(alphas=alphas, alpha_per_target=True))
  return mdl.fit(Xtr, Ytr)


def mlp_fit(Xtr, Ytr, seed=0):
  from sklearn.decomposition import PCA
  from sklearn.neural_network import MLPRegressor
  from sklearn.pipeline import make_pipeline
  from sklearn.preprocessing import StandardScaler
  from sklearn.compose import TransformedTargetRegressor
  reg = make_pipeline(StandardScaler(), PCA(n_components=min(120, Xtr.shape[1]), random_state=seed),
                      MLPRegressor(hidden_layer_sizes=(128, 64), alpha=1e-3, max_iter=600,
                                   early_stopping=True, random_state=seed))
  return TransformedTargetRegressor(regressor=reg, transformer=StandardScaler()).fit(Xtr, Ytr)


def score(Y, Yh):
  ss = ((Y - Y.mean(0))**2).sum(0)
  r2 = 1 - ((Y - Yh)**2).sum(0) / np.maximum(ss, 1e-12)
  rmse = np.sqrt(((Y - Yh)**2).mean(0))
  return r2, rmse


def cmd_fit(args):
  tr, te, od = load("train"), load("test"), load("ood")
  print(f"strokes: train {len(tr['tgt'])}, test {len(te['tgt'])}, ood {len(od['tgt'])}")
  sets = [("proprio", None)] + [("both", t) for t in TYPES] + [("press", t) for t in ("ideal", "diff")]
  rows = []
  for kind, pt in sets:
    Xtr, Xte, Xod = (features(D, kind, pt) for D in (tr, te, od))
    for est in args.estimators:
      t0 = time.time()
      mdl = ridge_fit(Xtr, tr["tgt"]) if est == "ridge" else mlp_fit(Xtr, tr["tgt"])
      r2, rmse = score(te["tgt"], mdl.predict(Xte))
      r2o, rmseo = score(od["tgt"], mdl.predict(Xod))
      label = kind if pt is None else f"{kind}:{pt}"
      rows.append(dict(features=label, estimator=est, r2=r2.tolist(), rmse=rmse.tolist(),
                       r2_ood=r2o.tolist(), rmse_ood=rmseo.tolist()))
      print(f"{label:14s} {est:5s} ({time.time() - t0:4.0f} s) R2 "
            + " ".join(f"{n}={v:5.2f}" for n, v in zip(TARGETS, r2))
            + " | OOD " + " ".join(f"{v:5.2f}" for v in r2o), flush=True)
  sd = tr["tgt"].std(0)
  (OUT / "estimation.json").write_text(json.dumps(dict(targets=TARGETS, target_sd=sd.tolist(),
                                                       rows=rows), indent=1))
  print(f"wrote {OUT / 'estimation.json'}")


def cmd_placement(args):
  """Greedy forward selection of sites (both flippers' matching site counts as one choice)."""
  tr, te = load("train"), load("test")
  names = list(tr["names"])
  half = len(names) // 2  # left sites first, right sites mirror them
  ti = [TARGETS.index(t) for t in args.targets]
  base_tr, base_te = features(tr, "proprio"), features(te, "proprio")
  out = dict(type=args.type, targets=args.targets, greedy={}, single={})
  from sklearn.linear_model import Ridge
  from sklearn.pipeline import make_pipeline
  from sklearn.preprocessing import StandardScaler

  def fit_score(sites):
    Xa = [base_tr]
    Xb = [base_te]
    if sites:
      idx = sites + [s + half for s in sites]
      Xa.append(tr[f"X_{args.type}"][:, :, idx].reshape(len(base_tr), -1))
      Xb.append(te[f"X_{args.type}"][:, :, idx].reshape(len(base_te), -1))
    mdl = make_pipeline(StandardScaler(), Ridge(alpha=args.alpha))
    mdl.fit(np.concatenate(Xa, 1), tr["tgt"][:, ti])
    r2, _ = score(te["tgt"][:, ti], mdl.predict(np.concatenate(Xb, 1)))
    return r2
  r0 = fit_score([])
  print("proprio only: " + " ".join(f"{t}={v:.3f}" for t, v in zip(args.targets, r0)))
  out["proprio"] = r0.tolist()
  # single site pair, every location
  for s in range(half):
    out["single"][names[s][1:]] = fit_score([s]).tolist()
  # greedy per target
  for j, t in enumerate(args.targets):
    chosen, curve = [], [float(r0[j])]
    for _ in range(args.max_sites):
      best = max((s for s in range(half) if s not in chosen), key=lambda s: fit_score(chosen + [s])[j])
      chosen.append(best)
      curve.append(float(fit_score(chosen)[j]))
      print(f"{t}: +{names[best][1:]} -> R2 {curve[-1]:.3f}", flush=True)
    out["greedy"][t] = dict(sites=[names[s][1:] for s in chosen], r2=curve)
  (OUT / f"placement_{args.type}.json").write_text(json.dumps(out, indent=1))


ABS1_VARIANTS = {
    # default pose estimate (IMU bias 0.5 deg, blade twist from the static prior)
    "base": dict(specs=["diff", "abs1"], est={}, twist=True),
    # hydrostatic correction told the true blade shape: removes the deflection channel
    "blade_known": dict(specs=["abs1"], est=dict(blade_known=True)),
    # a worse IMU (2 deg attitude bias)
    "att2": dict(specs=["abs1"], est=dict(att_bias=2.0)),
}


def cmd_abs1check(args):
  """Is the single-face absolute sensor's blade-stiffness estimate real? Hypothesis: its
  hydrostatic residual rho g (z_true - z_estimated) depends on the real blade deflection, so the
  sensor doubles as a deflection sensor. Same conditions, three pose-estimate variants, plus a
  directly measured blade twist for comparison."""
  path = DATA / "abs1check.npz"
  if not args.fit_only:
    _init_area()
    rng = np.random.default_rng(300000)
    n = args.episodes_train + args.episodes_test
    conds = [sample_condition(rng, "test") for _ in range(n)]
    jobs = [(c, 300000 + i, 10, ABS1_VARIANTS[v]) for v in ABS1_VARIANTS for i, c in enumerate(conds)]
    t0 = time.time()
    with ProcessPoolExecutor(args.processes) as ex:
      res = list(ex.map(episode, jobs, chunksize=2))
    print(f"{len(jobs)} episodes, {time.time() - t0:.0f} s", flush=True)
    out = {}
    for k, v in enumerate(ABS1_VARIANTS):
      rr = res[k * n:(k + 1) * n]
      good = [i for i, r in enumerate(rr) if r is not None and len(r["tgt"])]
      out[v] = (good, rr)
    common = sorted(set.intersection(*[set(g) for g, _ in out.values()]))
    z = {}
    for v, (_, rr) in out.items():
      for key in rr[common[0]]:
        if key.startswith("X_"):
          z[f"{v}:{key}"] = np.concatenate([rr[i][key] for i in common])
    base = out["base"][1]
    for key in ("P", "cmd", "tgt"):
      z[key] = np.concatenate([base[i][key] for i in common])
    z["group"] = np.concatenate([np.full(len(base[i]["tgt"]), i) for i in common])
    np.savez_compressed(path, n_train=args.episodes_train, **z)
  Z = dict(np.load(path))
  tr = Z["group"] < int(Z["n_train"])
  D = {k: v for k, v in Z.items() if k not in ("group", "n_train")}
  feats = [("proprio", None), ("+ diff", "base:X_diff"), ("+ abs1", "base:X_abs1"),
           ("+ abs1, blade shape known", "blade_known:X_abs1"), ("+ abs1, IMU bias 2 deg", "att2:X_abs1"),
           ("+ measured blade twist", "base:X_twist")]
  base = np.concatenate([D["P"].reshape(len(D["P"]), -1), D["cmd"]], 1)
  rows = []
  for label, key in feats:
    X = base if key is None else np.concatenate([base, D[key].reshape(len(base), -1)], 1)
    mdl = ridge_fit(X[tr], D["tgt"][tr])
    r2, rmse = score(D["tgt"][~tr], mdl.predict(X[~tr]))
    rows.append(dict(features=label, r2=r2.tolist(), rmse=rmse.tolist()))
    print(f"{label:28s} " + " ".join(f"{t}={v:5.2f}" for t, v in zip(TARGETS, r2)), flush=True)
  # the residual itself: abs1 minus the ideal dp, stroke-mean at the tip segment, vs log k
  info = dict(targets=TARGETS, rows=rows, n_train_strokes=int(tr.sum()), n_test_strokes=int((~tr).sum()))
  (OUT / "abs1check.json").write_text(json.dumps(info, indent=1))
  print(f"wrote {OUT / 'abs1check.json'}")


def cmd_robust(args):
  """Phase 3: the headline estimation numbers with MuJoCo's fluid coefficients scaled +-50 %.
  retrained: fit and test in the scaled fluid (does the conclusion hold in a different fluid?)
  nominal_model: fit on the nominal fluid, test in the scaled one (sim-to-real mismatch)."""
  sets = [("proprio", None), ("both", "diff")]
  tr0, te0 = load("train"), load("test")
  nominal = {}
  out = dict(targets=TARGETS, variants={})
  res = {}
  for kind, pt in sets:
    label = kind if pt is None else f"{kind}:{pt}"
    nominal[label] = ridge_fit(features(tr0, kind, pt), tr0["tgt"])
    res[label] = score(te0["tgt"], nominal[label].predict(features(te0, kind, pt)))[0].tolist()
  out["variants"]["nominal"] = dict(retrained=res, nominal_model=res)
  # the scaled-fluid training sets have 200 episodes: a matched-size nominal reference
  sub = {k: (v[tr0["group"] < 200] if k not in ("names",) else v) for k, v in tr0.items()}
  res = {}
  for kind, pt in sets:
    label = kind if pt is None else f"{kind}:{pt}"
    mdl = ridge_fit(features(sub, kind, pt), sub["tgt"])
    res[label] = score(te0["tgt"], mdl.predict(features(te0, kind, pt)))[0].tolist()
  out["variants"]["nominal_200ep"] = dict(retrained=res)
  for f in FLUID:
    if not (DATA / f"train_{f}.npz").exists():
      continue
    tr, te = load(f"train_{f}"), load(f"test_{f}")
    r = dict(retrained={}, nominal_model={}, rmse={})
    for kind, pt in sets:
      label = kind if pt is None else f"{kind}:{pt}"
      mdl = ridge_fit(features(tr, kind, pt), tr["tgt"])
      r2, rmse = score(te["tgt"], mdl.predict(features(te, kind, pt)))
      r["retrained"][label], r["rmse"][label] = r2.tolist(), rmse.tolist()
      yh = nominal[label].predict(features(te, kind, pt))
      r2n, rmsen = score(te["tgt"], yh)
      r["nominal_model"][label] = r2n.tolist()
      r.setdefault("rmse_nominal_model", {})[label] = rmsen.tolist()
      r.setdefault("bias_nominal_model", {})[label] = (yh - te["tgt"]).mean(0).tolist()
    r["speed_mean"] = float(te["tgt"][:, 0].mean())
    out["variants"][f] = r
  for v, r in out["variants"].items():
    for mode in ("retrained", "nominal_model"):
      for label, r2 in r.get(mode, {}).items():
        print(f"{v:8s} {mode:13s} {label:10s} " + " ".join(f"{t}={x:5.2f}" for t, x in zip(TARGETS, r2)))
  (OUT / "robust.json").write_text(json.dumps(out, indent=1))
  print(f"wrote {OUT / 'robust.json'}")


def main():
  p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  sub = p.add_subparsers(dest="cmd", required=True)
  s = sub.add_parser("data")
  s.add_argument("--episodes", type=int, default=100)
  s.add_argument("--split", choices=["train", "test", "ood"], default="train")
  s.add_argument("--strokes", type=int, default=8)
  s.add_argument("--processes", type=int, default=os.cpu_count())
  s.add_argument("--fluid", choices=list(FLUID), default=None,
                 help="scaled fluid coefficients (writes <split>_<fluid>.npz)")
  s = sub.add_parser("fit")
  s.add_argument("--estimators", nargs="+", default=["ridge", "mlp"])
  s = sub.add_parser("placement")
  s.add_argument("--type", default="diff")
  s.add_argument("--targets", nargs="+", default=["v_water", "thrust_L", "log_k", "log_drag"])
  s.add_argument("--max-sites", type=int, default=4)
  s.add_argument("--alpha", type=float, default=100.0)
  s = sub.add_parser("abs1check")
  s.add_argument("--episodes-train", type=int, default=200)
  s.add_argument("--episodes-test", type=int, default=60)
  s.add_argument("--processes", type=int, default=os.cpu_count())
  s.add_argument("--fit-only", action="store_true")
  sub.add_parser("robust")
  args = p.parse_args()
  {"data": cmd_data, "fit": cmd_fit, "placement": cmd_placement,
   "abs1check": cmd_abs1check, "robust": cmd_robust}[args.cmd](args)


if __name__ == "__main__":
  main()
