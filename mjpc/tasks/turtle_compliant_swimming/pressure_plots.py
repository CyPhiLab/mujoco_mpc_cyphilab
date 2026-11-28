#!/usr/bin/env python3
"""Figures and tables for PRESSURE_STUDY.md.

  python pressure_plots.py

Reads results/pressure/ (pressure_sensors.py signal, pressure_estimation.py fit / placement /
abs1check / robust, pressure_control.py speed / twist-table / feather / heading) and writes:
  signal.png       pressure traces over a stroke (root / mid / tip) and the spanwise profile
                   of signal, speed sensitivity and sensor error
  estimation.png   test R2 per target and feature set (ridge and MLP), OOD alongside
  placement.png    R2 vs number of sensor pairs (greedy) and single-site R2 along the span
  abs1check.png    blade-stiffness R2: what the single-face absolute sensor's information is
  control.png      closed-loop metrics per sensing condition (every episode + mean +- sd)
  robustness.png   headline R2 and closed-loop speed error with the fluid coefficients +-50 %
  summary.md       the tables used in PRESSURE_STUDY.md
Any figure whose inputs are missing is skipped.
"""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import design_plots as dp  # noqa: E402

OUT = HERE / "results" / "pressure"
C1, C2, C3, GRAY, INK, INK2 = dp.C1, dp.C2, dp.C3, dp.GRAY, dp.INK, dp.INK2
C4 = "#8a5cc2"
TARGET_LABEL = {"v_water": "speed through water", "v_lat": "lateral water velocity",
                "v_end": "end-of-stroke speed", "thrust_L": "thrust, left blade",
                "thrust_R": "thrust, right blade", "load_L": "load, left blade",
                "load_R": "load, right blade", "log_k": "blade stiffness (log)",
                "log_drag": "shell drag (log)"}
COND_COLOR = {"open": GRAY, "imu": INK2, "proprio": C1, "pressure": C2, "oracle": C3}
MD = []


def jload(name):
  p = OUT / name
  return json.loads(p.read_text()) if p.exists() else None


def md(*lines):
  MD.extend(lines)


# ----------------------------------------------------------------------------------------------
def fig_signal(plt):
  p = OUT / "signal_xw540_3s_e0.12.npz"
  j = jload("signal_xw540_3s_e0.12.json")
  if not p.exists() or j is None:
    return
  z = np.load(p, allow_pickle=True)
  names = list(z["names"])
  ph = z["phase"]
  m = (ph >= 3) & (ph < 5)
  fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
  for seg, col in ((1, C1), (5, C3), (9, C2)):
    i = names.index(f"L{seg}M")
    ax[0].plot(ph[m] - 3, z["dp"][m, i], color=col, lw=1.4, label=f"segment {seg}" + (" (root)" if seg == 1 else " (tip)" if seg == 9 else ""))
  i = names.index("L9M")
  ax[0].plot(ph[m] - 3, z["meas_abs1"][m, i], color=INK2, lw=0.8, ls="--", label="tip, 1 x absolute (measured)")
  ax[0].set_xlabel("stroke")
  ax[0].set_ylabel("pressure difference across blade (Pa)")
  ax[0].set_title("Left blade, mid-chord, 0.12 m/s cruise", fontsize=10)
  ax[0].set_ylim(None, ax[0].get_ylim()[1] * 1.35)
  ax[0].legend(fontsize=7, ncol=2, loc="upper left")
  sites = [s for s in j["sites"] if s["site"].startswith("L") and s["site"].endswith("M")]
  seg = np.arange(1, len(sites) + 1)
  ax[1].plot(seg, [s["p2p"] for s in sites], "o-", color=C1, label="signal, peak-to-peak")
  ax[1].plot(seg, [s["sens_rms"] for s in sites], "s-", color=C3, label="sensitivity, Pa per m/s (rms)")
  for t, col in (("diff", C2), ("abs2", C4), ("abs1", GRAY)):
    ax[1].plot(seg, [s[f"err_{t}"] for s in sites], "^--", color=col, ms=4, lw=1,
               label=f"error rms: {j['sensors'][t]['label']}")
  ax[1].set_yscale("log")
  ax[1].set_xlabel("blade segment (1 root, 9 tip insert)")
  ax[1].set_ylabel("Pa")
  ax[1].set_title("Spanwise profile", fontsize=10)
  ax[1].set_ylim(2, 8000)
  ax[1].legend(fontsize=7, ncol=2, loc="upper left")
  fig.tight_layout()
  fig.savefig(OUT / "signal.png", dpi=150)
  plt.close(fig)
  md("## Signal (cruise gait, left blade, mid-chord)", "",
     "| segment | p2p Pa | sens Pa/(m/s) | err diff | err abs2 | err abs1 |", "|---|---|---|---|---|---|")
  for k, s in enumerate(sites):
    md(f"| {k + 1} | {s['p2p']:.0f} | {s['sens_rms']:.0f} | {s['err_diff']:.1f} | {s['err_abs2']:.1f} | {s['err_abs1']:.1f} |")
  md("")


# ----------------------------------------------------------------------------------------------
def fig_estimation(plt):
  j = jload("estimation.json")
  if j is None:
    return
  T = j["targets"]
  show = ["v_water", "v_lat", "v_end", "thrust_L", "load_L", "log_k", "log_drag"]
  sets = ["proprio", "both:diff", "both:abs2", "both:abs1", "both:ideal", "press:diff"]
  lab = {"proprio": "proprio (encoders, current, IMU, depth)", "both:diff": "+ differential",
         "both:abs2": "+ 2 x absolute", "both:abs1": "+ 1 x absolute", "both:ideal": "+ ideal",
         "press:diff": "differential only (+ gait cmd)"}
  cols = [GRAY, C2, C4, "#c9a227", INK2, C1]
  ests = sorted({r["estimator"] for r in j["rows"]}, key=lambda e: e != "ridge")
  fig, axes = plt.subplots(len(ests), 1, figsize=(11, 3.4 * len(ests)), squeeze=False)
  w = 0.8 / len(sets)
  for a, est in zip(axes[:, 0], ests):
    for k, (s, c) in enumerate(zip(sets, cols)):
      r = next((r for r in j["rows"] if r["features"] == s and r["estimator"] == est), None)
      if r is None:
        continue
      x = np.arange(len(show)) + (k - len(sets) / 2 + 0.5) * w
      a.bar(x, [max(r["r2"][T.index(t)], 0) for t in show], w, color=c, label=lab[s])
      a.plot(x, [max(r["r2_ood"][T.index(t)], 0) for t in show], "_", color=INK, ms=7, mew=1.5)
    a.set_xticks(np.arange(len(show)), [TARGET_LABEL[t] for t in show], fontsize=8)
    a.set_ylim(0, 1.05)
    a.set_ylabel(f"test R2 ({est})")
  axes[0, 0].legend(fontsize=7, ncol=6, loc="upper center", bbox_to_anchor=(0.5, -0.12))
  for a in axes[:, 0]:
    a.set_ylim(0, 1.05)
  axes[0, 0].set_title("Per-stroke estimation; bars = test, black ticks = out-of-distribution "
                       "(stiffness / drag outside training)", fontsize=10)
  fig.tight_layout()
  fig.savefig(OUT / "estimation.png", dpi=150)
  plt.close(fig)
  sd = j["target_sd"]
  for est in ests:
    md(f"## Estimation, {est} (test R2 / OOD R2; RMSE in target units)", "",
       "| features | " + " | ".join(T) + " |", "|---" * (len(T) + 1) + "|")
    for r in j["rows"]:
      if r["estimator"] != est:
        continue
      md(f"| {r['features']} | " + " | ".join(
          f"{a:.2f} / {b:.2f} ({e:.3g})" for a, b, e in zip(r["r2"], r["r2_ood"], r["rmse"])) + " |")
    md("")
  md("target sd (train): " + ", ".join(f"{t} {s:.3g}" for t, s in zip(T, sd)), "")


# ----------------------------------------------------------------------------------------------
def fig_placement(plt):
  j = jload("placement_diff.json")
  if j is None:
    return
  fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
  cols = [C1, C2, C3, C4, INK2]
  for (t, g), c in zip(j["greedy"].items(), cols):
    ax[0].plot(range(len(g["r2"])), g["r2"], "o-", color=c, label=TARGET_LABEL[t])
    for n, s in enumerate(g["sites"], 1):
      ax[0].annotate(s, (n, g["r2"][n]), fontsize=6, color=c, xytext=(2, -8), textcoords="offset points")
  ax[0].set_xlabel("sensor pairs added (one per flipper, mirrored)")
  ax[0].set_xticks(range(5))
  ax[0].set_ylabel("test R2 (ridge)")
  ax[0].set_title("Greedy placement, differential sensors", fontsize=10)
  ax[0].legend(fontsize=7)
  single = j["single"]
  for k, (t, c) in enumerate(zip(j["targets"], cols)):
    for chord, mk in (("A", "^"), ("M", "o"), ("P", "v")):
      seg = [int(s[:-1]) for s in single if s.endswith(chord)]
      r2 = [single[s][k] - j["proprio"][k] for s in single if s.endswith(chord)]
      ax[1].plot(seg, r2, mk + ("-" if chord == "M" else ":"), color=c, ms=4, lw=1,
                 label=TARGET_LABEL[t] if chord == "M" else None)
  ax[1].axhline(0, color=INK2, lw=0.8)
  ax[1].set_xlabel("segment (1 root, 9 tip); ^ anterior, o mid, v posterior")
  ax[1].set_ylabel("R2 gain over proprio")
  ax[1].set_title("One sensor pair: where on the span", fontsize=10)
  ax[1].legend(fontsize=7)
  fig.tight_layout()
  fig.savefig(OUT / "placement.png", dpi=150)
  plt.close(fig)
  md("## Greedy placement (differential)", "", "| target | proprio | +1 | +2 | +3 | +4 | sites |",
     "|---|---|---|---|---|---|---|")
  for t, g in j["greedy"].items():
    md(f"| {t} | " + " | ".join(f"{v:.3f}" for v in g["r2"]) + f" | {', '.join(g['sites'])} |")
  md("")


# ----------------------------------------------------------------------------------------------
def fig_abs1(plt):
  j = jload("abs1check.json")
  if j is None:
    return
  T = j["targets"]
  k = T.index("log_k")
  rows = j["rows"]
  fig, ax = plt.subplots(figsize=(7.5, 3.2))
  y = np.arange(len(rows))[::-1]
  cols = [GRAY, C2, "#c9a227", C1, C4, C3]
  ax.barh(y, [r["r2"][k] for r in rows], color=cols[:len(rows)])
  for yy, r in zip(y, rows):
    ax.text(r["r2"][k] + 0.01, yy, f"{r['r2'][k]:.2f}", va="center", fontsize=8)
  ax.set_yticks(y, [r["features"] for r in rows], fontsize=8)
  ax.set_xlim(0, 1.08)
  ax.set_xlabel("test R2, blade stiffness (log k)")
  ax.set_title("Where the single-face absolute sensor's stiffness information comes from", fontsize=10)
  fig.tight_layout()
  fig.savefig(OUT / "abs1check.png", dpi=150)
  plt.close(fig)
  md("## abs1 / blade-stiffness check (ridge, test R2)", "", "| features | " + " | ".join(T) + " |",
     "|---" * (len(T) + 1) + "|")
  for r in rows:
    md(f"| {r['features']} | " + " | ".join(f"{v:.2f}" for v in r["r2"]) + " |")
  md("")


# ----------------------------------------------------------------------------------------------
def paired(rows, key, a, b):
  """Mean and sd of the per-seed difference b - a (episodes share disturbances by seed)."""
  A = {r["seed"]: r[key] for r in rows if r["cond"] == a}
  B = {r["seed"]: r[key] for r in rows if r["cond"] == b}
  d = np.array([B[s] - A[s] for s in A if s in B])
  return d.mean(), d.std(ddof=1) / np.sqrt(len(d)), len(d)


CONTROL = [("speed", "rms", 1000, "speed error rms (mm/s)", "Hold 0.12 m/s through the water"),
           ("feather", "jpm", 1, "energy per metre (J/m)", "Twist scale from estimated stiffness"),
           ("heading", "yaw_rms", 1, "heading error rms (deg)", "Heading hold, one blade 2-4x stiffer")]


def control_rows(name, tag=""):
  j = jload(f"control_{name}_diff{tag}.json")
  return j


def fig_control(plt):
  have = [(c, control_rows(c[0])) for c in CONTROL]
  have = [(c, r) for c, r in have if r]
  if not have:
    return
  fig, axes = plt.subplots(1, len(have), figsize=(4.2 * len(have), 3.6), squeeze=False)
  rng = np.random.default_rng(0)
  for a, ((name, key, scale, ylabel, title), rows) in zip(axes[0], have):
    conds = [c for c in COND_COLOR if any(r["cond"] == c for r in rows)]
    for x, c in enumerate(conds):
      v = np.array([r[key] for r in rows if r["cond"] == c]) * scale
      a.scatter(x + rng.uniform(-0.15, 0.15, len(v)), v, s=10, color=COND_COLOR[c], alpha=0.6)
      a.errorbar(x + 0.3, v.mean(), v.std(), fmt="o", color=INK, ms=5, capsize=3)
    a.set_xticks(range(len(conds)), conds)
    a.set_ylabel(ylabel)
    a.set_title(title, fontsize=10)
    if name == "heading":
      a.set_yscale("log")
  fig.tight_layout()
  fig.savefig(OUT / "control.png", dpi=150)
  plt.close(fig)
  for (name, key, scale, ylabel, title), rows in have:
    conds = [c for c in COND_COLOR if any(r["cond"] == c for r in rows)]
    keys = {"speed": ["rms", "bias", "power", "ground_speed"], "feather": ["speed", "power", "jpm", "lk_err"],
            "heading": ["yaw_rms", "yaw_max", "cross_track_water"]}[name]
    md(f"## Closed loop: {title} (mean +- sd over episodes)", "", "| condition | n | " + " | ".join(keys) + " |",
       "|---" * (len(keys) + 2) + "|")
    for c in conds:
      rr = [r for r in rows if r["cond"] == c]
      cells = []
      for k in keys:
        v = np.array([r[k] for r in rr if r.get(k) is not None], dtype=float)
        cells.append(f"{v.mean():.4g} +- {v.std():.2g}" if len(v) else "-")
      md(f"| {c} | {len(rr)} | " + " | ".join(cells) + " |")
    if "proprio" in conds and "pressure" in conds:
      m, se, n = paired(rows, key, "proprio", "pressure")
      md("", f"paired pressure - proprio, {key}: {m * scale:+.3g} +- {se * scale:.2g} (se, n={n})")
    md("")


# ----------------------------------------------------------------------------------------------
def fig_robust(plt):
  j = jload("robust.json")
  if j is None:
    return
  T = j["targets"]
  show = ["v_water", "v_lat", "log_k", "log_drag"]
  V = j["variants"]
  fluids = [v for v in V if v not in ("nominal", "nominal_200ep")]
  fig, ax = plt.subplots(1, 4, figsize=(18, 3.8))
  # a. retrained in each fluid (200 training episodes each; nominal matched in size)
  bars = ["nominal_200ep"] + fluids
  w = 0.8 / len(bars)
  for k, v in enumerate(bars):
    x = np.arange(len(show)) + (k - len(bars) / 2 + 0.5) * w
    r = V[v]["retrained"]
    gain = [r["both:diff"][T.index(t)] - r["proprio"][T.index(t)] for t in show]
    ax[0].bar(x, gain, w, color=[GRAY, C1, C2, C3, C4][k % 5], label="nominal" if v == "nominal_200ep" else v)
  ax[0].axhline(0, color=INK2, lw=0.8)
  ax[0].set_xticks(np.arange(len(show)), [TARGET_LABEL[t].replace(" ", "\n", 1) for t in show], fontsize=7)
  ax[0].set_ylabel("R2 gain from + differential")
  ax[0].set_title("Trained and tested in the same fluid", fontsize=10)
  ax[0].legend(fontsize=7)
  # b. trained on the nominal fluid, tested in the scaled one: speed-through-water error
  i = T.index("v_water")
  x = np.arange(len(fluids))
  for k, (f, c, lab) in enumerate((("proprio", C1, "proprio"), ("both:diff", C2, "+ differential"))):
    ax[1].bar(x + (k - 0.5) * 0.35, [1000 * V[v]["rmse_nominal_model"][f][i] for v in fluids], 0.35,
              color=c, label=lab)
  ax[1].set_xticks(x, fluids, fontsize=8)
  ax[1].set_ylabel("speed-through-water RMSE (mm/s)")
  ax[1].set_title("Trained on nominal fluid, tested in scaled fluid", fontsize=10)
  ax[1].legend(fontsize=7)
  # c. closed-loop speed hold with the fluid scaled, nominal estimators
  def speed_runs(tag_of):
    labels, data = [], []
    for v in ["nominal"] + fluids:
      rows = control_rows("speed", "" if v == "nominal" else tag_of(v))
      if not rows:
        continue
      labels.append(v)
      data.append({c: 1000 * np.array([r["rms"] for r in rows if r["cond"] == c]) for c in COND_COLOR})
    return labels, data

  def speed_bars(a, labels, data, title):
    for k, c in enumerate(["open", "proprio", "pressure", "oracle"]):
      xx = np.arange(len(labels)) + (k - 1.5) * 0.2
      m = [d[c].mean() if len(d[c]) else np.nan for d in data]
      sd = [d[c].std() if len(d[c]) else np.nan for d in data]
      a.bar(xx, m, 0.2, yerr=sd, color=COND_COLOR[c], label=c, capsize=2)
    a.set_xticks(np.arange(len(labels)), labels, fontsize=8)
    a.set_ylabel("speed error rms (mm/s)")
    a.set_title(title, fontsize=10)
    a.legend(fontsize=7)
  labels, data = speed_runs(lambda v: f"_{v}")
  speed_bars(ax[2], labels, data, "Speed hold, scaled fluid, nominal estimators")
  labels2, data2 = speed_runs(lambda v: f"_{v}_train_{v}")
  speed_bars(ax[3], labels2, data2, "Speed hold, scaled fluid, estimators retrained")
  ax[3].set_ylim(ax[2].get_ylim())
  fig.tight_layout()
  fig.savefig(OUT / "robustness.png", dpi=150)
  plt.close(fig)
  md("## Robustness: fluid coefficients scaled (ridge test R2)", "",
     "| fluid | trained on | features | " + " | ".join(show) + " | speed RMSE mm/s | speed bias mm/s |",
     "|---" * (len(show) + 5) + "|")
  for v in ["nominal_200ep"] + fluids:
    r = V[v]
    for mode in ("retrained", "nominal_model"):
      if mode not in r:
        continue
      for f in ("proprio", "both:diff"):
        if mode == "nominal_model":
          extra = f"{1000 * r['rmse_nominal_model'][f][i]:.0f} | {1000 * r['bias_nominal_model'][f][i]:+.0f}"
        elif v != "nominal_200ep":
          extra = f"{1000 * r['rmse'][f][i]:.1f} | -"
        else:
          extra = "- | -"
        md(f"| {'nominal (200 ep)' if v == 'nominal_200ep' else v} | "
           f"{'same fluid' if mode == 'retrained' else 'nominal fluid'} | {f} | "
           + " | ".join(f"{r[mode][f][T.index(t)]:.2f}" for t in show) + f" | {extra} |")
  md("")
  for lab, d in zip(labels, data):
    md(f"speed hold, fluid {lab}: " + ", ".join(
        f"{c} {d[c].mean():.1f} +- {d[c].std():.1f} mm/s" for c in ("open", "proprio", "pressure", "oracle") if len(d[c])))
  for lab, d in zip(labels2[1:], data2[1:]):
    md(f"speed hold, fluid {lab}, estimators retrained in that fluid: " + ", ".join(
        f"{c} {d[c].mean():.1f} +- {d[c].std():.1f} mm/s" for c in ("open", "proprio", "pressure", "oracle") if len(d[c])))
    rows = control_rows("speed", f"_{lab}_train_{lab}")
    m, se, n = paired(rows, "rms", "proprio", "pressure")
    md(f"  paired pressure - proprio: {1000 * m:+.1f} +- {1000 * se:.1f} mm/s (se, n={n})")
  for lab in labels[1:]:
    rows = control_rows("heading", f"_{lab}")
    if rows:
      md(f"heading hold, fluid {lab}: " + ", ".join(
          f"{c} {np.mean([r['yaw_rms'] for r in rows if r['cond'] == c]):.2f} deg" for c in COND_COLOR
          if any(r["cond"] == c for r in rows)))
  md("")


def main():
  import matplotlib
  matplotlib.use("Agg")
  import matplotlib.pyplot as plt
  dp.style(plt)
  for f in (fig_signal, fig_estimation, fig_placement, fig_abs1, fig_control, fig_robust):
    f(plt)
  tw = jload("twist_table.json")
  if tw:
    bs = sorted({r["bs"] for r in tw})
    ts = sorted({r["tsc"] for r in tw})
    md("## Twist table: speed m/s / J per m at the cruise cadence", "",
       "| blade stiffness | " + " | ".join(f"twist x{t}" for t in ts) + " |", "|---" * (len(ts) + 1) + "|")
    for b in bs:
      md(f"| {b} | " + " | ".join(f"{r['speed']:.3f} / {r['jpm']:.1f}" for t in ts
                                    for r in tw if r["bs"] == b and r["tsc"] == t) + " |")
    md("")
  (OUT / "summary.md").write_text("\n".join(MD) + "\n")
  print(f"wrote figures and {OUT / 'summary.md'}")


if __name__ == "__main__":
  main()
