#!/usr/bin/env python3
"""Virtual pressure sensors on the compliant front flippers.

  python pressure_sensors.py check              # per-body fluid port == MuJoCo's qfrc_fluid
  python pressure_sensors.py signal             # Phase 0: signal size, sensor error, SNR table

Where the signal comes from
---------------------------
MuJoCo's ellipsoid fluid model gives one force and torque per geom; the compliant blade is 8
spanwise strips (shoulder{L,R}3_blade1..8) plus the rigid tip insert, so the model resolves the
spanwise load distribution but not the chordwise one. MuJoCo's Python bindings only expose the
summed generalized force (qfrc_fluid), so `FluidPort` re-implements mj_ellipsoidFluidModel
(engine_passive.c) per geom in numpy; `check` verifies it reproduces qfrc_fluid.

Pressure difference across the blade at a sensor site (segment s, chord coordinate xi):
  segment mean     dp_s = F_normal / A,  A = pi a b (planform of the segment's ellipsoid)
  chordwise shape  dp(xi) = dp_s * shape(x, alpha), x = distance from the instantaneous leading
                   edge / chord. Attached flow (|alpha| < 15 deg): thin-airfoil loading
                   (2/pi) sqrt((1-x)/x); separated (> 35 deg): uniform; blended in between.
                   The shape integrates to 1, so the mean stays MuJoCo's force. The shape is an
                   assumption (the sim has no chordwise information): chordwise placement
                   results depend on it, spanwise ones do not.
  face pressures   p(+n face) = -dp/2, p(-n face) = +dp/2 (antisymmetric; the common-mode
                   dynamic pressure is not in the model).
  hydrostatic      rho g depth of each face (the sim runs with gravity off, so it is added here).

Sensor types (SENSORS): an ideal differential sensor; a differential transducer ported to both
faces; two absolute (MS5837-class) sensors, one per face; one absolute sensor on one face. The
non-ideal types correct the hydrostatic head with the robot's own estimate of where the sensor
is: body depth sensor + attitude (IMU, with bias) + motor encoders, with the passive blade twist
unknown (the static, unloaded spring-chain shape is assumed). The residual of that correction is
usually the dominant error.
"""
import argparse
import dataclasses
import json
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import design_study as ds  # noqa: E402
import gait_study as gs  # noqa: E402

TURTLE_SIM = HERE.parents[3] / "turtle_simulator"
OUT = HERE / "results" / "pressure"
RHO = 1000.0
G0 = 9.81
DEPTH0 = 0.5  # m, depth of the body origin (only depth differences matter)
SWIM = np.array([0.0, -1.0, 0.0])  # the robot swims along -y

# ----------------------------------------------------------------------------------------------
# MuJoCo ellipsoid fluid model, per geom (numpy port of mj_ellipsoidFluidModel)
# ----------------------------------------------------------------------------------------------


class FluidPort:
  def __init__(self, model):
    self.m = model
    g = np.where(model.geom_fluid[:, 0] > 0)[0]
    self.gid = g
    self.body = model.geom_bodyid[g]
    self.root = model.body_rootid[self.body]
    s = model.geom_size[g].copy()  # mesh geoms: semi-axes of the inertia-equivalent ellipsoid
    self.size = s
    f = model.geom_fluid[g]
    self.coef, self.blunt, self.slender, self.angd, self.kutta, self.magnus = f[:, :6].T
    self.vmass, self.vinert = f[:, 6:9], f[:, 9:12]
    self.index = {int(gi): k for k, gi in enumerate(g)}
    # bodies with mass but no ellipsoid geom get MuJoCo's inertia-box model instead
    has = set(self.body.tolist())
    self.box = np.array([b for b in range(1, model.nbody)
                         if model.body_mass[b] >= 1e-15 and b not in has], dtype=int)
    if len(self.box):
      I, mb = model.body_inertia[self.box], model.body_mass[self.box][:, None]
      self.boxdim = np.sqrt(np.maximum(1e-15, I[:, [1, 0, 0]] + I[:, [2, 2, 1]] - I) / mb * 6.0)

  def box_forces(self, data):
    """World force and torque (at xipos) of the inertia-box fluid model, for self.box bodies."""
    b = self.box
    rho, mu = self.m.opt.density, self.m.opt.viscosity
    R = data.ximat[b].reshape(-1, 3, 3)
    cv = data.cvel[b]
    w, v = cv[:, :3], cv[:, 3:]
    r = data.xipos[b] - data.subtree_com[self.m.body_rootid[b]]
    v = v + np.cross(w, r) - self.m.opt.wind
    lw = np.einsum("gji,gj->gi", R, w)
    lv = np.einsum("gji,gj->gi", R, v)
    bx = self.boxdim
    diam = bx.mean(1)
    t = -np.pi * diam[:, None]**3 * mu * lw
    f = -3 * np.pi * diam[:, None] * mu * lv
    area = np.stack([bx[:, 1] * bx[:, 2], bx[:, 0] * bx[:, 2], bx[:, 0] * bx[:, 1]], 1)
    f = f - 0.5 * rho * area * np.abs(lv) * lv
    b4 = bx**4
    mom = np.stack([bx[:, 0] * (b4[:, 1] + b4[:, 2]), bx[:, 1] * (b4[:, 0] + b4[:, 2]),
                    bx[:, 2] * (b4[:, 0] + b4[:, 1])], 1)
    t = t - rho * mom * np.abs(lw) * lw / 64.0
    return np.einsum("gij,gj->gi", R, f), np.einsum("gij,gj->gi", R, t)

  def local_velocity(self, data):
    """6D velocity [ang, lin] of each fluid geom, in the geom frame, minus the current (wind)."""
    R = data.geom_xmat[self.gid].reshape(-1, 3, 3)
    cv = data.cvel[self.body]
    w, v = cv[:, :3], cv[:, 3:]
    r = data.geom_xpos[self.gid] - data.subtree_com[self.root]
    v = v + np.cross(w, r) - self.m.opt.wind
    lw = np.einsum("gji,gj->gi", R, w)
    lv = np.einsum("gji,gj->gi", R, v)
    return lw, lv, R

  def forces(self, data):
    """Local (geom-frame) torque and force on each fluid geom; also returns the local velocity."""
    rho, mu = self.m.opt.density, self.m.opt.viscosity
    w, v, R = self.local_velocity(data)
    s = self.size
    # added-mass forces (the acceleration term is disabled in MuJoCo)
    plin = rho * self.vmass * v
    pang = rho * self.vinert * w
    torque = np.cross(plin, v) + np.cross(pang, w)
    force = np.cross(plin, w)
    # viscous forces
    vol = 4 / 3 * np.pi * s.prod(1)
    dmax, dmin = s.max(1), s.min(1)
    dmid = s.sum(1) - dmax - dmin
    Amax = np.pi * dmax * dmid
    magnus = (self.magnus * rho * vol)[:, None] * np.cross(w, v)
    s12, s20, s01 = s[:, 1] * s[:, 2], s[:, 2] * s[:, 0], s[:, 0] * s[:, 1]
    pd = s12**4 * v[:, 0]**2 + s20**4 * v[:, 1]**2 + s01**4 * v[:, 2]**2
    pn = (s12 * v[:, 0])**2 + (s20 * v[:, 1])**2 + (s01 * v[:, 2])**2
    Aproj = np.pi * np.sqrt(pd / np.maximum(1e-15, pn))
    norm = np.stack([s12**2 * v[:, 0], s20**2 * v[:, 1], s01**2 * v[:, 2]], 1)
    speed = np.linalg.norm(v, axis=1)
    cosa = pn / np.maximum(1e-15, speed * pd)
    circ = (self.kutta * rho * cosa * Aproj)[:, None] * np.cross(norm, v)
    kutta = np.cross(circ, v)
    eqD = 2 / 3 * s.sum(1)
    lin_f = 3 * np.pi * eqD
    lin_t = np.pi * eqD**3
    Imax = 8 / 15 * np.pi * dmid * dmax**4
    II = np.stack([8 / 15 * np.pi * s[:, i] * np.maximum(s[:, (i + 1) % 3], s[:, (i + 2) % 3])**4
                   for i in range(3)], 1)
    mom = w * (self.angd[:, None] * II + self.slender[:, None] * (Imax[:, None] - II))
    drag_lin = mu * lin_f + rho * speed * (Aproj * self.blunt + self.slender * (Amax - Aproj))
    drag_ang = mu * lin_t + rho * np.linalg.norm(mom, axis=1)
    torque = torque - drag_ang[:, None] * w
    force = force + magnus + kutta - drag_lin[:, None] * v
    c = self.coef[:, None]
    parts = dict(kutta=c * kutta, drag=-c * drag_lin[:, None] * v, magnus=c * magnus,
                 added=c * np.cross(plin, w))
    return c * torque, c * force, v, w, R, parts

  def world(self, data):
    """World-frame force and torque on each fluid geom, applied at geom_xpos."""
    t, f, _, _, R, _ = self.forces(data)
    return np.einsum("gij,gj->gi", R, f), np.einsum("gij,gj->gi", R, t)

  def qfrc(self, data):
    import mujoco
    F, T = self.world(data)
    q = np.zeros(self.m.nv)
    for k in range(len(self.gid)):
      mujoco.mj_applyFT(self.m, data, F[k], T[k], data.geom_xpos[self.gid[k]], int(self.body[k]), q)
    if len(self.box):
      F, T = self.box_forces(data)
      for k, b in enumerate(self.box):
        mujoco.mj_applyFT(self.m, data, F[k], T[k], data.xipos[b], int(b), q)
    return q


# ----------------------------------------------------------------------------------------------
# Blade geometry and sensor sites
# ----------------------------------------------------------------------------------------------
SEGMENTS = 9  # 8 silicone strips + the rigid tip insert
CHORD = {"A": 0.7, "M": 0.0, "P": -0.7}  # chord coordinate xi: anterior edge +1, posterior -1
FOOTPRINT = 0.003  # m, sensor port radius (the chordwise shape is averaged over it)


def blade_bodies(side):
  tip = "flipper" if side == "L" else "flipper_2"
  return [f"shoulder{side}3_blade{i}" for i in range(1, 9)] + [tip]


@dataclasses.dataclass
class Site:
  name: str      # e.g. L4A = left flipper, segment 4, anterior
  side: str
  seg: int       # 1..9 (9 = tip insert)
  xi: float      # chord coordinate
  g: int         # index into FluidPort arrays
  ichord: int    # geom-frame axis indices
  ispan: int
  inorm: int
  sgn: float     # +1 if the geom's +chord axis points to the anterior edge


class Blades:
  """Sensor sites on both front blades (9 segments x 3 chord positions x 2 sides = 54)."""

  def __init__(self, model, port):
    import mujoco
    self.m, self.port = model, port
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    self.sites = []
    for side in "LR":
      for k, b in enumerate(blade_bodies(side)):
        bid = model.body(b).id
        gs_ = [g for g in port.gid if model.geom_bodyid[g] == bid]
        assert len(gs_) == 1, (b, gs_)
        g = port.index[int(gs_[0])]
        size = port.size[g]
        order = np.argsort(size)
        inorm, ispan, ichord = order  # thinnest = normal, longest = chord
        R = data.geom_xmat[port.gid[g]].reshape(3, 3)
        # anterior = towards the head at the neutral pose
        sgn = 1.0 if R[:, ichord] @ SWIM > 0 else -1.0
        for c, xi in CHORD.items():
          self.sites.append(Site(f"{side}{k + 1}{c}", side, k + 1, xi, g, ichord, ispan, inorm, sgn))
    self.names = [s.name for s in self.sites]
    self.g = np.array([s.g for s in self.sites])
    self.ic = np.array([s.ichord for s in self.sites])
    self.isp = np.array([s.ispan for s in self.sites])
    self.inr = np.array([s.inorm for s in self.sites])
    self.sgn = np.array([s.sgn for s in self.sites])
    self.xi = np.array([s.xi for s in self.sites])
    sz = port.size[self.g]
    ar = np.arange(len(self.sites))
    self.a_chord = sz[ar, self.ic]
    self.a_span = sz[ar, self.isp]
    self.a_norm = sz[ar, self.inr]
    self.area = np.pi * self.a_chord * self.a_span
    self.half_t = self.a_norm * np.sqrt(np.clip(1 - self.xi**2, 0.05, 1))
    # footprint quadrature in x (fraction of chord)
    self.fq = np.linspace(-1, 1, 9)[None, :] * (FOOTPRINT / (2 * self.a_chord))[:, None]

  def segment_index(self, seg_list=None, sides="LR", chords="AMP"):
    return [i for i, s in enumerate(self.sites)
            if s.side in sides and s.name[-1] in chords and (seg_list is None or s.seg in seg_list)]

  def evaluate(self, data, F=None):
    """True hydrodynamic pressure difference at every site plus face positions (world)."""
    port = self.port
    t, f, v, w, R, _ = port.forces(data) if F is None else F
    ar = np.arange(len(self.sites))
    g = self.g
    fn = f[g, self.inr]
    dp_mean = fn / self.area
    # local velocity of the segment centre relative to the water, geom frame
    vc = v[g, self.ic] * self.sgn  # >0: moving towards the anterior edge
    vn = v[g, self.inr]
    alpha = np.degrees(np.arctan2(np.abs(vn), np.abs(vc)))
    # distance from the instantaneous leading edge, as a fraction of chord
    x = np.where(vc >= 0, (1 - self.xi) / 2, (1 + self.xi) / 2)[:, None] + self.fq
    x = np.clip(x, 1e-3, 1 - 1e-3)
    attached = (2 / np.pi * np.sqrt((1 - x) / x)).mean(1)
    blend = np.clip((alpha - 15.0) / 20.0, 0, 1)
    shape = (1 - blend) * attached + blend * 1.0
    dp = dp_mean * shape
    # site and face positions in the world
    Rg = R[g]
    chord_ax = Rg[ar, :, self.ic] * self.sgn[:, None]
    n_ax = Rg[ar, :, self.inr]
    centre = data.geom_xpos[port.gid[g]] + chord_ax * (self.xi * self.a_chord)[:, None]
    z_top = centre[:, 2] + n_ax[:, 2] * self.half_t  # +n face
    z_bot = centre[:, 2] - n_ax[:, 2] * self.half_t
    return dict(dp=dp, dp_mean=dp_mean, alpha=alpha, z_top=z_top, z_bot=z_bot, fn=fn,
                speed=np.sqrt(vc**2 + vn**2))


# ----------------------------------------------------------------------------------------------
# Sensor hardware models
# ----------------------------------------------------------------------------------------------
@dataclasses.dataclass
class SensorSpec:
  name: str
  kind: str          # ideal | diff | abs2 | abs1
  noise: float       # Pa rms per channel
  lsb: float         # Pa
  fs: float          # Hz (sim runs at 200 Hz)
  tau: float         # s, first-order bandwidth limit
  label: str = ""


SENSORS = {
    # A noise-free differential sensor at the sim rate: the upper bound.
    "ideal": SensorSpec("ideal", "ideal", 0.0, 0.0, 200.0, 0.0, "ideal differential"),
    # Wet/wet differential piezoresistive MEMS ported to both faces (order of magnitude for
    # +-2.5 kPa parts with a 16-bit ADC): low noise, fast, sees only rho g t cos(tilt).
    "diff": SensorSpec("diff", "diff", 3.0, 0.5, 200.0, 0.002, "differential transducer"),
    # Two absolute sensors (MS5837-02BA class, high oversampling: ~2-3 Pa rms, ~50 Hz with
    # temperature interleaved), one per face.
    "abs2": SensorSpec("abs2", "abs2", 2.5, 1.6, 50.0, 0.01, "2 x absolute (MS5837-class)"),
    # One absolute sensor on the +n face only; dp inferred as -2 (p - hydrostatic estimate).
    "abs1": SensorSpec("abs1", "abs1", 2.5, 1.6, 50.0, 0.01, "1 x absolute (MS5837-class)"),
}


@dataclasses.dataclass
class Estimation:
  """Errors in the robot's estimate of where the sensors are (for the hydrostatic correction)."""
  depth_noise: float = 0.0003   # m rms, body depth sensor (MS5837 on the shell)
  att_bias: float = 0.5         # deg rms per episode, IMU roll / pitch bias
  att_noise: float = 0.2        # deg rms per sample
  blade_known: bool = False     # True: passive blade twist measured (e.g. strain / hall sensors)


class SensorBank:
  """Runs every sensor type on every site. `step` is called once per sim step with the true
  site evaluation; returns a dict of measured dp per sensor type (held between samples)."""

  def __init__(self, model, blades, dt, specs=None, est=None, rng=None):
    import mujoco
    self.m, self.bl, self.dt = model, blades, dt
    self.specs = [SENSORS[s] for s in (specs or SENSORS)]
    self.est = est or Estimation()
    self.rng = rng or np.random.default_rng(0)
    self.shadow = mujoco.MjData(model)
    n = len(blades.sites)
    self.state = {s.name: dict(filt=None, hfilt=None, held=np.zeros(n), t_next=0.0) for s in self.specs}
    self.att_bias = np.radians(self.est.att_bias) * self.rng.standard_normal(2)
    # passive twist prior: static series springs, joint_i = q3 * (1/k_i) / sum(1/k)
    self.prior = {}
    for side in "LR":
      js = [model.joint(f"shoulder{side}3_twist{i}") for i in range(1, 9)]
      kj = np.array([model.jnt_stiffness[j.id] for j in js])
      tn = [t for t in range(model.ntendon) if f"{side}3" in (model.tendon(t).name or "")]
      kt = model.tendon_stiffness[tn[0]] if tn else kj[-1]
      comp = 1 / kj
      frac = comp / (comp.sum() + 1 / kt)
      self.prior[side] = ([j.qposadr[0] for j in js], frac, model.joint(f"shoulder{side}3").qposadr[0])
    self.root = model.body(ds.ROOT).id
    self.z_hat = None

  def _estimate_z(self, data, qpos):
    """Robot's estimate of the face heights: true joint encoders, noisy depth and attitude,
    blade twist from the static prior unless measured."""
    import mujoco
    sh = self.shadow
    sh.qpos[:] = qpos
    if not self.est.blade_known:
      for side, (adr, frac, q3) in self.prior.items():
        sh.qpos[adr] = qpos[q3] * frac
    mujoco.mj_kinematics(self.m, sh)
    ev = self.bl.evaluate_positions(sh)
    c = data.xpos[self.root]
    rx, ry = self.att_bias + np.radians(self.est.att_noise) * self.rng.standard_normal(2)
    dz_depth = self.est.depth_noise * self.rng.standard_normal()
    out = {}
    for key in ("z_top", "z_bot", "x_top", "y_top", "x_bot", "y_bot"):
      out[key] = ev[key]
    # small-angle attitude error about the body origin: dz = ry * dx - rx * dy
    for face in ("top", "bot"):
      dx = out[f"x_{face}"] - c[0]
      dy = out[f"y_{face}"] - c[1]
      out[f"z_{face}"] = out[f"z_{face}"] + ry * dx - rx * dy + dz_depth
    return out

  def step(self, data, ev, qpos):
    """The hydrostatic correction is time-aligned with each sensor: the robot's estimate of the
    face depths goes through the same first-order filter and sample instants as the sensor."""
    t = data.time
    zh = self._estimate_z(data, qpos)
    dp = ev["dp"]
    p_top = -dp / 2 + RHO * G0 * (DEPTH0 - ev["z_top"])
    p_bot = dp / 2 + RHO * G0 * (DEPTH0 - ev["z_bot"])
    h_top = RHO * G0 * (DEPTH0 - zh["z_top"])
    h_bot = RHO * G0 * (DEPTH0 - zh["z_bot"])
    out = {}
    for s in self.specs:
      st = self.state[s.name]
      if s.kind == "ideal":
        out[s.name] = dp.copy()
        continue
      if s.kind in ("abs2", "abs1"):
        raw, hyd = np.stack([p_top, p_bot]), np.stack([h_top, h_bot])
      else:
        raw, hyd = (p_bot - p_top)[None], (h_bot - h_top)[None]
      if st["filt"] is None:
        st["filt"], st["hfilt"] = raw.copy(), hyd.copy()
      a = self.dt / (s.tau + self.dt) if s.tau > 0 else 1.0
      st["filt"] = st["filt"] + a * (raw - st["filt"])
      st["hfilt"] = st["hfilt"] + a * (hyd - st["hfilt"])
      if t >= st["t_next"] - 1e-9:
        st["t_next"] = t + 1.0 / s.fs
        meas = st["filt"] + s.noise * self.rng.standard_normal(st["filt"].shape)
        if s.lsb > 0:
          meas = np.round(meas / s.lsb) * s.lsb
        c = meas - st["hfilt"]
        if s.kind == "diff":
          est = c[0]
        elif s.kind == "abs2":
          est = c[1] - c[0]
        else:  # abs1: only the +n face; antisymmetric loading assumed
          est = -2.0 * c[0]
        st["held"] = est
      out[s.name] = st["held"].copy()
    return out


def _evaluate_positions(self, data):
  port = self.port
  g = self.g
  ar = np.arange(len(self.sites))
  Rg = data.geom_xmat[port.gid[g]].reshape(-1, 3, 3)
  chord_ax = Rg[ar, :, self.ic] * self.sgn[:, None]
  n_ax = Rg[ar, :, self.inr]
  centre = data.geom_xpos[port.gid[g]] + chord_ax * (self.xi * self.a_chord)[:, None]
  top = centre + n_ax * self.half_t[:, None]
  bot = centre - n_ax * self.half_t[:, None]
  return dict(z_top=top[:, 2], z_bot=bot[:, 2], x_top=top[:, 0], y_top=top[:, 1],
              x_bot=bot[:, 0], y_bot=bot[:, 1])


Blades.evaluate_positions = _evaluate_positions


# ----------------------------------------------------------------------------------------------
# Models and episodes
# ----------------------------------------------------------------------------------------------
def make_model(design="xw540_3s", mode="locked", blade_scale=None, fluid_scale=None):
  """mode: locked (shell translates only), yaw (translation + heading), free."""
  d = ds.DESIGNS[design]
  if blade_scale is not None:
    d = dataclasses.replace(d, blade_scale=blade_scale)
  xml, acts = ds.build(d)
  joint = {
      "locked": '<joint name="slide_x" type="slide" axis="1 0 0"/>'
                '<joint name="slide_y" type="slide" axis="0 1 0"/>'
                '<joint name="slide_z" type="slide" axis="0 0 1"/>',
      "yaw": '<joint name="slide_x" type="slide" axis="1 0 0"/>'
             '<joint name="slide_y" type="slide" axis="0 1 0"/>'
             '<joint name="slide_z" type="slide" axis="0 0 1"/>'
             '<joint name="yaw" type="hinge" axis="0 0 1"/>',
  }
  if mode in joint:
    xml, n = re.subn(r'<joint name="world_frame_to_base" type="free"[^>]*/>', joint[mode], xml)
    assert n == 1
  model = ds.compile_xml(xml, locked=False)
  for i in range(model.nu):
    model.actuator_ctrllimited[i] = 0
  if fluid_scale:  # dict: blunt, slender, ang, kutta, magnus -> multiplier
    cols = dict(blunt=1, slender=2, ang=3, kutta=4, magnus=5)
    for k, v in fluid_scale.items():
      model.geom_fluid[:, cols[k]] *= v
  return model, acts, d


def best_gait(name):
  """Gait knobs saved by design_study.py search (results/design_study/<name>.json)."""
  rec = json.loads((ds.OUT / f"{name}.json").read_text())
  return rec["best"]["x"]


_BIO = None


def gait_table(knobs, turtle_sim=TURTLE_SIM):
  global _BIO
  if _BIO is None:
    _BIO = gs.biological_table(turtle_sim)
  b, jm, _ = _BIO
  return gs.gait_table(b, jm, knobs["yaw"], knobs["roll"], knobs.get("twist", 0.0),
                       knobs.get("shift", 0.0))


class Gait:
  """Open-loop stroke generator with per-stroke knobs. `knobs` may change at stroke
  boundaries (closed-loop controllers do that). Extra knobs:
     turn   left/right stroke asymmetry: L2 x (1 + turn), R2 x (1 - turn)
     twist_scale, roll_scale   multipliers on the base knobs."""

  def __init__(self, model, acts, d, knobs):
    self.model, self.acts, self.d = model, acts, d
    self.cmat = np.array([a["coef"] for a in acts])
    self.set(knobs)

  def set(self, knobs):
    self.knobs = dict(knobs)
    k = dict(knobs)
    k["roll"] = k["roll"] * k.get("roll_scale", 1.0)
    k["twist"] = k.get("twist", 0.0) * k.get("twist_scale", 1.0)
    tab = gait_table(k)
    turn = k.get("turn", 0.0)
    if turn:
      tab = tab.copy()
      tab[:, 1] *= 1 + turn  # shoulderL2 (stroke)
      tab[:, 4] *= 1 - turn  # shoulderR2
    jt = ds.joint_targets(tab, self.d)
    self.jt = jt
    self.ctab = jt @ self.cmat.T
    self.period = gs.BASE_PERIOD / k["cadence"]

  def ctrl(self, phase):
    x = (phase % 1.0) * gs.N
    i = int(x)
    f = x - i
    return (1 - f) * self.ctab[i % gs.N] + f * self.ctab[(i + 1) % gs.N]


def init_pose(model, d, gait, data):
  import mujoco
  for k, a in enumerate(ds.JOINTS):
    data.qpos[model.joint(a).qposadr[0]] = gait.jt[0, k]
  mujoco.mj_forward(model, data)


class Recorder:
  """Collects per-step ground truth, proprioception and sensor readings."""

  def __init__(self, model, acts, blades, bank, keep_sites=None):
    self.m, self.bl, self.bank = model, blades, bank
    self.root = model.body(ds.ROOT).id
    self.jq = [model.joint(n).qposadr[0] for n in ds.JOINTS]
    self.jv = [model.joint(n).dofadr[0] for n in ds.JOINTS]
    self.eta = np.array([a["eta"] for a in acts])
    sb = {s: [model.body(b).id for b in blade_bodies(s)] for s in "LR"}
    self.side_idx = {s: [k for k, b in enumerate(blades.port.body) if b in sb[s]] for s in "LR"}
    self.rows = {k: [] for k in ("t", "phase", "q", "dq", "tau", "pos", "vel", "acc", "gyro",
                                  "heading", "wind", "thrust", "dp_true", "dp_mean", "alpha")}
    self.meas = {s.name: [] for s in bank.specs} if bank else {}
    self._prev_v = None
    # passive blade twist (sum of the 8 spring joints per side): ground truth for a measured-
    # deflection comparison (pressure_estimation.py abs1check)
    try:
      self.tw = [[model.joint(f"shoulder{s}3_twist{i}").qposadr[0] for i in range(1, 9)] for s in "LR"]
      self.rows["twist"] = []
    except KeyError:
      self.tw = None

  def __call__(self, data, phase, ev, port_world):
    m = self.m
    r = self.rows
    r["t"].append(data.time)
    r["phase"].append(phase)
    r["q"].append(data.qpos[self.jq].copy())
    r["dq"].append(data.qvel[self.jv].copy())
    r["tau"].append(data.actuator_force / self.eta)
    com = data.subtree_com[self.root].copy()
    r["pos"].append(com)
    v = data.cvel[self.root][3:].copy()  # linear velocity at subtree com (world)
    r["vel"].append(v)
    r["acc"].append(data.cacc[self.root][3:].copy())
    r["gyro"].append(data.cvel[self.root][:3].copy())
    R = data.xmat[self.root].reshape(3, 3)
    fwd = R @ SWIM
    r["heading"].append(np.arctan2(fwd[0], -fwd[1]))
    r["wind"].append(m.opt.wind.copy())
    F, _ = port_world
    r["thrust"].append(np.concatenate([F[self.side_idx[s]].sum(0) for s in "LR"]))
    r["dp_true"].append(ev["dp"])
    r["dp_mean"].append(ev["dp_mean"])
    r["alpha"].append(ev["alpha"])
    if self.tw is not None:
      r["twist"].append([data.qpos[a].sum() for a in self.tw])

  def add_meas(self, meas):
    for k, v in meas.items():
      self.meas[k].append(v)

  def arrays(self):
    out = {k: np.array(v) for k, v in self.rows.items()}
    out.update({f"meas_{k}": np.array(v) for k, v in self.meas.items()})
    return out


def run(model, acts, d, knobs, duration, wind=(0, 0, 0), controller=None, sensors=True,
        est=None, seed=0, specs=None, check=False, push=None, max_strokes=None):
  """One episode. controller(rec_arrays_so_far, stroke_index, gait) -> new knobs or None,
  called at each stroke boundary. wind: water current (world, m/s), constant or a function of
  time. push: external force on the shell (world, N): a constant
  vector, or a function of time (unknown drag / tether / payload disturbance)."""
  import mujoco
  wind_fn = wind if callable(wind) else None
  model.opt.wind[:] = wind_fn(0.0) if wind_fn else wind
  data = mujoco.MjData(model)
  gait = Gait(model, acts, d, knobs)
  init_pose(model, d, gait, data)
  port = FluidPort(model)
  blades = Blades(model, port)
  rng = np.random.default_rng(seed)
  bank = SensorBank(model, blades, model.opt.timestep, specs, est, rng) if sensors else None
  rec = Recorder(model, acts, blades, bank)
  env = ds.Envelope(model, acts)
  mujoco.set_mjcb_control(env)
  phase, stroke = 0.0, 0
  err = 0.0
  root = model.body(ds.ROOT).id
  try:
    while data.time < duration - 1e-9:
      if push is not None:
        data.xfrc_applied[root, :3] = push(data.time) if callable(push) else push
      if wind_fn:
        model.opt.wind[:] = wind_fn(data.time)
      data.ctrl[:] = gait.ctrl(phase)
      q_pre = data.qpos.copy()  # the state the post-step kinematic fields refer to
      mujoco.mj_step(model, data)
      if not np.isfinite(data.qpos).all():
        return None
      # after mj_step the kinematic / velocity fields are those of the pre-step state, the same
      # state qfrc_fluid was computed at
      Fl = port.forces(data)
      if check:
        q = port.qfrc(data)
        err = max(err, np.abs(q - data.qfrc_fluid).max() / max(1e-9, np.abs(data.qfrc_fluid).max()))
      ev = blades.evaluate(data, Fl)
      R = Fl[4]
      Fw = (np.einsum("gij,gj->gi", R, Fl[1]), None)
      rec(data, stroke + phase, ev, Fw)
      if bank:
        rec.add_meas(bank.step(data, ev, q_pre))
      phase += model.opt.timestep / gait.period
      if phase >= 1.0:
        phase -= 1.0
        stroke += 1
        if max_strokes is not None and stroke >= max_strokes:
          break
        if controller is not None:
          new = controller(rec, stroke, gait)
          if new is not None:
            gait.set(new)
  finally:
    mujoco.set_mjcb_control(None)
  out = rec.arrays()
  out["names"] = blades.names
  out["check_err"] = err
  out["mass"] = float(model.body_subtreemass[rec.root])
  return out


# ----------------------------------------------------------------------------------------------
# CLI
# ----------------------------------------------------------------------------------------------
def cmd_check(args):
  import mujoco
  model, acts, d = make_model(args.design, "free")
  knobs = best_gait(args.gait)
  res = run(model, acts, d, knobs, 3.0, wind=(0.03, 0.05, 0.0), sensors=False, check=True)
  print(f"free body, 3 s, current (0.03, 0.05, 0) m/s: max relative |qfrc_port - qfrc_fluid| = "
        f"{res['check_err']:.2e}")
  assert res["check_err"] < 1e-6
  # the blade normal-force integral equals the blade force (segment means are consistent)
  model, acts, d = make_model(args.design, "locked")
  data = mujoco.MjData(model)
  port = FluidPort(model)
  bl = Blades(model, port)
  print(f"{len(bl.sites)} sites; segment planform areas (cm^2): "
        + " ".join(f"{a * 1e4:.1f}" for a in bl.area[::3][:9]))
  # motors idle in a current: the shell drifts towards the current speed
  model.opt.wind[:] = (0, 0.1, 0)
  mujoco.mj_forward(model, data)
  for _ in range(int(20 / model.opt.timestep)):
    mujoco.mj_step(model, data)
  v = data.cvel[model.body(ds.ROOT).id][3:]
  print(f"idle in a 0.1 m/s current for 20 s: shell velocity {np.round(v, 4)} (-> 0.1 along y)")


def stroke_bins(phase, x, nb=32):
  """Average x (T x ...) into nb phase bins per stroke: returns (strokes, nb, ...)."""
  s = np.floor(phase).astype(int)
  b = np.minimum(((phase % 1.0) * nb).astype(int), nb - 1)
  ns = s.max() + 1
  out = np.full((ns, nb) + x.shape[1:], np.nan)
  for i in range(ns):
    for j in range(nb):
      m = (s == i) & (b == j)
      if m.any():
        out[i, j] = x[m].mean(0)
  return out


def cmd_signal(args):
  """Phase 0: signal size per site, sensor error per type, sensitivity to a head current."""
  OUT.mkdir(parents=True, exist_ok=True)
  model, acts, d = make_model(args.design, "locked")
  knobs = best_gait(args.gait)
  strokes = args.strokes
  period = gs.BASE_PERIOD / knobs["cadence"]
  dur = strokes * period
  runs = {}
  # a uniform steady current does not change the flow relative to a free-swimming body
  # (Galilean invariance); the sensitivity to speed through the water is measured with an
  # external drag / tow force instead
  for label, wind, push in (("still", (0, 0, 0), None), ("current", (0, args.dU, 0), None),
                            ("drag", (0, 0, 0), (0, args.push, 0)), ("tow", (0, 0, 0), (0, -args.push, 0))):
    runs[label] = run(model, acts, d, knobs, dur, wind=wind, seed=1, push=push)
    v = runs[label]["vel"][:, 1] - runs[label]["wind"][:, 1]
    print(f"{label:8s}: speed through water {-v[len(v) // 3:].mean():.4f} m/s")
  sw = {k: -(runs[k]["vel"][:, 1] - runs[k]["wind"][:, 1])[len(runs[k]["vel"]) // 3:].mean() for k in runs}
  inv = np.abs(runs["current"]["dp_true"][-200:] - runs["still"]["dp_true"][-200:]).max()
  print(f"head current {args.dU} m/s: max change of any site's dp after settling = {inv:.2e} Pa")
  r = runs["still"]
  names = r["names"]
  keep = r["phase"] >= 2  # skip the start-up strokes
  ph = r["phase"][keep]
  true = r["dp_true"][keep]
  table = []
  specs = list(SENSORS)
  # sensitivity of the stroke-phase pattern to the current (speed through water)
  pat = {k: stroke_bins(runs[k]["phase"][runs[k]["phase"] >= 2] - 2,
                        runs[k]["dp_true"][runs[k]["phase"] >= 2]) for k in runs}
  dv = sw["tow"] - sw["drag"]
  sens = (np.nanmean(pat["tow"], 0) - np.nanmean(pat["drag"], 0)) / dv  # Pa per m/s of water speed
  for i, n in enumerate(names):
    row = dict(site=n, p2p=float(np.ptp(true[:, i])), rms=float(true[:, i].std()),
               peak=float(np.abs(true[:, i]).max()),
               alpha_med=float(np.median(r["alpha"][keep][:, i])),
               sens_rms=float(np.sqrt(np.nanmean(sens[:, i]**2))))
    for s in specs:
      e = r[f"meas_{s}"][keep][:, i] - true[:, i]
      row[f"err_{s}"] = float(np.sqrt(np.mean(e**2)))
      # matched filter: current change resolvable from one stroke of this one sensor
      eb = stroke_bins(ph - 2, e[:, None])[:, :, 0]
      sv = sens[:, i]
      proj = (eb @ sv) / max(1e-12, sv @ sv)
      row[f"dU_{s}"] = float(np.sqrt(np.mean(proj**2)))  # m/s (bias + noise)
    table.append(row)
  summary = dict(design=args.design, gait=args.gait, knobs=knobs, period=period, push=args.push,
                 dv=float(dv), current_invariance_pa=float(inv),
                 speed_still=float(-runs["still"]["vel"][len(runs["still"]["vel"]) // 3:, 1].mean()),
                 sensors={k: dataclasses.asdict(v) for k, v in SENSORS.items()},
                 estimation=dataclasses.asdict(Estimation()), sites=table)
  path = OUT / f"signal_{args.gait}.json"
  path.write_text(json.dumps(summary, indent=1))
  np.savez_compressed(OUT / f"signal_{args.gait}.npz", phase=r["phase"], dp=r["dp_true"],
                      alpha=r["alpha"], names=names, sens=sens,
                      **{f"meas_{s}": r[f"meas_{s}"] for s in specs})
  print(f"\n{'site':5s} {'p2p':>6s} {'rms':>5s} {'alpha':>5s} {'dp/dU':>6s} | "
        + " ".join(f"{'err_' + s:>9s}" for s in specs) + " | "
        + " ".join(f"{'dU_' + s:>8s}" for s in specs))
  for row in table:
    if row["site"][0] != "L":
      continue
    print(f"{row['site']:5s} {row['p2p']:6.0f} {row['rms']:5.0f} {row['alpha_med']:5.0f} {row['sens_rms']:6.0f} | "
          + " ".join(f"{row['err_' + s]:9.1f}" for s in specs) + " | "
          + " ".join(f"{row['dU_' + s]:8.3f}" for s in specs))
  print(f"wrote {path}")


def main():
  p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  p.add_argument("--design", default="xw540_3s")
  p.add_argument("--gait", default="xw540_3s_e0.12", help="saved design_study result for the gait knobs")
  sub = p.add_subparsers(dest="cmd", required=True)
  sub.add_parser("check")
  s = sub.add_parser("signal")
  s.add_argument("--strokes", type=int, default=8)
  s.add_argument("--dU", type=float, default=0.05, help="head current for the invariance check [m/s]")
  s.add_argument("--push", type=float, default=0.3, help="drag / tow force for the sensitivity [N]")
  args = p.parse_args()
  {"check": cmd_check, "signal": cmd_signal}[args.cmd](args)


if __name__ == "__main__":
  main()
