# SpiRob Track

Task-space tracking for tendon_clf's SpiRob (`CyPhiLab/tendon_clf`). The model is tendon_clf's exact model,
`external/spirob_mujoco/models/spirob.xml` with three tendon motors. The tracked point is `marker_seg_14_2`, and
`home` is tendon_clf's rest pose.

Cost terms, with weights in `task.xml` (user sensors, also tunable in the GUI):
- tip position minus the mocap `target` (weight 100);
- effort above the least pull (0.01);
- joint velocity (0.001).

Defaults: predictive sampling, 1 s horizon, 32 samples. The task can also follow a time-indexed reference path
instead of the mocap target (used by the tools below).

Used by tendon_clf's planning benchmark (`planning/plan_mjpc.py`, see `planning/README.md` there) to plan dynamically
feasible tip trajectories offline.

## Build (MuJoCo 4.1.0)

The task's model is copied at build time from a tendon_clf checkout, `../tendon_clf` by default; set the CMake cache
variable `SPIROB_TRACK_TENDON_CLF_DIR` to use another. Its `external/spirob_mujoco` submodule must be initialised.

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DMJPC_BUILD_GRPC_SERVICE=OFF
cmake --build build -j8 --target spirob_track_plan spirob_track_replay mjpc
```

Extra flags used on zach-home (Ubuntu, GCC 15, no X11 or GL dev headers; cmake and ninja from `uvx --from 'cmake<4'`):
- `-DCMAKE_C_FLAGS=-Wno-error=discarded-qualifiers`: MuJoCo 4.1 trips GCC 15's warning-as-error.
- `-DCMAKE_CXX_FLAGS=-DGLFW_INCLUDE_NONE`.
- `-DGLFW_BUILD_X11=OFF -DGLFW_BUILD_WAYLAND=OFF`: headless only. Leave these out on a desktop with X11 dev
  packages to get the `mjpc` GUI.

## Tools

- `spirob_track_plan PATH.txt OUT.csv [control_steps=20] [threads=8] [iters=1]` plans along a reference path ("t x y z"
  rows, zero-order hold) and writes tip, target, tendon commands and states. With `--stdio` in place of `OUT.csv`, it
  plans from states sent on stdin. Set `SPIROB_TRACK_XML` to use an alternative task file (planner and cost
  overrides; `plan_mjpc.py --set` writes one).
- `spirob_track_replay TARGETS.txt OUT.csv [plan_every_steps] [threads]` is a headless replay of a target path with the
  planner in the loop.
- GUI: `build/bin/mjpc --task="SpiRob Track"`. Drag the red target with a double-click, then Ctrl + right-drag.

Planning speed with 8 threads: about 250 ms per 20 ms tick, about 0.075× real time.

## Notes

- **MuJoCo pin:** 3.2.3 → 4.1.0 (`86d5b44`). The old pin can't load the model, which uses tendon `armature`, and MuJoCo
  4.0 changed the physics, so plans made with 3.x don't replay on tendon_clf's 4.1 plant. The upgrade's API fixes
  touch the planners, agent, utilities, `simulate.cc` and a few tasks.
- **rubik:** MuJoCo 4.x rewrote its cube model, so the 3.3.1 cube model is vendored in `../rubik/cube_model`.
- **Tasks failing for reasons unrelated to the upgrade** (same on the old pin):
  - `spirob` needs a `../spirob_mujoco` checkout;
  - `crab_swimming` is missing STL meshes;
  - `particle` defines body `goal` twice.
- **Replay precision:** plans replay bitwise on tendon_clf's pip-wheel MuJoCo except for rare sub-mm differences after
  contact. They come from rounding between this `-O3`/LTO build and the wheel's build.
