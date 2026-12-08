// Offline MJPC plan of a feasible SpiRob tip trajectory along a desired path (SpiRob Track task).
// The desired path is set as the task's time-indexed reference, so every rollout previews the path's
// future. At each control tick (every CONTROL_STEPS physics steps) the planner runs ITERS planning
// iterations from the current state, the policy's command at that time is held over the whole tick
// (zero-order hold, so the command sequence replays exactly on any plant with the same physics), and
// the simulation advances. Runs synchronously: wall time is whatever planning needs.
//
// usage: spirob_track_plan PATH.txt OUT.csv [control_steps=20] [threads=8] [iters=1]
//        spirob_track_plan PATH.txt --stdio [control_steps=20] [threads=8] [iters=1]
//   --stdio: planner only, for an external plant (e.g. another MuJoCo version). Per tick, read one line
//   "time qpos[nq] qvel[nv]" from stdin, plan from that state and write "u0 u1 u2" to stdout.
//   Ends at EOF.
//   PATH.txt: rows "t x y z" (desired tip, t from 0). The plan covers [0, last t].
// OUT.csv, one row per tick plus a final row: t, tip xyz, desired xyz, u0..u2 (held from t over the
//   next tick; nan on the final row), plan_wall (s), qpos0..qpos{nq-1}.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include "mjpc/agent.h"
#include "mjpc/task.h"
#include "mjpc/threadpool.h"
#include "mjpc/utilities.h"
#include "mjpc/tasks/tasks.h"
#include "mjpc/tasks/spirob_track/spirob_track.h"

namespace {
mjpc::Task* task;
void residual_callback(const mjModel* model, mjData* data, int stage) {
  if (stage == mjSTAGE_ACC) task->Residual(model, data, data->sensordata);
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "usage: " << argv[0] << " PATH.txt OUT.csv [control_steps=20] [threads=8] [iters=1]\n";
    return 1;
  }
  int control_steps = argc > 3 ? std::atoi(argv[3]) : 20;
  int threads = argc > 4 ? std::atoi(argv[4]) : 8;
  int iters = argc > 5 ? std::atoi(argv[5]) : 1;

  std::vector<double> rt, rx;
  {
    std::ifstream in(argv[1]);
    double t, x, y, z;
    while (in >> t >> x >> y >> z) { rt.push_back(t); rx.insert(rx.end(), {x, y, z}); }
  }
  if (rt.empty()) { std::cerr << "no path rows read\n"; return 1; }
  double t_end = rt.back();
  mjpc::SpirobTrack::SetReference(rt, rx);

  mjpc::Agent agent;
  agent.SetTaskList(mjpc::GetTasks());
  agent.gui_task_id = agent.GetTaskIdByName("SpiRob Track");
  auto load = agent.LoadModel();
  mjModel* model = load.model.get();
  if (!model) { std::cerr << load.error << "\n"; return 1; }
  mjData* data = mj_makeData(model);
  mj_resetDataKeyframe(model, data, mj_name2id(model, mjOBJ_KEY, "home"));
  mj_forward(model, data);

  agent.estimator_enabled = false;
  agent.Initialize(model);
  agent.Allocate();
  agent.Reset(data->ctrl);
  agent.plan_enabled = true;
  task = agent.ActiveTask();
  mjcb_sensor = &residual_callback;
  mjpc::ThreadPool pool(threads);

  if (std::string(argv[2]) == "--stdio") {
    std::vector<double> buf(1 + model->nq + model->nv);
    double u[3], plan_total = 0;
    int k = 0;
    while (true) {
      for (double& v : buf)
        if (!(std::cin >> v)) goto done;
      data->time = buf[0];
      mju_copy(data->qpos, buf.data() + 1, model->nq);
      mju_copy(data->qvel, buf.data() + 1 + model->nq, model->nv);
      mju_copy(data->ctrl, u, k ? model->nu : 0);
      mj_forward(model, data);
      agent.state.Set(model, data);
      auto p0 = std::chrono::steady_clock::now();
      for (int i = 0; i < iters; i++) agent.PlanIteration(&pool);
      plan_total += std::chrono::duration<double>(std::chrono::steady_clock::now() - p0).count();
      agent.state.Set(model, data);
      agent.ActivePlanner().ActionFromPolicy(u, agent.state.state().data(), agent.state.time(), false);
      for (int i = 0; i < model->nu; i++)
        u[i] = mju_clip(u[i], model->actuator_ctrlrange[2 * i], model->actuator_ctrlrange[2 * i + 1]);
      std::printf("%.10g %.10g %.10g\n", u[0], u[1], u[2]);
      std::fflush(stdout);
      if (++k % 50 == 0)
        std::fprintf(stderr, "t %5.2f  plan %.0f ms/tick\n", data->time, 1e3 * plan_total / k);
    }
  done:
    std::fprintf(stderr, "stdio planner: %d ticks, %.0f ms planning per tick\n", k,
                 k ? 1e3 * plan_total / k : 0.0);
    mj_deleteData(data);
    mjcb_sensor = nullptr;
    return 0;
  }

  int tip = mj_name2id(model, mjOBJ_SITE, "marker_seg_14_2");
  int mocap = model->body_mocapid[mj_name2id(model, mjOBJ_BODY, "target")];
  std::FILE* out = std::fopen(argv[2], "w");
  std::fprintf(out, "t,x,y,z,xd,yd,zd,u0,u1,u2,plan_wall");
  for (int i = 0; i < model->nq; i++) std::fprintf(out, ",q%d", i);
  std::fprintf(out, "\n");
  auto row = [&](const double* u, double plan_wall) {
    // after mj_step, site_xpos still holds the pre-step kinematics; recompute them for the current qpos
    // (kinematics only: no effect on the simulation state)
    mj_kinematics(model, data);
    double goal[3];
    mjpc::SpirobTrack::ReferenceAt(data->time, goal);
    const double* p = data->site_xpos + 3 * tip;
    std::fprintf(out, "%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.4f", data->time, p[0], p[1],
                 p[2], goal[0], goal[1], goal[2], u[0], u[1], u[2], plan_wall);
    for (int i = 0; i < model->nq; i++) std::fprintf(out, ",%.17g", data->qpos[i]);
    std::fprintf(out, "\n");
  };

  int ticks = (int)std::lround(t_end / (control_steps * model->opt.timestep));
  double u[3], plan_total = 0;
  auto t0 = std::chrono::steady_clock::now();
  for (int k = 0; k < ticks; k++) {
    mjpc::SpirobTrack::ReferenceAt(data->time, data->mocap_pos + 3 * mocap);  // display only
    agent.state.Set(model, data);
    auto p0 = std::chrono::steady_clock::now();
    for (int i = 0; i < iters; i++) agent.PlanIteration(&pool);
    double pw = std::chrono::duration<double>(std::chrono::steady_clock::now() - p0).count();
    plan_total += pw;
    agent.state.Set(model, data);
    agent.ActivePlanner().ActionFromPolicy(u, agent.state.state().data(), agent.state.time(),
                                           /*use_previous=*/false);
    for (int i = 0; i < model->nu; i++)
      u[i] = mju_clip(u[i], model->actuator_ctrlrange[2 * i], model->actuator_ctrlrange[2 * i + 1]);
    row(u, pw);
    for (int s = 0; s < control_steps; s++) {
      mju_copy(data->ctrl, u, model->nu);
      mj_step(model, data);
    }
    if (k % 50 == 0)
      std::fprintf(stderr, "t %5.2f  plan %.0f ms/tick  wall %.0f s\n", data->time,
                   1e3 * plan_total / (k + 1),
                   std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  }
  double nanu[3] = {NAN, NAN, NAN};
  row(nanu, 0);
  std::fclose(out);
  double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  std::printf("planned %.2f s in %.0f s wall (%.4fx realtime); %d ticks of %.0f ms, %.0f ms planning per tick\n",
              t_end, wall, t_end / wall, ticks, 1e3 * control_steps * model->opt.timestep,
              1e3 * plan_total / ticks);
  mj_deleteData(data);
  mjcb_sensor = nullptr;
  return 0;
}
