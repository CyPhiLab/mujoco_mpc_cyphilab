// Headless replay of a recorded target path through the SpiRob Track task with the MJPC planner in
// the loop (synchronous: the simulation waits for each planning iteration).
//
// usage: spirob_track_replay TARGETS.txt OUT.csv [plan_every_steps=10] [threads=8]
//   TARGETS.txt: rows "t x y z" (sim time from the start, target position), held zero-order like the
//                live mocap target. The run lasts until the last row's time.
//   plan_every_steps: physics steps (1 ms) between planning iterations, i.e. the planning period.
//   The planner and its settings come from the task XML (agent_planner etc.).
// OUT.csv: t, tip xyz, target xyz, ctrl, per-plan wall time (s, on the steps where a plan ran).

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

namespace {
mjpc::Task* task;
void residual_callback(const mjModel* model, mjData* data, int stage) {
  if (stage == mjSTAGE_ACC) task->Residual(model, data, data->sensordata);
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "usage: " << argv[0]
              << " TARGETS.txt OUT.csv [plan_every_steps=10] [threads=8]\n";
    return 1;
  }
  int plan_every = argc > 3 ? std::atoi(argv[3]) : 10;
  int threads = argc > 4 ? std::atoi(argv[4]) : 8;

  std::vector<double> tt, tx;
  {
    std::ifstream in(argv[1]);
    double t, x, y, z;
    while (in >> t >> x >> y >> z) {
      tt.push_back(t);
      tx.insert(tx.end(), {x, y, z});
    }
  }
  if (tt.empty()) { std::cerr << "no targets read\n"; return 1; }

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

  int tip = mj_name2id(model, mjOBJ_SITE, "marker_seg_14_2");
  int mocap = model->body_mocapid[mj_name2id(model, mjOBJ_BODY, "target")];
  std::FILE* out = std::fopen(argv[2], "w");
  std::fprintf(out, "t,x,y,z,xd,yd,zd,u0,u1,u2,plan_wall\n");

  int steps = (int)std::ceil(tt.back() / model->opt.timestep);
  size_t k = 0;
  double plan_wall_total = 0;
  int plans = 0;
  auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < steps; i++) {
    while (k + 1 < tt.size() && tt[k + 1] <= data->time + 1e-9) k++;
    mju_copy3(data->mocap_pos + 3 * mocap, tx.data() + 3 * k);
    double plan_wall = 0;
    if (i % plan_every == 0) {
      agent.state.Set(model, data);
      auto p0 = std::chrono::steady_clock::now();
      agent.PlanIteration(&pool);
      plan_wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - p0).count();
      plan_wall_total += plan_wall;
      plans++;
    }
    agent.state.Set(model, data);
    agent.ActivePlanner().ActionFromPolicy(data->ctrl, agent.state.state().data(),
                                           agent.state.time(), /*use_previous=*/false);
    mj_step(model, data);
    if (i % 5 == 0 || plan_wall > 0) {
      const double* p = data->site_xpos + 3 * tip;
      const double* q = data->mocap_pos + 3 * mocap;
      std::fprintf(out, "%.4f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,%.5f\n", data->time, p[0],
                   p[1], p[2], q[0], q[1], q[2], data->ctrl[0], data->ctrl[1], data->ctrl[2],
                   plan_wall);
    }
    if (i % 5000 == 0)
      std::fprintf(stderr, "t %.1f  mean plan %.1f ms\n", data->time,
                   plans ? 1e3 * plan_wall_total / plans : 0.0);
  }
  double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  std::fclose(out);
  std::printf("sim %.1f s, wall %.1f s (%.3fx realtime); %d plans, mean %.1f ms each; "
              "real-time planning needs <= %.1f ms per plan\n",
              tt.back(), wall, tt.back() / wall, plans, 1e3 * plan_wall_total / plans,
              1e3 * plan_every * model->opt.timestep);
  mj_deleteData(data);
  mjcb_sensor = nullptr;
  return 0;
}
