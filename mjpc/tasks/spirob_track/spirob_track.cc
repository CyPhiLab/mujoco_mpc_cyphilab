#include "mjpc/tasks/spirob_track/spirob_track.h"

#include <algorithm>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

#include <mujoco/mujoco.h>
#include "mjpc/utilities.h"

namespace mjpc {

namespace {
std::vector<double> ref_t, ref_xyz;
}  // namespace

void SpirobTrack::SetReference(std::vector<double> t, std::vector<double> xyz) {
  ref_t = std::move(t);
  ref_xyz = std::move(xyz);
}

// Linear interpolation, held constant before the first and after the last sample.
bool SpirobTrack::ReferenceAt(double time, double* pos) {
  if (ref_t.empty()) return false;
  size_t n = ref_t.size();
  if (time <= ref_t[0]) { mju_copy3(pos, ref_xyz.data()); return true; }
  if (time >= ref_t[n - 1]) { mju_copy3(pos, ref_xyz.data() + 3 * (n - 1)); return true; }
  size_t k = std::upper_bound(ref_t.begin(), ref_t.end(), time) - ref_t.begin() - 1;
  double a = (time - ref_t[k]) / (ref_t[k + 1] - ref_t[k]);
  for (int j = 0; j < 3; j++)
    pos[j] = (1 - a) * ref_xyz[3 * k + j] + a * ref_xyz[3 * (k + 1) + j];
  return true;
}

// SPIROB_TRACK_XML: an alternative task file (absolute path), e.g. task.xml with planner or cost overrides
// written next to it (so its relative includes still resolve).
std::string SpirobTrack::XmlPath() const {
  const char* alt = std::getenv("SPIROB_TRACK_XML");
  if (alt && *alt) return alt;
  return GetModelPath("spirob_track/task.xml");
}
std::string SpirobTrack::Name() const { return "SpiRob Track"; }

void SpirobTrack::ResidualFn::Residual(const mjModel* model, const mjData* data,
                                       double* residual) const {
  int counter = 0;

  // tip position - target
  const double* tip = SensorByName(model, data, "tip_position");
  double goal[3];
  if (!ReferenceAt(data->time, goal)) {
    int target = mj_name2id(model, mjOBJ_BODY, "target");
    mju_copy3(goal, data->mocap_pos + 3 * model->body_mocapid[target]);
  }
  mju_sub3(residual + counter, tip, goal);
  counter += 3;

  // effort above the least pull (ctrlrange is [-1.9, -0.1]: more negative = more pull)
  for (int i = 0; i < model->nu; i++) {
    double lo = model->actuator_ctrlrange[2 * i + 1];  // the least pull
    residual[counter++] = data->ctrl[i] - lo;
  }

  // joint velocity
  mju_copy(residual + counter, data->qvel, model->nv);
  counter += model->nv;

  CheckSensorDim(model, counter);
}

}  // namespace mjpc
