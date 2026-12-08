// SpiRob task-space tracking: the tracked marker follows a mocap target.

#ifndef MJPC_TASKS_SPIROB_TRACK_SPIROB_TRACK_H_
#define MJPC_TASKS_SPIROB_TRACK_SPIROB_TRACK_H_

#include <memory>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>
#include "mjpc/task.h"

namespace mjpc {
class SpirobTrack : public Task {
 public:
  std::string Name() const override;
  std::string XmlPath() const override;

  class ResidualFn : public BaseResidualFn {
   public:
    explicit ResidualFn(const SpirobTrack* task) : BaseResidualFn(task) {}
    // ------- Residuals -------
    //   (0-2)  tip position - target position (mocap body "target")
    //   (3-5)  effort: ctrl above the least pull (ctrl - ctrl_min)
    //   (6-53) joint velocity
    void Residual(const mjModel* model, const mjData* data,
                  double* residual) const override;
  };

  SpirobTrack() : residual_(this) {}

  // Optional time-indexed reference (sim time t -> desired tip), e.g. a desired path for offline
  // planning. When set, the residual tracks it at the rollout's own time (so the planner previews the
  // path's future) instead of the mocap target. Set once before planning; read-only afterwards.
  static void SetReference(std::vector<double> t, std::vector<double> xyz);
  static bool ReferenceAt(double time, double* pos);  // false if no reference is set

 protected:
  std::unique_ptr<mjpc::ResidualFn> ResidualLocked() const override {
    return std::make_unique<ResidualFn>(this);
  }
  ResidualFn* InternalResidual() override { return &residual_; }

 private:
  ResidualFn residual_;
};
}  // namespace mjpc

#endif  // MJPC_TASKS_SPIROB_TRACK_SPIROB_TRACK_H_
