#pragma once
#include "paper_kinematics.hpp"
#include <memory>
#include "rollout_snapshot.hpp"

namespace paper_model {
struct Response {
  double height,pitch,tau_height,tau_pitch,tau_roll;
};
struct SolverResult {
  Input command;
  double max_bound_violation;
  double max_shooting_defect;
  bool shifted_warm_start;
  RolloutStats rollout{};
};
struct SafetyCost {
  Arm pose=(Arm()<<0.,.70,-1.35,0.,.35,0.).finished();
  Arm arm=Arm::Constant(.01);
  Input input=(Input()<<.0005,.002,.010,.001,.001,.001,.001,.001,.001).finished();
};
enum class PredictionMode { Nominal, Learned, Mixed };
class PaperSolver {
 public:
  PaperSolver(const Kinematics&, Response, const Pose& start, bool fixed_target,double orientation_weight,
              const SafetyCost& safety=SafetyCost{},double delta_weight=0.,bool tune=false);
  ~PaperSolver();
  SolverResult solve(double trajectory_time,const State&,FrozenRollout snapshot=nullptr,
                     PredictionMode mode=PredictionMode::Nominal,Vec3 previous=Vec3::Zero());
 private:
  struct Impl;
  std::unique_ptr<Impl> impl;
};
}
