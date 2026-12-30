#pragma once
#include "paper_kinematics.hpp"
#include <memory>

namespace paper_model {
struct Response {
  double height,pitch,tau_height,tau_pitch,tau_roll;
};
struct SolverResult {
  Input command;
  double max_bound_violation;
  double max_shooting_defect;
  bool shifted_warm_start;
};
class PaperSolver {
 public:
  PaperSolver(const Kinematics&, Response, const Pose& start, bool fixed_target,double orientation_weight,
              double delta_weight=0.,bool tune=false);
  ~PaperSolver();
  SolverResult solve(double trajectory_time,const State&,Vec3 previous=Vec3::Zero());
 private:
  struct Impl;
  std::unique_ptr<Impl> impl;
};
}
