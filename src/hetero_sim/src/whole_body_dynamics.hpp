#pragma once
#include "motion_limits.hpp"
#include "paper_dynamics.hpp"
#include <ocs2_core/dynamics/SystemDynamicsBase.h>

namespace whole_body {
using Physical=paper_model::State;
using Input=Eigen::Matrix<double,10,1>;  // body vx, vy, yaw rate, pitch setpoint, arm rates
using Memory=Eigen::Vector4d;
inline constexpr int baseIndex=4, armIndex=10, stateDim=16;
using State=Eigen::Matrix<double,stateDim,1>;  // previous applied reference, then physical state
enum class Mode { Walk, Stance };
constexpr double dt=paper_model::sample_period_s;
// Reserve tracking headroom below the low-level pitch command limit.
constexpr double planned_pitch_limit=.13;

struct Parameters {
  paper_model::Response walk;
  double stance_pitch_tau;
  std::array<double,4> limits=magnitude;
  double plannedPitch=planned_pitch_limit;
  double reachWeight=0.;  // Optional WALK tracking regularizer.
  void useGuide() {
    plannedPitch=guide_planned_pitch;
    walk.height=.33;
    walk.pitch=0;
    limits=guide_magnitude;
  }
  static Parameters load(const std::string& path);
};

// OCS2 inputs represent the next feasible references. SQP candidate evaluations
// remain differentiable outside the box. Apply bounds when seeding or dispatching.
class Dynamics final : public ocs2::SystemDynamicsBase {
  Mode mode_;
  Parameters params_;
 public:
  Dynamics(Mode mode,Parameters params);
  Dynamics* clone() const override {return new Dynamics(*this);}
  Mode mode() const {return mode_;}
  State initialize(const Physical&,Memory applied) const;
  Input project(const State&,Input requested) const;
  State step(const State&,const Input& feasible) const;
  ocs2::vector_t computeFlowMap(double,const ocs2::vector_t&,const ocs2::vector_t&,
                                const ocs2::PreComputation&) override;
  ocs2::VectorFunctionLinearApproximation linearApproximation(
      double,const ocs2::vector_t&,const ocs2::vector_t&,const ocs2::PreComputation&) override;
 private:
  bool active(int i) const {return mode_==Mode::Walk ? i<3 : i==3;}
  State flow(const State&,const Input&) const;
};
}
