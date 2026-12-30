#pragma once
#include "rollout_snapshot.hpp"
#include <memory>
#include <string>

namespace paper_model {
struct LearningDiagnostics { double residual=0,innovation=0,rho=.1; };
class ShadowLearner {
  struct Impl;
  std::unique_ptr<Impl> impl;
 public:
  ShadowLearner(const std::string& scales,int multiplier,double persistence=default_rho_persistence,double beta=1.);
  ~ShadowLearner();
  LearningDiagnostics update(int tick,const LearningInput&,const Residual&);
  FrozenRollout freeze(int tick,double time,const State&,const Observation&);
  void record_rollout(int tick,const RolloutStats&);
  void timing(int tick,double solve_us,double policy_us,double control_us);
  void save(const std::string& path) const;
};
}
