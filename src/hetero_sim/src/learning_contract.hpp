#pragma once
#include "transition_contract.hpp"
#include <vector>

namespace paper_model {
constexpr int rff_count=64;
constexpr int rff_seed=44;
constexpr double kernel_width=.25;
using Observation=Eigen::Matrix<double,447,1>;
using LearningInput=Eigen::Matrix<double,468,1>;

// Policy::step stores ten frames per term, oldest first. Preview must not
// advance policy history. The first policy call replicates the current command
// into every command slot, so it cannot supply an independent observation.
inline Observation frozen_observation(const std::vector<float>& preview,bool has_history) {
  if(!has_history || preview.size()!=450)
    throw std::invalid_argument("Need a 450-value preview with prior policy history");
  constexpr int current_command=3*10+3*10+3*9;
  Observation o;
  for(int i=0;i<o.size();++i) o[i]=preview[i+(i>=current_command?3:0)];
  if(!o.allFinite()) throw std::invalid_argument("Nonfinite policy observation");
  return o;
}

inline LearningInput learning_input(const State& x,const Observation& o,const Input& u) {
  LearningInput s;
  s<<x,o,u;
  if(!s.allFinite()) throw std::invalid_argument("Invalid residual model input");
  return s;
}

// Eq. (3): Bd maps a discrete increment, not a velocity, into state space.
inline State inject_increment(State nominal_next,const Residual& increment) {
  if(!nominal_next.allFinite() || !increment.allFinite())
    throw std::invalid_argument("Invalid discrete residual");
  nominal_next.head<6>()+=increment;
  return nominal_next;
}
}
