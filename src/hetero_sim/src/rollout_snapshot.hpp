#pragma once
#include "learning_contract.hpp"
#include <memory>
#include <array>

namespace paper_model {
constexpr double default_rho_persistence=.95; // engineering value per 20 ms
using ProbabilityHorizon=std::array<double,51>;
inline ProbabilityHorizon forecast_rho(double rho,double prior,double lambda) {
  if(!(rho>=0 && rho<=1 && prior>0 && prior<1 && lambda>0 && lambda<1))
    throw std::invalid_argument("Invalid probability forecast parameters");
  ProbabilityHorizon result{};
  result[0]=rho;
  for(size_t i=1;i<result.size();++i)
    result[i]=prior+lambda*(result[i-1]-prior);
  return result;
}

struct Compensation { double magnitude,radius,eta; };
struct RolloutStats {
  std::array<Compensation,50> gates{};
  Eigen::Matrix<double,6,50> means=Eigen::Matrix<double,6,50>::Zero();
  Eigen::Matrix<double,21,50> candidates=Eigen::Matrix<double,21,50>::Zero();
  double beta=0;
  ProbabilityHorizon probabilities{};
  double persistence=0;
  int learned_flow_calls=0,learned_seed_nodes=0,learned_linearizations=0;
  double first_correction_mps=0;
  int linearizations=0, final_nodes=0;
  double evaluation_us=0, feature_span=0, mean_span=0, covariance_span=0;
};

class ResidualGp;
// One immutable measurement and posterior per solve, shared by all candidates.
struct RolloutSnapshot {
  int tick;
  double trajectory_time;
  State measured;
  Observation observation;
  double prior, rho;
  std::size_t updates;
  std::shared_ptr<const ResidualGp> model;

  double persistence=default_rho_persistence;
  double beta=1.; // configurable engineering value, not the proof bound

  void validate(double time,const State& x) const {
    if(!std::isfinite(beta) || beta<=0 || !(persistence>0 && persistence<1) || !model || !std::isfinite(trajectory_time) || !std::isfinite(time) ||
       std::abs(time-trajectory_time)>1e-8 || !measured.allFinite() || measured!=x ||
       !observation.allFinite() || !(prior>0 && prior<1) || !(rho>=0 && rho<=1))
      throw std::invalid_argument("Invalid or stale rollout snapshot");
  }
};
using FrozenRollout=std::shared_ptr<const RolloutSnapshot>;
}
