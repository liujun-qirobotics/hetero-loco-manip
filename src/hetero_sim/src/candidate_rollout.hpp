#pragma once
#include "rollout_snapshot.hpp"
#include "residual_gp.hpp"
#include "uncertainty_gate.hpp"
#include <array>
#include <chrono>

namespace paper_model {
// Shared by OCS2's clones in the single-threaded SQP solver. Index by
// shooting time: an SQP iteration may revisit the same node with new x,u.
struct CandidatePrediction : GpPrediction {
  double rho;
  Compensation gate;
};
struct CandidateLinearization {
  GpLinearization gp;
  GateLinearization gate;
};
class CandidateRollout {
  FrozenRollout frozen_;
  UncertaintyGate gate_;
  std::array<CandidatePrediction,50> nodes_;
  RolloutStats stats_;
 public:
  void begin(FrozenRollout frozen) {
    frozen_=std::move(frozen);
    stats_={};
    if(frozen_) {
      if(!frozen_->model) throw std::invalid_argument("Missing GP");
      gate_.configure(frozen_->model->reference_covariance(),frozen_->beta);
      stats_.beta=frozen_->beta;
      stats_.persistence=frozen_->persistence;
      stats_.probabilities=forecast_rho(frozen_->rho,frozen_->prior,frozen_->persistence);
    }
  }
  size_t index_at(double time) const {
    if(!frozen_) throw std::logic_error("Missing frozen model");
    const double index=(time-frozen_->trajectory_time)/sample_period_s;
    if(!std::isfinite(index) || index<-.00001 || index>49.00001 ||
       std::abs(index-std::round(index))>1e-5)
      throw std::invalid_argument("Off-grid SQP candidate");
    return static_cast<size_t>(std::round(index));
  }
  void linearize(double time,const State& x,const Input& u) {
    if(!frozen_) return;
    evaluate(index_at(time),x,u);
    ++stats_.linearizations;
  }
  const CandidatePrediction& evaluate(size_t i,const State& x,const Input& u) {
    if(!frozen_ || !frozen_->model || i>=nodes_.size())
      throw std::invalid_argument("Missing posterior or invalid node");
    const auto start=std::chrono::steady_clock::now();
    const auto gp=frozen_->model->predict(learning_input(x,frozen_->observation,u));
    nodes_[i]={gp,stats_.probabilities[i],gate_.evaluate(gp.mean,gp.epistemic)};
    stats_.evaluation_us+=std::chrono::duration<double,std::micro>(
        std::chrono::steady_clock::now()-start).count();
    return nodes_[i];
  }
  const CandidatePrediction& flow_node(double time,const State& x,const Input& u) {
    ++stats_.learned_flow_calls;
    return evaluate(index_at(time),x,u);
  }
  const CandidatePrediction& seed_node(size_t i,const State& x,const Input& u) {
    ++stats_.learned_seed_nodes;
    return evaluate(i,x,u);
  }
  CandidateLinearization derivatives(size_t i,const State& x,const Input& u) {
    if(!frozen_ || !frozen_->model || i>=nodes_.size())
      throw std::invalid_argument("Missing posterior or invalid node");
    const auto start=std::chrono::steady_clock::now();
    CandidateLinearization out;
    out.gp=frozen_->model->linearize(learning_input(x,frozen_->observation,u));
    out.gate=gate_.linearize(out.gp);
    nodes_[i]={out.gp.prediction,stats_.probabilities[i],out.gate.gate};
    stats_.evaluation_us+=std::chrono::duration<double,std::micro>(
        std::chrono::steady_clock::now()-start).count();
    ++stats_.linearizations;
    ++stats_.learned_linearizations;
    return out;
  }
  const CandidatePrediction& final_node(size_t i,const State& x,const Input& u) {
    if(i!=static_cast<size_t>(stats_.final_nodes)) throw std::logic_error("Incomplete rollout");
    const auto& p=evaluate(i,x,u);
    stats_.gates[i]=p.gate;
    stats_.means.col(i)=p.mean;
    stats_.candidates.col(i)<<x,u;
    if(i==0) stats_.first_correction_mps=p.gate.eta*p.mean.head<3>().norm()/sample_period_s;
    ++stats_.final_nodes;
    stats_.feature_span=std::max(stats_.feature_span,(p.phi-nodes_[0].phi).norm());
    stats_.mean_span=std::max(stats_.mean_span,(p.mean-nodes_[0].mean).norm());
    stats_.covariance_span=std::max(stats_.covariance_span,(p.epistemic-nodes_[0].epistemic).norm());
    return p;
  }
  const RolloutStats& stats() const { return stats_; }
};
}
