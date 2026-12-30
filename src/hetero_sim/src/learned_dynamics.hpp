#pragma once
#include "candidate_rollout.hpp"
#include "paper_dynamics.hpp"

namespace paper_model {
// Eq. (34) is a discrete map. No additional dt or mixture probability here.
inline State learned_step(const State& x,const Input& u,const Response& response,
                          const GpPrediction& prediction,const Compensation& gate) {
  if(!(gate.eta>=0 && gate.eta<=1)) throw std::invalid_argument("Invalid compensation factor");
  return inject_increment(nominal_step(x,u,response),gate.eta*prediction.mean);
}

inline State learned_step(size_t i,const State& x,const Input& u,const Response& response,
                          CandidateRollout& rollout) {
  const auto& prediction=rollout.evaluate(i,x,u);
  return learned_step(x,u,response,prediction,prediction.gate);
}

// Equivalent flow only for the fixed 20 ms Euler transcription.
struct LearnedLinearization {
  State next,velocity;
  FlowDerivatives discrete,continuous;
  double eta;
};

LearnedLinearization linearize_learned(size_t i,const State& x,const Input& u,
                                      const Response& response,CandidateRollout& rollout);
}
