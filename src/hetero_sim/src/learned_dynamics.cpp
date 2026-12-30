#include "learned_dynamics.hpp"

namespace paper_model {
LearnedLinearization linearize_learned(size_t i,const State& x,const Input& u,
                                      const Response& response,CandidateRollout& rollout) {
  const auto candidate=rollout.derivatives(i,x,u);
  const auto& gp=candidate.gp;
  const auto& gate=candidate.gate;
  const auto& mu=gp.prediction.mean;
  LearnedLinearization out;
  out.eta=gate.gate.eta;
  out.next=learned_step(x,u,response,gp.prediction,gate.gate);
  // The nominal yaw derivative uses only the nominal translation velocity.
  out.velocity=flow(x,u,response);
  out.continuous=linearize_flow(x,out.velocity,response);
  out.velocity.head<6>()+=out.eta*mu/sample_period_s;
  out.continuous.state.topRows<6>()+=(out.eta*gp.dx.mean+mu*gate.dx)/sample_period_s;
  out.continuous.input.topRows<6>()+=(out.eta*gp.du.mean+mu*gate.du)/sample_period_s;
  out.discrete.state=sample_period_s*out.continuous.state;
  out.discrete.state.diagonal().array()+=1.;
  out.discrete.input=sample_period_s*out.continuous.input;
  if(!out.next.allFinite() || !out.velocity.allFinite() ||
     !out.continuous.state.allFinite() || !out.continuous.input.allFinite())
    throw std::runtime_error("Nonfinite learned dynamics linearization");
  return out;
}
}
