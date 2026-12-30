#include "shadow_learner.hpp"
#include "online_learner.hpp"
#include <chrono>
#include <fstream>

namespace paper_model {
struct ShadowLearner::Impl {
  struct Update {
    int tick;
    double rho,gamma,norm,trace,us;
    Residual d,e;
  };
  struct Timing { int tick; double solve,policy,control; };
  struct Capture { int tick; std::size_t updates; double rho,us; };
  std::vector<Capture> captures;
  std::vector<std::pair<int,RolloutStats>> rollouts;
  static constexpr double prior=.1;
  OnlineLearner learner;
  const double persistence,beta;
  std::vector<Update> updates;
  std::vector<Timing> times;
  static ResidualGp make_model(const std::string& path,int factor) {
    if(factor!=1 && factor!=4 && factor!=16) throw std::invalid_argument("Expected noise multiplier 1,4,16");
    LearningScales scales(path);
    auto p=ResidualGp::prior(scales,4);
    scales.sigma0*=factor;
    return ResidualGp(scales,12,Parameters::Zero(),std::move(p));
  }
  Impl(const std::string& path,int factor,double lambda,double scale):learner(make_model(path,factor),prior),persistence(lambda),beta(scale) {
    if(!std::isfinite(beta) || beta<=0) throw std::invalid_argument("Invalid uncertainty_beta");
    if(!(lambda>0 && lambda<1)) throw std::invalid_argument("rho_persistence must be in (0,1)");
    updates.reserve(750);
    rollouts.reserve(750);
    captures.reserve(750);
    times.reserve(751);
  }
};
ShadowLearner::ShadowLearner(const std::string& path,int factor,double lambda,double beta):impl(new Impl(path,factor,lambda,beta)) {}
ShadowLearner::~ShadowLearner()=default;
LearningDiagnostics ShadowLearner::update(int tick,const LearningInput& s,const Residual& d) {
  if((!impl->updates.empty() && tick<=impl->updates.back().tick) ||
     (!impl->captures.empty() && tick<=impl->captures.back().tick))
    throw std::invalid_argument("Update must precede snapshot and occur once per transition");
  auto begin=std::chrono::steady_clock::now();
  auto& gp=impl->learner;
  const auto step=gp.update(s,d);
  const double us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count();
  impl->updates.push_back({tick,step.probability.rho,step.probability.gamma,gp.mean().norm(),
                           gp.covariance().trace(),us,d,step.innovation});
  return {d.norm(),step.innovation.norm(),step.probability.rho};
}
FrozenRollout ShadowLearner::freeze(int tick,double time,const State& x,const Observation& o) {
  const auto begin=std::chrono::steady_clock::now();
  const auto& updates=impl->updates;
  if((!impl->captures.empty() && tick<=impl->captures.back().tick) ||
     (!updates.empty() && tick!=updates.back().tick))
    throw std::invalid_argument("Expected current posterior before snapshot");
  const double rho=updates.empty()?Impl::prior:updates.back().rho;
  auto result=std::make_shared<const RolloutSnapshot>(RolloutSnapshot{
      tick,time,x,o,Impl::prior,rho,updates.size(),
      std::make_shared<const ResidualGp>(impl->learner.model()),impl->persistence,impl->beta});
  result->validate(time,x);
  const double us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count();
  impl->captures.push_back({tick,updates.size(),rho,us});
  return result;
}
void ShadowLearner::record_rollout(int tick,const RolloutStats& stats) {
  impl->rollouts.emplace_back(tick,stats);
}
void ShadowLearner::timing(int tick,double solve,double policy,double control) {
  impl->times.push_back({tick,solve,policy,control});
}
void ShadowLearner::save(const std::string& path) const {
  std::ofstream out;
  out.exceptions(std::ios::failbit|std::ios::badbit);
  out.precision(17);
  out.open(path+".online.csv");
  out<<"start_tick,rho,gamma,theta_norm,trace_p";
  for(int i=0;i<6;++i) out<<",d"<<i<<",e"<<i;
  out<<",learn_us\n";
  for(const auto& r:impl->updates) {
    out<<r.tick-physics_ticks_per_sample<<','<<r.rho<<','<<r.gamma<<','<<r.norm<<','<<r.trace;
    for(int i=0;i<6;++i) out<<','<<r.d[i]<<','<<r.e[i];
    out<<','<<r.us<<'\n';
  }
  out.close();
  out.open(path+".snapshots.csv");
  out<<"tick,updates,rho,freeze_us\n";
  for(const auto& r:impl->captures) out<<r.tick<<','<<r.updates<<','<<r.rho<<','<<r.us<<'\n';
  out.close();
  out.open(path+".rollouts.csv");
  out<<"tick,linearizations,final_nodes,evaluation_us,feature_span,mean_span,covariance_span,learned_flow_calls,learned_seed_nodes,learned_linearizations\n";
  for(const auto& [tick,r]:impl->rollouts)
    out<<tick<<','<<r.linearizations<<','<<r.final_nodes<<','<<r.evaluation_us<<','
       <<r.feature_span<<','<<r.mean_span<<','<<r.covariance_span<<','
       <<r.learned_flow_calls<<','<<r.learned_seed_nodes<<','<<r.learned_linearizations<<'\n';
  out.close();
  out.open(path+".rho.csv");
  out<<"tick,persistence";
  for(size_t i=0;i<ProbabilityHorizon{}.size();++i) out<<",rho"<<i;
  out<<'\n';
  for(const auto& [tick,r]:impl->rollouts) {
    out<<tick<<','<<r.persistence;
    for(double rho:r.probabilities) out<<','<<rho;
    out<<'\n';
  }
  out.close();
  out.open(path+".eta.csv");
  out<<"tick,node,beta,m,r,eta\n";
  for(const auto& [tick,r]:impl->rollouts)
    for(int i=0;i<r.final_nodes;++i) {
      const auto& gate=r.gates[i];
      out<<tick<<','<<i<<','<<r.beta<<','<<gate.magnitude<<','<<gate.radius<<','<<gate.eta<<'\n';
    }
  out.close();
  out.open(path+".timing.csv");
  out<<"tick,solve_us,policy_us,control_us\n";
  for(const auto& r:impl->times) out<<r.tick<<','<<r.solve<<','<<r.policy<<','<<r.control<<'\n';
  out.close();
}
}
