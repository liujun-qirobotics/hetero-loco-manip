#pragma once
#include "learned_dynamics.hpp"
#include "tracking_cost.hpp"

namespace paper_model {
// Shared by the cost and dynamics clones during a single-threaded SQP solve.
struct SolveContext : CandidateRollout {
  bool learned=false,mixed=false;
  State measured=State::Zero();
  double weight(size_t i) const { return mixed?stats().probabilities.at(i):0.; }
  double cost_weight(double t) const { return mixed?weight(index_at(t)):0.; }
};

// Eq. (39): keep the current measurement fixed throughout the horizon.
// Angular coordinates use the continuous local branch of the shooting states.
inline State conservative_step(const State& measured,const State& x,const Input& u) {
  State next=measured;
  next.tail<6>()=x.tail<6>()+sample_period_s*u.tail<6>();
  return next;
}
inline State mixed_step(const State& learned,const State& measured,double rho) {
  State next=learned;
  next.head<6>()=(1-rho)*learned.head<6>()+rho*measured.head<6>();
  return next;
}
inline void mix_linearization(LearnedLinearization& l,const State& measured,
                              const State& x,double rho) {
  l.next=mixed_step(l.next,measured,rho);
  l.discrete.state.topRows<6>()*=1-rho;
  l.discrete.input.topRows<6>()*=1-rho;
  l.velocity.head<6>()=(l.next.head<6>()-x.head<6>())/sample_period_s;
  l.continuous.state.topRows<6>()=l.discrete.state.topRows<6>();
  l.continuous.state.topLeftCorner<6,6>().diagonal().array()-=1.;
  l.continuous.state.topRows<6>()/=sample_period_s;
  l.continuous.input.topRows<6>()=l.discrete.input.topRows<6>()/sample_period_s;
}

class MixedCost final : public ocs2::StateInputCost {
  TrackingCost normal;
  std::shared_ptr<SolveContext> context;
  SafetyCost safe;
 public:
  MixedCost(const Kinematics& kin,Pose initial,bool fixed,double ori,
            std::shared_ptr<SolveContext> c,const SafetyCost& params,bool tune=false)
      :normal(kin,initial,fixed,ori,tune),context(std::move(c)),safe(params) {
    if(!safe.pose.allFinite() || (safe.pose.array()<kin.lower.array()).any() ||
       (safe.pose.array()>kin.upper.array()).any() || !safe.arm.allFinite() ||
       safe.arm.minCoeff()<0 || !safe.input.allFinite() || safe.input.minCoeff()<=0)
      throw std::invalid_argument("Invalid conservative posture or cost weights");
  }
  MixedCost* clone() const override {return new MixedCost(*this);}
  double getValue(double t,const ocs2::vector_t& x,const ocs2::vector_t& u,
                  const ocs2::TargetTrajectories& targets,const ocs2::PreComputation& pre) const override {
    const double rho=context->cost_weight(t);
    const double tracking=normal.getValue(t,x,u,targets,pre);
    if(rho==0) return tracking;
    const Arm e=x.tail<6>()-safe.pose;
    return (1-rho)*tracking+.5*rho*(e.dot(safe.arm.cwiseProduct(e))+u.dot(safe.input.cwiseProduct(u)));
  }
  ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation(
      double t,const ocs2::vector_t& x,const ocs2::vector_t& u,
      const ocs2::TargetTrajectories& targets,const ocs2::PreComputation& pre) const override {
    auto q=normal.getQuadraticApproximation(t,x,u,targets,pre);
    const double rho=context->cost_weight(t);
    if(rho==0) return q;
    const Arm e=x.tail<6>()-safe.pose, qe=safe.arm.cwiseProduct(e);
    const Input ru=safe.input.cwiseProduct(u);
    q.f=(1-rho)*q.f+.5*rho*(e.dot(qe)+u.dot(ru));
    q.dfdx*=1-rho;
    q.dfdx.tail<6>()+=rho*qe;
    q.dfdu*=1-rho;
    q.dfdu+=rho*ru;
    q.dfdxx*=1-rho;
    q.dfdxx.bottomRightCorner<6,6>().diagonal()+=rho*safe.arm;
    q.dfduu*=1-rho;
    q.dfduu.diagonal()+=rho*safe.input;
    q.dfdux*=1-rho;
    return q;
  }
};
}
