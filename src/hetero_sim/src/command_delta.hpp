#pragma once
#include "tracking_cost.hpp"

namespace paper_model {
// Optional engineering extension. Augmented state = [previous base command, physical state].
class CommandDeltaCost final : public ocs2::StateInputCost {
  TrackingCost stage;
  double weight;
 public:
  CommandDeltaCost(const TrackingCost& base,double w):stage(base),weight(w) {
    if(!std::isfinite(w) || w<=0) throw std::invalid_argument("Invalid command delta weight");
  }
  CommandDeltaCost* clone() const override {return new CommandDeltaCost(*this);}
  double getValue(double t,const ocs2::vector_t& x,const ocs2::vector_t& u,
                  const ocs2::TargetTrajectories& targets,const ocs2::PreComputation& pre) const override {
    return stage.getValue(t,x.tail<12>(),u,targets,pre)+.5*weight*(u.head<3>()-x.head<3>()).squaredNorm();
  }
  ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation(
      double t,const ocs2::vector_t& x,const ocs2::vector_t& u,
      const ocs2::TargetTrajectories& targets,const ocs2::PreComputation& pre) const override {
    auto b=stage.getQuadraticApproximation(t,x.tail<12>(),u,targets,pre);
    auto q=ocs2::ScalarFunctionQuadraticApproximation::Zero(15,9);
    const Vec3 diff=u.head<3>()-x.head<3>();
    q.f=b.f+.5*weight*diff.squaredNorm();
    q.dfdx.tail<12>()=b.dfdx;
    q.dfdx.head<3>()=-weight*diff;
    q.dfdu=b.dfdu;
    q.dfdu.head<3>()+=weight*diff;
    q.dfdxx.bottomRightCorner<12,12>()=b.dfdxx;
    q.dfdxx.diagonal().head<3>().setConstant(weight);
    q.dfduu=b.dfduu;
    q.dfduu.diagonal().head<3>().array()+=weight;
    q.dfdux.rightCols<12>()=b.dfdux;
    q.dfdux.diagonal().head<3>().setConstant(-weight);
    return q;
  }
};
}
