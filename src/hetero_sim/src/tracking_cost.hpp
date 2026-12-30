#pragma once
#include "selection_path.hpp"
#include <ocs2_core/cost/StateInputCost.h>

namespace paper_model {
class TrackingCost final : public ocs2::StateInputCost {
  Kinematics kin;
  Pose start;
  bool fixed,selection;
  double rotation_weight;
  Input effort;
  Eigen::Matrix<double,6,1> error(double t,const State& x,PoseJac* jac) const {
    const auto pose=kin.evaluate(x,jac);
    Vec3 goal=start.translation();
    if(selection) goal+=selection_offset(t);
    else if(!fixed) {
      const double phase=t*(2*std::acos(-1.)/5.);
      goal+=Vec3(-.2*t,.15*std::sin(phase),.15*(std::cos(phase)-1));
    }
    Eigen::Matrix<double,6,1> e;
    e.head<3>()=pose.translation()-goal;
    Eigen::AngleAxisd delta(pose.linear()*start.linear().transpose());
    const Vec3 phi=delta.axis()*delta.angle();
    e.tail<3>()=rotation_weight*phi;
    if(jac) {
      Eigen::Matrix3d cross;
      cross<<0,-phi.z(),phi.y(),phi.z(),0,-phi.x(),-phi.y(),phi.x(),0;
      double theta=delta.angle();
      double c=theta<1.e-4?1./12.:(1-.5*theta/std::tan(theta/2))/(theta*theta);
      jac->bottomRows<3>()=(rotation_weight*(Eigen::Matrix3d::Identity()-.5*cross+c*cross*cross)*jac->bottomRows<3>()).eval();
    }
    return e;
  }
 public:
  TrackingCost(const Kinematics& k,Pose initial,bool stationary,double ori,bool tune=false):
      kin(k),start(initial),fixed(stationary),selection(tune),rotation_weight(std::sqrt(ori)) {
    if(!std::isfinite(ori) || ori<0) throw std::invalid_argument("Invalid orientation weight");
    effort<<.0005,.002,.010,.001,.001,.001,.001,.001,.001;
  }
  TrackingCost* clone() const override {return new TrackingCost(*this);}
  double getValue(double t,const ocs2::vector_t& x,const ocs2::vector_t& w,const ocs2::TargetTrajectories&,const ocs2::PreComputation&) const override {
    return .5*(error(t,x,nullptr).squaredNorm()+w.dot(effort.cwiseProduct(w)));
  }
  ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation(double t,const ocs2::vector_t& x,const ocs2::vector_t& w,
                                      const ocs2::TargetTrajectories&,const ocs2::PreComputation&) const override {
    PoseJac J;
    auto e=error(t,x,&J);
    auto q=ocs2::ScalarFunctionQuadraticApproximation::Zero(12,9);
    Input ru=effort.cwiseProduct(w);
    q.f=.5*(e.squaredNorm()+w.dot(ru));
    q.dfdx=J.transpose()*e;
    q.dfdu=ru;
    // Gauss-Newton curvature of the weighted pose residual.
    q.dfdxx=J.transpose()*J;
    q.dfduu.diagonal()=effort;
    return q;
  }
};
} // namespace paper_model
