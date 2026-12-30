#include "../src/tracking_cost.hpp"
#include "../src/nominal_mpc.hpp"
#include <ocs2_core/PreComputation.h>
#include <ocs2_core/reference/TargetTrajectories.h>
#include <memory>
#include <iostream>
#include <random>

using namespace paper_model;

// Independent shortest-arc quaternion residual, with the simulator's reference generator.
Eigen::Matrix<double,6,1> reference_error(const Pose& actual, const Pose& target, double weight) {
  Eigen::Quaterniond q=Eigen::Quaterniond(actual.linear())*Eigen::Quaterniond(target.linear()).conjugate();
  if(q.w()<0) q.coeffs()*=-1;
  const double n=q.vec().norm();
  const double scale=n<1e-12 ? 2. : 2*std::atan2(n,q.w())/n;
  Eigen::Matrix<double,6,1> e;
  e<<actual.translation()-target.translation(),std::sqrt(weight)*scale*q.vec();
  return e;
}

int main(int argc,char** argv) {
  if(argc!=2) return 1;
  char error[1024]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[1],nullptr,error,sizeof(error)),mj_deleteModel);
  if(!model) throw std::runtime_error(error);
  Kinematics kin(model.get());
  std::mt19937 rng(44);
  std::uniform_real_distribution<double> draw(-1.,1.);
  const ocs2::PreComputation pre;
  const ocs2::TargetTrajectories targets;
  Input weights;
  weights<<.0005,.002,.010,.001,.001,.001,.001,.001,.001;
  double value_error=0,gradient_error=0,curvature_error=0;
  constexpr double step=1e-6;
  for(bool fixed:{false,true}) for(double weight:{0.,.2}) for(int i=0;i<32;++i) {
    State x;
    Input u;
    for(auto& v:x) v=draw(rng);
    for(auto& v:u) v=.3*draw(rng);
    x.tail<6>()=.5*(kin.lower+kin.upper)+.4*(kin.upper-kin.lower).cwiseProduct(x.tail<6>());
    Pose initial=kin.evaluate(x);
    double t=i==0 ? 0. : .23*i;
    if(i>0) {
      double angle=i==1 ? 1e-7 : (i==2 ? std::acos(-1.)-.001 : 2.8*draw(rng));
      initial.rotate(Eigen::AngleAxisd(angle,Vec3(1,-2,3).normalized()));
      initial.translation()+=Vec3(.04,-.12,.16);
    }
    NominalMpc reference;
    reference.start=initial.translation();
    reference.fixed_target=fixed;
    Pose goal=initial;
    goal.translation()=reference.reference(t);
    TrackingCost cost(kin,initial,fixed,weight);
    const auto q=cost.getQuadraticApproximation(t,x,u,targets,pre);
    auto value=[&](const State& state,const Input& input) {
      return cost.getValue(t,state,input,targets,pre);
    };
    auto residual=[&](const State& state) {return reference_error(kin.evaluate(state),goal,weight);};
    double expected=.5*(residual(x).squaredNorm()+u.dot(weights.cwiseProduct(u)));
    if(!std::isfinite(q.f) || !std::isfinite(value(x,u)) || !q.dfdxx.allFinite() ||
       !q.dfduu.allFinite() || !q.dfdux.allFinite() || !q.dfdx.allFinite() || !q.dfdu.allFinite()) return 2;
    value_error=std::max({value_error,std::abs(q.f-expected),std::abs(value(x,u)-expected)});
    PoseJac J;
    for(int j=0;j<12;++j) {
      State delta=step*State::Unit(j);
      J.col(j)=(residual(x+delta)-residual(x-delta))/(2*step);
      double g=(value(x+delta,u)-value(x-delta,u))/(2*step);
      gradient_error=std::max(gradient_error,std::abs(g-q.dfdx[j]));
    }
    for(int j=0;j<9;++j) {
      Input delta=step*Input::Unit(j);
      double g=(value(x,u+delta)-value(x,u-delta))/(2*step);
      gradient_error=std::max(gradient_error,std::abs(g-q.dfdu[j]));
    }
    curvature_error=std::max({curvature_error,(q.dfdxx-J.transpose()*J).norm(),
                              (q.dfduu-weights.asDiagonal().toDenseMatrix()).norm(),q.dfdux.norm()});
  }
  std::cout<<"128 cases, max value/gradient/Gauss-Newton errors: "
           <<value_error<<" "<<gradient_error<<" "<<curvature_error<<"\n";
  return value_error<1e-10 && gradient_error<1e-7 && curvature_error<1e-7 ? 0 : 3;
}
