#include "../src/paper_constraints.hpp"
#include <ocs2_core/cost/QuadraticStateInputCost.h>
#include <ocs2_core/dynamics/LinearSystemDynamics.h>
#include <ocs2_core/initialization/DefaultInitializer.h>
#include <ocs2_oc/synchronized_module/ReferenceManager.h>
#include <ocs2_sqp/SqpSolver.h>
#include <iostream>
#include <limits>

using namespace paper_model;

void check(bool ok,const char* message) {
  if(!ok) throw std::runtime_error(message);
}

// Drive every channel beyond its limit in a convex problem using the same
// constraint collections and HPIPM adapter as the nonlinear controller.
void stress(const Kinematics& kin,double sign,bool near_stop) {
  using namespace ocs2;
  OptimalControlProblem problem;
  matrix_t B=matrix_t::Zero(12,9);
  B.bottomRightCorner<6,6>().setIdentity();
  problem.dynamicsPtr=std::make_unique<LinearSystemDynamics>(matrix_t::Zero(12,12),B);
  problem.costPtr->add("saturate",std::make_unique<QuadraticStateInputCost>(
      matrix_t::Zero(12,12),matrix_t::Identity(9,9)));
  add_constraints(problem,kin);
  State x=State::Zero();
  x.tail<6>()=.5*(kin.lower+kin.upper);
  Arm stop=sign>0?kin.upper:kin.lower;
  if(near_stop) x.tail<6>()=stop-Arm::Constant(sign*.03);
  TargetTrajectories target({0.,sample_period_s},{x,x},{Input::Constant(sign*4),Input::Zero()});
  sqp::Settings settings;
  settings.dt=sample_period_s;
  settings.nThreads=1;
  settings.enableLogging=false;
  settings.useFeedbackPolicy=false;
  settings.integratorType=SensitivityIntegratorType::EULER;
  settings.hpipmSettings.hpipmMode=hpipm_mode::ROBUST;
  settings.hpipmSettings.iter_max=100;
  SqpSolver solver(settings,problem,DefaultInitializer(9));
  solver.setReferenceManager(std::make_shared<ReferenceManager>(target));
  solver.run(0,x,1.);
  auto result=solver.primalSolution(1.);
  check(result.stateTrajectory_.size()==51 && result.inputTrajectory_.size()>=50,"horizon");
  for(int i=0;i<=50;++i) {
    Arm q=result.stateTrajectory_[i].tail<6>();
    check(q.allFinite() && arm_violation(kin,q)<1e-6,"joint position");
    if(i==50) break;
    Input u=result.inputTrajectory_[i];
    check(u.allFinite() && (u.cwiseAbs()-input_limits()).maxCoeff()<1e-6,"speed");
    check(arm_violation(kin,q+.30*u.tail<6>())<1e-6,"braking");
    if(i==0) check((sign*u.head<3>()-Vec3(.6,.4,.6)).norm()<1e-4,"base saturation");
    if(i==0) {
      check((sign*u.tail<6>()-Arm::Constant(near_stop?.1:1.5)).norm()<1e-4,"arm saturation");
    }
  }
}

int main(int argc,char** argv) {
  if(argc!=2) return 1;
  char error[1024]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[1],nullptr,error,sizeof(error)),mj_deleteModel);
  if(!model) throw std::runtime_error(error);
  Kinematics kin(model.get());
  for(double sign:{-1.,1.}) {
    stress(kin,sign,false);
    stress(kin,sign,true);
  }
  State x=State::Zero();
  x[2]=.32;
  x.tail<6>()=.5*(kin.lower+kin.upper);
  ocs2::OptimalControlProblem bounds;
  add_constraints(bounds,kin);
  ocs2::PreComputation pre;
  for(auto* box:{bounds.stateInequalityConstraintPtr.get(),bounds.finalInequalityConstraintPtr.get()}) {
    for(int j=0;j<6;++j) for(double sign:{-1.,1.}) for(double offset:{-.01,0.,.01}) {
      State probe=x;
      probe[j+6]=(sign>0?kin.upper[j]:kin.lower[j])+sign*offset;
      const auto margin=box->getLinearApproximation(0.,probe,pre).f;
      check(margin.size()==12 && std::abs(margin.minCoeff()+offset)<1.e-10,"joint box margin");
    }
  }
  PaperSolver solver(kin,{.32,0.,.08,.41,.21},kin.evaluate(x),false,0.);
  check(!solver.solve(0,x).shifted_warm_start,"initial cold start");
  check(solver.solve(.02,x).shifted_warm_start,"continuous warm start");
  check(!solver.solve(.08,x).shifted_warm_start,"time gap");
  for(int j=0;j<6;++j) {
    for(double limit:{kin.lower[j]-.01,kin.upper[j]+.01,std::numeric_limits<double>::quiet_NaN()}) {
      State bad=x;
      bad[j+6]=limit;
      try {solver.solve(.1,bad); return 2;}
      catch(const std::invalid_argument&) {}
      auto recovered=solver.solve(.1,x);
      check(!recovered.shifted_warm_start && recovered.command.allFinite(),"recovery");
    }
  }
  std::cout<<"4 constrained horizons and 18 rejected states with cold recovery passed\n";
}
