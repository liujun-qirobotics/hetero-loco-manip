#include <ocs2_core/constraint/LinearStateInputConstraint.h>
#include <ocs2_core/cost/QuadraticStateInputCost.h>
#include <ocs2_core/dynamics/LinearSystemDynamics.h>
#include <ocs2_core/initialization/DefaultInitializer.h>
#include <ocs2_oc/synchronized_module/ReferenceManager.h>
#include <ocs2_sqp/SqpSolver.h>
#include <iostream>

int main() {
  using namespace ocs2;
  const auto one=matrix_t::Ones(1,1);
  OptimalControlProblem problem;
  problem.dynamicsPtr=std::make_unique<LinearSystemDynamics>(0*one,one);
  problem.costPtr->add("tracking",std::make_unique<QuadraticStateInputCost>(one,.01*one));
  problem.inequalityConstraintPtr->add("u_max",std::make_unique<LinearStateInputConstraint>(vector_t::Constant(1,.4),0*one,-one));
  TargetTrajectories target({0.},{vector_t::Ones(1)},{vector_t::Zero(1)});
  auto reference=std::make_shared<ReferenceManager>(target);
  sqp::Settings settings;
  settings.dt=.02; settings.nThreads=1; settings.enableLogging=false;
  SqpSolver solver(settings,problem,DefaultInitializer(1));
  solver.setReferenceManager(reference);
  solver.run(0.,vector_t::Zero(1),1.);
  auto result=solver.primalSolution(1.);
  std::cout<<"Integrator terminal state: "<<result.stateTrajectory_.back()[0]<<"\n";
  for(const auto& u:result.inputTrajectory_) if(u[0]>.40001) return 1;
  return result.stateTrajectory_.back()[0]>.38 && result.stateTrajectory_.back()[0]<.401?0:2;
}
