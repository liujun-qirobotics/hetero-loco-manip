#include "paper_dynamics.hpp"
#include "command_delta.hpp"
#include "paper_constraints.hpp"
#include <ocs2_core/initialization/DefaultInitializer.h>
#include <ocs2_oc/synchronized_module/ReferenceManager.h>
#include <ocs2_sqp/SqpSolver.h>

namespace paper_model {
namespace {
using namespace ocs2;

class Dynamics final : public SystemDynamicsBase {
  Response response;
 public:
  explicit Dynamics(Response r):response(r) {}
  Dynamics* clone() const override {return new Dynamics(*this);}
  vector_t computeFlowMap(double,const vector_t& state,const vector_t& w,const PreComputation&) override {
    const State x=state.tail<12>();
    State f=flow(x,w,response);
    if(state.size()==12) return f;
    // Euler at 20 ms gives previous_{i+1} = command_i exactly.
    vector_t augmented(15);
    augmented<<(w.head<3>()-state.head<3>())/sample_period_s,f;
    return augmented;
  }
  VectorFunctionLinearApproximation linearApproximation(double,const vector_t& state,const vector_t& w,
                                                         const PreComputation&) override {
    auto physical=physicalLinearization(state.tail<12>(),w);
    if(state.size()==12) return physical;
    auto l=VectorFunctionLinearApproximation::Zero(15,15,9);
    l.f<<(w.head<3>()-state.head<3>())/sample_period_s,physical.f;
    l.dfdx.bottomRightCorner<12,12>()=physical.dfdx;
    l.dfdu.bottomRows<12>()=physical.dfdu;
    l.dfdx.diagonal().head<3>().setConstant(-1./sample_period_s);
    l.dfdu.diagonal().head<3>().setConstant(1./sample_period_s);
    return l;
  }
  VectorFunctionLinearApproximation physicalLinearization(const State& x,const Input& w) {
    auto l=VectorFunctionLinearApproximation::Zero(12,12,9);
    l.f=flow(x,w,response);
    const auto jac=linearize_flow(x,l.f,response);
    l.dfdx=jac.state;
    l.dfdu=jac.input;
    return l;
  }
};

} // namespace

struct PaperSolver::Impl {
  Kinematics kin;
  Response response;
  std::unique_ptr<ocs2::SqpSolver> solver;
  ocs2::PrimalSolution warm;
  bool reusable=false;
  bool augmented;
  ocs2::vector_t pack(const State& x,const Vec3& previous) const {
    if(!augmented) return x;
    ocs2::vector_t state(15);
    state<<previous,x;
    return state;
  }
  Impl(const Kinematics& k,Response r,const Pose& start,bool fixed,double orientation,double weight,bool tune):kin(k),response(r),augmented(weight!=0) {
    if(!(orientation>=0 && r.tau_height>0 && r.tau_pitch>0 && r.tau_roll>0))
      throw std::invalid_argument("Invalid paper model parameters");
    ocs2::OptimalControlProblem problem;
    problem.dynamicsPtr=std::make_unique<Dynamics>(r);
    TrackingCost stage(kin,start,fixed,orientation,tune);
    if(augmented) problem.costPtr->add("tcp_pose_and_delta",std::make_unique<CommandDeltaCost>(stage,weight));
    else problem.costPtr->add("tcp_pose_and_input",std::make_unique<TrackingCost>(stage));
    add_constraints(problem,kin,augmented?15:12);
    ocs2::sqp::Settings settings;
    settings.dt=sample_period_s; settings.integratorType=ocs2::SensitivityIntegratorType::EULER;
    settings.sqpIteration=3; settings.nThreads=1; settings.enableLogging=false;
    settings.useFeedbackPolicy=false;
    settings.hpipmSettings.hpipmMode=hpipm_mode::ROBUST;
    settings.hpipmSettings.iter_max=100;
    settings.hpipmSettings.reg_prim=1e-9;
    settings.hpipmSettings.tol_comp=1e-6;
    settings.hpipmSettings.tol_ineq=1e-7;
    solver=std::make_unique<ocs2::SqpSolver>(settings,problem,ocs2::DefaultInitializer(9));
  }
};
PaperSolver::PaperSolver(const Kinematics& k,Response r,const Pose& start,bool fixed,double orientation,double weight,bool tune)
    :impl(std::make_unique<Impl>(k,r,start,fixed,orientation,weight,tune)) {}
PaperSolver::~PaperSolver()=default;

SolverResult PaperSolver::solve(double time,const State& x,Vec3 previous) {
  if(!previous.allFinite()) throw std::invalid_argument("Invalid previous command");
  // Shift the previous controls and integrate from the new measurement.
  // The multiple-shooting initial guess then satisfies the dynamics even
  // when the frozen policy departs from the nominal base response.
  auto& warm=impl->warm;
  const bool shifted=impl->reusable && std::isfinite(time) &&
                     std::abs(time-warm.timeTrajectory_[1])<1.e-8;
  // Commit the new warm start only after the entire horizon passes validation.
  impl->reusable=false;
  if(!std::isfinite(time) || !x.allFinite() || arm_violation(impl->kin,x.tail<6>())>feasibility_tolerance)
    throw std::invalid_argument("Invalid or out-of-range initial state");
  if(!shifted) warm.inputTrajectory_.assign(51,Input::Zero());
  else std::rotate(warm.inputTrajectory_.begin(),warm.inputTrajectory_.begin()+1,warm.inputTrajectory_.end());
  warm.inputTrajectory_.back()=warm.inputTrajectory_[49];
  warm.stateTrajectory_.resize(51); warm.timeTrajectory_.resize(51);
  const auto initial=impl->pack(x,previous);
  State predicted=x;
  for(int i=0;i<=50;++i) {
    warm.timeTrajectory_[i]=time+i*sample_period_s;
    warm.stateTrajectory_[i]=impl->pack(predicted,previous);
    if(i<50) {
      auto& u=warm.inputTrajectory_[i];
      u=feasible_seed(impl->kin,predicted,u);
      previous=u.head<3>();
      predicted=nominal_step(predicted,u,impl->response);
    }
  }
  impl->solver->run(time,initial,time+1.,warm);
  auto p=impl->solver->primalSolution(time+1.);
  if(p.stateTrajectory_.size()!=51 || p.inputTrajectory_.size()<50)
    throw std::runtime_error("Incomplete SQP shooting horizon");
  SolverResult out{Input::Zero(),0.,0.,shifted};
  for(size_t i=0;i<p.stateTrajectory_.size();++i) {
    if(p.stateTrajectory_[i].size()!=initial.size()) throw std::runtime_error("Invalid SQP state dimension");
    const State y=p.stateTrajectory_[i].tail<12>();
    if(!p.stateTrajectory_[i].allFinite()) throw std::runtime_error("Nonfinite shooting state");
    if(i==0 && (initial-p.stateTrajectory_[i]).lpNorm<Eigen::Infinity>()>feasibility_tolerance)
      throw std::runtime_error("SQP initial state mismatch");
    out.max_bound_violation=std::max(out.max_bound_violation,arm_violation(impl->kin,y.tail<6>()));
    if(i==50) break;
    if(p.inputTrajectory_[i].size()!=9 || p.stateTrajectory_[i+1].size()!=initial.size())
      throw std::runtime_error("Invalid SQP trajectory dimensions");
    const Input u=p.inputTrajectory_[i];
    if(!u.allFinite()) throw std::runtime_error("Nonfinite shooting input");
    const Arm braking_position=y.tail<6>()+braking_seconds*u.tail<6>();
    out.max_bound_violation=std::max({out.max_bound_violation,(u.cwiseAbs()-input_limits()).maxCoeff(),
                                      arm_violation(impl->kin,braking_position)});
    State next=nominal_step(y,u,impl->response);
    if(!next.allFinite()) throw std::runtime_error("Nonfinite predicted state");
    out.max_shooting_defect=std::max(out.max_shooting_defect,(impl->pack(next,u.head<3>())-p.stateTrajectory_[i+1]).lpNorm<Eigen::Infinity>());
  }
  if(out.max_bound_violation>feasibility_tolerance) throw std::runtime_error("Infeasible SQP joint trajectory at "+std::to_string(time)+" s, violation "+std::to_string(out.max_bound_violation));
  out.command=p.inputTrajectory_.front();
  warm.inputTrajectory_.assign(p.inputTrajectory_.begin(),p.inputTrajectory_.begin()+50);
  warm.inputTrajectory_.push_back(warm.inputTrajectory_.back());
  impl->reusable=true;
  return out;
}
}
