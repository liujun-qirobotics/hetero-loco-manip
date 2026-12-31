#include "whole_body_cost.hpp"
#include "paper_constraints.hpp"
#include <ocs2_core/initialization/DefaultInitializer.h>
#include <ocs2_sqp/SqpSolver.h>

namespace whole_body {
namespace {
constexpr int steps=30;
constexpr double brake=.20;
constexpr double tolerance=1.e-5;

void constraints(OptimalControlProblem& p,const Kin& k,Mode mode,bool parking,const Parameters& params) {
  // One-sided HPIPM rows b + C z + D u >= 0.
  auto add=[&](const char* name,vector_t b,matrix_t C,matrix_t D) {
    p.inequalityConstraintPtr->add(name,std::make_unique<LinearStateInputConstraint>(b,C,D));
  };
  Input limit=Input::Constant(arm_speed);
  for(int i=0;i<4;++i) limit[i]=params.limits[i];
  if(parking) limit.head<3>()<<.27,.15,.50;
  limit[3]=params.plannedPitch;
  matrix_t U(20,10);
  U<<matrix_t::Identity(10,10),-matrix_t::Identity(10,10);
  vector_t bounds(20);
  bounds<<limit,limit;
  add("speed_and_pitch",bounds,matrix_t::Zero(20,16),U);
  const int n=mode==Mode::Walk?3:1;
  matrix_t C=matrix_t::Zero(2*n,16),D=matrix_t::Zero(2*n,10);
  vector_t rate(2*n);
  for(int i=0;i<n;++i) {
    int j=mode==Mode::Walk?i:3;
    C(i,j)=D(n+i,j)=1.;
    C(n+i,j)=D(i,j)=-1.;
    rate[i]=rate[n+i]=slew[j]*dt;
  }
  add("reference_slew",rate,C,D);
  matrix_t F=matrix_t::Zero(12,16);
  F.topRightCorner<6,6>().setIdentity();
  F.bottomRightCorner<6,6>()=-matrix_t::Identity(6,6);
  vector_t box(12);
  box<<-k.lower,k.upper;
  matrix_t B=matrix_t::Zero(12,10);
  B.rightCols(6)=brake*F.rightCols(6);
  add("arm_braking",box,F,B);
  p.finalInequalityConstraintPtr->add("terminal_arm",std::make_unique<LinearStateConstraint>(box,F));
  // Each Euler arm step lies between q and q+brake*dq, so the whole segment is bounded.
}
}

struct Mpc::Impl {
  Kin kin;
  Parameters params;
  std::shared_ptr<Reference> ref=std::make_shared<Reference>();
  std::unique_ptr<Dynamics> model;
  std::unique_ptr<SqpSolver> solver;
  PrimalSolution warm;
  bool valid=false;
  Impl(const Kin& k,Parameters p):kin(k),params(p) {}
  void configure(Mode mode,bool parking) {
    solver.reset();
    model=std::make_unique<Dynamics>(mode,params);
    OptimalControlProblem p;
    p.dynamicsPtr=std::make_unique<Dynamics>(*model);
    const PoseCost tcp{kin,ref,mode==Mode::Stance?.23:.13};
    p.costPtr->add("tracking",std::make_unique<Stage>(tcp,mode));
    p.finalCostPtr->add("goal",std::make_unique<Terminal>(tcp));
    constraints(p,kin,mode,parking,params);
    sqp::Settings settings;
    settings.dt=dt;
    settings.integratorType=SensitivityIntegratorType::EULER;
    settings.sqpIteration=3;
    settings.nThreads=1;
    settings.enableLogging=false;
    settings.useFeedbackPolicy=false;
    settings.hpipmSettings.hpipmMode=hpipm_mode::ROBUST;
    settings.hpipmSettings.iter_max=100;
    settings.hpipmSettings.reg_prim=1e-9;
    settings.hpipmSettings.tol_comp=1e-7;
    settings.hpipmSettings.tol_ineq=1e-7;
    solver=std::make_unique<SqpSolver>(settings,p,DefaultInitializer(10));
  }
};

Mpc::Mpc(const Kin& k,Parameters p):impl(std::make_unique<Impl>(k,p)) {}
Mpc::~Mpc()=default;
void Mpc::reset() {impl->valid=false;}

Solution Mpc::solve(Mode mode,const Physical& measured,const Memory& applied,const Pose& goal,const Eigen::Vector3d* parking,const Guidance* guidance,const Preview& future) {
  auto& m=*impl;
  const double pitchLimit=m.params.plannedPitch;
  Solution out;
  const bool change=m.ref->park!=(parking!=nullptr);
  out.warm=m.valid && !change && m.model->mode()==mode;
  reset();
  if(!goal.matrix().allFinite() || !goal.linear().isUnitary(1e-6) || goal.linear().determinant()<0 ||
      !measured.allFinite() || !applied.allFinite() ||
      paper_model::arm_violation(m.kin,measured.tail<6>())>.01)
    throw std::invalid_argument("Invalid goal or robot state");
  if(parking && (mode!=Mode::Walk || !parking->allFinite()))
    throw std::invalid_argument("Parking requires a finite WALK target");
  if(!m.solver || change || mode!=m.model->mode()) m.configure(mode,parking!=nullptr);
  m.ref->park=parking!=nullptr;
  if(parking) m.ref->parking=*parking;
  Physical x=measured;
  // Soft contacts at a joint stop can place the measured angle just outside the model.
  x.tail<6>()=x.tail<6>().cwiseMax(m.kin.lower).cwiseMin(m.kin.upper);
  const State initial=m.model->initialize(x,applied);
  for(int i=0;i<4;++i) if(std::abs(initial[i])>(i==3?pitchLimit:m.params.limits[i])+1e-8)
    throw std::invalid_argument("Waiting for reference to enter the admissible box");
  if(future.size()>steps) throw std::invalid_argument("Preview exceeds horizon");
  for(const auto& xyz:future) if(!xyz.allFinite() || xyz.z()<.02)
    throw std::invalid_argument("Invalid preview point");
  m.ref->future=future;
  m.ref->goal=goal;
  if(guidance && (mode!=Mode::Stance || !(std::abs(guidance->pitch)<=pitchLimit) ||
      !guidance->arm.allFinite() || paper_model::arm_violation(m.kin,guidance->arm)>0))
    throw std::invalid_argument("Invalid stance posture");
  if(guidance) {m.ref->pitch=guidance->pitch;m.ref->posture=guidance->arm;}
  else if(!out.warm || m.ref->guided) m.ref->posture=x.tail<6>();
  m.ref->guided=guidance!=nullptr;
  auto& w=m.warm;
  w.timeTrajectory_.resize(steps+1);
  w.stateTrajectory_.resize(steps+1);
  if(!out.warm) w.inputTrajectory_.assign(steps+1,Input::Zero());
  State z=initial;
  for(int i=0;i<=steps;++i) {
    w.timeTrajectory_[i]=dt*i;
    w.stateTrajectory_[i]=z;
    if(i==steps) break;
    w.inputTrajectory_[i+1][3]=std::clamp(w.inputTrajectory_[i+1][3],-pitchLimit,pitchLimit);
    Input u=m.model->project(z,w.inputTrajectory_[i+1]);
    if(parking) {
      const Vec cap(.27,.15,.50);
      u.head<3>()=u.head<3>().cwiseMax(-cap).cwiseMin(cap);
    }
    u.tail<6>()=u.tail<6>().cwiseMax((m.kin.lower-z.tail<6>())/brake)
                           .cwiseMin((m.kin.upper-z.tail<6>())/brake);
    w.inputTrajectory_[i]=u;
    z=m.model->step(z,u);
  }
  w.inputTrajectory_.back()=w.inputTrajectory_[steps-1];
  m.solver->run(0,initial,steps*dt,w);
  auto p=m.solver->primalSolution(steps*dt);
  if(p.stateTrajectory_.size()!=steps+1 || p.inputTrajectory_.size()<steps)
    throw std::runtime_error("Incomplete MPC horizon");
  State expected=initial;
  for(int i=0;i<=steps;++i) {
    if(p.stateTrajectory_[i].size()!=16 || !p.stateTrajectory_[i].allFinite())
      throw std::runtime_error("Invalid shooting state");
    z=p.stateTrajectory_[i];
    out.defect=std::max(out.defect,(z-expected).lpNorm<Eigen::Infinity>());
    out.bound=std::max(out.bound,paper_model::arm_violation(m.kin,z.tail<6>()));
    if(i==steps) break;
    if(p.inputTrajectory_[i].size()!=10 || !p.inputTrajectory_[i].allFinite())
      throw std::runtime_error("Invalid shooting input");
    Input u=p.inputTrajectory_[i];
    out.bound=std::max({out.bound,(m.model->project(z,u)-u).lpNorm<Eigen::Infinity>(),std::abs(u[3])-pitchLimit,
                        paper_model::arm_violation(m.kin,z.tail<6>()+brake*u.tail<6>())});
    if(parking) out.bound=std::max(out.bound,(u.head<3>().cwiseAbs()-Vec(.27,.15,.50)).maxCoeff());
    expected=m.model->step(z,u);
    w.inputTrajectory_[i]=u;
  }
  if(out.bound>tolerance || out.defect>.001)
    throw std::runtime_error("MPC rejected: bound="+std::to_string(out.bound)+" defect="+std::to_string(out.defect));
  w.inputTrajectory_.back()=w.inputTrajectory_[steps-1];
  out.u=m.model->project(initial,w.inputTrajectory_[0]);
  m.valid=true;
  return out;
}
}
