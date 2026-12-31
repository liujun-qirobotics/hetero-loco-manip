#include "whole_body_dynamics.hpp"
#include <yaml-cpp/yaml.h>

namespace whole_body {
namespace {
void validate(const ocs2::vector_t& x,const ocs2::vector_t& u) {
  if(x.size()!=16 || u.size()!=10 || !x.allFinite() || !u.allFinite())
    throw std::invalid_argument("Expected finite 16-state and 10-input vectors");
}
paper_model::Input walkingInput(const Input& u) {
  paper_model::Input w;
  w<<u.head<3>(),u.tail<6>();
  return w;
}
}
Parameters Parameters::load(const std::string& path) {
  const auto cfg=YAML::LoadFile(path);
  return {{cfg["height_m"].as<double>(),cfg["pitch_rad"].as<double>(),
           cfg["tau_height_s"].as<double>(),cfg["tau_pitch_s"].as<double>(),
           cfg["tau_roll_s"].as<double>()},cfg["stance_pitch_tau_s"].as<double>()};
}
Dynamics::Dynamics(Mode mode,Parameters params):mode_(mode),params_(params) {
  const auto& w=params.walk;
  if((mode!=Mode::Walk && mode!=Mode::Stance) || !std::isfinite(w.pitch) ||
      !std::isfinite(w.height) || w.height<=0) throw std::invalid_argument("Invalid base parameters");
  for(double tau:{w.tau_height,w.tau_pitch,w.tau_roll,params.stance_pitch_tau})
    if(!std::isfinite(tau) || tau<dt) throw std::invalid_argument("Invalid Euler time constant");
}
State Dynamics::initialize(const Physical& x,Memory applied) const {
  if(!x.allFinite() || !applied.allFinite()) throw std::invalid_argument("Invalid initial state");
  for(int i=0;i<4;++i) if(!active(i)) applied[i]=0.;
  State z;
  z<<applied,x;
  return z;
}
Input Dynamics::project(const State& z,Input u) const {
  if(!z.allFinite() || !u.allFinite()) throw std::invalid_argument("Invalid motion command");
  for(int i=0;i<4;++i) {
    if(!active(i)) {u[i]=0; continue;}
    // A measured stance entry angle can already be outside the target box.
    // In that case converge to the nearest limit at the actual handoff slew rate.
    const double target=std::clamp(u[i],-params_.limits[i],params_.limits[i]);
    u[i]=z[i]+std::clamp(target-z[i],-dt*slew[i],dt*slew[i]);
  }
  for(int i=4;i<10;++i) u[i]=std::clamp(u[i],-arm_speed,arm_speed);
  return u;
}
State Dynamics::flow(const State& z,const Input& u) const {
  State f=State::Zero();
  for(int i=0;i<4;++i) f[i]=((active(i)?u[i]:0.)-z[i])/dt;
  if(mode_==Mode::Walk) {
    f.tail<12>()=paper_model::flow(z.tail<12>(),walkingInput(u),params_.walk);
  } else {
    // The stance origin, yaw and roll are anchored at the latest measurement.
    // The offset of link0 and the TCP rotates with pitch in Pinocchio.
    f[8]=(u[3]-z[8])/params_.stance_pitch_tau;
    f.tail<6>()=u.tail<6>();
  }
  return f;
}
State Dynamics::step(const State& z,const Input& u) const {
  if(!z.allFinite() || !u.allFinite()) throw std::invalid_argument("Nonfinite rollout");
  return z+dt*flow(z,u);
}
ocs2::vector_t Dynamics::computeFlowMap(double,const ocs2::vector_t& z,const ocs2::vector_t& u,
                                       const ocs2::PreComputation&) {
  validate(z,u);
  return flow(z,u);
}
ocs2::VectorFunctionLinearApproximation Dynamics::linearApproximation(
    double,const ocs2::vector_t& z,const ocs2::vector_t& u,const ocs2::PreComputation&) {
  validate(z,u);
  auto l=ocs2::VectorFunctionLinearApproximation::Zero(16,16,10);
  l.f=flow(z,u);
  l.dfdx.diagonal().head<4>().setConstant(-1./dt);
  for(int i=0;i<4;++i) if(active(i)) l.dfdu(i,i)=1./dt;
  if(mode_==Mode::Walk) {
    auto jac=paper_model::linearize_flow(z.tail<12>(),l.f.tail<12>(),params_.walk);
    l.dfdx.bottomRightCorner<12,12>()=jac.state;
    l.dfdu.bottomLeftCorner<12,3>()=jac.input.leftCols<3>();
  } else {
    l.dfdx(8,8)=-1./params_.stance_pitch_tau;
    l.dfdu(8,3)=1./params_.stance_pitch_tau;
  }
  l.dfdu.bottomRightCorner<6,6>().setIdentity();
  return l;
}
}
