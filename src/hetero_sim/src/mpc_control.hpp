#pragma once
#include "whole_body_mpc.hpp"
#include "motion_adapter.hpp"
#include "coordinator.hpp"
#include <whole_body_interfaces/msg/mpc_goal.hpp>
#include <chrono>

namespace whole_body {
using Goal=whole_body_interfaces::msg::MpcGoal;
class Controller {
  double pitchLimit;
  Mpc solver;
  Kin kin;
  Dynamics walk,stance;
  Preview future;
  Pose target=Pose::Identity();
  std::string token;
  uint8_t mode=0;
  bool park=false;
  bool guided=false;
  Guidance guidance;
  Eigen::Vector3d parking=Eigen::Vector3d::Zero();
 public:
  Controller(const Kin& k,Parameters p):pitchLimit(p.plannedPitch),solver(k,p),kin(k),walk(Mode::Walk,p),stance(Mode::Stance,p) {}
  void clear() {token.clear();solver.reset();}
  bool accept(const Goal& g,Coordinator& gate,double now) {
    if(g.session_id.empty() || g.session_id!=gate.session) return false;
    const auto& q=g.orientation_wxyz;
    Eigen::Quaterniond rot(q[0],q[1],q[2],q[3]);
    Eigen::Map<const Eigen::Vector3d> pos(g.position.data());
    const Eigen::Map<const Eigen::Vector3d> base(g.parking_xy_yaw.data());
    const auto& points=g.future_xyz;
    bool invalid=points.size()%3!=0;
    for(size_t i=0;i<points.size();++i)
      invalid|=!std::isfinite(points[i]) || (i%3==2 && points[i]<.02);
    if(invalid || (g.park && (g.mode!=Goal::WALK || !base.allFinite())) || !pos.allFinite() || pos.z()<.02 || !rot.coeffs().allFinite() ||
       std::abs(rot.norm()-1)>.001 || (g.mode!=Goal::WALK && g.mode!=Goal::STANCE)) {
      gate.cancel(g.session_id);
      gate.reason="invalid_goal";
      clear();
      return false;
    }
    Command heartbeat;
    heartbeat.session_id=g.session_id;
    heartbeat.mode=g.mode;
    if(!gate.input("skill",heartbeat,now)) return false;
    if(token!=g.session_id || mode!=g.mode) solver.reset();
    future.clear();
    for(size_t i=0;i<points.size();i+=3) future.emplace_back(points[i],points[i+1],points[i+2]);
    park=g.park;
    guided=g.guided;
    guidance.pitch=g.pitch_reference;
    guidance.arm=Eigen::Map<const paper_model::Arm>(g.arm_reference.data());
    parking=base;
    token=g.session_id;
    mode=g.mode;
    target.translation()=pos;
    target.linear()=rot.normalized().toRotationMatrix();
    return true;
  }
  // Only an external goal renews the lease. Optimization never extends it.
  Command update(const Coordinator& gate,const Handoff& h,const Physical& x,bool active,Feedback& f) {
    f.mpc_reference_xyz.fill(0);
    f.mpc_active=f.mpc_warm=false;
    f.mpc_ms=f.mpc_position_error=f.mpc_orientation_error=f.mpc_bound_violation=f.mpc_defect=0;
    if(token.empty() || token!=gate.session) {
      clear();
      return gate.command();
    }
    const bool standing=mode==Goal::STANCE;
    if(!active || h.mode!=(standing?"stance":"walk") ||
       (standing && std::abs(h.pitch_ref)>pitchLimit+1e-8)) {
      solver.reset();
      return gate.command();
    }
    const auto start=std::chrono::steady_clock::now();
    Memory prev;
    prev<<h.velocity[0],h.velocity[1],h.velocity[2],h.pitch_ref;
    const auto& dynamics=standing?stance:walk;
    const auto result=solver.solve(dynamics.mode(),x,prev,target,park?&parking:nullptr,guided?&guidance:nullptr,future);
    auto cmd=motionCommand(dynamics,dynamics.initialize(x,prev),result.u,token);
    const auto tcp=kin.evaluate(x);
    std::copy_n(target.translation().data(),3,f.mpc_reference_xyz.begin());
    f.mpc_position_error=(tcp.translation()-target.translation()).norm();
    f.mpc_orientation_error=Eigen::AngleAxisd(tcp.linear()*target.linear().transpose()).angle();
    f.mpc_bound_violation=result.bound;
    f.mpc_defect=result.defect;
    f.mpc_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    f.mpc_active=true;
    f.mpc_warm=result.warm;
    return cmd;
  }
};
}
