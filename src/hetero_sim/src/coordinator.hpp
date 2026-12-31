#pragma once
#include "motion_limits.hpp"
#include <whole_body_interfaces/msg/motion_command.hpp>
#include <algorithm>
#include <cmath>
#include <string>

using Motion=whole_body_interfaces::msg::MotionCommand;
using Speed=std::array<double,3>;

// Single-threaded. Deadlines use steady seconds, never the simulated clock.
class Coordinator {
  double pitchLimit_;
  double deadline=0;
  uint64_t sequence=0;
  Motion request;
  void clear(const std::string& why) {
    reason=why;
    owner="idle";
    session.clear();
    request=Motion{};
  }
 public:
  explicit Coordinator(bool guide=false):pitchLimit_(guide?whole_body::guide_magnitude[3]:whole_body::magnitude[3]) {}
  std::string owner="idle",session,reason="startup";
  bool stopped=false;
  void expire(double now) {
    if(owner!="idle" && now>=deadline) clear("timeout");
  }
  bool start(double now) {
    expire(now);
    if(stopped || owner=="manual" || !session.empty()) return false;
    clear("session");
    session=std::to_string(static_cast<uint64_t>(now*1e9))+"-"+std::to_string(++sequence);
    owner="skill";
    deadline=now+1.;
    return true;
  }
  bool cancel(const std::string& id) {
    if(session.empty() || id!=session) return false;
    clear("canceled");
    return true;
  }
  void stop(bool latch) {
    stopped=latch;
    clear(latch?"estop":"reset");
  }
  bool input(const std::string& source,Motion cmd,double now) {
    expire(now);
    if(stopped) return false;
    if(source=="skill") {
      if(session.empty() || session!=cmd.session_id) return false;
    } else if(source=="navigation") {
      if(owner=="manual" || !session.empty()) return false;
    } else if(source=="manual") {
      if(cmd.mode==0) {
        if(owner=="manual") clear("released");
        return false;
      }
      session.clear();
    } else return false;
    const auto valid=[](const auto& x) {
      return std::all_of(x.begin(),x.end(),[](double v){return std::isfinite(v);});
    };
    if(!valid(cmd.base_velocity) || !valid(cmd.arm_velocity) || !std::isfinite(cmd.pitch_target)
       || (cmd.mode!=Motion::WALK && cmd.mode!=Motion::STANCE)
       || (cmd.mode==Motion::STANCE && cmd.base_velocity!=Speed{})
       || (cmd.mode==Motion::WALK && cmd.pitch_target!=0)) {
      clear("invalid");
      return false;
    }
    const auto& limits=whole_body::magnitude;
    for(int i=0;i<3;++i)
      cmd.base_velocity[i]=std::clamp(cmd.base_velocity[i],-limits[i],limits[i]);
    cmd.pitch_target=std::clamp(cmd.pitch_target,-pitchLimit_,pitchLimit_);
    for(auto& v:cmd.arm_velocity) v=std::clamp(v,-whole_body::arm_speed,whole_body::arm_speed);
    owner=source;
    reason="active";
    request=cmd;
    deadline=now+.30;
    return true;
  }
  const Motion& command() const {return request;}
};

struct Handoff {
  std::string mode="walk";
  Speed velocity{};
  double since=0,stable=0,pitch_ref=0;
  bool anchored() const {return mode=="stance" || mode=="recover" || mode=="release";}
  bool ready() const {return mode=="walk" || mode=="stance";}
  void change(const char* next,double t) {
    mode=next;
    since=t;
    stable=0;
  }
  void step(const Motion& u,double t,double dt,double pitch,bool slow,int feet,bool guide=false) {
    bool stand=u.mode==Motion::STANCE;
    if(mode=="walk" && stand) change("brake",t);
    if((mode=="brake" || mode=="landing") && !stand) change("walk",t);
    if(mode=="stance" && !stand) change("recover",t);
    for(int i=0;i<3;++i) {
      double goal=mode=="walk"?u.base_velocity[i]:0.;
      double limit=whole_body::slew[i]*dt;
      velocity[i]+=std::clamp(goal-velocity[i],-limit,limit);
    }
    if(mode=="brake" || mode=="landing") {
      bool stationary=velocity==Speed{} && slow;
      stable=stationary && feet==4?stable+dt:0;
      if(stable>=.15) {
        pitch_ref=guide?0.:pitch;
        change("stance",t);
      } else if(!guide && mode=="brake" && t-since>1.8 && stationary && feet<4) change("landing",t);
    } else if(anchored()) {
      double goal=mode=="stance"?u.pitch_target:0;
      pitch_ref+=std::clamp(goal-pitch_ref,-whole_body::slew[3]*dt,whole_body::slew[3]*dt);
      if(mode=="recover") {
        stable=std::abs(pitch)<.045 && pitch_ref==0 && slow && feet==4?stable+dt:0;
        if(stable>=.15) change("release",t);
      } else if(mode=="release" && t-since>=.4) change("walk",t);
    }
  }
};
