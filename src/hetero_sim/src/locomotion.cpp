#include "locomotion.hpp"

namespace locomotion {
class RL final:public Backend {
  Policy policy;
  Frame target,landing;
  WalkLevel level;
  bool leveling,active=false,wasLanding=false,wasRelease=false;
  double anchoredFor=0.;
 public:
  RL(const std::string& path,bool trim):policy(path),target(stand.begin(),stand.end()),
      landing(target),leveling(trim) {}
  bool canWalk() const override {return true;}
  Torque step(const State& s,const Command& c) override {
    if(c.landing && !wasLanding) {
      landing=target;
      for(int i=0;i<12;i++) landing[i]+=level.offset(i);
      level={};
    }
    if(c.release && !wasRelease) {policy.reset();active=false;}
    wasLanding=c.landing;
    wasRelease=c.release;
    if(leveling && c.activation==1 && !c.anchored && !c.landing) level.update(s.pitch,s.dt);
    anchoredFor=c.anchored?anchoredFor+s.dt:0.;
    if(anchoredFor>=.2) level={};
    if(c.landing) {
      for(int i=0;i<12;++i) target[i]=(1-c.landingBlend)*landing[i]+c.landingBlend*policy.home[i];
    } else if(c.activation>=0 && (s.tick%10==0 || !active) && (!c.anchored || c.release)) {
      const auto& v=c.velocity;
      target=policy.step(s.data,s.legs,s.rotation,v[0],v[1],v[2]);
      active=true;
    }
    constexpr double kp[]={60,80,80},kd[]={5,4,4};
    Torque out{};
    const double blend=std::max(0.,c.activation);
    for(int i=0;i<12;++i) {
      auto j=s.legs.at(i);
      const double q=s.data->qpos[j.q],dq=s.data->qvel[j.v];
      double hold=kp[i%3]*(stand[i]-q)-kd[i%3]*dq;
      double walk=policy.kp[i]*(target[i]+level.offset(i)-q)-policy.kd[i]*dq;
      out[i]=(1-blend)*hold+blend*walk;
    }
    return out;
  }
};

class Guide final:public Backend {
  guide::Stance stance;
 public:
  bool canWalk() const override {return true;}
  const guide::Report* balance() const override {return &stance.report;}
  Torque step(const State& s,const Command& c) override {
    if(c.landing || c.release || (c.velocity!=guide::Point{} && !s.support.model))
      throw std::logic_error("Guide requires simulator support and manual mode");
    Torque q{},dq{};
    for(int i=0;i<12;++i) {
      const auto j=s.legs.at(i);
      q[i]=s.data->qpos[j.q];
      dq[i]=s.data->qvel[j.v];
    }
    const auto fixed=guide::swapOrder(guide::fixedStand(guide::swapOrder(q),guide::swapOrder(dq),
                                              guide::swapOrder(stand)));
    if(!s.support.model) return fixed;
    return stance.update(s.support,s.data,s.legs,fixed,s.dt,c.velocity);
  }
};

std::unique_ptr<Backend> create(const std::string& name,const std::string& path,bool level) {
  if(name=="rl") return std::make_unique<RL>(path,level);
  if(name=="guide" && !level) return std::make_unique<Guide>();
  throw std::invalid_argument("controller must be rl or guide; walk_level is RL only");
}
}
