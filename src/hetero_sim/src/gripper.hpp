#pragma once
#include "joints.hpp"
#include <algorithm>
#include <cmath>

// Deploy's gap is the displacement of one finger, in metres. The two
// independent slide joints use opposite coordinates for symmetric motion.
struct Gripper {
  double speed=.035, kp=225., kd=5.6;
  double gap=0.;
  bool closed=true;

  void step(const mjModel* m,mjData* d,const Joint (&fingers)[2],double close_limit=5.) {
    const double goal=closed?0.:.04;
    const double delta=speed*m->opt.timestep;
    gap+=std::clamp(goal-gap,-delta,delta);
    for(int i=0;i<2;++i) {
      const auto& j=fingers[i];
      const double error=(i?-gap:gap)-d->qpos[j.q];
      double effort=kp*error-kd*d->qvel[j.v];
      if(closed) effort=std::clamp(effort,-close_limit,close_limit);
      const auto* range=m->actuator_ctrlrange+2*j.actuator;
      d->ctrl[j.actuator]=std::clamp(effort,range[0],range[1]);
    }
  }
};
