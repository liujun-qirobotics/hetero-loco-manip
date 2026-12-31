#pragma once
#include "coordinator.hpp"
#include "guide_stance.hpp"

// Guide owns both standing and trotting. Never dispatch the RL landing pose
// or overwrite Guide's leg torques with the RL stance servo.
inline void guideHandoff(Handoff& h,const guide::Report& last,const Motion& cmd,
                         double t,double dt,double pitch,bool slow,int contacts) {
  if(last.blend<1.) {
    h=Handoff{};
    return;
  }
  h.step(cmd,t,dt,pitch,slow && !last.moving,contacts,true);
}

inline void guideFeedback(Handoff& h,const guide::Report& applied) {
  // The MPC's slew constraints start at the applied command, including
  // saturation, the return-to-level interlock and stance IK rejection.
  h.velocity=applied.velocity;
  h.pitch_ref=applied.pitch;
}
