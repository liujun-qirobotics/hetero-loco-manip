#pragma once
#include "whole_body_dynamics.hpp"
#include <whole_body_interfaces/msg/control_state.hpp>
#include <whole_body_interfaces/msg/motion_command.hpp>

namespace whole_body {
using Feedback=whole_body_interfaces::msg::ControlState;
using Command=whole_body_interfaces::msg::MotionCommand;

// Do not use the measured pitch as command memory after a stance transition.
inline State measuredState(const Dynamics& model,const Physical& x,const Feedback& feedback) {
  if(feedback.mode!=(model.mode()==Mode::Walk?"walk":"stance"))
    throw std::invalid_argument("Wait for the requested controller to be active");
  Memory previous;
  previous<<Eigen::Map<const Eigen::Vector3d>(feedback.base_velocity.data()),feedback.pitch_target;
  return model.initialize(x,previous);
}

inline Command motionCommand(const Dynamics& model,const State& z,const Input& requested,
                             const std::string& session) {
  if(session.empty()) throw std::invalid_argument("Missing skill session");
  const Input applied=model.project(z,requested);
  Command msg;
  msg.session_id=session;
  msg.mode=model.mode()==Mode::Walk?Command::WALK:Command::STANCE;
  for(int i=0;i<3;++i) msg.base_velocity[i]=std::clamp(applied[i],-magnitude[i],magnitude[i]);
  msg.pitch_target=applied[3];  // Dynamics::project uses the backend-specific pitch bound.
  std::copy_n(applied.data()+4,6,msg.arm_velocity.begin());
  return msg;
}
}
