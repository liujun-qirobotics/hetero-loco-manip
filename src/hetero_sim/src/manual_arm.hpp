#pragma once
#include "paper_kinematics.hpp"
#include "coordinator.hpp"
#include <legged_wbc_interfaces/msg/manual_command.hpp>
#include <Eigen/Cholesky>

// Integrate bounded joint rates from the commanded arm configuration. Body
// oscillation must not become a world-frame tracking request during teleop.
inline void manualArm(const paper_model::Kinematics& kin,
                      const std::array<double,6>& target,
                      const legged_wbc_interfaces::msg::ManualCommand& input,
                      Motion& cmd) {
  using namespace paper_model;
  State x=State::Zero();
  x.tail<6>()=Eigen::Map<const Arm>(target.data());
  PoseJac jac;
  kin.evaluate(x,&jac);
  Eigen::Matrix<double,6,6> J=jac.rightCols<6>();
  Arm twist;
  twist.head<3>()=kin.worldLink0(x).linear()*Eigen::Map<const Eigen::Vector3f>(input.arm_rate.data()).cast<double>();
  twist.tail<3>()=kin.worldLink0(x).linear()*Eigen::Map<const Eigen::Vector3f>(input.arm_rpy_rate.data()).cast<double>();
  J.bottomRows<3>()*=.18;
  twist.tail<3>()*=.18;
  Eigen::Matrix<double,6,6> normal=J.transpose()*J;
  normal.diagonal().array()+=.025*.025;
  Arm speed=normal.ldlt().solve(J.transpose()*twist);
  speed/=std::max(1.,speed.cwiseAbs().maxCoeff()/.8);
  for(int i=0;i<6;++i) cmd.arm_velocity[i]=speed[i];
}
