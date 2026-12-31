// SPDX-License-Identifier: Apache-2.0
// Adapted from biao's quadruped_ros2_control (humble). See ORIGIN.md.
#pragma once
#include <array>

namespace guide {
using Point = std::array<double,3>;
using Legs = std::array<double,12>;
// Guide FR FL RR RL <-> local FL FR RL RR. This permutation is its own inverse.
constexpr int localLeg(int guideLeg) { return guideLeg ^ 1; }
inline Legs swapOrder(const Legs& in) {
  Legs out{};
  for(int leg=0;leg<4;++leg)
    for(int j=0;j<3;++j) out[3*localLeg(leg)+j]=in[3*leg+j];
  return out;
}
inline Legs fixedStand(const Legs& q,const Legs& dq,const Legs& target) {
  Legs torque{};
  for(int i=0;i<12;++i) torque[i]=80.*(target[i]-q[i])-3.5*dq[i];
  return torque;
}
struct Phase {
  bool contact=true;
  double fraction=.5;
};
using Schedule=std::array<Phase,4>;
class WaveGenerator {
 public:
  WaveGenerator(double period=.45,double stance=.5);
  Schedule update(double time,bool trot);
  double swingTime() const {return period_*(1-stance_);}
  double stanceTime() const {return period_*stance_;}
 private:
  double period_,stance_,epoch_=0,last_=-1;
  bool requested_=false;
  std::array<bool,4> pending_{};
  Schedule state_{};
};
struct Foot { Point position,velocity; };
Foot swing(const Point& start,const Point& end,double clearance,double phase,double duration);
// Position/velocity and desired velocity in world frame, nominal offset in body frame.
Point touchdown(const WaveGenerator&,const Point& position,const Point& velocity,
                const Point& desired,const Point& offset,double yaw,double yawRate,
                double desiredYawRate,double phase);
}
