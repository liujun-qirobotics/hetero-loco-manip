// SPDX-License-Identifier: Apache-2.0
// Adapted from biao's WaveGenerator, GaitGenerator and FeetEndCalc. See ORIGIN.md.
#include "guide.hpp"
#include <cmath>
#include <stdexcept>

namespace guide {
constexpr double pi=3.14159265358979323846;
WaveGenerator::WaveGenerator(double period,double stance):period_(period),stance_(stance) {
  if(!(std::isfinite(period) && period>0 && stance>0 && stance<1))
    throw std::invalid_argument("Invalid Guide gait timing");
}

Schedule WaveGenerator::update(double time,bool trot) {
  if(!std::isfinite(time) || time<0 || time<last_)
    throw std::invalid_argument("Guide requires monotonic simulation time");
  last_=time;
  if(trot!=requested_) {
    for(int i=0;i<4;++i)
      pending_[i]=trot?state_[i].contact:!state_[i].contact;
    if(trot && state_[0].contact && state_[1].contact && state_[2].contact && state_[3].contact)
      epoch_=time;
    requested_=trot;
  }
  // One clock for both diagonal pairs. Snap a sub-nanosecond rounding
  // residual at cycle boundaries before offsetting the second diagonal.
  double cycle=std::fmod(time-epoch_,period_)/period_;
  if(cycle>1-1e-10) cycle=0;
  if(std::abs(cycle-.5)<1e-10) cycle=.5;
  const double opposite=cycle<.5?cycle+.5:cycle-.5;
  const double phases[]={cycle,opposite,opposite,cycle};
  for(int i=0;i<4;++i) {
    const double t=phases[i];
    const Phase wave{t<stance_,t<stance_ ? t/stance_ : (t-stance_)/(1-stance_)};
    // Switch each leg only at matching contact, completing any pending swing.
    if(wave.contact) pending_[i]=false;
    state_[i]=(trot!=pending_[i])?wave:Phase{};
  }
  return state_;
}

Foot swing(const Point& start,const Point& end,double clearance,double phase,double duration) {
  if(!(duration>0 && std::isfinite(duration) && phase>=0 && phase<=1 &&
       std::isfinite(clearance) && clearance>=0)) throw std::invalid_argument("Invalid swing");
  const double a=2*pi*phase;
  Foot foot{};
  for(int i=0;i<3;++i) {
    const double delta=end[i]-start[i];
    foot.position[i]=start[i]+delta*(a-std::sin(a))/(2*pi);
    foot.velocity[i]=delta*(1-std::cos(a))/duration;
  }
  foot.position[2]+=clearance*(1-std::cos(a))/2;
  foot.velocity[2]+=clearance*pi*std::sin(a)/duration;
  return foot;
}

Point touchdown(const WaveGenerator& wave,const Point& position,const Point& velocity,
                const Point& desired,const Point& offset,double yaw,double yawRate,
                double desiredYawRate,double phase) {
  if(!(phase>=0 && phase<=1)) throw std::invalid_argument("Invalid step phase");
  const double dt=(1-phase)*wave.swingTime()+wave.stanceTime()/2;
  const double angle=yaw+std::atan2(offset[1],offset[0])+yawRate*dt+.005*(desiredYawRate-yawRate);
  const double radius=std::hypot(offset[0],offset[1]);
  Point end{radius*std::cos(angle),radius*std::sin(angle),0};
  for(int i=0;i<2;++i) end[i]+=position[i]+velocity[i]*dt+.005*(velocity[i]-desired[i]);
  return end;
}
}
