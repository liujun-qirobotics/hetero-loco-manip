#pragma once
#include "paper_dynamics.hpp"
#include <deque>
#include <ostream>

namespace paper_model {
class ResponseTrial {
  struct Sample { State measured; Input applied; };
  std::deque<Sample> history;
  Response response;
  Kinematics kin;
  int axis;
  double amplitude;
  bool walk_stop;

 public:
  ResponseTrial(Response r,const mjModel* model,int channel,double magnitude,bool cycling=false)
      :response(r),kin(model),axis(channel),amplitude(magnitude),walk_stop(cycling) {
    if(walk_stop && (axis!=0 || amplitude==0))
      throw std::invalid_argument("Walk-stop requires a nonzero longitudinal command");
    if(axis<0 || axis>2 || !std::isfinite(amplitude) || std::abs(amplitude)>input_limits()[axis])
      throw std::invalid_argument("Invalid velocity step");
  }

  int end_tick() const { return walk_stop?8000:4500; }

  Input command(int tick) const {
    Input u=Input::Zero();
    if(walk_stop) {
      // Two identical 3 s plateaus with a 1 s linear deceleration.
      for(int start:{1500,5000}) {
        int age=tick-start;
        if(age>=0 && age<2000)
          u[0]=amplitude*std::min(1.,(2000-age)/500.);
      }
    } else if(tick>=1500 && tick<3500) u[axis]=amplitude;
    return u;
  }

  void record(std::ostream& out,int tick,const State& x,const Vec3& tip) {
    const Input u=command(tick);
    if(history.empty())
      out<<"time,vx_cmd,vy_cmd,wz_cmd,x,y,z,yaw,pitch,roll,shoulder,tcp_x,tcp_y,tcp_z"
            ",base_m_20ms,angle_rad_20ms,tcp_m_20ms,base_m_1s,angle_rad_1s,tcp_m_1s\n";
    out<<tick*.002;
    for(int i=0;i<3;++i) out<<','<<u[i];
    for(int i=0;i<6;++i) out<<','<<x[i];
    out<<','<<x[7]<<','<<tip.x()<<','<<tip.y()<<','<<tip.z();
    for(size_t steps:{1u,50u}) {
      if(history.size()<steps) {out<<",,,"; continue;}
      auto begin=history.end()-steps;
      State prediction=begin->measured;
      for(auto it=begin;it!=history.end();++it)
        prediction=nominal_step(prediction,it->applied,response);
      State diff=x-prediction;
      for(int i=3;i<6;++i) diff[i]=std::atan2(std::sin(diff[i]),std::cos(diff[i]));
      out<<','<<diff.head<3>().norm()<<','<<diff.segment<3>(3).norm()
         <<','<<(tip-kin.evaluate(prediction).translation()).norm();
    }
    out<<'\n';
    history.push_back({x,u});
    if(history.size()>50) history.pop_front();
  }
};
}
