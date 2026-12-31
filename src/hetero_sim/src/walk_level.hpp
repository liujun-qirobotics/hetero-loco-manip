#pragma once
#include <algorithm>

// Slow pitch trim, independent of gait phase. Positive pitch means nose down.
// Shorten front legs and lengthen hind legs symmetrically while preserving
// thigh + calf/2 (approximate leg axis). Leg order FL, FR, RL, RR.
struct WalkLevel {
  double trim=0,filtered=0;
  void update(double pitch,double dt,double gain=1.5) {
    filtered+=dt/(.12+dt)*(pitch-filtered);
    trim=std::clamp(trim+dt*std::clamp(-gain*filtered,-.10,.10),0.,.12);
  }
  double offset(int i) const {
    return (i<6?1:-1)*(i%3==1?.5:i%3==2?-1:0)*trim;
  }
};
