#pragma once
#include <Eigen/Core>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace paper_model {
using State = Eigen::Matrix<double,12,1>; // world xyz, continuous yaw/pitch/roll, six arm angles
using Input = Eigen::Matrix<double,9,1>;  // heading-frame vx,vy; yaw rate; six arm rates
using Residual = Eigen::Matrix<double,6,1>;
constexpr int physics_ticks_per_sample=10;
constexpr double sample_period_s=.02;

// Cache the prediction made with the command actually dispatched at start_tick.
struct PendingTransition {
  std::int64_t start_tick;
  State nominal_next;

  Residual finish(std::int64_t end_tick,const State& measured_next) const {
    if(end_tick-start_tick!=physics_ticks_per_sample)
      throw std::invalid_argument("Nonconsecutive 50 Hz transition");
    if(!nominal_next.allFinite() || !measured_next.allFinite())
      throw std::invalid_argument("Nonfinite state in residual label");
    Residual d=measured_next.head<6>()-nominal_next.head<6>();
    for(int i=3;i<6;++i) d[i]=std::atan2(std::sin(d[i]),std::cos(d[i]));
    return d;
  }
};
}
