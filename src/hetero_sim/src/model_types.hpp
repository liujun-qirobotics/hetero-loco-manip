#pragma once
#include <Eigen/Core>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace paper_model {
using State = Eigen::Matrix<double,12,1>; // world xyz, continuous yaw/pitch/roll, six arm angles
using Input = Eigen::Matrix<double,9,1>;  // heading-frame vx,vy; yaw rate; six arm rates
constexpr double sample_period_s=.02;
}
