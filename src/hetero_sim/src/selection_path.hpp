#pragma once
#include "paper_kinematics.hpp"

namespace paper_model {
// Independent tuning path. Start exactly at the initial TCP position.
inline Vec3 selection_offset(double t) {
  const double phase=t*(2*std::acos(-1.)/5.);
  return Vec3(-.18*t,.12*std::sin(phase),-.065*std::sin(2*phase));
}
}
