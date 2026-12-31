#pragma once
#include <array>

namespace whole_body {
// Order shared by the 500 Hz handoff and the 50 Hz prediction model.
inline constexpr std::array<double,4> magnitude{.6,.4,.6,.16};
inline constexpr std::array<double,4> slew{.5,.5,1.,.25};
inline constexpr std::array<double,4> guide_magnitude{.4,.3,.5,.22};
inline constexpr double guide_planned_pitch=.19;
static_assert(guide_planned_pitch < guide_magnitude[3]);
inline constexpr double arm_speed=1.5;
}
