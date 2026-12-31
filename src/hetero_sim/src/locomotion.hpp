#pragma once
#include "go2_policy.hpp"
#include "walk_level.hpp"
#include "guide_stance.hpp"
#include "../guide/guide.hpp"
#include <memory>

namespace locomotion {
using Torque=guide::Legs;
// Commands use SI units in the body frame. The upstream handoff owns rate
// limits and the stance controller still owns stationary pitch.
struct Command {
  std::array<double,3> velocity;
  bool landing,anchored,release;
  double landingBlend,activation;
};
struct State {
  const mjData* data;
  const std::vector<Joint>& legs;
  const Mat& rotation;
  double pitch,dt;
  int tick;
  guide::Support support{};
};
class Backend {
 public:
  virtual ~Backend()=default;
  virtual const guide::Report* balance() const {return nullptr;}
  virtual bool canWalk() const=0;
  virtual Torque step(const State&,const Command&)=0;
};
inline constexpr Torque stand{0,.8,-1.5,0,.8,-1.5,0,.8,-1.5,0,.8,-1.5};
std::unique_ptr<Backend> create(const std::string& name,const std::string& policyPath,bool level);
}
