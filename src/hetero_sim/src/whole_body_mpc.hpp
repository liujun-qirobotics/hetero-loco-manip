#pragma once
#include "whole_body_dynamics.hpp"
#include <vector>

namespace whole_body {
using Pose=paper_model::Pose;
using Kin=paper_model::Kinematics;
using Preview=std::vector<Eigen::Vector3d>;
struct Guidance {double pitch=0; paper_model::Arm arm=paper_model::Arm::Zero();};
struct Solution {
  Input u=Input::Zero();
  double bound=0,defect=0;
  bool warm=false;
};

// A single active mode and a single warm start. Mode changes invalidate the horizon.
class Mpc {
  struct Impl;
  std::unique_ptr<Impl> impl;
 public:
  Mpc(const Kin&,Parameters);
  ~Mpc();
  void reset();
  Solution solve(Mode mode,const Physical& measured,const Memory& applied,const Pose& goal,
                 const Eigen::Vector3d* parking=nullptr,const Guidance* guidance=nullptr,const Preview& future={});
};
}
