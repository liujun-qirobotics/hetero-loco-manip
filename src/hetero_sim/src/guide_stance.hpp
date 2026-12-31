#pragma once
#include "balance.hpp"
#include "joints.hpp"
#include "guide.hpp"
#include <vector>

namespace guide {
struct Support {
  const mjModel* model=nullptr;
  int base=-1;
  std::array<int,4> feet{};
  std::array<int,4> contactIndex{-1,-1,-1,-1};
  bool enabled=false;
  double pitchTarget=0;
  bool coordinated=false;
};
struct Report {
  Composite body;
  FootMatrix forces=FootMatrix::Zero();
  double blend=0;
  double pitch=0;
  Point velocity{};
  bool moving=false;
  bool solved=false;
  const char* mode="fixed_stand";
};
Composite composite(const mjModel*,const mjData*,int base);
class Stance {
  BalanceQP qp_;
  Vector3 anchor_=Vector3::Zero();
  Matrix3 desired_=Matrix3::Identity();
  WaveGenerator wave_{.45,.60};
  Schedule phase_{};
  FootMatrix nominal_,start_;
  Vector3 speed_=Vector3::Zero();
  bool moving_=false;
  double pitch_=0,levelTime_=0,quiet_=0;
  bool leveling_=false;
  double settle_=0;
  double elapsed_=0;
  std::vector<double> jac_;
 public:
  Report report;
  Legs update(const Support&,const mjData*,const std::vector<Joint>&,
              const Legs& fixed,double dt,const Point& command);
};
}
