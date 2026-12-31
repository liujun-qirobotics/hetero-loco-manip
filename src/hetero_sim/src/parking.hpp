#pragma once
#include "paper_kinematics.hpp"
#include <vector>

namespace parking {
using paper_model::State;
using paper_model::Arm;
using paper_model::Vec3;
using paper_model::Pose;
struct Task {
  Pose grasp=Pose::Identity();
  double pre=.10,lift=.15;
  bool preferFrontal=false;
  double heading=0.;
};
struct Candidate {
  Vec3 parking;
  double score=0,pitch=0,margin=10,clearance=.020,position_error=0,angle_error=0;
  std::vector<State> path;
  size_t grasp_index=0;
};
struct Result {
  std::vector<Candidate> region;
  int evaluated=0,collisions=0;
  int ikFailures=0,jumps=0,blockedPaths=0;
};
class Planner {
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model;
  std::unique_ptr<mjData,decltype(&mj_deleteData)> data;
  paper_model::Kinematics kin;
  bool guide_;
  int base,mount;
  std::array<int,6> arm{};
  bool collision(const State& x,double& clearance);
  bool solvePose(State& x,const Pose& goal) const;
  bool validate(const State& start,const Task& task,Candidate& c,Result& stats);
 public:
  explicit Planner(const mjModel* scene,bool guide=false);
  Result search(const State& start,const Task& task,bool verify_only=false);
};
}
