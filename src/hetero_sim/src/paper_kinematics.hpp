#pragma once
#include "model_types.hpp"
#include <Eigen/Geometry>
#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <string>
#include <memory>

namespace paper_model {
using Pose=Eigen::Isometry3d;
using Vec3=Eigen::Vector3d;
using PoseJac=Eigen::Matrix<double,6,12>;
using Arm=Eigen::Matrix<double,6,1>;

inline Pose transform(const double* pos,const double* quat) {
  Pose T=Pose::Identity();
  T.translation()=Eigen::Map<const Vec3>(pos);
  T.linear()=Eigen::Quaterniond(quat[0],quat[1],quat[2],quat[3]).toRotationMatrix();
  return T;
}

// Each copy owns independent Pinocchio scratch storage for solver clones.
class Kinematics {
  struct Impl;
  std::unique_ptr<Impl> impl;
 public:
  Arm lower,upper;
  enum class Backend { Pinocchio, LegacyHelix };
  explicit Kinematics(const mjModel*, Backend backend=Backend::Pinocchio);
  Kinematics(const Kinematics&);
  Kinematics& operator=(const Kinematics&);
  ~Kinematics();
  Pose evaluate(const State&,PoseJac* jac=nullptr) const;
  Pose worldLink0(const State&) const;
  Vec3 fromDeployPosition(const State&,const Vec3& xy_local_z_world) const;
  Vec3 toDeployPosition(const State&,const Vec3& world) const;
};

inline Pose worldBase(const State& x) {
  if(!x.allFinite()) throw std::invalid_argument("Nonfinite robot state");
  Pose b=Pose::Identity();
  b.translation()=x.head<3>();
  b.linear()=(Eigen::AngleAxisd(x[3],Vec3::UnitZ())*Eigen::AngleAxisd(x[4],Vec3::UnitY())*
              Eigen::AngleAxisd(x[5],Vec3::UnitX())).toRotationMatrix();
  return b;
}
}
