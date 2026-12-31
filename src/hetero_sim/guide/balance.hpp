#pragma once
#include <Eigen/Dense>
#include <array>

namespace guide {
using Vector3=Eigen::Vector3d;
using Matrix3=Eigen::Matrix3d;
using FootMatrix=Eigen::Matrix<double,3,4>;
using Contacts=std::array<bool,4>;
struct Composite {
  double mass=0;
  Vector3 com=Vector3::Zero();
  Matrix3 inertia=Matrix3::Zero(); // about COM, axes parallel to world
};
// World-frame ground reaction forces. Columns follow the input foot order.
class BalanceQP {
  FootMatrix previous_=FootMatrix::Zero();
 public:
  void reset() { previous_.setZero(); }
  bool solve(const Composite&,const FootMatrix& points,const Contacts&,
             const Vector3& acceleration,const Vector3& angularAcceleration,
             const Vector3& omega,const Vector3& gravity,FootMatrix& forces);
};
}
