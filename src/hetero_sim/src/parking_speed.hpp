#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <cmath>

namespace whole_body {
// Frozen for one SQP solve, refreshed from measured XY and applied velocity at 50 Hz.
struct ParkingSpeed {
  using Velocity=Eigen::Vector3d;
  static constexpr int rows=16;
  using Bounds=Eigen::Matrix<double,rows,1>;
  Eigen::Matrix<double,rows,3> normals=Eigen::Matrix<double,rows,3>::Zero();
  Bounds bounds;
  const Velocity acceleration{.30,.25,.60};

  ParkingSpeed() {
    // Inscribed dodecagon. Vertices on the axes allow full forward speed.
    for(int i=0;i<12;++i) {
      const double angle=(2*i+1)*std::acos(-1.)/12;
      normals.row(i)<<std::cos(angle),std::sin(angle),0.;
    }
    normals(12,1)=normals(14,2)=1.;
    normals(13,1)=normals(15,2)=-1.;
  }
  static double limit(double distance) {
    // Linear final approach, smoothly joined to a constant-deceleration envelope.
    return distance<=.05 ? 1.2*distance : std::min(.18,std::sqrt(.0036+.144*(distance-.05)));
  }
  Velocity braking(const Velocity& v,double dt) const {
    return v-v.cwiseMax(-acceleration*dt).cwiseMin(acceleration*dt);
  }
  void update(double distance,const Velocity& applied,double dt) {
    bounds.head<12>().setConstant(limit(distance)*std::cos(std::acos(-1.)/12));
    bounds.tail<4>()<<.10,.10,.25,.25;
    // Always admit a reachable braking command, even after a disturbance.
    bounds=bounds.cwiseMax(normals*braking(applied,dt)).cwiseMax(1e-7);
  }
  Velocity seed(const Velocity& prev,const Velocity& requested,double dt) const {
    const Velocity step=acceleration*dt;
    const Velocity candidate=prev+(requested-prev).cwiseMax(-step).cwiseMin(step);
    if((normals*candidate-bounds).maxCoeff()<=0.) return candidate;
    return braking(prev,dt);
  }
};
}
