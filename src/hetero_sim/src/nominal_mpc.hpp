#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>

// Local linear MPC. State deviations are accumulated body-frame planar motion,
// yaw and arm joint displacement. A new TCP Jacobian is supplied each cycle.
class NominalMpc {
 public:
  using State = Eigen::Matrix<double,9,1>;
  using Jacobian = Eigen::Matrix<double,3,9>;
  using Matrix = Eigen::Matrix<double,9,9>;
  using Arm = Eigen::Matrix<double,6,1>;
  static constexpr double dt=0.02;
  static constexpr int horizon=50;
  Eigen::Vector3d start;
  Arm posture;
  bool fixed_target=false;

  Eigen::Vector3d reference(double t) const {
    if(fixed_target) return start;
    constexpr double omega=2*3.141592653589793/5;
    return start+Eigen::Vector3d(-.2*t,.15*std::sin(omega*t),.15*(std::cos(omega*t)-1));
  }

  State solve(double t,const Eigen::Vector3d& tip,const Jacobian& jac,
              const Eigen::Vector3d& drift_velocity,const Arm& angles,double yaw,double yaw_start,const Eigen::Vector3d& velocity_bias) const {
    // Penalize TCP error, arm drift and yaw. A Cartesian cost alone leaves
    // infinitely many equivalent distributions of base and arm motion.
    Matrix Q=jac.transpose()*jac;
    State drift=State::Zero();
    drift[2]=std::remainder(yaw-yaw_start,2*3.141592653589793);
    drift.tail<6>()=angles-posture;
    State posture_weights;
    posture_weights<<0,0,.035,.004,.004,.004,.002,.002,.002;
    Q.diagonal()+=posture_weights;
    Matrix R=Matrix::Zero();
    R.diagonal()<<.004,.016,.025,.00025,.00025,.00025,.0004,.0004,.0004;
    Matrix P=Matrix::Zero();
    State p=State::Zero(), command=State::Zero();
    for(int k=horizon;k>=1;--k) {
      P+=Q;
      // Short-lived measured motion (including roll, pitch and heave) at
      // the beginning of the rollout. No online parameter fitting.
      constexpr double decay_time=.035;
      const double drift_time=decay_time*(1-std::exp(-k*dt/decay_time));
      p+=jac.transpose()*(tip+drift_time*drift_velocity+.08*(1-std::exp(-(k*dt-drift_time)/.08))*velocity_bias-reference(t+k*dt))+posture_weights.cwiseProduct(drift);
      Eigen::LDLT<Matrix> factor(R+dt*dt*P);
      command=-factor.solve(dt*p);
      p+=dt*P*command;
      Matrix correction=dt*dt*P*factor.solve(P);
      P-=correction;
    }
    return command;
  }
};
