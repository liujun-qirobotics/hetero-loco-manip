#pragma once
#include "paper_solver.hpp"

namespace paper_model {
inline Input input_limits() {
  Input limits;
  limits<<.6,.4,.6,1.5,1.5,1.5,1.5,1.5,1.5;
  return limits;
}
inline State flow(const State& x,const Input& u,const Response& r) {
  State f;
  const double c=std::cos(x[3]),s=std::sin(x[3]);
  f<<c*u[0]-s*u[1],s*u[0]+c*u[1],(r.height-x[2])/r.tau_height,
     u[2],(r.pitch-x[4])/r.tau_pitch,-x[5]/r.tau_roll,u.tail<6>();
  return f;
}

struct FlowDerivatives {
  Eigen::Matrix<double,12,12> state=Eigen::Matrix<double,12,12>::Zero();
  Eigen::Matrix<double,12,9> input=Eigen::Matrix<double,12,9>::Zero();
};

inline FlowDerivatives linearize_flow(const State& x,const State& velocity,const Response& r) {
  FlowDerivatives jac;
  jac.input.topLeftCorner<2,2>()=Eigen::Rotation2Dd(x[3]).toRotationMatrix();
  jac.input(3,2)=1;
  jac.input.bottomRightCorner<6,6>().setIdentity();
  jac.state(0,3)=-velocity[1];
  jac.state(1,3)=velocity[0];
  jac.state(2,2)=-1/r.tau_height;
  jac.state(4,4)=-1/r.tau_pitch;
  jac.state(5,5)=-1/r.tau_roll;
  return jac;
}

inline State nominal_step(const State& x,const Input& u,const Response& r) {
  return x+sample_period_s*flow(x,u,r);
}
}
