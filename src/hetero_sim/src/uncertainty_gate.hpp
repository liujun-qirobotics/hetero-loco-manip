#pragma once
#include "rollout_snapshot.hpp"

namespace paper_model {
using GateMatrix=Eigen::Matrix<double,6,6>;
struct GpLinearization;
struct GateLinearization {
  Compensation gate;
  Eigen::Matrix<double,1,12> dx=Eigen::Matrix<double,1,12>::Zero();
  Eigen::Matrix<double,1,9> du=Eigen::Matrix<double,1,9>::Zero();
  int top_rank=0;
};
class UncertaintyGate {
  GateMatrix whitening_=GateMatrix::Identity();
  double beta_=0;
 public:
  void configure(const GateMatrix& sigma0,double beta);
  GateLinearization linearize(const GpLinearization& prediction) const;
  Compensation evaluate(const Residual& mean,const GateMatrix& epistemic) const;
};
}
