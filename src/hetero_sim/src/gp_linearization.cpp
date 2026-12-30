#include "residual_gp.hpp"

namespace paper_model {
namespace {
template<int N>
void differentiate(const Eigen::Matrix<double,rff_count,N>& jac,
                   const Parameters& theta,const CrossCov& pht,GpDerivatives<N>& out) {
  // theta stacks output columns. For each j, B_j=(dH/ds_j) P H^T.
  // Form all N rows of each output block together, reusing P H^T.
  const Eigen::Map<const Eigen::Matrix<double,rff_count,6>> weights(theta.data());
  out.mean.noalias()=weights.transpose()*jac;
  for(int a=0;a<6;++a) {
    const Eigen::Matrix<double,N,6> block=jac.transpose()*pht.middleRows<rff_count>(a*rff_count);
    for(int j=0;j<N;++j) out.epistemic[j].row(a)=block.row(j);
  }
  if(!out.mean.allFinite()) throw std::runtime_error("Nonfinite GP mean derivative");
  for(auto& b:out.epistemic) {
    b=(b+b.transpose()).eval();
    if(!b.allFinite()) throw std::runtime_error("Nonfinite GP covariance derivative");
  }
}
}

GpLinearization ResidualGp::linearize(const LearningInput& input) const {
  const auto features=linearize_features(input);
  CrossCov pht;
  GpLinearization result;
  result.prediction=evaluate_features(features.phi,pht);
  differentiate(features.dx,theta_,pht,result.dx);
  differentiate(features.du,theta_,pht,result.du);
  return result;
}
}
