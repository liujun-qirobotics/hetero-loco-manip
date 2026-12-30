#include "uncertainty_gate.hpp"
#include <Eigen/Eigenvalues>
#include "residual_gp.hpp"
#include <algorithm>

namespace paper_model {
void UncertaintyGate::configure(const GateMatrix& sigma0,double beta) {
  if(!std::isfinite(beta) || beta<=0 || !sigma0.allFinite() || !sigma0.isApprox(sigma0.transpose()))
    throw std::invalid_argument("Invalid uncertainty gate parameters");
  Eigen::LLT<GateMatrix> factor(sigma0);
  if(factor.info()!=Eigen::Success) throw std::invalid_argument("Nonpositive reference covariance");
  // L^-1 and the symmetric inverse square root differ by an orthogonal factor.
  whitening_=factor.matrixL().solve(GateMatrix::Identity());
  beta_=beta;
}

namespace {
using Spectrum=Eigen::SelfAdjointEigenSolver<GateMatrix>;
Compensation evaluate_gate(const GateMatrix& whitening_,double beta_,const Residual& mean,
                           const GateMatrix& epistemic,Spectrum& eig,int options) {
  if(beta_<=0 || !mean.allFinite() || !epistemic.allFinite() || !epistemic.isApprox(epistemic.transpose()))
    throw std::invalid_argument("Invalid uncertainty gate input");
  const GateMatrix a=whitening_*epistemic*whitening_.transpose();
  if(!a.allFinite()) throw std::overflow_error("Nonfinite whitened covariance");
  eig.compute(a,options);
  if(eig.info()!=Eigen::Success || eig.eigenvalues()[0]<-1e-12*std::max(1.,a.norm()))
    throw std::runtime_error("Invalid epistemic spectrum");
  const double m=(whitening_*mean).eval().stableNorm();
  const double r=beta_*std::sqrt(std::max(0.,eig.eigenvalues()[5]));
  if(!std::isfinite(m) || !std::isfinite(r)) throw std::overflow_error("Nonfinite uncertainty bound");
  return {m,r,m>r ? 1.-r/m : 0.};
}
}

Compensation UncertaintyGate::evaluate(const Residual& mean,const GateMatrix& epistemic) const {
  Spectrum eig;
  return evaluate_gate(whitening_,beta_,mean,epistemic,eig,Eigen::EigenvaluesOnly);
}

GateLinearization UncertaintyGate::linearize(const GpLinearization& gp) const {
  Spectrum eig;
  GateLinearization out;
  out.gate=evaluate_gate(whitening_,beta_,gp.prediction.mean,gp.prediction.epistemic,
                         eig,Eigen::ComputeEigenvectors);
  const double top=std::max(0.,eig.eigenvalues()[5]);
  // For a tied maximum use the trace-one projector, independent of basis.
  const double tolerance=1e-10*top;
  out.top_rank=1;
  while(out.top_rank<6 && top-eig.eigenvalues()[5-out.top_rank]<=tolerance) ++out.top_rank;
  const auto [m,r,eta]=out.gate;
  // Inactive side at the hinge; constant gain convention at zero radius.
  if(m<=r || r==0.) return out;
  const Residual unit=(whitening_*gp.prediction.mean)/m;
  const Residual dm=whitening_.transpose()*unit;
  const auto vectors=eig.eigenvectors().rightCols(out.top_rank);
  const GateMatrix projector=(vectors*vectors.transpose())/double(out.top_rank);
  const GateMatrix dlambda=whitening_.transpose()*projector*whitening_;
  auto block=[&](const auto& derivatives,auto& result) {
    for(int j=0;j<result.cols();++j) {
      const double dl=(dlambda.array()*derivatives.epistemic[j].array()).sum();
      const double dr=.5*beta_*dl/std::sqrt(top);
      result[j]=((r/m)*dm.dot(derivatives.mean.col(j))-dr)/m;
    }
    if(!result.allFinite()) throw std::overflow_error("Nonfinite compensation derivative");
  };
  block(gp.dx,out.dx);
  block(gp.du,out.du);
  return out;
}
}
