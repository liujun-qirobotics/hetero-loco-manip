#pragma once
#include "learning_scales.hpp"
#include <utility>
#include <array>

namespace paper_model {
// Eq. (16): theta stacks six contiguous 64-weight columns of W.
constexpr int parameter_count=6*rff_count;
using Parameters=Eigen::Matrix<double,parameter_count,1>;
using Cov6=Eigen::Matrix<double,6,6>;
using CrossCov=Eigen::Matrix<double,parameter_count,6>;

struct GpPrediction {
  FourierMap::Features phi;
  Residual mean;
  Cov6 epistemic;
};

template<int N>
struct GpDerivatives {
  Eigen::Matrix<double,6,N> mean;
  std::array<Cov6,N> epistemic;
};

struct GpLinearization {
  GpPrediction prediction;
  GpDerivatives<12> dx;
  GpDerivatives<9> du;
};

struct GpInnovation {
  GpPrediction prediction;
  CrossCov pht;
  Residual error;
  Cov6 s0,s1;
};

class ResidualGp {
  friend class OnlineLearner;
  LearningScales scales_;
  FourierMap map_;
  Parameters theta_;
  Eigen::MatrixXd p_;
  double kappa_;

  GpPrediction evaluate(const LearningInput& input,CrossCov& cross) const {
    if(!input.allFinite()) throw std::invalid_argument("Nonfinite GP input");
    return evaluate_features(map_(scales_.normalize(input)),cross);
  }

  GpPrediction evaluate_features(const FourierMap::Features& phi,CrossCov& cross) const {
    GpPrediction out;
    out.phi=phi;
    // Multiply by the nonzero blocks of H only, preserving cross-axis terms.
    for(int a=0;a<6;++a) {
      int offset=a*rff_count;
      out.mean[a]=theta_.segment<rff_count>(offset).dot(out.phi);
      cross.col(a).noalias()=p_.middleCols(offset,rff_count)*out.phi;
    }
    for(int a=0;a<6;++a)
      out.epistemic.row(a).noalias()=out.phi.transpose()*cross.middleRows<rff_count>(a*rff_count);
    out.epistemic=(.5*(out.epistemic+out.epistemic.transpose())).eval();
    if(!out.mean.allFinite() || !out.epistemic.allFinite())
      throw std::runtime_error("Invalid GP prediction");
    return out;
  }

 public:
  // Engineering prior: independent features, full output covariance.
  static Eigen::MatrixXd prior(const LearningScales& scales,double variance_ratio) {
    if(!std::isfinite(variance_ratio) || variance_ratio<=0)
      throw std::invalid_argument("Invalid GP prior variance ratio");
    Eigen::MatrixXd p=Eigen::MatrixXd::Zero(parameter_count,parameter_count);
    for(int i=0;i<6;++i) for(int j=0;j<6;++j)
      p.block(i*rff_count,j*rff_count,rff_count,rff_count).diagonal()
          .setConstant(variance_ratio*scales.sigma0(i,j));
    return p;
  }

  ResidualGp(const LearningScales& scales,double kappa,Parameters theta,Eigen::MatrixXd p)
      :scales_(scales),theta_(std::move(theta)),p_(std::move(p)),kappa_(kappa) {
    if(!std::isfinite(kappa_) || kappa_<=1 || !theta_.allFinite() ||
       p_.rows()!=parameter_count || p_.cols()!=parameter_count ||
       !p_.allFinite() || !p_.isApprox(p_.transpose()) || p_.llt().info()!=Eigen::Success)
      throw std::invalid_argument("Invalid GP posterior or inflation factor");
  }
  const Cov6& reference_covariance() const { return scales_.sigma0; }
  FourierMap::CandidateFeatures linearize_features(const LearningInput& input) const {
    return map_.linearize(input,scales_);
  }
  // Posterior and policy observation fixed throughout differentiation.
  GpLinearization linearize(const LearningInput& input) const;
  GpPrediction predict(const LearningInput& input) const {
    CrossCov cross;
    return evaluate(input,cross);
  }
  // Evaluate a completed transition against the pre-update posterior (21-24).
  GpInnovation innovation(const LearningInput& input,const Residual& measured) const {
    if(!measured.allFinite()) throw std::invalid_argument("Nonfinite GP label");
    GpInnovation out;
    out.prediction=evaluate(input,out.pht);
    out.error=measured-out.prediction.mean;
    out.s0=out.prediction.epistemic+scales_.sigma0;
    out.s1=out.prediction.epistemic+kappa_*scales_.sigma0;
    if(!out.error.allFinite() || !out.s0.allFinite() || !out.s1.allFinite())
      throw std::runtime_error("Invalid GP innovation");
    return out;
  }
};
}
