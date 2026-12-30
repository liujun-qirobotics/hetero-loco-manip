#pragma once
#include "residual_gp.hpp"

namespace paper_model {
struct Learnability {
  double rho, gamma;  // joint nonreference and reference probabilities
  double log_odds;
  double nis0, nis1;
};

// Eqs. (25)-(27). A single latent condition is shared by all six axes.
inline Learnability infer_learnability(const GpInnovation& sample,double prior) {
  if(!(prior>0 && prior<1) || !sample.error.allFinite())
    throw std::invalid_argument("Invalid unlearnability prior or innovation");
  auto likelihood=[&](const Cov6& s) {
    if(!s.allFinite() || !s.isApprox(s.transpose()))
      throw std::invalid_argument("Invalid innovation covariance");
    Eigen::LLT<Cov6> factor(s);
    if(factor.info()!=Eigen::Success)
      throw std::invalid_argument("Innovation covariance must be positive definite");
    const Residual white=factor.matrixL().solve(sample.error);
    const double half_logdet=factor.matrixLLT().diagonal().array().log().sum();
    return std::make_pair(half_logdet,white.squaredNorm());
  };
  const auto ref=likelihood(sample.s0);
  const auto wide=likelihood(sample.s1);
  const double odds=std::log(prior)-std::log1p(-prior)
                    +(ref.first-wide.first)+.5*(ref.second-wide.second);
  if(!std::isfinite(odds)) throw std::overflow_error("Nonfinite posterior log odds");
  // Evaluate both tails separately so gamma survives rounding of rho to one.
  const double t=std::exp(-std::abs(odds));
  const double small=t/(1+t), large=1/(1+t);
  return {odds>=0?large:small,odds>=0?small:large,odds,ref.second,wide.second};
}
}
