#pragma once
#include "learnability.hpp"

namespace paper_model {
struct LearningStep {
  Learnability probability;
  Residual innovation;
  CrossCov gain;
};

// One completed transition per call. MPC queries the read-only model.
class OnlineLearner {
  ResidualGp gp_;
  double prior_;
 public:
  OnlineLearner(ResidualGp gp,double prior):gp_(std::move(gp)),prior_(prior) {
    if(!(prior>0 && prior<1)) throw std::invalid_argument("Invalid mixture prior");
  }
  const ResidualGp& model() const { return gp_; }
  const Parameters& mean() const { return gp_.theta_; }
  const Eigen::MatrixXd& covariance() const { return gp_.p_; }
  LearningStep update(const LearningInput& input,const Residual& measured) {
    const auto obs=gp_.innovation(input,measured);
    const auto prob=infer_learnability(obs,prior_);
    LearningStep step{prob,obs.error,CrossCov::Zero()};
    if(prob.gamma==0) return step;
    // (28) B=L L^T. Never divide by a small responsibility.
    const Cov6 b=gp_.scales_.sigma0+prob.gamma*obs.prediction.epistemic;
    Eigen::LLT<Cov6> factor(b);
    if(factor.info()!=Eigen::Success) throw std::runtime_error("Invalid GP gain system");
    Eigen::Matrix<double,6,parameter_count> white=obs.pht.transpose();
    factor.matrixL().solveInPlace(white);
    step.gain=(prob.gamma*factor.matrixU().solve(white)).transpose();
    const Parameters next=gp_.theta_+step.gain*obs.error;
    // (29b) symmetric rank-six downdate, using the pre-update PH^T.
    Eigen::MatrixXd p=gp_.p_;
    p.selfadjointView<Eigen::Lower>().rankUpdate(white.transpose(),-prob.gamma);
    p.triangularView<Eigen::StrictlyUpper>()=p.transpose().triangularView<Eigen::StrictlyUpper>();
    if(!next.allFinite() || !p.allFinite() || p.diagonal().minCoeff()<=0)
      throw std::runtime_error("Invalid GP update");
    gp_.p_.swap(p);
    gp_.theta_=next;
    return step;
  }
};
}
