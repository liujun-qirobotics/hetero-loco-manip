#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>
#include <string>

// Shared feature covariance is exact for three independent output priors,
// isotropic reference noise and one joint mixture responsibility per transition.
class ResidualModel {
 public:
  using Input = Eigen::Matrix<double,12,1>;
  using Features = Eigen::Matrix<double,64,1>;
  using Velocity = Eigen::Vector3d;
  explicit ResidualModel(const std::string& method): method_(method) {
    if(method!="nominal" && method!="homogeneous" && method!="heterogeneous")
      throw std::invalid_argument("unknown residual_model: "+method);
    std::mt19937 rng(44);
    std::normal_distribution<double> normal(0,4);
    std::uniform_real_distribution<double> uniform(0,2*std::acos(-1.0));
    for(int i=0;i<64;++i) {
      phase_[i]=uniform(rng);
      for(int j=0;j<12;++j) frequencies_(i,j)=normal(rng);
    }
  }
  Features features(const Input& s) const {
    return (std::sqrt(2./64)*(frequencies_*s+phase_).array().cos()).matrix();
  }
  Velocity mean(const Features& h) const { return weights_.transpose()*h; }

  void update(const Features& h,const Velocity& measured) {
    const Velocity innovation=measured-mean(h);
    error=innovation.norm();
    observed=measured.norm();
    if(method_=="nominal") return;
    if(method_=="homogeneous") {
      weights_.noalias()+=.12*h*innovation.transpose();
      return;
    }
    const Features ph=covariance_*h;
    const double epistemic=std::max(0.,h.dot(ph));
    const double narrow=epistemic+noise, wide=epistemic+25*noise;
    const double log_odds=std::log(.1/.9)+1.5*std::log(narrow/wide)
        +.5*innovation.squaredNorm()*(1/narrow-1/wide);
    rho=1/(1+std::exp(-std::clamp(log_odds,-40.,40.)));
    const double gamma=1-rho;
    const Features gain=ph*(gamma/(noise+gamma*epistemic));
    weights_.noalias()+=gain*innovation.transpose();
    covariance_.noalias()-=gain*ph.transpose();
  }
  Velocity correction(const Features& h) const {
    if(method_=="nominal") return Velocity::Zero();
    if(method_=="homogeneous") return mean(h);
    const double variance=std::max(0.,h.dot(covariance_*h));
    return ((1-rho)*noise/(noise+variance))*mean(h);
  }
  double rho=0,error=0,observed=0;
 private:
  static constexpr double noise=.08*.08;
  std::string method_;
  Eigen::Matrix<double,64,12> frequencies_;
  Features phase_;
  Eigen::Matrix<double,64,3> weights_=Eigen::Matrix<double,64,3>::Zero();
  Eigen::Matrix<double,64,64> covariance_=.04*Eigen::Matrix<double,64,64>::Identity();
};
