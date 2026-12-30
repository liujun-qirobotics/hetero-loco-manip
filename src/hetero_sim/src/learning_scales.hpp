#pragma once
#include "learning_contract.hpp"
#include <Eigen/Cholesky>
#include <yaml-cpp/yaml.h>
#include <random>

namespace paper_model {
struct LearningScales {
  LearningInput center, gain;
  Eigen::Matrix<double,6,6> sigma0;

  explicit LearningScales(const std::string& path) {
    const auto cfg=YAML::LoadFile(path);
    if(cfg["version"].as<int>()!=1 || cfg["dt_s"].as<double>()!=sample_period_s ||
       cfg["kernel_width"].as<double>()!=kernel_width ||
       cfg["axes"].as<std::vector<std::string>>()!=std::vector<std::string>{"x","y","z","yaw","pitch","roll"} ||
       cfg["center"].size()!=468 || cfg["gain"].size()!=468 || cfg["sigma0"].size()!=6)
      throw std::invalid_argument("Incompatible learning scales");
    for(int i=0;i<468;++i) {
      center[i]=cfg["center"][i].as<double>();
      gain[i]=cfg["gain"][i].as<double>();
    }
    for(int i=0;i<6;++i) {
      if(cfg["sigma0"][i].size()!=6) throw std::invalid_argument("Expected 6x6 covariance");
      for(int j=0;j<6;++j) sigma0(i,j)=cfg["sigma0"][i][j].as<double>();
    }
    if(!center.allFinite() || !gain.allFinite() || gain.minCoeff()<=0 ||
       !sigma0.allFinite() || !sigma0.isApprox(sigma0.transpose()) || sigma0.llt().info()!=Eigen::Success)
      throw std::invalid_argument("Invalid normalization or covariance");
  }
  LearningInput normalize(const LearningInput& s) const { return gain.cwiseProduct(s-center); }
};

struct FourierMap {
  using Features=Eigen::Matrix<double,rff_count,1>;
  Eigen::MatrixXd omega{rff_count,468};
  Features phase;
  FourierMap() {
    std::mt19937 rng(rff_seed);
    std::normal_distribution<double> normal(0,1/kernel_width);
    std::uniform_real_distribution<double> angle(0,2*std::acos(-1.));
    for(int i=0;i<rff_count;++i) {
      phase[i]=angle(rng);
      for(int j=0;j<468;++j) omega(i,j)=normal(rng);
    }
  }
  struct CandidateFeatures {
    Features phi;
    Eigen::Matrix<double,rff_count,12> dx;
    Eigen::Matrix<double,rff_count,9> du;
  };

  // Eq. (33), columns in original input units. The frozen o still affects
  // the phase, but contributes no independent SQP decision columns.
  CandidateFeatures linearize(const LearningInput& s,const LearningScales& scales) const {
    const Features z=angles(s,scales);
    const Features slope=-std::sqrt(2./rff_count)*z.array().sin().matrix();
    CandidateFeatures result;
    result.phi=std::sqrt(2./rff_count)*z.array().cos().matrix();
    result.dx=slope.asDiagonal()*omega.leftCols<12>()*scales.gain.head<12>().asDiagonal();
    result.du=slope.asDiagonal()*omega.rightCols<9>()*scales.gain.tail<9>().asDiagonal();
    return result;
  }

  // Full 64 x 468 matrix for diagnostics, kept off the control path.
  Eigen::MatrixXd jacobian(const LearningInput& s,const LearningScales& scales) const {
    const Features slope=-std::sqrt(2./rff_count)*angles(s,scales).array().sin().matrix();
    return slope.asDiagonal()*omega*scales.gain.asDiagonal();
  }

  Features operator()(const LearningInput& normalized) const {
    return (std::sqrt(2./rff_count)*(omega*normalized+phase).array().cos()).matrix();
  }

 private:
  Features angles(const LearningInput& s,const LearningScales& scales) const {
    const Features z=omega*scales.normalize(s)+phase;
    if(!z.allFinite()) throw std::invalid_argument("Nonfinite RFF phase");
    return z;
  }
};
}
