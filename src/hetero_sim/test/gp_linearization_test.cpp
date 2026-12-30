#include "../src/online_learner.hpp"
#include <fstream>
#include <iostream>
#include <sstream>

using namespace paper_model;

struct Checks {
  int samples=0;
  double mean[2]{},cov[2]{};
  void operator()(const ResidualGp& gp,const LearningInput& s) {
    const auto l=gp.linearize(s);
    const auto p=gp.predict(s);
    if(!p.mean.isApprox(l.prediction.mean,1e-13) ||
       !p.epistemic.isApprox(l.prediction.epistemic,1e-13) ||
       !p.phi.isApprox(l.prediction.phi,1e-13)) throw std::runtime_error("Prediction mismatch");
    for(int j=0;j<21;++j) {
      const bool u=j>=12;
      const int idx=u?j+447:j;
      const double h=2e-6;
      LearningInput plus=s,minus=s;
      plus[idx]+=h;
      minus[idx]-=h;
      const auto hi=gp.predict(plus),lo=gp.predict(minus);
      const Residual dm=u?Residual(l.du.mean.col(j-12)):Residual(l.dx.mean.col(j));
      const Cov6& da=u?l.du.epistemic[j-12]:l.dx.epistemic[j];
      if(da!=da.transpose()) throw std::runtime_error("Asymmetric derivative");
      const double em=(dm-(hi.mean-lo.mean)/(2*h)).cwiseAbs().maxCoeff();
      const double ea=(da-(hi.epistemic-lo.epistemic)/(2*h)).cwiseAbs().maxCoeff();
      if(!(em<1e-9 && ea<1e-11)) throw std::runtime_error("Derivative mismatch at "+std::to_string(idx));
      mean[u]=std::max(mean[u],em);
      cov[u]=std::max(cov[u],ea);
    }
    ++samples;
  }
  void report() const {
    std::cout<<samples<<" samples, "<<samples*21<<" directions, max abs error mean x/u "
             <<mean[0]<<" / "<<mean[1]<<", covariance x/u "<<cov[0]<<" / "<<cov[1]<<'\n';
  }
};

int main(int argc,char** argv) {
  if(argc!=2 && argc!=3) return 1;
  LearningScales base(argv[1]);
  const auto prior=ResidualGp::prior(base,4);
  if(argc==2) {
    Checks check;
    ResidualGp initial(base,12,Parameters::Zero(),prior);
    check(initial,base.center);
    // Break separability between output axes and feature indices.
    Eigen::MatrixXd v=Eigen::MatrixXd::Random(parameter_count,16)*.001;
    ResidualGp gp(base,12,Parameters::Random()*.01,prior+v*v.transpose());
    for(int i=0;i<32;++i) check(gp,base.center+LearningInput::Random());
    const auto l=gp.linearize(base.center);
    if(l.du.epistemic[0].isDiagonal() || l.dx.mean.isZero()) return 2;
    try {gp.linearize(LearningInput::Constant(NAN)); return 3;}
    catch(const std::invalid_argument&) {}
    check.report();
    return 0;
  }
  for(int factor:{1,4,16}) {
    auto scales=base;
    scales.sigma0*=factor;
    OnlineLearner learner(ResidualGp(scales,12,Parameters::Zero(),prior),.1);
    Checks check;
    std::ifstream in(argv[2]);
    std::string line,field;
    std::getline(in,line);
    while(std::getline(in,line)) {
      std::istringstream row(line);
      Eigen::VectorXd data(500);
      for(int j=0;j<500;++j) {
        if(!std::getline(row,field,',')) return 4;
        data[j]=std::stod(field);
      }
      if(data[0]!=510+10*check.samples || data[1]!=data[0]+10 || !data.allFinite()) return 5;
      const LearningInput s=data.segment<468>(2);
      check(learner.model(),s);
      learner.update(s,data.tail<6>());
    }
    if(check.samples!=749) return 6;
    std::cout<<"factor "<<factor<<": ";
    check.report();
  }
}
