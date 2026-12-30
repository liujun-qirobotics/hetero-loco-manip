#include "../src/uncertainty_gate.hpp"
#include "../src/online_learner.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
using namespace paper_model;

void boundaries() {
  UncertaintyGate gate;
  gate.configure(Cov6::Identity(),1.);
  GpLinearization g;
  g.dx.mean.setZero(); g.du.mean.setZero();
  for(auto& d:g.dx.epistemic) d.setZero();
  for(auto& d:g.du.epistemic) d.setZero();
  g.dx.mean(0,0)=1;
  g.prediction.mean=Residual::Unit(0);
  g.prediction.epistemic=Cov6::Identity();
  auto zero=[&] {
    auto l=gate.linearize(g);
    if(!l.dx.isZero(0) || !l.du.isZero(0)) throw std::runtime_error("Boundary gradient");
  };
  zero(); // m=r
  g.prediction.mean*=1e-18;
  zero();
  g.prediction.mean.setZero();
  g.prediction.epistemic.setZero();
  zero();
  g.prediction.mean=2*Residual::Unit(0);
  zero(); // zero radius, nonzero mean
  g.prediction.epistemic.diagonal()<<1,1,.5,.5,.5,.5;
  g.du.epistemic[0](0,0)=2;
  auto tied=gate.linearize(g);
  if(tied.top_rank!=2 || std::abs(tied.du[0]+.25)>1e-12 ||
     std::abs(tied.dx[0]-.25)>1e-12) throw std::runtime_error("Repeated root");
  // One-sided slopes at the split are -0.5 and 0.
  auto f=[&](double h){return gate.evaluate(g.prediction.mean,
      g.prediction.epistemic+h*g.du.epistemic[0]).eta;};
  if(std::abs((f(1e-6)-f(0))/1e-6+.5)>1e-6 || f(-1e-6)!=f(0))
    throw std::runtime_error("One-sided slopes");
}

struct Checks {
  int count=0,active=0,tied=0;
  double peak[2]{};
  void check(const ResidualGp& gp,const LearningInput& s,double beta) {
    UncertaintyGate gate;
    gate.configure(gp.reference_covariance(),beta);
    auto l=gate.linearize(gp.linearize(s));
    auto eta=[&](const LearningInput& x) {
      auto p=gp.predict(x);
      return gate.evaluate(p.mean,p.epistemic).eta;
    };
    if(std::abs(l.gate.eta-eta(s))>1e-12) throw std::runtime_error("Gate value mismatch");
    active+=l.gate.eta>0;
    tied+=l.top_rank>1;
    for(int j=0;j<21;++j) {
      bool u=j>=12;
      const int idx=u?j+447:j;
      LearningInput hi=s,lo=s;
      constexpr double h=2e-6;
      hi[idx]+=h; lo[idx]-=h;
      const double fd=(eta(hi)-eta(lo))/(2*h);
      const double err=std::abs(fd-(u?l.du[j-12]:l.dx[j]));
      if(!(err<1e-7)) throw std::runtime_error("Gate difference "+std::to_string(err));
      peak[u]=std::max(peak[u],err);
    }
    ++count;
  }
  void report() const {
    std::cout<<count<<" samples, "<<active<<" active, "<<tied<<" tied, max eta error x/u "
             <<peak[0]<<" / "<<peak[1]<<'\n';
  }
};
int main(int argc,char** argv) {
  if(argc!=2 && argc!=3) return 1;
  LearningScales base(argv[1]);
  auto prior=ResidualGp::prior(base,4);
  if(argc==2) {
    boundaries();
    Checks checks;
    Eigen::MatrixXd v=Eigen::MatrixXd::Random(parameter_count,16)*.001;
    ResidualGp gp(base,12,Parameters::Random()*.01,prior+v*v.transpose());
    for(int i=0;i<64;++i) checks.check(gp,base.center+LearningInput::Random(),.25+i*.01);
    checks.report();
    return checks.active==0 || checks.tied!=0;
  }
  for(int factor:{1,4,16}) {
    auto scales=base;
    scales.sigma0*=factor;
    OnlineLearner learner(ResidualGp(scales,12,Parameters::Zero(),prior),.1);
    Checks checks;
    std::ifstream in(argv[2]);
    std::string line,field;
    std::getline(in,line);
    while(std::getline(in,line)) {
      std::istringstream row(line);
      Eigen::VectorXd data(500);
      for(int j=0;j<500;++j) {
        if(!std::getline(row,field,',')) return 2;
        data[j]=std::stod(field);
      }
      if(data[0]!=510+10*checks.count || data[1]!=data[0]+10 || !data.allFinite()) return 3;
      const LearningInput s=data.segment<468>(2);
      checks.check(learner.model(),s,1.);
      learner.update(s,data.tail<6>());
    }
    if(checks.count!=749 || !checks.active) return 4;
    std::cout<<"factor "<<factor<<": ";
    checks.report();
  }
}
