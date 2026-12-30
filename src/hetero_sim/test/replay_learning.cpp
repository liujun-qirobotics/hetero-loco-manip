#include "../src/online_learner.hpp"
#include <fstream>
#include <sstream>
#include <iostream>

using namespace paper_model;
struct Trial {LearningInput s; Residual d;};
struct Setting {const char* name; double noise,alpha,kappa,prior;};
int main(int argc,char** argv) {
  if(argc!=2) return 1;
  const std::string root=std::string(argv[1])+"/";
  const LearningScales base(root+"learning_scales_v1.yaml");
  std::ofstream out;
  out.exceptions(std::ios::failbit|std::ios::badbit);
  out.open(root+"scores.csv");
  out.precision(16);
  out<<"trial,setting,tick,rho,gamma,nis,theta_step,full_step";
  for(int j=0;j<6;++j) out<<",d"<<j<<",e"<<j;
  out<<'\n';
  const Setting settings[]={{"base",1,4,12,.1},{"noise4",4,4,12,.1},{"noise16",16,4,12,.1},
    {"alpha16",1,16,12,.1},{"alpha64",1,64,12,.1},{"kappa4",1,4,4,.1},
    {"kappa48",1,4,48,.1},{"prior01",1,4,12,.01},{"prior25",1,4,12,.25}};
  for(std::string name:{"quiet","push","moving","home"}) {
    std::ifstream in(root+name+".csv.transitions.csv");
    std::string line,field;
    std::getline(in,line);
    std::vector<Trial> data;
    while(std::getline(in,line)) {
      std::istringstream row(line);
      Eigen::VectorXd a(500);
      for(int j=0;j<500;++j) {
        if(!std::getline(row,field,',')) return 2;
        a[j]=std::stod(field);
      }
      if(!a.allFinite() || a[0]!=510+data.size()*10 || a[1]!=a[0]+10) return 3;
      PendingTransition pending{int(a[0]),a.segment<12>(470)};
      if(!pending.finish(int(a[1]),a.segment<12>(482)).isApprox(a.tail<6>(),1e-10)) return 4;
      data.push_back({a.segment<468>(2),a.tail<6>()});
    }
    if(data.size()!=749) return 5;
    for(auto cfg:settings) {
      if(name=="home" && std::string(cfg.name)!="base") continue;
      auto scales=base;
      scales.sigma0*=cfg.noise;
      // Hold P0 fixed when varying the reference noise alone.
      OnlineLearner learner(ResidualGp(scales,cfg.kappa,Parameters::Zero(),
                          ResidualGp::prior(base,cfg.alpha)),cfg.prior);
      int tick=510;
      for(const auto& sample:data) {
        const auto obs=learner.model().innovation(sample.s,sample.d);
        // Counterfactual at exactly the same posterior; no second training stream.
        const Parameters full=obs.pht*obs.s0.llt().solve(obs.error);
        const auto step=learner.update(sample.s,sample.d);
        const auto& prob=step.probability;
        out<<name<<','<<cfg.name<<','<<tick<<','<<prob.rho<<','<<prob.gamma<<','<<prob.nis0
           <<','<<(step.gain*step.innovation).norm()<<','<<full.norm();
        for(int j=0;j<6;++j) out<<','<<sample.d[j]<<','<<step.innovation[j];
        out<<'\n';
        tick+=10;
      }
      if(learner.covariance().llt().info()!=Eigen::Success) return 6;
    }
  }
  out.close();
}
