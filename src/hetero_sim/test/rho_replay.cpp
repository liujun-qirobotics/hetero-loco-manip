#include "../src/online_learner.hpp"
#include <fstream>
#include <sstream>
using namespace paper_model;

// Recompute each posterior from scratch, retaining the pre-update covariance.
int main(int argc,char** argv) {
  const bool freeze=argc==6 && std::string(argv[5])=="--freeze-first-lap";
  Parameters first_lap=Parameters::Zero();
  const bool attribution=argc==6 && std::string(argv[5])=="--attribution";
  if(argc!=5 && !freeze && !attribution && (argc!=6 || std::string(argv[5])!="--gamma")) return 1;
  LearningScales scales(argv[1]);
  auto p=ResidualGp::prior(scales,4);
  scales.sigma0*=std::stoi(argv[3]);
  OnlineLearner learner(ResidualGp(scales,12,Parameters::Zero(),std::move(p)),.1);
  std::ifstream in(argv[2]);
  std::ofstream out(argv[4]);
  out.exceptions(std::ios::badbit|std::ios::failbit);
  out.precision(17);
  std::string line,field;
  std::getline(in,line);
  int tick=510;
  while(std::getline(in,line)) {
    std::istringstream row(line);
    Eigen::VectorXd v(500);
    for(int i=0;i<500;++i) {
      if(!std::getline(row,field,',')) return 2;
      v[i]=std::stod(field);
    }
    if(!v.allFinite() || v[0]!=tick || v[1]!=tick+10) return 3;
    tick+=10;
    LearningInput x=v.segment<468>(2);
    const auto prediction=learner.model().predict(x);
    const auto& a=prediction.epistemic;
    const FourierMap::Features prior_x=learner.mean().head<rff_count>();
    auto step=learner.update(x,v.tail<6>());
    out<<v[1]<<','<<step.probability.rho<<','<<step.probability.log_odds;
    for(double e:step.innovation) out<<','<<e;
    for(int i=0;i<36;++i) out<<','<<a.data()[i];
    if(argc==6) out<<','<<step.probability.gamma;
    if(freeze) {
      // Snapshot after the transition ending at 6 s, evaluate on later inputs only.
      if(tick==3000) first_lap=learner.mean();
      for(int j=0;j<6;++j)
        out<<','<<first_lap.segment<rff_count>(j*rff_count).dot(prediction.phi);
    }
    if(attribution) {
      // Pre-update features and realized change in the X weight vector.
      for(double z:prediction.phi) out<<','<<z;
      for(int j=0;j<rff_count;++j) out<<','<<learner.mean()[j]-prior_x[j];
    }
    out<<'\n';
  }
  return tick==510;
}
