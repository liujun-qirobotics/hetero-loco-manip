// Replay measured transitions causally. Export pre-update weights for offline
// substitutions only. No measured future sample enters the solver.
#include "../src/online_learner.hpp"
#include <fstream>
#include <sstream>
using namespace paper_model;

int main(int argc,char** argv) {
  if(argc!=2 && argc!=3) return 1;
  const int end_tick=argc==3?std::stoi(argv[2]):15500;
  if(end_tick!=8000 && end_tick!=15500) return 1;
  const std::string dir=std::string(argv[1])+"/";
  LearningScales scales(dir+"learning_scales_v1.yaml");
  FourierMap map;
  OnlineLearner learner(ResidualGp(scales,12,Parameters::Zero(),ResidualGp::prior(scales,4)),.1);
  std::ofstream basis(dir+"basis.csv"),weights(dir+"weights.csv");
  for(auto* file:{&basis,&weights}) {
    file->exceptions(std::ios::failbit|std::ios::badbit);
    file->precision(17);
  }
  for(int i=0;i<rff_count;++i) {
    basis<<map.phase[i];
    for(int j=0;j<468;++j) basis<<','<<map.omega(i,j);
    basis<<'\n';
  }
  std::ifstream in(dir+"mixed.csv.transitions.csv");
  std::string line,field;
  std::getline(in,line);
  int tick=510;
  while(tick<end_tick && std::getline(in,line)) {
    std::istringstream row(line);
    Eigen::VectorXd v(500);
    for(int j=0;j<500;++j) {
      if(!std::getline(row,field,',')) return 2;
      v[j]=std::stod(field);
    }
    if(!v.allFinite() || v[0]!=tick || v[1]!=tick+10) return 3;
    weights<<tick;
    for(double value:learner.mean()) weights<<','<<value;
    weights<<'\n';
    learner.update(v.segment<468>(2),v.tail<6>());
    tick+=10;
  }
  return tick==end_tick?0:4;
}
