#include "../src/candidate_rollout.hpp"
#include <iostream>
using namespace paper_model;

int main(int argc,char** argv) {
  if(argc!=2) return 1;
  LearningScales scales(argv[1]);
  Parameters theta=Parameters::LinSpaced(-.01,.01);
  auto p=ResidualGp::prior(scales,4);
  Eigen::MatrixXd v=Eigen::MatrixXd::Random(384,4)*.001;
  p+=v*v.transpose();
  auto model=std::make_shared<const ResidualGp>(scales,12,theta,p);
  State x=State::Zero();
  Input u=Input::Zero();
  Observation o=Observation::Random();
  auto snapshot=std::make_shared<const RolloutSnapshot>(
      RolloutSnapshot{510,.02,x,o,.1,.2,1,model});
  CandidateRollout rollout;
  rollout.begin(snapshot);
  for(int i:{49,0,15,15,1,49}) {
    auto expected=.1+.1*std::pow(snapshot->persistence,i);
    if(std::abs(rollout.evaluate(i,x,u).rho-expected)>1e-14) return 10;
  }
  const auto initial=rollout.evaluate(0,x,u);
  auto changed=[&](const GpPrediction& b) {
    return initial.phi!=b.phi && initial.mean!=b.mean && initial.epistemic!=b.epistemic;
  };
  if(!changed(rollout.evaluate(0,State::Ones(),u)) ||
     !changed(rollout.evaluate(0,x,Input::Ones()))) return 2;
  FourierMap map;
  double peak=0;
  for(int i=0;i<50;++i) {
    x[0]=.005*i;
    u[1]=.2*std::sin(i*.1);
    rollout.linearize(.02+i*.02,x,u);
    const auto& result=rollout.evaluate(i,x,u);
    LearningInput s;
    s<<x,o,u;
    const auto phi=map(scales.normalize(s));
    Eigen::MatrixXd h=Eigen::MatrixXd::Zero(6,384);
    for(int a=0;a<6;++a) h.block(a,a*64,1,64)=phi.transpose();
    peak=std::max({peak,(result.phi-phi).norm(),(result.mean-h*theta).norm(),
                   (result.epistemic-h*p*h.transpose()).norm()});
    rollout.final_node(i,x,u);
  }
  if(peak>1e-12 || rollout.stats().final_nodes!=50 || rollout.stats().linearizations!=50) return 3;
  try {rollout.linearize(1.02,x,u); return 4;} catch(const std::invalid_argument&) {}
  try {rollout.linearize(.031,x,u); return 5;} catch(const std::invalid_argument&) {}
  const auto again=rollout.evaluate(0,State::Zero(),Input::Zero());
  if(again.mean!=initial.mean || again.epistemic!=initial.epistemic) return 6;
  rollout.begin(nullptr);
  try {rollout.evaluate(0,x,u); return 7;} catch(const std::invalid_argument&) {}
  std::cout<<"50 nodes, peak norm error "<<peak<<'\n';
}
