#include "../src/learned_dynamics.hpp"
#include "../src/shadow_learner.hpp"
#include <fstream>
#include <iostream>
#include <sstream>

using namespace paper_model;
struct Checks {
  double discrete[2]{},continuous[2]{};
  int samples=0,active=0;
  void check(FrozenRollout snapshot,const Input& u,const Response& r,size_t i) {
    CandidateRollout rollout;
    rollout.begin(snapshot);
    const auto& x=snapshot->measured;
    const auto l=linearize_learned(i,x,u,r,rollout);
    const State y=learned_step(i,x,u,r,rollout);
    if((l.next-y).norm()>1e-12 || (x+sample_period_s*l.velocity-y).norm()>1e-12)
      throw std::runtime_error("Euler prediction mismatch");
    auto nominal=linearize_flow(x,flow(x,u,r),r);
    if(l.continuous.state.bottomRows<6>()!=nominal.state.bottomRows<6>() ||
       l.continuous.input.bottomRows<6>()!=nominal.input.bottomRows<6>())
      throw std::runtime_error("Arm rows changed");
    if(l.eta==0 && (l.continuous.state!=nominal.state || l.continuous.input!=nominal.input ||
                    l.next!=nominal_step(x,u,r))) throw std::runtime_error("Inactive gate mismatch");
    for(int j=0;j<21;++j) {
      bool control=j>=12;
      State xp=x,xm=x;
      Input up=u,um=u;
      constexpr double h=2e-6;
      if(control) {up[j-12]+=h; um[j-12]-=h;}
      else {xp[j]+=h; xm[j]-=h;}
      const State yp=learned_step(i,xp,up,r,rollout),ym=learned_step(i,xm,um,r,rollout);
      auto col=[&](const FlowDerivatives& d)->State {
        if(control) return d.input.col(j-12);
        return d.state.col(j);
      };
      double ed=((yp-ym)/(2*h)-col(l.discrete)).cwiseAbs().maxCoeff();
      double ec=(((yp-xp)-(ym-xm))/(2*h*sample_period_s)-col(l.continuous)).cwiseAbs().maxCoeff();
      if(!(ed<1e-8 && ec<5e-7)) throw std::runtime_error("Difference at column "+std::to_string(j));
      discrete[control]=std::max(discrete[control],ed);
      continuous[control]=std::max(continuous[control],ec);
    }
    ++samples;
    active+=l.eta>0;
  }
  void report() const {
    std::cout<<samples<<" samples, "<<active<<" active, max error discrete x/u "
             <<discrete[0]<<" / "<<discrete[1]<<", Euler flow x/u "
             <<continuous[0]<<" / "<<continuous[1]<<'\n';
  }
};

int main(int argc,char** argv) {
  if(argc!=3 && argc!=4) return 1;
  auto cfg=YAML::LoadFile(argv[2]);
  Response r{cfg["height_m"].as<double>(),cfg["pitch_rad"].as<double>(),cfg["tau_height_s"].as<double>(),
             cfg["tau_pitch_s"].as<double>(),cfg["tau_roll_s"].as<double>()};
  if(argc==3) {
    LearningScales base(argv[1]);
    Eigen::MatrixXd f=Eigen::MatrixXd::Random(384,16)*.001;
    auto model=std::make_shared<const ResidualGp>(base,12,Parameters::Random()*.01,
                                                 ResidualGp::prior(base,4)+f*f.transpose());
    Checks checks;
    for(int i=0;i<50;++i) {
      State x=State::Random();
      x[3]=.15*i-3.7;
      auto snapshot=std::make_shared<const RolloutSnapshot>(RolloutSnapshot{
          510,.02,x,Observation::Random(),.1,1.,1,model,.95,i%5==0?1e6:.3});
      checks.check(snapshot,Input::Random(),r,i);
    }
    checks.report();
    return checks.active==0 || checks.active>=checks.samples;
  }
  for(int factor:{1,4,16}) {
    ShadowLearner learner(argv[1],factor);
    Checks checks;
    std::ifstream in(argv[3]);
    std::string line,field;
    std::getline(in,line);
    LearningInput previous;
    Residual label;
    while(std::getline(in,line)) {
      std::istringstream row(line);
      Eigen::VectorXd data(500);
      for(int j=0;j<500;++j) {
        if(!std::getline(row,field,',')) return 2;
        data[j]=std::stod(field);
      }
      int tick=510+10*checks.samples;
      if(data[0]!=tick || data[1]!=tick+10 || !data.allFinite()) return 3;
      if(checks.samples) learner.update(tick,previous,label);
      previous=data.segment<468>(2);
      label=data.tail<6>();
      auto snapshot=learner.freeze(tick,(tick-500)*.002,previous.head<12>(),previous.segment<447>(12));
      checks.check(snapshot,previous.tail<9>(),r,0);
    }
    if(checks.samples!=749 || checks.active==0 || checks.active==749) return 4;
    std::cout<<"factor "<<factor<<": ";
    checks.report();
  }
}
