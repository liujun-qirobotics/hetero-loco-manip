#include "../src/paper_solver.hpp"
#include "../src/residual_gp.hpp"
#include <iostream>
using namespace paper_model;

int main(int argc,char** argv) {
  if(argc!=3) return 1;
  char error[1024]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[1],nullptr,error,sizeof(error)),mj_deleteModel);
  if(!model) throw std::runtime_error(error);
  Kinematics kin(model.get());
  State x=State::Zero();
  x[2]=.32;
  x.tail<6>()<<0,.70,-1.35,0,.35,0;
  Response response{.32,0.,.08,.41,.21};
  auto make=[&](){return PaperSolver(kin,response,kin.evaluate(x),true,0.);};
  auto nominal=make(), active=make(), gated=make();
  LearningScales scales(argv[2]);
  const Observation o=Observation::Zero();
  FourierMap map;
  const auto phi=map(scales.normalize(learning_input(x,o,Input::Zero())));
  Parameters theta=Parameters::Zero();
  theta.head<64>()=.001*phi/phi.squaredNorm();
  auto gp=std::make_shared<const ResidualGp>(scales,12,theta,ResidualGp::prior(scales,.001));
  auto snapshot=[&](double t,double beta) {
    return std::make_shared<const RolloutSnapshot>(RolloutSnapshot{
        500+int(500*t),t,x,o,.1,.1,1,gp,.95,beta});
  };
  constexpr auto learned=PredictionMode::Learned;
  auto ref=nominal.solve(0,x);
  auto off=gated.solve(0,x,snapshot(0,1e6),learned);
  if((ref.command-off.command).norm()>1e-9 || off.rollout.first_correction_mps!=0) return 2;
  auto result=active.solve(0,x,snapshot(0,1),learned);
  const auto& r=result.rollout;
  std::cout<<"command delta norm "<<(ref.command-result.command).norm()
           <<", defect "<<result.max_shooting_defect<<", flow calls "<<r.learned_flow_calls
           <<", linearizations "<<r.learned_linearizations<<'\n';
  if((ref.command-result.command).norm()<1e-4 || r.first_correction_mps<=0 ||
     r.learned_flow_calls<50 || r.learned_linearizations<50 || r.learned_seed_nodes!=50 ||
     r.final_nodes!=50 || result.max_shooting_defect>1e-5) return 3;
  auto warm=active.solve(.02,x,snapshot(.02,1),learned);
  if(!warm.shifted_warm_start || warm.rollout.learned_seed_nodes!=50) return 4;
  try {active.solve(.04,x,nullptr,learned);return 5;} catch(const std::invalid_argument&) {}
  auto reset=active.solve(.04,x);
  if(reset.shifted_warm_start || reset.rollout.learned_flow_calls ||
     (ref.command-reset.command).norm()>1e-9) return 6;
}
