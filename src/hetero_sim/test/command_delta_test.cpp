#include "../src/command_delta.hpp"
#include "../src/paper_solver.hpp"
#include "../src/residual_gp.hpp"
#include <iostream>
using namespace paper_model;

int main(int argc,char** argv) {
  if(argc!=2) return 1;
  char error[1024]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[1],nullptr,error,sizeof(error)),mj_deleteModel);
  if(!model) throw std::runtime_error(error);
  Kinematics kin(model.get());
  State x=State::Zero();
  x[2]=.32;
  x.tail<6>()<<0,.70,-1.35,0,.35,0;
  Response response{.32,0.,.08,.41,.21};
  const double w=.005;
  auto c=std::make_shared<SolveContext>();
  MixedCost base(kin,kin.evaluate(x),true,0.,c,SafetyCost{});
  CommandDeltaCost cost(base,w);
  ocs2::TargetTrajectories targets;
  ocs2::PreComputation pre;
  Vec3 prev(.2,-.1,.3);
  ocs2::vector_t z(15);
  z<<prev,x;
  Input u=Input::Constant(.04);
  auto q=cost.getQuadraticApproximation(0,z,u,targets,pre);
  double expected=base.getValue(0,x,u,targets,pre)+.5*w*(u.head<3>()-prev).squaredNorm();
  if(std::abs(q.f-expected)>1e-12 || std::abs(cost.getValue(0,z,u,targets,pre)-expected)>1e-12) return 2;
  for(int i=0;i<6;++i) {
    ocs2::vector_t dz=ocs2::vector_t::Zero(15),du=ocs2::vector_t::Zero(9);
    (i<3?dz:du)[i%3]=1;
    auto eval=[&](double h){return cost.getQuadraticApproximation(0,z+h*dz,u+h*du,targets,pre);};
    double h=1e-5;
    auto a=eval(h),b=eval(-h);
    if(std::abs((a.f-b.f)/(2*h)-q.dfdx.dot(dz)-q.dfdu.dot(du))>1e-9 ||
       ((a.dfdx-b.dfdx)/(2*h)-q.dfdxx*dz-q.dfdux.transpose()*du).norm()>1e-9 ||
       ((a.dfdu-b.dfdu)/(2*h)-q.dfdux*dz-q.dfduu*du).norm()>1e-9) return 3;
  }
  PaperSolver solver(kin,response,kin.evaluate(x),true,0.,SafetyCost{},w);
  auto result=solver.solve(0,x,nullptr,PredictionMode::Nominal,prev);
  if(result.command.head<3>().dot(prev)<=0 || result.max_shooting_defect>1e-5) return 4;
  auto next=solver.solve(.02,x,nullptr,PredictionMode::Nominal,result.command.head<3>());
  if(!next.shifted_warm_start || next.max_shooting_defect>1e-5) return 5;
  try { CommandDeltaCost invalid(base,-1); return 6; } catch(const std::invalid_argument&) {}
}
