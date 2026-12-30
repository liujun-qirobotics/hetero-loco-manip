#include "../src/mixed_prediction.hpp"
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
  LearningScales scales(argv[2]);
  const Observation o=Observation::Zero();
  FourierMap map;
  const auto phi=map(scales.normalize(learning_input(x,o,Input::Zero())));
  Parameters theta=Parameters::Zero();
  theta.head<64>()=.001*phi/phi.squaredNorm();
  auto gp=std::make_shared<const ResidualGp>(scales,12,theta,ResidualGp::prior(scales,.001));
  auto c=std::make_shared<SolveContext>();
  c->mixed=true;
  SafetyCost s;
  s.input*=2.;
  MixedCost cost(kin,kin.evaluate(x),true,0.,c,s);
  TrackingCost normal(kin,kin.evaluate(x),true,0.);
  ocs2::TargetTrajectories targets;
  ocs2::PreComputation pre;
  State y=x;
  y[0]+=.04; y[7]-=.2;
  Input u=Input::Constant(.03);
  for(double r:{0.,.35,1.}) {
    c->begin(std::make_shared<const RolloutSnapshot>(RolloutSnapshot{500,0,x,o,.1,r,1,gp,.95,1.}));
    if(std::abs(c->cost_weight(.02)-(.1+.95*(r-.1)))>1e-12) return 2;
    auto l=linearize_learned(0,y,u,response,*c);
    mix_linearization(l,x,y,r);
    auto step=[&](State a,Input b)->State {
      return (1-r)*learned_step(0,a,b,response,*c)+r*conservative_step(x,a,b);
    };
    if((l.next-step(y,u)).norm()>1e-12 ||
       (l.next-y-.02*l.velocity).norm()>1e-12) return 3;
    auto q=cost.getQuadraticApproximation(0,y,u,targets,pre);
    auto n=normal.getQuadraticApproximation(0,y,u,targets,pre);
    Arm e=y.tail<6>()-s.pose;
    double expected=(1-r)*n.f+.5*r*(e.dot(s.arm.cwiseProduct(e))+u.dot(s.input.cwiseProduct(u)));
    if(std::abs(expected-q.f)>1e-12) return 4;
    n.dfdxx*=1-r; n.dfdxx.diagonal().tail<6>()+=r*s.arm;
    n.dfduu*=1-r; n.dfduu.diagonal()+=r*s.input;
    if((q.dfdxx-n.dfdxx).norm()+(q.dfduu-n.dfduu).norm()+
       (q.dfdux-(1-r)*n.dfdux).norm()>1e-12) return 5;
    for(int i=0;i<21;++i) {
      State a=State::Zero(); Input b=Input::Zero();
      if(i<12) a[i]=1; else b[i-12]=1;
      const double h=1e-6;
      State fd=(step(y+h*a,u+h*b)-step(y-h*a,u-h*b))/(2*h);
      if((fd-l.discrete.state*a-l.discrete.input*b).norm()>1e-6 ||
         (fd-a-.02*(l.continuous.state*a+l.continuous.input*b)).norm()>1e-6) return 6;
      auto value=[&](double d){return cost.getValue(0,y+d*a,u+d*b,targets,pre);};
      if(std::abs((value(h)-value(-h))/(2*h)-q.dfdx.dot(a)-q.dfdu.dot(b))>1e-7 ||
         std::abs(value(0)-expected)>1e-12) return 7;
    }
  }
  s.pose[1]=-1;
  try { MixedCost invalid(kin,kin.evaluate(x),true,0.,c,s); return 8; }
  catch(const std::invalid_argument&) {}
}
