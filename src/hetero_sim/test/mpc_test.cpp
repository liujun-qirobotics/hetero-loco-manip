#include "../src/whole_body_cost.hpp"
#include "../src/mpc_control.hpp"
#include <iostream>
using namespace whole_body;
#define CHECK(expr) do { if(!(expr)) throw std::runtime_error(#expr); } while(false)

int main(int argc,char** argv) {
  CHECK(argc==3);
  char error[1024]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> m(mj_loadXML(argv[1],nullptr,error,sizeof(error)),mj_deleteModel);
  if(!m) throw std::runtime_error(error);
  Kin kin(m.get());
  auto params=Parameters::load(argv[2]);
  Mpc mpc(kin,params);
  Physical x;
  x<<.1,-.2,.32,.21,.08,.01,.12,1.2,-.6,.13,.26,-.16;
  auto ref=std::make_shared<Reference>();
  ref->future={Vec(.2,.1,.3),Vec(.3,.1,.3)};
  CHECK(ref->position(0).isZero());
  CHECK(ref->position(dt).isApprox(ref->future.front()));
  CHECK(ref->position(30*dt).isApprox(ref->future.back()));
  ref->future.clear();
  ref->goal=kin.evaluate(x);
  ref->goal.translation()+=Vec(.15,.02,-.08);
  ref->goal.rotate(Eigen::AngleAxisd(.6,Vec::UnitY()));
  State z;
  z.setZero();
  z.head<4>()<<.01,.02,.03,.04;
  z.tail<12>()=x;
  const Input u=Input::LinSpaced(-.08,.1);
  for(auto mode:{Mode::Walk,Mode::Stance}) {
    ref->reachWeight=mode==Mode::Walk?.08:0.;
    ref->reach=Eigen::Vector2d(.18,-.03);
    ref->park=mode==Mode::Walk;
    ref->guided=mode==Mode::Stance;
    ref->pitch=.12;
    ref->parking=Vec(.3,.1,x[3]+2*std::acos(-1.)-.01);
    Stage stage({kin,ref},mode);
    auto a=stage.evaluate(z,u,true);
    if(ref->park) {
      const auto saved=ref->goal;
      ref->goal.translation().setConstant(3.);
      CHECK(std::abs(stage.evaluate(z,u,false).f-a.f)<1e-12);
      ref->goal=saved;
      ref->parking[2]-=2*std::acos(-1.);
      CHECK(std::abs(stage.evaluate(z,u,false).f-a.f)<1e-12);
    }
    CHECK(std::abs(stage.evaluate(z,u,false).f-a.f)<1e-12);
    for(int i=0;i<stateDim+10;++i) {
      State dz=State::Zero();
      Input du=Input::Zero();
      if(i<stateDim) dz[i]=1; else du[i-stateDim]=1;
      auto value=[&](double h){return stage.evaluate(z+h*dz,u+h*du,false).f;};
      const double numeric=(value(1e-6)-value(-1e-6))/2e-6;
      CHECK(std::abs(numeric-a.dfdx.dot(dz)-a.dfdu.dot(du))<1e-7);
    }
    Dynamics dynamics(mode,params);
    State y=dynamics.initialize(x,Memory::Zero());
    double initial=(kin.evaluate(x).translation()-ref->goal.translation()).norm();
    for(int i=0;i<50;++i) {
      auto result=mpc.solve(mode,y.tail<12>(),y.head<4>(),ref->goal);
      CHECK(result.warm==(i!=0));
      CHECK(result.bound<1e-5 && result.defect<.001);
      if(mode==Mode::Walk) CHECK(result.u[3]==0);
      else CHECK(result.u.head<3>().isZero());
      y=dynamics.step(y,result.u);
    }
    CHECK((kin.evaluate(y.tail<12>()).translation()-ref->goal.translation()).norm()<initial*.5);
  }
  // Fixed input snapshots only. Check the shared speed envelope after warm starts.
  {
    auto config=params;
    config.useGuide();
    Mpc parkingSolver(kin,config);
    for(double distance:{.4,.05,.02,0.}) {
      Vec park(x[0]+distance,x[1],x[3]+.1);
      Memory applied=Memory::Zero();
      applied[0]=std::min(.174,1.2*distance);
      const auto r=parkingSolver.solve(Mode::Walk,x,applied,ref->goal,&park);
      CHECK(r.u.tail<6>().lpNorm<Eigen::Infinity>()<.001);  // numerical drift below 1 mrad/s
      CHECK(r.u.head<2>().norm()<=std::min(.18,1.2*distance)+1e-5);
      CHECK(std::abs(r.u[0]-applied[0])<=.00601);
      CHECK(std::abs(r.u[1])<=.00501 && std::abs(r.u[2])<=.01201);
    }
    Vec park(x[0]+.01,x[1],x[3]);
    Physical displaced=x;
    displaced[6]+=.15;
    const auto correction=parkingSolver.solve(Mode::Walk,displaced,Memory::Zero(),ref->goal,&park);
    CHECK(correction.u[4]<0. && correction.u.tail<6>().cwiseAbs().maxCoeff()<=.25001);
    Memory fast(.17,.02,.1,0.);
    const auto r=parkingSolver.solve(Mode::Walk,x,fast,ref->goal,&park);
    CHECK(std::abs(r.u[0]-.164)<1e-5);
  }
  Guidance guide;
  guide.arm=x.tail<6>(); guide.pitch=.13;
  CHECK(mpc.solve(Mode::Stance,x,Memory::Zero(),ref->goal,nullptr,&guide).u.head<3>().isZero());
  guide.pitch=.3;
  try {mpc.solve(Mode::Stance,x,Memory::Zero(),ref->goal,nullptr,&guide);return 3;}
  catch(const std::invalid_argument&) {}
  Physical bad=x;
  bad[6]=kin.upper[0]+.05;
  try {mpc.solve(Mode::Stance,bad,Memory::Zero(),ref->goal);return 2;}
  catch(const std::invalid_argument&) {}
  CHECK(!mpc.solve(Mode::Stance,x,Memory::Zero(),ref->goal).warm);
  Controller ctrl(kin,params);
  Coordinator gate;
  CHECK(gate.start(0));
  Goal g;
  g.mode=Goal::WALK;
  g.position={.4,0,.5};
  g.orientation_wxyz={1,0,0,0};
  CHECK(!ctrl.accept(g,gate,.01));
  g.session_id=gate.session;
  CHECK(ctrl.accept(g,gate,.02));
  Handoff handoff;
  Feedback feedback;
  ctrl.update(gate,handoff,x,true,feedback);
  CHECK(feedback.mpc_active);
  gate.expire(.33);
  auto cmd=ctrl.update(gate,handoff,x,true,feedback);
  CHECK(!feedback.mpc_active && cmd.mode==0);
  CHECK(gate.start(.34));
  g.session_id=gate.session;
  g.future_xyz={.5,.1};
  CHECK(!ctrl.accept(g,gate,.35) && gate.session.empty());
  CHECK(gate.start(.36));
  g.session_id=gate.session;
  g.future_xyz.clear();
  g.orientation_wxyz.fill(0);
  CHECK(!ctrl.accept(g,gate,.35) && gate.session.empty());
  std::cout<<"Cost gradients, tracking, session expiry and mode reset passed\n";
}
