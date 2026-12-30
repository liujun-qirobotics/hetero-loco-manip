#include "../src/motion_adapter.hpp"
#include "../src/coordinator.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <random>

using namespace whole_body;
#define CHECK(condition) do {if(!(condition)) throw std::runtime_error(#condition);} while(false)

void replay(const Dynamics& model,const std::string& path) {
  std::ifstream stream(path);
  std::string line;
  std::getline(stream,line);
  State z=State::Zero();
  double squared=0,max_error=0;
  int n=0;
  while(std::getline(stream,line)) {
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream row(line);
    double ref,pitch;
    CHECK(row>>ref>>pitch);
    CHECK(std::isfinite(ref) && std::isfinite(pitch));
    if(n==0) {
      z[3]=ref;
      z[8]=pitch;
    } else {
      Input u=Input::Zero();
      u[3]=ref;
      z=model.step(z,u);
      squared+=std::pow(z[8]-pitch,2);
      max_error=std::max(max_error,std::abs(z[8]-pitch));
    }
    ++n;
  }
  CHECK(n>=150);
  std::cout<<"STANCE pitch replay: "<<n<<" samples, RMSE "<<std::sqrt(squared/(n-1))
           <<" rad, max "<<max_error<<" rad\n";
  CHECK(std::sqrt(squared/(n-1))<.03);
}

int main(int argc,char** argv) {
  CHECK(argc==3 || argc==4);
  const auto params=Parameters::load(argv[1]);
  Dynamics walk(Mode::Walk,params),stance(Mode::Stance,params);
  ocs2::PreComputation pre;
  std::mt19937 random(27);
  std::uniform_real_distribution<double> draw(-1.,1.);
  double max_error=0;
  for(auto* model:{&walk,&stance}) {
    std::unique_ptr<ocs2::SystemDynamicsBase> clone(model->clone());
    for(int n=0;n<40;++n) {
      State z=State::NullaryExpr([&](){return draw(random);});
      Input u=Input::NullaryExpr([&](){return draw(random);});
      const auto l=clone->linearApproximation(0,z,u,pre);
      CHECK((z+dt*l.f-model->step(z,u)).norm()<1e-12);
      for(int i=0;i<26;++i) {
        State dz=State::Zero();
        Input du=Input::Zero();
        if(i<16) dz[i]=1.; else du[i-16]=1.;
        const double h=1e-6;
        const State numeric=(clone->computeFlowMap(0,z+h*dz,u+h*du,pre)-
                             clone->computeFlowMap(0,z-h*dz,u-h*du,pre))/(2*h);
        max_error=std::max(max_error,(numeric-l.dfdx*dz-l.dfdu*du).norm());
      }
      if(model==&walk) {
        paper_model::Input reduced;
        reduced<<u.head<3>(),u.tail<6>();
        const auto old=paper_model::nominal_step(z.tail<12>(),reduced,params.walk);
        CHECK((model->step(z,u).tail<12>()-old).norm()<1e-12);
      } else {
        auto y=model->step(z,u);
        CHECK((y.segment<4>(4)-z.segment<4>(4)).isZero() && y[9]==z[9]);
        CHECK(y.head<3>().isZero());
      }
    }
    // Compare 20 ms optimizer references with ten 2 ms low-level rate updates.
    Handoff h;
    Feedback feedback;
    h.mode=feedback.mode=model==&walk?"walk":"stance";
    feedback.pitch_target=h.pitch_ref=model==&walk?0:-.18;
    State z=measuredState(*model,Physical::Zero(),feedback);
    Coordinator gate;
    CHECK(gate.start(0.));
    for(int k=0;k<150;++k) {
      Input raw=Input::Constant(k<90?2.:-2.);
      auto msg=motionCommand(*model,z,raw,gate.session);
      CHECK(gate.input("skill",msg,k*dt));
      CHECK(std::abs(msg.arm_velocity[5])==arm_speed);
      for(int t=0;t<10;++t) h.step(gate.command(),k*dt+t*.002,.002,0,true,4);
      z=model->step(z,model->project(z,raw));
      CHECK((z.head<3>()-Eigen::Map<Eigen::Vector3d>(h.velocity.data())).norm()<1e-12);
      CHECK(std::abs(z[3]-h.pitch_ref)<1e-12);
    }
  }
  std::cout<<"Max flow derivative error: "<<max_error<<"\n";
  CHECK(max_error<1e-7);
  char error[1024]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> m(mj_loadXML(argv[2],nullptr,error,sizeof(error)),mj_deleteModel);
  if(!m) throw std::runtime_error(error);
  paper_model::Kinematics kin(m.get());
  Physical x=Physical::Zero();
  x[2]=.33;
  State z=stance.initialize(x,Memory::Ones());
  CHECK(z.head<3>().isZero());
  z[3]=0;
  const auto start=kin.worldLink0(x);
  Input request=Input::Zero();
  request[3]=.12;
  for(int k=0;k<50;++k) z=stance.step(z,stance.project(z,request));
  CHECK(std::abs(z[8]-.12)<1e-4);
  CHECK((kin.worldLink0(z.tail<12>()).translation()-start.translation()).norm()>.008);
  CHECK(walk.initialize(z.tail<12>(),z.head<4>())[3]==0);
  try {measuredState(stance,x,Feedback{}); return 2;} catch(const std::invalid_argument&) {}
  try {walk.computeFlowMap(0,z,ocs2::vector_t::Zero(9),pre); return 3;} catch(const std::invalid_argument&) {}
  request[0]=NAN;
  try {walk.project(z,request); return 4;} catch(const std::invalid_argument&) {}
  if(argc==4) replay(stance,argv[3]);
}
