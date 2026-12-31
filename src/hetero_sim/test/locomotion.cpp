#include "locomotion.hpp"
#include <cmath>
#include <stdexcept>
void check(bool ok) {if(!ok) throw std::runtime_error("Locomotion backend test failed");}
int main(int argc,char** argv){
  using namespace locomotion;
  if(argc!=2)return 1;
  auto fixed=create("guide","/nonexistent",false);
  check(fixed->canWalk());
  for(auto name:{"invalid","guide"}){
    bool rejected=false;
    try {create(name,"",true);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected);
  }
  // Synthetic sensor frames only. No physics stepping or ROS processes.
  mjData d{};
  Torque q=stand;
  d.qpos=q.data();
  double vel[15]{};
  d.qvel=vel;
  std::vector<Joint> legs;
  for(int i=0;i<12;++i)legs.push_back({i,i,i+3,i});
  const Mat rot=Mat::Identity();
  State state{&d,legs,rot,0,.002,0};
  Command cmd{{},false,false,false,0,1};
  check(fixed->step(state,cmd)==Torque{});
  q[4]+=.01;
  vel[9]=.1;
  auto out=fixed->step(state,cmd);
  check(std::abs(out[4]+.8)<1e-10 && std::abs(out[6]+.35)<1e-10);
  cmd.velocity={.23,-.08,.15};
  bool rejected=false;
  try {fixed->step(state,cmd);}catch(const std::logic_error&){rejected=true;}
  check(rejected);
  auto rl=create("rl",argv[1],false);
  check(rl->canWalk());
  Policy original(argv[1]);
  Frame target;
  for(int tick=0;tick<150;++tick) {
    state.tick=tick;
    q[2]=stand[2]+.05*std::sin(.2*tick);
    if(tick%10==0) target=original.step(&d,legs,rot,.23,-.08,.15);
    auto result=rl->step(state,cmd);
    for(int i=0;i<12;++i) {
      double ref=original.kp[i]*(target[i]-q[i])-original.kd[i]*vel[i+3];
      check(std::abs(ref-result[i])<1e-10);
    }
  }
}
