#include "teleop/command_mapper.hpp"
#include "guide.hpp"
#include <cmath>
#include <stdexcept>
using namespace guide;
void check(bool ok) {if(!ok) throw std::runtime_error("Guide core test failed");}
int main(){
  teleop::CommandMapper mapper;
  teleop::RemoteState pad;
  pad.connected=true;
  mapper.Update(pad);
  mapper.Update(pad);
  auto press=[&](teleop::Button b) {
    pad.buttons.fill(false);
    pad.buttons[static_cast<int>(b)]=true;
    return mapper.Update(pad);
  };
  check(press(teleop::Button::Down).pitch_key==1);
  check(press(teleop::Button::Up).pitch_key==-1);
  check(press(teleop::Button::Left).pitch_key==2);
  pad.l2=1;
  check(press(teleop::Button::Down).pitch_key==0);
  pad.buttons.fill(false);
  mapper.Update(pad);
  auto arm=press(teleop::Button::Down);
  check(arm.pitch_key==0 && arm.arm_rate[2]<0);
  Legs q{};
  for(int i=0;i<12;++i) q[i]=i;
  check(swapOrder(q)==Legs{3,4,5,0,1,2,9,10,11,6,7,8});
  check(swapOrder(swapOrder(q))==q);
  WaveGenerator wave;
  auto all=[](Schedule s){for(auto p:s) if(!p.contact) return false;return true;};
  check(all(wave.update(0,false)));
  check(all(wave.update(.01,true)));
  for(int i=1;i<800;++i){
    auto s=wave.update(.01+i*.002,true);
    for(auto p:s)check(p.fraction>=0 && p.fraction<=1);
    check(s[0].contact==s[3].contact && s[1].contact==s[2].contact);
    if(i>113 && s[0].contact==s[1].contact) throw std::runtime_error("phase boundary tick "+std::to_string(i));
  }
  wave.update(1.61,false);
  for(int i=1;i<=130;++i)wave.update(1.61+i*.002,false);
  check(all(wave.update(2,false)));
  bool rejected=false;
  try {wave.update(.1,false);}catch(const std::invalid_argument&){rejected=true;}
  check(rejected);
  WaveGenerator longRun;
  for(int i=0;i<500000;++i) {
    auto s=longRun.update(i*.002,true);
    if(i>113)check(s[0].contact!=s[1].contact);
  }
  const Point p{.2,.1,0},t{.3,.1,0};
  auto a=swing(p,t,.06,0,.225),b=swing(p,t,.06,.5,.225),c=swing(p,t,.06,1,.225);
  check(a.position==p && a.velocity==Point{} && c.position==t);
  check(std::abs(b.position[0]-.25)<1e-12 && std::abs(b.position[2]-.06)<1e-12);
  check(std::abs(c.velocity[2])<1e-12);
  auto landing=touchdown(wave,{0,0,.33},{.2,0,0},{.2,0,0},p,0,0,0,1);
  check(std::abs(landing[0]-.2225)<1e-12 && std::abs(landing[1]-.1)<1e-12 && landing[2]==0);
}
