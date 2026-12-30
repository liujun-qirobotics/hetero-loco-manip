#include "../src/transition_recorder.hpp"
using namespace paper_model;
int main() {
  TransitionRecorder r({.32,0,.08,.4,.2});
  State x=State::Zero();
  auto start=[&](int tick){r.dispatch(tick,x,Observation::Zero(),Input::Zero());};
  if(r.observe(500,x)) return 1;
  start(510);
  if(r.observe(530,x) || r.observe(520,x)) return 2;
  start(540);
  r.reset_interval();
  if(r.observe(550,x)) return 3;
  start(560);
  if(!r.observe(570,x) || r.observe(570,x)) return 4;
  return 0;
}
