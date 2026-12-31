#include "../src/coordinator.hpp"
#include <limits>
#define CHECK(expr) do { if(!(expr)) return __LINE__; } while(false)

int main() {
  Coordinator c;
  Motion v;
  v.mode=Motion::WALK;
  v.base_velocity={1,-1,1};
  CHECK(c.input("navigation",v,0.));
  CHECK(c.command().base_velocity==Speed({.6,-.4,.6}));
  CHECK(c.start(.1));
  CHECK(!c.input("navigation",v,.11));
  CHECK(!c.input("skill",v,.12));
  v.session_id=c.session;
  CHECK(c.input("skill",v,.15));
  CHECK(!c.cancel("stale"));
  CHECK(c.input("manual",v,.16));
  CHECK(!c.start(.17));
  CHECK(!c.input("skill",v,.18));
  CHECK(!c.input("navigation",v,.19));
  c.expire(.5);
  CHECK(c.owner=="idle" && c.command().base_velocity==Speed{});
  CHECK(c.start(.51));
  CHECK(!c.input("skill",v,.52));
  v.session_id=c.session;
  v.mode=Motion::STANCE;
  CHECK(!c.input("skill",v,.53) && c.reason=="invalid" && c.session.empty());
  v.mode=Motion::WALK;
  v.pitch_target=.12;
  CHECK(!c.input("navigation",v,.54));
  v.pitch_target=0;
  v.base_velocity[0]=std::numeric_limits<double>::quiet_NaN();
  CHECK(!c.input("manual",v,.55));
  c.stop(true);
  CHECK(!c.start(.56) && !c.input("manual",v,.57));
  c.stop(false);
  CHECK(c.start(.58));
  Motion u;
  u.session_id=c.session;
  u.mode=Motion::STANCE;
  u.pitch_target=1.;
  CHECK(c.input("skill",u,.59) && c.command().pitch_target==.16);
  Coordinator guide(true);
  CHECK(guide.start(0));
  u.session_id=guide.session;
  CHECK(guide.input("skill",u,.1) && guide.command().pitch_target==.22);
  u.session_id=c.session;
  c.expire(.9);
  CHECK(!c.input("skill",u,.91) && c.reason=="timeout");

  Handoff h;
  h.velocity={.2,0,0};
  auto advance=[&](int count,bool slow,int feet,double pitch) {
    static int tick=0;
    for(int i=0;i<count;++i) h.step(u,++tick*.002,.002,pitch,slow,feet);
  };
  advance(150,true,4,0);
  CHECK(h.mode=="brake" && h.velocity[0]>0);
  advance(200,false,4,0);
  CHECK(h.mode=="brake");
  advance(600,true,3,0);
  CHECK(h.mode=="landing");
  advance(60,true,4,0);
  advance(1,true,3,0);
  advance(50,true,4,0);
  CHECK(!h.anchored());
  advance(30,true,4,0);
  CHECK(h.mode=="stance" && h.velocity==Speed{});
  u.mode=Motion::WALK;
  u.base_velocity={.2,0,0};
  advance(200,true,4,.1);
  CHECK(h.mode=="recover" && h.velocity==Speed{});
  advance(90,true,4,0);
  CHECK(h.mode=="release" && h.velocity==Speed{});
  advance(210,true,4,0);
  CHECK(h.mode=="walk" && h.velocity[0]>0);
}
