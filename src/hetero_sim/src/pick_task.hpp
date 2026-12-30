#pragma once
#include <iostream>
#include <mujoco/mujoco.h>
#include <Eigen/Dense>
#include <algorithm>
#include <array>

// Each placement requires a bilateral contact, physical lift, release,
// and a stationary object on the surface inside its assigned destination.
class PickTask {
 public:
  using Point=Eigen::Vector3d;
  PickTask(mjModel* m) {
    for(int i=0;i<3;++i) objects[i]=mj_name2id(m,mjOBJ_BODY,names[i]);
    for(auto id:objects) if(id<0) throw std::runtime_error("Missing pickup object");
    for(int i=0;i<2;++i) fingers[i]=mj_name2id(m,mjOBJ_BODY,i?"link8":"link7");
    surface=mj_name2id(m,mjOBJ_GEOM,"work_surface");
  }
  Point ref=Point::Zero();
  int target_index() const {return index;}
  int phase() const {return stage;}
  Point measured=Point::Zero();
  bool bilateral=false;
  bool closed=false,done=false;
  void step(mjModel* m,mjData* d,const Point& tip) {
    if(done) return;
    Point obj=Eigen::Map<Point>(d->xpos+3*objects[index]);
    measured=obj;
    const Point up(0,0,.12);
    if(stage==0) {
      pick=obj;
      // Grip the upper half of the can so the finger tips clear the table.
      grasp=pick+Point(0,0,index==2?.02:0);
      destination=Point(.83,pick.y(),pick.z());
      begin(tip,d->time,1);
    }
    bool touch[2]={},supported=false;
    for(int c=0;c<d->ncon;++c) {
      const auto& contact=d->contact[c];
      int a=contact.geom1,b=contact.geom2;
      if(m->geom_bodyid[b]==objects[index]) std::swap(a,b);
      if(m->geom_bodyid[a]!=objects[index]) continue;
      for(int i=0;i<2;++i) touch[i]|=m->geom_bodyid[b]==fingers[i];
      supported|=b==surface;
    }
    bilateral=touch[0] && touch[1];
    Point end;
    double duration;
    switch(stage) {
      case 1: end=grasp+up; duration=2.5; break;
      case 2: end=grasp; duration=1.5; break;
      case 3: end=grasp; duration=.65; break;
      case 4: end=grasp+up; duration=1.2; break;
      case 5: end=grasp+up+destination-pick; duration=1.; break;
      case 6: end=grasp+destination-pick; duration=1.2; break;
      case 7: end=grasp+destination-pick; duration=.5; break;
      default: end=grasp+destination-pick+up; duration=1.5;
    }
    closed=stage>=3 && stage<=6;
    double age=d->time-start_time;
    double w=std::clamp(age/duration,0.,1.);
    ref=start+(end-start)*(w*w*(3-2*w));
    if(age<duration+.4) return;
    if(stage==3 && !(touch[0] && touch[1])) fail("bilateral contact",tip,obj);
    if(stage==4 && obj.z()<pick.z()+.07) fail("lift",tip,obj);
    if(stage==8) {
      int v=m->jnt_dofadr[m->body_jntadr[objects[index]]];
      if(!supported || touch[0] || touch[1] || (obj-destination).head<2>().norm()>.045 ||
         Eigen::Map<Point>(d->qvel+v).norm()>.02) fail("release",tip,obj);
      std::cout<<"Physically placed "<<names[index]<<" at "<<obj.transpose()<<"\n";
      done=++index==3; stage=0;
    } else begin(tip,d->time,stage+1);
  }
 private:
  std::array<const char*,3> names{"Apple_01","Banana_01","Can_01"};
  std::array<int,3> objects;
  std::array<int,2> fingers;
  int surface,index=0,stage=0;
  Point start,pick,grasp,destination;
  double start_time=0;
  void begin(const Point& tip,double t,int next){start=tip; start_time=t; stage=next;}
  void fail(const char* message,const Point& tip,const Point& obj) {
    std::cerr<<names[index]<<" stage "<<stage<<" tip "<<tip.transpose()<<" goal "<<ref.transpose()<<" object "<<obj.transpose()<<"\n";
    throw std::runtime_error(std::string("Pickup check failed: ")+message);
  }
};
