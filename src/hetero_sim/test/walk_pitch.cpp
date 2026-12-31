#include "walk_level.hpp"
#include "robot_control.hpp"
#include <iostream>
int main(int argc,char** argv){
 if(argc!=2)return 1;
 std::string root=argv[1];
 Policy policy(root+"/policy");
 char err[1024]{};
 auto m=mj_loadXML((root+"/model/flat.xml").c_str(),nullptr,err,sizeof(err));
 if(!m)throw std::runtime_error(err);
 auto d=mj_makeData(m);
 int base=lookup(m,mjOBJ_BODY,"base_link"),mount=lookup(m,mjOBJ_BODY,"Piper");
 std::vector<Joint> leg,arm;
 for(auto l:legs)for(auto part:{"hip","thigh","calf"})leg.push_back(joint(m,std::string(l)+"_"+part));
 for(int i=1;i<=6;i++)arm.push_back(joint(m,"link"+std::to_string(i)));
 double ready[]={0,1.84,-.574,0,-1.10,0};
 for(int pose:{0,1,2})for(int variant:{0,1,2}){
  if(variant==2 && pose!=1)continue;
  const bool enabled=variant!=0;
  if(pose==2 && enabled)continue;
  if(variant==2){ready[1]=1.776;ready[2]=-.587;}
  if(pose==2){
   for(int i=mount;i<m->nbody;i++){
    m->body_mass[i]*=.001;
    for(int j=0;j<3;j++)m->body_inertia[3*i+j]*=.001;
   }
   mj_setConst(m,d);
  }
  WalkLevel level;
  mj_resetData(m,d);policy.reset();
  Frame stand{0,.67,-1.3,0,.67,-1.3,0,.67,-1.3,0,.67,-1.3},target=stand;
  for(int i=0;i<12;i++)d->qpos[leg[i].q]=stand[i];
  double sum=0,sq=0,v=0,com=0;int n=0;
  for(int tick=0;tick<6000;tick++){
   mj_forward(m,d);
   double t=tick*.002,b=ramp((t-1)/.5);
   Mat R=Eigen::Map<Mat>(d->xmat+9*base);
   double p=asin(-R(2,0));
   if(!std::isfinite(p)||std::abs(p)>.7||d->qpos[2]<.18){std::cout<<"fall "<<t<<std::endl;return 2;}
   if(t>=1.5 && enabled)level.update(p,.002);
   if(tick>=500 && tick%10==0)target=policy.step(d,leg,R,std::clamp(.5*(t-7),0.,.27));
   for(int i=0;i<12;i++){
    auto j=leg[i];double q=d->qpos[j.q],u=d->qvel[j.v];
    double offset=level.offset(i);
    d->ctrl[j.actuator]=(1-b)*((i%3==2?75.:60.)*(stand[i]-q)-5*u)+b*(25*(target[i]+offset-q)-.5*u);
   }
   for(int i=0;i<6;i++){
    auto j=arm[i];double goal=pose==1?ramp((t-2.5)/2.6)*ready[i]:0;
    d->ctrl[j.actuator]=d->qfrc_bias[j.v]+55*(goal-d->qpos[j.q])-4*d->qvel[j.v];
   }
   if((tick>=2800&&tick<3500)||tick>=4000){
    sum+=p;sq+=p*p;v+=d->qvel[0];n++;
    com+=(R.transpose()*(Eigen::Map<Vec>(d->subtree_com+3*base)-Eigen::Map<Vec>(d->xpos+3*base))).x();
   }
   if(tick==3499||tick==5999){
    std::cout<<"level "<<enabled<<" pose "<<pose<<" "<<t<<" pitch "<<sum/n*57.3<<" sd "<<sqrt(sq/n-pow(sum/n,2))*57.3<<" vx "<<v/n<<" com "<<com/n<<std::endl;
    if(enabled && (std::abs(sum/n)>.035 || (tick==5999 && v/n<.15)))return 3;
    sum=sq=v=com=0;n=0;
   }
   mj_step(m,d);
  }
 }
 mj_deleteData(d);mj_deleteModel(m);
}
