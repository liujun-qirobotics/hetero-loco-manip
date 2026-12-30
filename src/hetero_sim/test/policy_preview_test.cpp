#include "../src/go2_policy.hpp"
#include <memory>

int main(int argc,char** argv) {
  if(argc!=2) return 1;
  const std::string root=argv[1];
  Policy baseline(root+"/policy"), previewed(root+"/policy");
  char error[1024]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(
      mj_loadXML((root+"/model/robot.xml").c_str(),nullptr,error,sizeof(error)),mj_deleteModel);
  if(!model) throw std::runtime_error(error);
  std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(model.get()),mj_deleteData);
  auto* d=data.get();
  std::vector<Joint> joints;
  for(auto leg:{"FL","FR","RL","RR"}) for(auto part:{"hip","thigh","calf"}) {
    const int a=mj_name2id(model.get(),mjOBJ_ACTUATOR,(std::string(leg)+"_"+part).c_str());
    if(a<0) return 2;
    const int j=model->actuator_trnid[2*a];
    joints.push_back({a,model->jnt_qposadr[j],model->jnt_dofadr[j],j});
  }
  const Mat rot=Mat::Identity();
  for(int n=0;n<32;++n) {
    d->qvel[3]=.1*n;
    d->qpos[joints[0].q]=.01*n;
    const auto before=previewed.last_input();
    const auto o=previewed.preview(d,joints,rot);
    if(bool(o)!=(n>0)) return 3;
    for(int k=0;k<5;++k) if(previewed.preview(d,joints,rot)!=o) return 4;
    if(before!=previewed.last_input()) return 5;
    auto target=previewed.step(d,joints,rot,.01*n,-.005*n,.02*n);
    if(target!=baseline.step(d,joints,rot,.01*n,-.005*n,.02*n)) return 6;
    const auto& actual=previewed.last_input();
    if(actual!=baseline.last_input() || actual.size()!=450) return 7;
    if(o && *o!=paper_model::frozen_observation(actual,true)) return 8;
    if(n>0 && !std::equal(before.begin()+63,before.begin()+90,actual.begin()+60)) return 9;
  }
  return 0;
}
