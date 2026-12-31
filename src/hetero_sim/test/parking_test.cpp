#include "../src/parking.hpp"
#include <iostream>
using namespace parking;
#define CHECK(expr) do { if(!(expr)) throw std::runtime_error(#expr); } while(false)

auto load(const char* path) {
  char err[1024]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> m(mj_loadXML(path,nullptr,err,sizeof(err)),mj_deleteModel);
  if(!m) throw std::runtime_error(err);
  return m;
}
int main(int argc,char** argv){
  CHECK(argc==3);
  auto m=load(argv[1]);
  Planner planner(m.get());
  paper_model::Kinematics kin(m.get());
  State x=State::Zero(); x[2]=.33;
  Task task;
  task.grasp.linear()=Eigen::AngleAxisd(std::acos(-1.)/2,Vec3::UnitY()).toRotationMatrix();
  for(double z:{.05,.10,.20,.30}) {
    task.grasp.translation()=Vec3(.8,0,z);
    auto r=planner.search(x,task);
    CHECK(!r.region.empty());
    std::cout<<"height "<<z<<" feasible "<<r.region.size()<<"/"<<r.evaluated<<std::endl;
    double previous=0;
    for(const auto& c:r.region) {
      CHECK(c.clearance>=.004 && c.score>=previous && c.margin>=.03499 && std::abs(c.pitch)<=.131);
      previous=c.score;
      CHECK(c.grasp_index==10 && c.path.size()==26);
      for(int i=0;i<26;++i) {
        const auto tcp=kin.evaluate(c.path[i]);
        Vec3 expected(.8,0,z+.01*std::abs(i-10));
        CHECK((tcp.translation()-expected).norm()<.001);
        CHECK(Eigen::AngleAxisd(tcp.linear()*task.grasp.linear().transpose()).angle()<.008);
        if(i) CHECK((c.path[i]-c.path[i-1]).cwiseAbs().maxCoeff()<=.20);
      }
    }
    State parked=x;
    auto b=r.region.front().parking;
    parked[0]=b.x(); parked[1]=b.y(); parked[3]=b.z();
    CHECK(planner.search(parked,task,true).region.size()==1);
  }
  task.grasp.translation()=Vec3(.8,0,.10);
  CHECK(planner.search(x,task,true).region.empty());
  State close=x; close[0]=.79;
  CHECK(planner.search(close,task,true).region.empty());
  CHECK(!planner.search(close,task).region.empty());
  auto scene=load(argv[2]);
  Planner blocked(scene.get());
  auto r=blocked.search(x,task);
  CHECK(r.region.empty() && r.collisions>0);
  task.grasp(0,3)=2.;
  CHECK(planner.search(x,task).region.empty());
  task.pre=0;
  try {planner.search(x,task);return 1;} catch(const std::invalid_argument&) {}
}
