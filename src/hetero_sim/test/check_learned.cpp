#include "../src/learned_dynamics.hpp"
#include "../src/shadow_learner.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
using namespace paper_model;
struct Sample { int tick; LearningInput s; State next; Residual d; };

std::vector<Sample> load(const std::string& path,const Response& r) {
  std::ifstream in(path);
  std::string line,field;
  std::getline(in,line);
  std::vector<Sample> rows;
  while(std::getline(in,line)) {
    std::istringstream stream(line);
    Eigen::VectorXd a(500);
    for(int i=0;i<500;++i) {
      if(!std::getline(stream,field,',')) throw std::runtime_error("Short sample");
      a[i]=std::stod(field);
    }
    const int tick=510+10*int(rows.size());
    if(!a.allFinite() || a[0]!=tick || a[1]!=tick+10) throw std::runtime_error("Invalid sample");
    Sample row{tick,a.segment<468>(2),a.segment<12>(482),a.tail<6>()};
    const State x=row.s.head<12>();
    PendingTransition t{tick,nominal_step(x,row.s.tail<9>(),r)};
    if((!rows.empty() && x!=rows.back().next) ||
       !t.nominal_next.isApprox(a.segment<12>(470),1e-12) ||
       (t.finish(tick+10,row.next)-row.d).norm()>1e-12)
      throw std::runtime_error("Transition mismatch");
    rows.push_back(row);
  }
  if(rows.size()!=749) throw std::runtime_error("Expected 749 transitions");
  return rows;
}

int main(int argc,char** argv) {
  if(argc!=3) return 1;
  std::string root=std::string(argv[1])+"/";
  const auto cfg=YAML::LoadFile(root+"paper_nominal.yaml");
  Response r{cfg["height_m"].as<double>(),cfg["pitch_rad"].as<double>(),cfg["tau_height_s"].as<double>(),
             cfg["tau_pitch_s"].as<double>(),cfg["tau_roll_s"].as<double>()};
  char error[1024]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> m(mj_loadXML(argv[2],nullptr,error,sizeof(error)),mj_deleteModel);
  if(!m) throw std::runtime_error(error);
  Kinematics kin(m.get());
  std::ofstream out;
  out.exceptions(std::ios::failbit|std::ios::badbit);
  out.open(root+"prediction_windows.csv");
  out.precision(17);
  out<<"factor,tick,steps,nom_pos,nom_angle,nom_tcp,gp_pos,gp_angle,gp_tcp";
  for(int j=0;j<6;++j) out<<",delta"<<j;
  out<<'\n';
  for(int n=1;n<=3;++n) {
    const int factor=1<<(2*(n-1));
    const auto rows=load(root+std::to_string(n)+".csv.transitions.csv",r);
    ShadowLearner learner(root+"learning_scales_v1.yaml",factor);
    CandidateRollout rollout;
    for(size_t k=0;k<rows.size();++k) {
      const auto& row=rows[k];
      if(k) learner.update(row.tick,rows[k-1].s,rows[k-1].d);
      if(row.tick<3000) continue;
      State nominal=row.s.head<12>(), learned=nominal;
      rollout.begin(learner.freeze(row.tick,(row.tick-500)*.002,nominal,row.s.segment<447>(12)));
      for(size_t i=0;i<50 && k+i<rows.size();++i) {
        // Only the command is replayed. Neither predictor resets to future measurements.
        const Input u=rows[k+i].s.tail<9>();
        nominal=nominal_step(nominal,u,r);
        learned=learned_step(i,learned,u,r,rollout);
        if(learned.tail<6>()!=nominal.tail<6>()) throw std::runtime_error("Arm correction");
        if(i!=0 && i!=4 && i!=24 && i!=49) continue;
        const State& truth=rows[k+i].next;
        auto errors=[&](const State& y) {
          Residual d=y.head<6>()-truth.head<6>();
          for(int j=3;j<6;++j) d[j]=std::atan2(std::sin(d[j]),std::cos(d[j]));
          out<<','<<d.head<3>().norm()<<','<<d.tail<3>().norm()<<','
             <<(kin.evaluate(y).translation()-kin.evaluate(truth).translation()).norm();
        };
        out<<factor<<','<<row.tick<<','<<i+1;
        errors(nominal);
        errors(learned);
        for(int j=0;j<6;++j) out<<','<<learned[j]-nominal[j];
        out<<'\n';
      }
    }
  }
  out.close();
}
