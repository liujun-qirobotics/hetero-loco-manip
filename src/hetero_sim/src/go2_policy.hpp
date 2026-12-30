#pragma once
#include "learning_contract.hpp"
#include <mujoco/mujoco.h>
#include <onnxruntime_cxx_api.h>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <array>
#include <optional>
#include <string>

using Mat = Eigen::Matrix<double,3,3,Eigen::RowMajor>;
using Frame = std::vector<float>;
struct Joint { int actuator, q, v, id; };

class Policy {
  Ort::Env env{ORT_LOGGING_LEVEL_WARNING,"go2"};
  Ort::Session session{nullptr};
  Frame history;  // Last tensor actually passed to ONNX.
  std::array<Frame,6> scales;
  Frame action=Frame(12,0);
  std::string input,output;
 public:
  Frame home,kp,kd,scale;
  explicit Policy(const std::string& root) {
    auto cfg=YAML::LoadFile(root+"/deploy.yaml");
    home=cfg["default_joint_pos"].as<Frame>();
    kp=cfg["stiffness"].as<Frame>(); kd=cfg["damping"].as<Frame>();
    scale=cfg["actions"]["JointPositionAction"]["scale"].as<Frame>();
    size_t i=0;
    for(auto name:{"base_ang_vel","projected_gravity","velocity_commands","joint_pos_rel","joint_vel_rel","last_action"})
      scales[i++]=cfg["observations"][name]["scale"].as<Frame>();
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1); options.SetInterOpNumThreads(1);
    session=Ort::Session(env,(root+"/policy.onnx").c_str(),options);
    Ort::AllocatorWithDefaultOptions alloc;
    input=session.GetInputNameAllocated(0,alloc).get();
    output=session.GetOutputNameAllocated(0,alloc).get();
  }
 private:
  Frame tensor(const mjData* d,const std::vector<Joint>& joints,const Mat& rot,
               double vx,double vy,double wz) const {
    if(joints.size()!=12) throw std::invalid_argument("Expected 12 leg joints");
    std::array<Frame,6> terms;
    for(int k=0;k<3;++k) {
      terms[0].push_back(d->qvel[3+k]);
      terms[1].push_back(-rot(2,k));
    }
    terms[2]={float(vx),float(vy),float(wz)};
    for(int i=0;i<12;++i) {
      terms[3].push_back(d->qpos[joints[i].q]-home[i]);
      terms[4].push_back(d->qvel[joints[i].v]);
    }
    terms[5]=action;
    Frame obs;
    obs.reserve(450);
    for(size_t k=0;k<terms.size();++k) {
      for(size_t j=0;j<terms[k].size();++j)
        terms[k][j]=std::clamp(terms[k][j],-100.f,100.f)*scales[k].at(j);
      // Shift each term separately. Only a successful step commits the tensor.
      const auto& term=terms[k];
      if(history.empty()) {
        for(int n=0;n<9;++n) obs.insert(obs.end(),term.begin(),term.end());
      } else {
        auto start=history.begin()+obs.size();
        obs.insert(obs.end(),start+term.size(),start+10*term.size());
      }
      obs.insert(obs.end(),term.begin(),term.end());
    }
    return obs;
  }

 public:
  std::optional<paper_model::Observation> preview(const mjData* d,
      const std::vector<Joint>& joints,const Mat& rot) const {
    if(history.empty()) return std::nullopt;
    return paper_model::frozen_observation(tensor(d,joints,rot,0,0,0),true);
  }

  const Frame& last_input() const { return history; }

  Frame step(const mjData* d,const std::vector<Joint>& joints,const Mat& rot,
             double vx,double vy=0,double wz=0) {
    auto obs=tensor(d,joints,rot,vx,vy,wz);
    int64_t shape[]={1,450};
    auto mem=Ort::MemoryInfo::CreateCpu(OrtArenaAllocator,OrtMemTypeDefault);
    auto x=Ort::Value::CreateTensor<float>(mem,obs.data(),obs.size(),shape,2);
    const char* in=input.c_str(); const char* out=output.c_str();
    auto y=session.Run(Ort::RunOptions{nullptr},&in,&x,1,&out,1);
    if(y[0].GetTensorTypeAndShapeInfo().GetElementCount()!=12) throw std::runtime_error("Unexpected action shape");
    float* a=y[0].GetTensorMutableData<float>();
    Frame target(12);
    for(int i=0;i<12;++i) {
      action[i]=a[i];
      target[i]=std::clamp(home[i]+scale[i]*a[i],-100.f,100.f);
    }
    history=std::move(obs);
    return target;
  }
};

