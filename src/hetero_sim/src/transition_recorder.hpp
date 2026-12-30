#pragma once
#include "learning_contract.hpp"
#include "paper_dynamics.hpp"
#include <fstream>
#include <optional>

namespace paper_model {
class TransitionRecorder {
  struct Start {
    PendingTransition prediction;
    LearningInput input;
  };
  struct Sample {
    Start start;
    State measured;
    Residual label;
  };
  Response response;
  std::optional<Start> pending;
  std::vector<Sample> samples;
 public:
  explicit TransitionRecorder(Response r):response(r) { samples.reserve(750); }
  const LearningInput& last_input() const { return samples.back().start.input; }
  const Residual& last_label() const { return samples.back().label; }
  void reset_interval() { pending.reset(); }
  void dispatch(int tick,const State& x,const Observation& o,const Input& applied) {
    reset_interval();
    pending=Start{{tick,nominal_step(x,applied,response)},learning_input(x,o,applied)};
  }
  bool observe(int tick,const State& measured) {
    if(!pending) return false;
    const auto start=*pending;
    reset_interval();
    if(tick-start.prediction.start_tick!=physics_ticks_per_sample) return false;
    const auto label=start.prediction.finish(tick,measured);
    samples.push_back({start,measured,label});
    return true;
  }
  // Write only after the last interval, outside the control loop's solve timer.
  void save(const std::string& path) const {
    std::ofstream out;
    out.exceptions(std::ios::badbit|std::ios::failbit);
    out.open(path);
    out.precision(17);
    out<<"start_tick,end_tick";
    auto columns=[&](const char* name,int count) {
      for(int i=0;i<count;++i) out<<','<<name<<i;
    };
    columns("x",12); columns("o",447); columns("u",9);
    columns("nominal",12); columns("next",12); columns("d",6);
    out<<'\n';
    auto values=[&](const auto& v) { for(int i=0;i<v.size();++i) out<<','<<v[i]; };
    for(const auto& row:samples) {
      const auto& p=row.start.prediction;
      out<<p.start_tick<<','<<p.start_tick+physics_ticks_per_sample;
      values(row.start.input); values(p.nominal_next); values(row.measured); values(row.label);
      out<<'\n';
    }
    out.close();
  }
};
}
