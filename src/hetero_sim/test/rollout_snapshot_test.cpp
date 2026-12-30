#include "../src/shadow_learner.hpp"
#include "../src/residual_gp.hpp"
#include <type_traits>
using namespace paper_model;

int main(int argc,char** argv) {
  if(argc!=2) return 1;
  static_assert(std::is_const<FrozenRollout::element_type>::value);
  LearningScales scales(argv[1]);
  State x=State::Zero();
  Observation o=Observation::Ones();
  FrozenRollout old;
  GpPrediction prediction;
  const LearningInput input=scales.center;
  {
    ShadowLearner learner(argv[1],4);
    const auto initial=learner.freeze(510,.02,x,o);
    if(initial->updates || initial->rho!=initial->prior) return 2;
    learner.update(520,input,Residual::Constant(.0001));
    old=learner.freeze(520,.04,x,o);
    prediction=old->model->predict(input);
    if(old->updates!=1 || prediction.mean.isZero() ||
       !initial->model->predict(input).mean.isZero()) return 3;
    x[0]=1;
    o.setZero();
    learner.update(530,input,Residual::Constant(.0002));
    auto next=learner.freeze(530,.06,x,o);
    auto changed=next->model->predict(input);
    if(changed.mean==prediction.mean || changed.epistemic==prediction.epistemic ||
       old->measured[0]!=0 || !old->observation.isOnes()) return 4;
    try { learner.update(530,input,Residual::Zero()); return 5; }
    catch(const std::invalid_argument&) {}
    try { learner.freeze(540,.08,x,o); return 6; }
    catch(const std::invalid_argument&) {}
  }
  old->validate(.04,State::Zero());
  try { old->validate(.06,State::Zero()); return 7; }
  catch(const std::invalid_argument&) {}
  try { old->validate(.04,x); return 8; }
  catch(const std::invalid_argument&) {}
  auto retained=old->model->predict(input);
  if(retained.mean!=prediction.mean || retained.epistemic!=prediction.epistemic) return 9;
  return 0;
}
