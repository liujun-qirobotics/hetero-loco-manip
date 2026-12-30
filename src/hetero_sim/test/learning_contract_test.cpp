#include "../src/learning_contract.hpp"
#include <limits>
#include <numeric>

int main() {
  using namespace paper_model;
  std::vector<float> preview(450);
  std::iota(preview.begin(),preview.end(),0.f);
  try { frozen_observation(preview,false); return 1; }
  catch(const std::invalid_argument&) {}
  const Observation o=frozen_observation(preview,true);
  for(int i=0;i<447;++i) if(o[i]!=(i<87?i:i+3)) return 2;
  for(int i=87;i<90;++i) preview[i]=-99;
  if(frozen_observation(preview,true)!=o) return 3;
  const State x=State::LinSpaced(1,12);
  const Input u=Input::LinSpaced(-4,4);
  const auto s=learning_input(x,o,u);
  if(s.head<12>()!=x || s.segment<447>(12)!=o || s.tail<9>()!=u) return 4;
  const Residual d=Residual::LinSpaced(.001,.006);
  const State y=inject_increment(x,d);
  if(y.tail<6>()!=x.tail<6>() || !PendingTransition{500,x}.finish(510,y).isApprox(d,1e-10)) return 5;
  preview[86]=std::numeric_limits<float>::quiet_NaN();
  try { frozen_observation(preview,true); return 6; }
  catch(const std::invalid_argument&) {}
  preview.resize(449);
  try { frozen_observation(preview,true); return 7; }
  catch(const std::invalid_argument&) {}
  Input invalid=u;
  invalid[8]=std::numeric_limits<double>::infinity();
  try { learning_input(x,o,invalid); return 8; }
  catch(const std::invalid_argument&) {}
  return 0;
}
