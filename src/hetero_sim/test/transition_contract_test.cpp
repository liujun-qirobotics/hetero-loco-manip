#include "../src/transition_contract.hpp"
#include <limits>

int main() {
  using namespace paper_model;
  const double pi=std::acos(-1.);
  PendingTransition sample{500,State::Zero()};
  sample.nominal_next[3]=pi-.01;
  State measured=sample.nominal_next;
  measured[0]+=.004;
  measured[3]=-pi+.01;
  measured.tail<6>().setConstant(.1);
  Residual expected=Residual::Zero();
  expected[0]=.004;
  expected[3]=.02;
  if(!sample.finish(510,measured).isApprox(expected,1e-10)) return 1;
  for(auto tick:{500,509,520}) {
    try { sample.finish(tick,measured); return 2; }
    catch(const std::invalid_argument&) {}
  }
  measured[0]=std::numeric_limits<double>::quiet_NaN();
  try { sample.finish(510,measured); return 3; }
  catch(const std::invalid_argument&) {}
  return 0;
}
