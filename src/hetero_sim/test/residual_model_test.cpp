#include "../src/residual_model.hpp"
#include <iostream>

int main() {
  ResidualModel weighted("heterogeneous"), homogeneous("homogeneous");
  auto h=weighted.features(ResidualModel::Input::Zero());
  const Eigen::Vector3d bias(.12,-.05,.04);
  for(int i=0;i<150;++i) {
    weighted.update(h,bias);
    homogeneous.update(h,bias);
  }
  if((weighted.mean(h)-bias).norm()>.003 || weighted.rho>.02) return 1;
  const auto before=weighted.mean(h);
  const Eigen::Vector3d outlier(2,-2,1);
  weighted.update(h,outlier);
  homogeneous.update(h,outlier);
  if(weighted.rho<.99 || (weighted.mean(h)-before).norm()>1e-5) return 2;
  if((homogeneous.mean(h)-bias).norm()<.05) return 3;
  weighted.update(h,bias);
  if(weighted.rho>.02 || (weighted.correction(h)-bias).norm()>.005) return 4;
  std::cout<<"Verified clean learning, outlier rejection and recovery.\n";
}
