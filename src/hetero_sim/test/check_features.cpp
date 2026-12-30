#include "../src/learning_scales.hpp"
#include <fstream>
#include <iostream>
#include <sstream>

int main(int argc,char** argv) {
  if(argc!=3) return 1;
  using namespace paper_model;
  LearningScales scales(argv[1]);
  FourierMap map;
  std::ifstream file(argv[2]);
  std::string line,field;
  std::getline(file,line);
  std::vector<LearningInput> inputs;
  std::vector<FourierMap::Features> features;
  while(std::getline(file,line)) {
    std::istringstream row(line);
    std::getline(row,field,',');
    if(std::stoi(field)<3000) continue;
    std::getline(row,field,',');
    LearningInput s;
    for(int j=0;j<468;++j) {
      if(!std::getline(row,field,',')) return 2;
      s[j]=std::stod(field);
    }
    inputs.push_back(scales.normalize(s));
    features.push_back(map(inputs.back()));
    if(!features.back().allFinite()) return 3;
  }
  if(inputs.size()!=500) return 4;
  for(int lag:{1,50}) {
    double sum=0;
    int count=0;
    for(int i=lag;i<500;++i) {
      if(i/250!=(i-lag)/250) continue;
      double k=std::exp(-.5*((inputs[i]-inputs[i-lag])/kernel_width).squaredNorm());
      double err=features[i].dot(features[i-lag])-k;
      sum+=err*err;
      ++count;
    }
    std::cout<<"lag "<<lag<<" pairs "<<count<<" RFF kernel RMSE "<<std::sqrt(sum/count)<<'\n';
  }
}
