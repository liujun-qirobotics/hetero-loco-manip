#pragma once
#include <mujoco/mujoco.h>
#include <array>
#include <stdexcept>
#include <string>

struct Joint { int actuator, q, v, id; };
constexpr std::array<const char*,4> legs{"FL","FR","RL","RR"};

inline int lookup(mjModel* m, mjtObj type, const std::string& name) {
  int i = mj_name2id(m,type,name.c_str());
  if (i < 0) throw std::runtime_error("Missing model element " + name);
  return i;
}
inline Joint joint(mjModel* m,const std::string& actuator) {
  int a=lookup(m,mjOBJ_ACTUATOR,actuator), j=m->actuator_trnid[2*a];
  return {a,m->jnt_qposadr[j],m->jnt_dofadr[j],j};
}
