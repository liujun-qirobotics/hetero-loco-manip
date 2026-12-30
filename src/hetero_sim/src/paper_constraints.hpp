#pragma once
#include "paper_dynamics.hpp"
#include <ocs2_core/constraint/LinearStateConstraint.h>
#include <ocs2_core/constraint/LinearStateInputConstraint.h>
#include <ocs2_oc/oc_problem/OptimalControlProblem.h>

namespace paper_model {
constexpr double braking_seconds=.30;
constexpr double feasibility_tolerance=1.e-5;

inline double arm_violation(const Kinematics& kin,const Arm& q) {
  return std::max({0.,(kin.lower-q).maxCoeff(),(q-kin.upper).maxCoeff()});
}

inline void add_constraints(ocs2::OptimalControlProblem& problem,const Kinematics& kin,int nx=12) {
    using namespace ocs2;
    matrix_t D(18,9); D<<matrix_t::Identity(9,9),-matrix_t::Identity(9,9);
    vector_t ub(18); ub<<input_limits(),input_limits();
    problem.inequalityConstraintPtr->add("command_box",std::make_unique<LinearStateInputConstraint>(
        ub,matrix_t::Zero(18,nx),D));
    matrix_t F=matrix_t::Zero(12,nx);
    F.topRightCorner<6,6>().setIdentity();
    F.bottomRightCorner<6,6>()=-matrix_t::Identity(6,6);
    vector_t qb(12); qb<<-kin.lower,kin.upper;
    // The velocity servo has finite braking time. Limit the approach speed
    // as a joint nears its stop; impose the same margin at each shooting node.
    matrix_t brake=matrix_t::Zero(12,9);
    brake.rightCols(6)=braking_seconds*F.rightCols(6);
    problem.inequalityConstraintPtr->add("joint_braking",std::make_unique<LinearStateInputConstraint>(qb,F,brake));
    problem.stateInequalityConstraintPtr->add("arm_box",std::make_unique<LinearStateConstraint>(qb,F));
    problem.finalInequalityConstraintPtr->add("terminal_arm_box",std::make_unique<LinearStateConstraint>(qb,F));
}

inline Input feasible_seed(const Kinematics& kin,const State& x,const Input& previous) {
  Input seed=previous.cwiseMax(-input_limits()).cwiseMin(input_limits());
  seed.tail<6>()=seed.tail<6>().cwiseMax((kin.lower-x.tail<6>())/braking_seconds)
                              .cwiseMin((kin.upper-x.tail<6>())/braking_seconds);
  return seed;
}
}
