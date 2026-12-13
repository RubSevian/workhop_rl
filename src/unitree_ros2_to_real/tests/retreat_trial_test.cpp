/**
 * @file retreat_trial_test.cpp
 * @brief Retreat trial test assertion fixtures and regression contracts.
 */
#include "retreat_trial.hpp"
#include <cassert>
#include <iostream>
using namespace sim2real;
/**
 * @brief Run the assertions and fixtures for retreat trial contracts.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main(){
 RetreatTrialApproval g;assert(!g.Approve("before-wait",true));g.Stage("ownerA_plan1_epoch1");
 assert(!g.Approve("ownerB_plan1_epoch1",true));assert(!g.Approve("ownerA_plan1_epoch1",false));
 assert(!g.Consume("ownerA_plan1_epoch1",true));assert(g.Approve("ownerA_plan1_epoch1",true));
 assert(!g.Approve("ownerA_plan1_epoch1",true));assert(!g.Consume("ownerA_plan1_epoch1",false));
 assert(g.Consume("ownerA_plan1_epoch1",true));assert(!g.Consume("ownerA_plan1_epoch1",true));
 g.Stage("ownerA_plan2_epoch2");assert(!g.Approve("ownerA_plan1_epoch1",true));
 assert(g.Approve("ownerA_plan2_epoch2",true));g.Revoke();assert(!g.Consume("ownerA_plan2_epoch2",true));
 g.Stage("ownerC_plan1_epoch3");assert(!g.Approve("ownerA_plan2_epoch2",true));
 std::cout<<"PASS one-shot epoch/plan identity, live approval/consume, replay rejection, cancellation\n";
}
