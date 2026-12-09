/**
 * @file transition_events_test.cpp
 * @brief Transition events test assertion fixtures and regression contracts.
 */
#include "transition_events.hpp"
#include <cassert>
using namespace sim2real;
/**
 * @brief Build a transition-event fixture carrying a sequence identifier and optional fault flag.
 * @param[in] id Id value in the representation given by `int id`.
 * @param[in] fault Whether fault is selected for this operation.
 * @return Current `e` value.
 */
TransitionEvent event(int id,bool fault=false){TransitionEvent e;e.data.Add("sequence",id);e.fault=fault;return e;}
/**
 * @brief Run the assertions and fixtures for transition events contracts.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main(){
 TransitionEvents<2> q;q.Push(event(1));q.Push(event(2));q.Push(event(3,true));
 assert(q.dropped()==1);
 for(int id:{1,2}){auto e=q.Pop();assert(e);assert(YAML::Load(e->data.Serialize())["sequence"].as<int>()==id);}
 assert(!q.Pop());auto fault=q.TakeOverflowFault();assert(fault&&fault->fault);
 assert(YAML::Load(fault->data.Serialize())["sequence"].as<int>()==3);assert(!q.TakeOverflowFault());
 q.Push(event(4));assert(YAML::Load(q.Pop()->data.Serialize())["sequence"].as<int>()==4);
}
