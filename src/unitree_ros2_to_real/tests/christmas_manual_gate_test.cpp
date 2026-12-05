#include "christmas_manual_gate.hpp"
#include <cassert>
#include <limits>
using namespace sim2real;
int main(){
 ChristmasManualGate gate;std::array<float,6> q{};std::array<double,6> target{};
 const std::array<double,3> zero{},forward{.1,0,0},backward{-.1,0,0},turn{0,0,.2};
 int64_t now=1000000000;
 assert(gate.Select(now,true,q,forward)==zero);
 gate.Observe(now,now,true,1,"session",target);
 assert(gate.Select(now,true,q,forward)==zero); // no held-stick launch
 assert(gate.Select(now,true,q,zero)==zero);
 assert(gate.Select(now,true,q,forward)==forward);
 assert(gate.Select(now,true,q,backward)==backward);
 assert(gate.Select(now,true,q,turn)==turn);
 assert(gate.Select(now,false,q,forward)==zero); // graph/readiness lost
 assert(gate.Select(now,true,q,forward)==zero);
 gate.Select(now,true,q,zero);
 assert(gate.Select(now+500000001,true,q,forward)==zero);
 now+=600000000;gate.Observe(now,now,true,1,"session",target);
 assert(gate.Select(now,true,q,forward)==zero); // reacquisition needs neutral
 gate.Select(now,true,q,zero);q[0]=.03F;
 assert(gate.Select(now,true,q,forward)==zero);
 q[0]=0;gate.Select(now,true,q,zero);
 gate.Observe(now+1,now+1,true,2,"session",target);
 assert(gate.Select(now+1,true,q,forward)==zero); // another plan
 gate.Select(now+1,true,q,zero);gate.Revoke();
 assert(gate.Select(now+1,true,q,forward)==zero);
 gate.Observe(now+2,now+2,true,2,"new-session",target);
 assert(gate.Select(now+2,true,q,forward)==zero);
}
