#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <string>

namespace sim2real {
// Used only for CHRISTMAS. No graph calls, IO or allocation in Select().
// New/expired leases require a centred stick before admitting manual motion.
class ChristmasManualGate {
 public:
 void Revoke(){allowed_=false;neutral_=false;}
 void Observe(int64_t stamp,int64_t now,bool allowed,uint64_t plan,
              const std::string& session,const std::array<double,6>& target){
  if(stamp<=stamp_||stamp<=0||stamp>now){Revoke();return;}
  if(session!=session_||plan!=plan_||now-stamp_>500000000)neutral_=false;
  stamp_=stamp;session_=session;plan_=plan;target_=target;
  allowed_=allowed&&!session.empty()&&plan>0;
  for(auto q:target_)if(!std::isfinite(q))allowed_=false;
  if(!allowed_)neutral_=false;
 }
 std::array<double,3> Select(int64_t now,bool live,
                           const std::array<float,6>& measured,
                           const std::array<double,3>& command){
  if(!live||!allowed_||now<stamp_||now-stamp_>500000000){neutral_=false;return {};}
  for(size_t j=0;j<6;++j)if(!std::isfinite(measured[j])||std::abs(measured[j]-target_[j])>.025){neutral_=false;return {};}
  for(double v:command)if(!std::isfinite(v)){neutral_=false;return {};}
  if(!neutral_){if(command==std::array<double,3>{})neutral_=true;return {};}
  return command;
 }
 bool armed()const{return allowed_&&neutral_;}
 private:
 int64_t stamp_=0;uint64_t plan_=0;bool allowed_=false,neutral_=false;
 std::string session_;std::array<double,6> target_{};
};
}
