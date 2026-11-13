#pragma once
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>
namespace sim2real {
// No qualification bit is written. Authorization is for one immutable staged
// plan/ticket only, and live authority must still hold at approval and consume.
class RetreatTrialApproval {
 public:
 void Stage(std::string ticket){ticket_=std::move(ticket);approved_=consumed_=false;}
 bool Approve(const std::string& ticket,bool live){
  if(!live||ticket.empty()||ticket!=ticket_||approved_||consumed_)return false;
  approved_=true;return true;
 }
 bool Consume(const std::string& ticket,bool live){
  if(!live||ticket!=ticket_||!approved_||consumed_)return false;
  consumed_=true;approved_=false;return true;
 }
 void Revoke(){ticket_.clear();approved_=consumed_=false;}
 bool approved()const{return approved_;}
 const std::string& ticket()const{return ticket_;}
 private:std::string ticket_;bool approved_=false,consumed_=false;
};
}
