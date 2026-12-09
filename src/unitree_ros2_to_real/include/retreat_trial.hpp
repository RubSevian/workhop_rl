/**
 * @file retreat_trial.hpp
 * @brief Retreat trial interfaces, state and value helpers.
 */
#pragma once
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>
namespace sim2real {
// No qualification bit is written. Authorization is for one immutable staged
// plan/ticket only, and live authority must still hold at approval and consume.
/**
 * @brief Retreat trial approval state and value representation used by this component.
 */
class RetreatTrialApproval {
 public:
 /**
  * @brief Replace the retreat trial ticket and clear its previous approval and consumption state.
  * @param[in] ticket Ticket text used by this operation.
  */
 void Stage(std::string ticket){ticket_=std::move(ticket);approved_=consumed_=false;}
 /**
  * @brief Approve the current live retreat ticket once, rejecting mismatched or previously used
  *   tickets.
  * @param[in] ticket Ticket text used by this operation.
  * @param[in] live Whether live is selected for this operation.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool Approve(const std::string& ticket,bool live){
  if(!live||ticket.empty()||ticket!=ticket_||approved_||consumed_)return false;
  approved_=true;return true;
 }
 /**
  * @brief Consume a matching live approved retreat ticket exactly once.
  * @param[in] ticket Ticket text used by this operation.
  * @param[in] live Whether live is selected for this operation.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool Consume(const std::string& ticket,bool live){
  if(!live||ticket!=ticket_||!approved_||consumed_)return false;
  consumed_=true;approved_=false;return true;
 }
 /**
  * @brief Clear the retreat ticket together with its approval and consumption state.
  */
 void Revoke(){ticket_.clear();approved_=consumed_=false;}
 /**
  * @brief Read approved from the current stored state.
  * @return Current `approved_` value.
  */
 bool approved()const{return approved_;}
 /**
  * @brief Read ticket from the current stored state.
  * @return Current `ticket_` value.
  */
 const std::string& ticket()const{return ticket_;}
 private:std::string ticket_;bool approved_=false,consumed_=false;
};
}
