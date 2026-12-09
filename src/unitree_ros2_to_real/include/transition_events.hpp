/**
 * @file transition_events.hpp
 * @brief Transition events interfaces, state and value helpers.
 */
#pragma once
#include "control_diagnostics.hpp"
#include <array>
#include <optional>
#include <utility>
namespace sim2real {
/**
 * @brief Transition event state and value representation used by this component.
 */
struct TransitionEvent { ControlDiagnostics data; bool fault=false; };
// All access is serialized by the controller mutex. Formatting/logging is
// exclusively done by the status callback after releasing that mutex.
/**
 * @brief Bounded transition-event queue retaining overflow diagnostics.
 */
template<size_t Capacity=64> class TransitionEvents {
 public:
  /**
   * @brief Append a transition event, counting overflow and retaining the latest dropped fault
   *   separately.
   * @param[in] event Pending control or transition event handled by this dispatch operation.
   */
  void Push(TransitionEvent event) {
    if(size_==Capacity){++dropped_;if(event.fault)overflow_fault_=std::move(event);return;}
    slots_[(head_+size_)%Capacity]=std::move(event);++size_;
  }
  /**
   * @brief Remove the oldest retained transition event, or return an empty optional when the queue
   *   is empty.
   * @return The available value, or an empty optional when the required result is not available.
   */
  std::optional<TransitionEvent> Pop() {
    if(!size_)return {};
    auto result=std::move(slots_[head_]);slots_[head_].reset();head_=(head_+1)%Capacity;--size_;return result;
  }
  /**
   * @brief Move out the retained overflow fault and clear that separate diagnostic slot.
   * @return The available value, or an empty optional when the required result is not available.
   */
  std::optional<TransitionEvent> TakeOverflowFault(){return std::exchange(overflow_fault_,{});}
  /**
   * @brief Read dropped from the current stored state.
   * @return Current `dropped_` value.
   */
  size_t dropped()const{return dropped_;}
  static constexpr size_t capacity=Capacity;
 private:
  std::array<std::optional<TransitionEvent>,Capacity> slots_{};
  std::optional<TransitionEvent> overflow_fault_;
  size_t head_=0,size_=0,dropped_=0;
};
}
