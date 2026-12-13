/**
 * @file pending_stop.hpp
 * @brief Pending stop interfaces, state and value helpers.
 */
#pragma once
#include <atomic>

namespace sim2real {
/**
 * @brief Pending stop notification shared between producer and control-consumer paths.
 */
enum class PendingStop { NONE, ABORT, EMERGENCY };
// Separate from latest-state storage: a neutral/new state cannot erase a stop.
// Concurrent Publish/Take linearize at the atomic RMW. A stop belongs either
// to this Take or the next one. Both flags together consume as EMERGENCY.
/**
 * @brief Pending stop latch state and value representation used by this component.
 */
class PendingStopLatch {
 public:
  static_assert(std::atomic<unsigned>::is_always_lock_free);
  /**
   * @brief Publish a new immutable snapshot or pending event for the consuming control path.
   * @param[in] stop Stop value checked against `PendingStop`.
   */
  void Publish(PendingStop stop) noexcept {
    const unsigned mask = stop==PendingStop::EMERGENCY ? 2 : stop==PendingStop::ABORT ? 1 : 0;
    if(mask) bits_.fetch_or(mask,std::memory_order_release);
  }
  /**
   * @brief Consume the pending result once and clear its availability flag.
   * @return The result of `bits&2 ? PendingStop::EMERGENCY : bits&1 ? PendingStop::ABORT :
   *   PendingStop::NONE`.
   */
  PendingStop Take() noexcept {
    const auto bits=bits_.exchange(0,std::memory_order_acq_rel);
    return bits&2 ? PendingStop::EMERGENCY : bits&1 ? PendingStop::ABORT : PendingStop::NONE;
  }
 private:
  std::atomic<unsigned> bits_{0};
};
}
