/**
 * @file first_pending_event.hpp
 * @brief First pending event interfaces, state and value helpers.
 */
#pragma once
#include <atomic>
#include <type_traits>
namespace sim2real {
// SPSC preserving latch. Coalesce repeated events until the first is taken.
// Release/acquire transfers payload ownership in both directions.
/**
 * @brief Single-consumption pending event that preserves the first unhandled decision.
 */
template<class T>
class FirstPendingEvent {
 public:
  static_assert(std::is_trivially_copyable_v<T>);
  static_assert(std::atomic<bool>::is_always_lock_free);
  /**
   * @brief Publish a new immutable snapshot or pending event for the consuming control path.
   * @param[in] value Value value in the representation given by `const T& value`.
   * @return True when the documented check or admission condition holds; false otherwise.
   */
  bool Publish(const T& value) noexcept {
    if(pending_.load(std::memory_order_acquire))return false;
    value_=value;
    pending_.store(true,std::memory_order_release);
    return true;
  }
  /**
   * @brief Consume the pending result once and clear its availability flag.
   * @param[in,out] value Value value in the representation given by `T& value`.
   * @return True when the documented check or admission condition holds; false otherwise.
   */
  bool Take(T& value) noexcept {
    if(!pending_.load(std::memory_order_acquire))return false;
    value=value_;
    pending_.store(false,std::memory_order_release);
    return true;
  }
 private:
  T value_{};
  std::atomic<bool> pending_{false};
};
}
