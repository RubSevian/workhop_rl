/**
 * @file lowstate_timing.hpp
 * @brief Lowstate timing interfaces, state and value helpers.
 */
#pragma once
#include <atomic>
#include <chrono>
#include <cstdint>

namespace sim2real {
// Lifetime maxima since process start. One serialized receiver writer and one
// serialized IO writer; status may read concurrently. No allocation or locks.
// These are local receipt times, not end-to-end sensor measurement latency.
/**
 * @brief Low state timing state and value representation used by this component.
 */
class LowStateTiming {
 public:
  using Time = std::chrono::steady_clock::time_point;
  static_assert(std::atomic<int64_t>::is_always_lock_free);
  /**
   * @brief Validate and retain a newly received input while preserving ordering information.
   * @param[in] now Current control time; use the same monotonic clock domain as the retained
   *   timestamps.
   */
  void Receive(Time now) {
    if(previous_receive_!=Time{} && now>=previous_receive_)
      StoreMaximum(receive_gap_ns_,Ns(now-previous_receive_));
    previous_receive_=now;
  }
  /**
   * @brief Accumulate the age observed when the control path uses a received measurement.
   * @param[in] received Received value checked against `Time`.
   * @param[in] now Current control time; use the same monotonic clock domain as the retained
   *   timestamps.
   */
  void Use(Time received,Time now) {
    if(received!=Time{} && now>=received)
      StoreMaximum(io_age_ns_,Ns(now-received));
  }
  /**
   * @brief Read receive gap max ms from the current stored state.
   * @return The result of `receive_gap_ns_.load(std::memory_order_relaxed)/1e6`.
   */
  double ReceiveGapMaxMs() const {return receive_gap_ns_.load(std::memory_order_relaxed)/1e6;}
  /**
   * @brief Read io age max ms from the current stored state.
   * @return The result of `io_age_ns_.load(std::memory_order_relaxed)/1e6`.
   */
  double IoAgeMaxMs() const {return io_age_ns_.load(std::memory_order_relaxed)/1e6;}
 private:
  /**
   * @brief Convert the supplied steady-clock duration to integer nanoseconds.
   * @param[in] duration Duration value in the representation given by `Time::duration duration`.
   * @return The result of `std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count()`.
   */
  static int64_t Ns(Time::duration duration) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count();
  }
  /**
   * @brief Update a relaxed atomic maximum from its single permitted writer without a retry loop.
   * @param maximum Maximum exposing `load`, `store`.
   * @param[in] value Value value checked against `maximum.load`.
   */
  static void StoreMaximum(std::atomic<int64_t>& maximum,int64_t value) {
    // Each maximum has exactly one writer; no CAS retry on the hot path.
    if(value>maximum.load(std::memory_order_relaxed))maximum.store(value,std::memory_order_relaxed);
  }
  Time previous_receive_{};
  std::atomic<int64_t> receive_gap_ns_{0},io_age_ns_{0};
};
}
