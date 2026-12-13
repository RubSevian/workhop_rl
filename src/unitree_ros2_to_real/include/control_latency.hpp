/**
 * @file control_latency.hpp
 * @brief Control latency interfaces, state and value helpers.
 */
#pragma once
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <memory>
#include <pthread.h>
#include <string>
#include <thread>
#include <vector>

namespace sim2real {
// No fallback to a non-PI mutex: startup fails if the kernel rejects PI.
/**
 * @brief POSIX control mutex configured for priority inheritance.
 */
class PriorityMutex {
 public:
  /**
   * @brief Construct PriorityMutex from the supplied dependencies and initial configuration.
   */
  PriorityMutex();
  /**
   * @brief Release the resources owned by this PriorityMutex instance.
   */
  ~PriorityMutex();
  PriorityMutex(const PriorityMutex&) = delete;
  PriorityMutex& operator=(const PriorityMutex&) = delete;
  /**
   * @brief Acquire the priority-inheriting control mutex.
   */
  void lock();
  /**
   * @brief Release the control mutex owned by the current execution path.
   */
  void unlock() noexcept;
 private:
  pthread_mutex_t mutex_{};
};

// All wall stamps use CLOCK_MONOTONIC. CPU time distinguishes work from
// off-CPU time, but cannot distinguish runnable delay from blocking by itself.
/**
 * @brief Control latency sample state and value representation used by this component.
 */
struct ControlLatencySample {
  int kind=0,site=0,tid=0;
  int64_t begin=0,acquired=0,end=0,cpu_ns=0,expected=0,actual=0;
};
/**
 * @brief Read the host monotonic control clock in nanoseconds.
 * @return The result of `Clock(CLOCK_MONOTONIC)`.
 */
int64_t ControlMonotonicNs() noexcept;
/**
 * @brief Read the current thread CPU clock in nanoseconds.
 * @return The result of `Clock(CLOCK_THREAD_CPUTIME_ID)`.
 */
int64_t ControlCpuNs() noexcept;
/**
 * @brief Read the current Linux thread identifier for control diagnostics.
 * @return Current `tid` value.
 */
int ControlTid() noexcept;

/**
 * @brief Bounded control-span recorder whose file writes occur outside the measured path.
 */
class ControlLatency {
 public:
  static_assert(std::atomic<size_t>::is_always_lock_free);
  /**
   * @brief Construct ControlLatency from the supplied dependencies and initial configuration.
   * @param[in] path Path geometry or filesystem path handled by this operation, as identified by
   *   its declared type.
   * @param[in] capacity Capacity value in the representation given by `size_t capacity`.
   * @param[in] seconds Seconds value in the representation given by `double seconds`.
   * @param[in] flush_ms Time value in milliseconds used for flush.
   * @param[in] writer_idle_ms Time value in milliseconds used for writer idle.
   */
  ControlLatency(const std::string& path,size_t capacity,double seconds,int flush_ms,int writer_idle_ms=5);
  /**
   * @brief Release the resources owned by this ControlLatency instance.
   */
  ~ControlLatency();
  /**
   * @brief Read enabled from the current stored state.
   * @return The result of `enabled_.load(std::memory_order_relaxed)`.
   */
  bool enabled() const noexcept { return enabled_.load(std::memory_order_relaxed); }
  /**
   * @brief Submit a bounded work or diagnostic record without waiting for its eventual completion.
   * @param[in] sample Sample value in the representation given by `ControlLatencySample sample`.
   */
  void Submit(ControlLatencySample sample) noexcept;
  /**
   * @brief Read dropped from the current stored state.
   * @return The result of `dropped_.load(std::memory_order_relaxed)`.
   */
  uint64_t dropped() const noexcept { return dropped_.load(std::memory_order_relaxed); }
 private:
  /**
   * @brief Drain retained records to the owned diagnostic output stream.
   */
  void Write();
  FILE* file_=nullptr;
  /**
   * @brief Cell state and value representation used by this component.
   */
  struct Cell {std::atomic<size_t> sequence{0};ControlLatencySample sample{};};
  std::unique_ptr<Cell[]> queue_;
  size_t capacity_=0,head_=0;
  alignas(64) std::atomic<size_t> tail_{0};
  int flush_ms_,writer_idle_ms_;
  int64_t deadline_;
  std::atomic<bool> enabled_{true},stop_{false};
  std::atomic<uint64_t> dropped_{0};
  std::thread writer_;
};

// Records a complete scope, including its tail. Sites are source line numbers;
// retain the source hash/source copy alongside each binary and timing capture.
/**
 * @brief Scoped wall/CPU timing record for one control stage.
 */
class ControlScope {
 public:
  /**
   * @brief Construct ControlScope from the supplied dependencies and initial configuration.
   * @param trace Optional latency recorder; a disabled recorder is replaced with null.
   *   Initializes `trace_`.
   * @param[in] kind Kind value in the representation given by `int kind`.
   * @param[in] site Site value in the representation given by `int site`.
   * @param[in] expected Expected value in the representation given by `int64_t expected`.
   * @param[in] actual Actual value in the representation given by `int64_t actual`.
   */
  ControlScope(ControlLatency* trace,int kind,int site,int64_t expected=0,int64_t actual=0) noexcept;
  /**
   * @brief Release the resources owned by this ControlScope instance.
   */
  ~ControlScope();
 private:
  ControlLatency* trace_;
  ControlLatencySample sample_{};
  int64_t cpu_=0;
};
/**
 * @brief Scoped control-mutex acquisition and latency observation.
 */
class ControlLock {
 public:
  /**
   * @brief Construct ControlLock from the supplied dependencies and initial configuration.
   * @param mutex Control mutex referenced by this scoped lock. Initializes `mutex_`.
   * @param trace Optional latency recorder; a disabled recorder is replaced with null.
   *   Initializes `trace_`.
   * @param[in] site Site value in the representation given by `int site`.
   */
  ControlLock(PriorityMutex& mutex,ControlLatency* trace,int site);
  /**
   * @brief Release the resources owned by this ControlLock instance.
   */
  ~ControlLock();
  ControlLock(const ControlLock&)=delete;
 private:
  PriorityMutex& mutex_;
  ControlLatency* trace_;
  ControlLatencySample sample_{};
  int64_t cpu_=0;
};
} // namespace sim2real
