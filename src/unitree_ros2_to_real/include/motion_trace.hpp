/**
 * @file motion_trace.hpp
 * @brief Motion trace interfaces, state and value helpers.
 */
#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <fstream>
#include <memory>
#include <thread>
#include <vector>
namespace sim2real {
/**
 * @brief Motion trace sample state and value representation used by this component.
 */
struct MotionTraceSample {
 int kind=0,phase=0,accepted=-1;long long stamp_ns=0;unsigned long long packets=0;
 double interval_s=0,io_min_s=0,io_max_s=0,low_age_s=0,remote_age_s=0,arm_age_s=0,target_age_s=0;
 double compute_ms=0,job_age_s=0,result_age_s=0;
 double prepare_ms=0,compute_cpu_ms=-1,postprocess_ms=0,result_lock_wait_ms=0;
 double callback_lock_wait_ms=0,callback_lock_hold_ms=0,graph_ms=0;
 std::array<double,3> sticks{},requested{},command{},gyro{};
 std::array<float,4> quat{};
 std::array<float,12> q{},dq{},target{},action{},kp{},kd{};
};
// Fixed storage; producers never wait for disk or queue ownership.
/**
 * @brief Bounded movement-trace recorder with a separate non-control output worker.
 */
class MotionTrace {
 public:
 /**
  * @brief Construct MotionTrace from the supplied dependencies and initial configuration.
  * @param[in] path Path geometry or filesystem path handled by this operation, as identified by its
  *   declared type.
  * @param[in] duration_s Time value in seconds used for duration.
  * @param[in] queue_capacity Queue capacity value in the representation given by `size_t
  *   queue_capacity`.
  * @param[in] writer_idle_ms Time value in milliseconds used for writer idle.
  * @param[in] max_duration_s Time value in seconds used for max duration.
  */
 MotionTrace(const std::string& path,double duration_s,size_t queue_capacity=256,int writer_idle_ms=20,double max_duration_s=600);
 /**
  * @brief Release the resources owned by this MotionTrace instance.
  */
 ~MotionTrace();
 /**
  * @brief Read enabled from the current stored state.
  * @return The result of `enabled_.load(std::memory_order_relaxed)`.
  */
 bool enabled() const {return enabled_.load(std::memory_order_relaxed);}
 /**
  * @brief Submit a bounded work or diagnostic record without waiting for its eventual completion.
  * @param[in] sample Sample value in the representation given by `const MotionTraceSample& sample`.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool Submit(const MotionTraceSample& sample);
 /**
  * @brief Stop the owned activity and release its pending work through the existing shutdown path.
  */
 void Stop(){enabled_.store(false,std::memory_order_relaxed);}
 /**
  * @brief Read dropped from the current stored state.
  * @return The result of `dropped_.load()`.
  */
 size_t dropped() const {return dropped_.load();}
 private:
 /**
  * @brief Drain retained records to the owned diagnostic output stream.
  */
 void Write();
 std::ofstream file_;std::thread writer_;
 /**
  * @brief Cell state and value representation used by this component.
  */
 struct Cell {std::atomic<size_t> sequence{0};MotionTraceSample sample{};};
 std::unique_ptr<Cell[]> queue_;size_t capacity_=0,head_=0;
 alignas(64) std::atomic<size_t> tail_{0};
 std::atomic<size_t> submitting_{0};int writer_idle_ms_;
 std::atomic<bool> enabled_{true};std::atomic<size_t> dropped_{0};
 std::atomic<int64_t> first_ns_{0};double duration_s_;
};
}
