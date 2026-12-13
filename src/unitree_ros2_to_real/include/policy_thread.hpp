/**
 * @file policy_thread.hpp
 * @brief Policy thread interfaces, state and value helpers.
 */
#pragma once
#include <ATen/Parallel.h>
#include <omp.h>
#include <stdexcept>

namespace sim2real {
/**
 * @brief Policy thread settings state and value representation used by this component.
 */
struct PolicyThreadSettings { int openmp_max, interop; };
// Supported ATen thread-initialization API. The constructor's setter records
// the process setting; each new executor thread must install its OpenMP ICV.
/**
 * @brief Supported ATen thread-initialization API.
 *
 * @details Supported ATen thread-initialization API. The constructor's setter records the process
 *   setting; each new executor thread must install its OpenMP ICV.
 * @return Current `settings` value.
 */
inline const PolicyThreadSettings& InitializePolicyThread() {
  thread_local const PolicyThreadSettings settings=[] {
    at::init_num_threads();
    // Do not call get_num_threads(): its lazy initialization masks this bug.
    PolicyThreadSettings result{omp_get_max_threads(),static_cast<int>(at::get_num_interop_threads())};
    if(result.openmp_max!=1 || result.interop!=1)
      throw std::runtime_error("Policy worker requires effective OpenMP/inter-op=1");
    return result;
  }();
  return settings;
}
}
