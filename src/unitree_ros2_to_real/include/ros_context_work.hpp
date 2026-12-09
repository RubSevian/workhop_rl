/**
 * @file ros_context_work.hpp
 * @brief Ros context work interfaces, state and value helpers.
 */
#pragma once
#include <rclcpp/context.hpp>
#include <exception>

namespace sim2real {
// ROS graph/client APIs can throw std::runtime_error (not only RCLError)
// when shutdown invalidates the context between a validity check and a call.
// Never suppress an error while the node's own context is still live.
/**
 * @brief ROS graph/client APIs can throw std::runtime_error (not only RCLError) when shutdown
 *   invalidates the context between a validity check and a call.
 *
 * @details ROS graph/client APIs can throw std::runtime_error (not only RCLError) when shutdown
 *   invalidates the context between a validity check and a call. Never suppress an error while the
 *   node's own context is still live.
 * @param[in] context Context exposing `is_valid`.
 * @param work Callable invoked by this operation for work.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
template<class Work>
bool WithRosContext(const rclcpp::Context::SharedPtr& context, Work&& work) {
  if (!context->is_valid()) return false;
  try { work(); }
  catch (const std::exception&) {
    if (context->is_valid()) throw;
    return false;
  }
  return true;
}
}
