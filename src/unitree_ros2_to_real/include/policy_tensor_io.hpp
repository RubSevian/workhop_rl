/**
 * @file policy_tensor_io.hpp
 * @brief Policy tensor io interfaces, state and value helpers.
 */
#pragma once

#include <torch/torch.h>
#include <algorithm>
#include <array>

namespace sim2real {
// Only worker-owned observation inputs may be reused. Never pass action/history
// tensors: those are immutable snapshots used by PolicyStateTransaction.
/**
 * @brief Only worker-owned observation inputs may be reused.
 *
 * @details Only worker-owned observation inputs may be reused. Never pass action/history tensors:
 *   those are immutable snapshots used by PolicyStateTransaction.
 * @param[in,out] destination Destination exposing `defined`, `dim`, `numel`, `device`,
 *   `scalar_type`.
 * @param[in] source Source elements in the ordering required by the declared container type.
 */
template<std::size_t N>
void CopyPolicyInput(torch::Tensor& destination, const std::array<float,N>& source) {
  // Preserve the generic/autograd path used outside the real inference worker.
  if (!c10::InferenceMode::is_enabled()) {
    destination=torch::tensor(std::vector<float>(source.begin(),source.end()),torch::kFloat32);
    return;
  }
  if (!destination.defined() || destination.dim()!=1 || destination.numel()!=N ||
      !destination.device().is_cpu() || destination.scalar_type()!=torch::kFloat32 ||
      !destination.is_contiguous() || destination.requires_grad() ||
      !destination.is_inference()) {
    destination=torch::empty({static_cast<int64_t>(N)},torch::kFloat32);
  }
  std::copy(source.begin(),source.end(),destination.data_ptr<float>());
}

/**
 * @brief Validate contiguous CPU float32 output of length 12 and borrow its tensor-owned data
 *   pointer.
 * @param[in] value Value exposing `defined`, `dim`, `numel`, `device`, `scalar_type`.
 * @return The result of `value.data_ptr<float>()`.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
inline const float* PolicyOutputData(const torch::Tensor& value) {
  if (!value.defined() || value.dim()!=1 || value.numel()!=12 ||
      !value.device().is_cpu() || value.scalar_type()!=torch::kFloat32 ||
      !value.is_contiguous()) {
    throw std::runtime_error("Policy output must be contiguous CPU float32 [12]");
  }
  return value.data_ptr<float>();
}
}  // namespace sim2real
