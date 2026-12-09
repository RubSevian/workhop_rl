/**
 * @file observation_buffer.hpp
 * @brief Observation buffer interfaces, state and value helpers.
 */
/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef OBSERVATION_BUFFER_HPP
#define OBSERVATION_BUFFER_HPP

#include <torch/torch.h>
#include <vector>

/**
 * @brief Bounded history of observation frames in the policy-declared tensor layout.
 */
class ObservationBuffer
{
public:
    /**
     * @brief Construct ObservationBuffer from the supplied dependencies and initial configuration.
     * @param[in] num_envs Num envs value in the representation given by `int num_envs`.
     * @param[in] obs_dims Obs dims elements in the ordering required by the declared container
     *   type.
     * @param[in] history_length History length value in the representation given by `int
     *   history_length`.
     * @param[in] priority Priority policy retained for the observation-history buffer.
     *   Initializes `priority`.
     */
    ObservationBuffer(int num_envs, const std::vector<int>& obs_dims, int history_length, const std::string& priority);
    /**
     * @brief Construct ObservationBuffer from the supplied dependencies and initial configuration.
     */
    ObservationBuffer();

    /**
     * @brief Clear retained episode or history state before accepting new evidence.
     * @param[in] reset_idxs Reset idxs elements in the ordering required by the declared container
     *   type.
     * @param[in] new_obs New obs exposing `repeat`.
     */
    void reset(std::vector<int> reset_idxs, torch::Tensor new_obs);
    /**
     * @brief Append an observation frame to the bounded policy history.
     * @param[in] new_obs New obs value in the representation given by `torch::Tensor new_obs`.
     */
    void insert(torch::Tensor new_obs);
    /**
     * @brief Read the current obs vec.
     * @param[in] obs_ids Obs ids elements in the ordering required by the declared container type.
     * @return The result of `torch::cat(obs, -1)`.
     */
    torch::Tensor get_obs_vec(std::vector<int> obs_ids);

private:
    int num_envs;
    std::vector<int> obs_dims;
    std::string priority;
    int num_obs = 0;
    int history_length = 0;
    int num_obs_total = 0;
    torch::Tensor obs_buf;
};

#endif // OBSERVATION_BUFFER_HPP
