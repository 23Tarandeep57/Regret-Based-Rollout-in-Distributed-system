#pragma once

#include "dmar/state.hpp"

#include <functional>
#include <vector>

namespace dmar {

using Control = Position;
using BasePolicy = std::function<Control(const SimulationState&, std::size_t)>;

struct RolloutConfig {
    int horizon = 30;
    std::vector<Position> known_tasks;
    bool capacity_constrained = false;
};

struct RolloutResult {
    std::vector<std::vector<Control>> trajectories;
};

SimulationState apply_controls(const SimulationState& state, const std::vector<Control>& controls);
RolloutResult sequential_rollout(
    const SimulationState& state,
    const std::vector<std::size_t>& agent_order,
    const BasePolicy& base_policy,
    const RolloutConfig& config = {});

}  // namespace dmar