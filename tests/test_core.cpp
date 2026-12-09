#include "dmar/policies.hpp"
#include "dmar/rollout.hpp"
#include "dmar/scenarios.hpp"
#include "dmar/simulator.hpp"
#include "dmar/state.hpp"

#include <cassert>
#include <random>
#include <utility>

using namespace dmar;

namespace {

void test_state_and_environment() {
    GridEnvironment environment(3, 3);
    environment.set_obstacle({1, 1});
    environment.add_task({0, 1});
    environment.add_task({2, 2});

    SimulationState state(std::move(environment));
    state.add_agent(Agent{1, {0, 0}, 1, 1, 1, 1});
    state.add_agent(Agent{2, {2, 1}, 1, 1, 0, 0});

    assert(state.environment().unresolved_tasks() == 2);
    assert(state.environment().has_task_in_view({0, 0}, 1));
    assert(!state.environment().has_task_in_view({0, 0}, 0));
    const auto first_step = state.environment().shortest_step({0, 0}, {0, 1});
    assert((first_step == Position{0, 1}));
    assert(!state.environment().traversable({1, 1}));
    assert(state.agents()[0].remaining_capacity == 1);

    state.agents()[0].position = {0, 1};
    assert(state.complete_task(state.agents()[0]));
    assert(state.agents()[0].remaining_capacity == 0);
    assert(state.completed_tasks() == 1);
    assert(!state.complete_task(state.agents()[0]));

    state.agents()[1].position = {2, 2};
    assert(!state.complete_task(state.agents()[1]));
    assert(state.capacity_violations() == 1);

    std::mt19937 random(7);
    const Position next = state.environment().random_legal_move({0, 0}, random);
    assert((next.row == 0 && next.column == 1) || (next.row == 1 && next.column == 0));
}

void test_assignment_helpers() {
    GridEnvironment route_environment(1, 5);
    const Route route{{0, 0}, {{0, 2}}};
    assert(route_cost(route_environment, route) == 2.0);
    assert(cheapest_insertion_delta(route_environment, route, {0, 4}) == 2.0);
    assert(task_regret({3.0, 7.0, 4.0}) == 1.0);
    assert(task_regret({3.0}) == 0.0);
    assert(cluster_pressure(3, 0) == 0.0);
    assert(cluster_pressure(3, 2) == 1.5);

    const std::vector<Agent> agents{
        Agent{1, {0, 0}, 1, 1, 1, 1},
        Agent{2, {0, 4}, 1, 1, 2, 2}};
    const std::vector<Position> tasks{{0, 1}, {0, 3}};
    const std::vector<Assignment> assignments =
        capacity_weighted_assign(route_environment, agents, {0, 1}, tasks);
    assert(assignments.size() == tasks.size());
    for (const Assignment& assignment : assignments) {
        assert(assignment.route_after.size() == assignment.route_before.size() + 1);
    }
}

void test_rollout_controls_and_capacity() {
    GridEnvironment rollout_environment(1, 4);
    SimulationState rollout_state(std::move(rollout_environment));
    rollout_state.add_agent(Agent{1, {0, 0}, 1, 1, 0, 0});
    rollout_state.add_agent(Agent{2, {0, 3}, 1, 1, 0, 0});
    const auto stay_policy = [](const SimulationState& current, std::size_t index) {
        return current.agents()[index].position;
    };
    const RolloutResult rollout = sequential_rollout(rollout_state, {0, 1}, stay_policy);
    assert(rollout.trajectories[0].empty());
    assert(rollout.trajectories[1].empty());
    const SimulationState copy = apply_controls(rollout_state, {{0, 1}, {0, 2}});
    assert((rollout_state.agents()[0].position == Position{0, 0}));
    assert((copy.agents()[0].position == Position{0, 1}));

    GridEnvironment constrained_rollout_environment(1, 5);
    constrained_rollout_environment.add_task({0, 2});
    constrained_rollout_environment.add_task({0, 4});
    SimulationState constrained_rollout_state(std::move(constrained_rollout_environment));
    constrained_rollout_state.add_agent(Agent{1, {0, 0}, 4, 4, 1, 1});
    const auto nearest_task_policy = [](const SimulationState& current, std::size_t index) {
        const Agent& agent = current.agents()[index];
        const Position target = current.environment().has_task({0, 2})
            ? Position{0, 2}
            : Position{0, 4};
        return current.environment().shortest_step(agent.position, target).value_or(agent.position);
    };
    RolloutConfig constrained_config;
    constrained_config.known_tasks = {{0, 2}, {0, 4}};
    constrained_config.capacity_constrained = true;
    const RolloutResult constrained_rollout = sequential_rollout(
        constrained_rollout_state, {0}, nearest_task_policy, constrained_config);
    assert(constrained_rollout.trajectories[0].size() == 3);
    assert((constrained_rollout.trajectories[0].back() == Position{0, 2}));
}

void test_simulation_reproducibility() {
    GridEnvironment simulation_environment(1, 3);
    simulation_environment.add_task({0, 1});
    SimulationState simulation_state(std::move(simulation_environment));
    simulation_state.add_agent(Agent{1, {0, 0}, 1, 1, 1, 1});
    SimulatorConfig simulation_config;
    simulation_config.max_rounds = 4;
    simulation_config.seed = 11;
    const Metrics first_run = run_simulation(simulation_state, simulation_config);
    const Metrics second_run = run_simulation(simulation_state, simulation_config);
    assert(first_run.movement_cost == second_run.movement_cost);
    assert(first_run.completed_tasks == second_run.completed_tasks);
    assert(first_run.capacity_violations == 0);
}

void test_full_trajectory_execution() {
    for (const Algorithm algorithm : {
             Algorithm::CC_DMAR, Algorithm::CC_DMAR_LE, Algorithm::CA_DMAR_RW}) {
        GridEnvironment trajectory_environment(1, 5);
        trajectory_environment.add_task({0, 4});
        SimulationState trajectory_state(std::move(trajectory_environment));
        trajectory_state.add_agent(Agent{1, {0, 0}, 4, 4, 1, 1});
        SimulatorConfig trajectory_config;
        trajectory_config.algorithm = algorithm;
        trajectory_config.max_rounds = 10;
        const Metrics trajectory_run = run_simulation(trajectory_state, trajectory_config);
        assert(trajectory_run.completed_tasks == 1);
        assert(trajectory_run.rounds == 4);
        assert(trajectory_run.planning_epochs == 1);
        assert(trajectory_run.rollout_invocations == 1);
        assert(trajectory_run.map_aggregations == 1);
        if (algorithm == Algorithm::CA_DMAR_RW) {
            assert(trajectory_run.task_assignments == 1);
        }
    }
}

void test_capacity_exhaustion() {
    GridEnvironment capacity_environment(1, 3);
    capacity_environment.add_task({0, 1});
    capacity_environment.add_task({0, 2});
    SimulationState capacity_state(std::move(capacity_environment));
    capacity_state.add_agent(Agent{1, {0, 0}, 1, 1, 1, 1});
    SimulatorConfig capacity_config;
    capacity_config.algorithm = Algorithm::GreedyExploration;
    capacity_config.max_rounds = 4;
    const Metrics capacity_run = run_simulation(capacity_state, capacity_config);
    assert(capacity_run.completed_tasks == 1);
    assert(capacity_run.unresolved_tasks == 1);
    assert(capacity_run.capacity_violations == 0);

    GridEnvironment zero_capacity_environment(1, 2);
    zero_capacity_environment.add_task({0, 1});
    SimulationState zero_capacity_state(std::move(zero_capacity_environment));
    zero_capacity_state.add_agent(Agent{1, {0, 0}, 1, 1, 0, 0});
    SimulatorConfig zero_capacity_config;
    zero_capacity_config.algorithm = Algorithm::GreedyExploration;
    zero_capacity_config.max_rounds = 2;
    const Metrics zero_capacity_run = run_simulation(zero_capacity_state, zero_capacity_config);
    assert(zero_capacity_run.completed_tasks == 0);
    assert(zero_capacity_run.unresolved_tasks == 1);
    assert(zero_capacity_run.capacity_violations == 0);
}

void test_scenario_generation() {
    ScenarioConfig scenario;
    scenario.rows = 10;
    scenario.columns = 10;
    scenario.task_count = 8;
    scenario.agent_count = 3;
    scenario.seed = 42;
    scenario.map_distribution = MapDistribution::Corridors;
    scenario.task_distribution = TaskDistribution::Boundary;
    scenario.agent_distribution = AgentDistribution::Spread;
    const SimulationState generated = generate_scenario(scenario);
    assert(generated.agents().size() == 3);
    assert(generated.environment().unresolved_tasks() == 8);
    for (const Agent& agent : generated.agents()) {
        assert(generated.environment().traversable(agent.position));
    }
    const SimulationState repeated = generate_scenario(scenario);
    for (std::size_t index = 0; index < generated.agents().size(); ++index) {
        assert(repeated.agents()[index].position == generated.agents()[index].position);
    }
    assert(repeated.environment().unresolved_tasks() == generated.environment().unresolved_tasks());

    ScenarioConfig capacity_scenario;
    capacity_scenario.rows = 6;
    capacity_scenario.columns = 6;
    capacity_scenario.task_count = 3;
    capacity_scenario.agent_count = 3;
    capacity_scenario.agent_capacities = {0, 1, 2};
    const SimulationState capacity_generated = generate_scenario(capacity_scenario);
    assert(capacity_generated.agents()[0].initial_capacity == 0);
    assert(capacity_generated.agents()[1].initial_capacity == 1);
    assert(capacity_generated.agents()[2].initial_capacity == 2);
}

void test_frontier_behavior() {
    GridEnvironment frontier_environment(3, 5);
    frontier_environment.set_obstacle({0, 2});
    frontier_environment.set_obstacle({1, 2});
    frontier_environment.set_obstacle({2, 2});
    SimulationState frontier_state(std::move(frontier_environment));
    frontier_state.add_agent(Agent{1, {1, 1}, 0, 1, 0, 0});
    frontier_state.observe(frontier_state.agents()[0]);
    const Position frontier_step = deterministic_frontier_step(frontier_state, 0);
    assert((frontier_step == Position{0, 1}));
    frontier_state.agents()[0].position = {1, 3};
    assert(deterministic_frontier_step(frontier_state, 0) == frontier_state.agents()[0].position);
}

}  // namespace

int main() {
    test_state_and_environment();
    test_assignment_helpers();
    test_rollout_controls_and_capacity();
    test_simulation_reproducibility();
    test_full_trajectory_execution();
    test_capacity_exhaustion();
    test_scenario_generation();
    test_frontier_behavior();
    return 0;
}