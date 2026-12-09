#include "dmar/policies.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>

namespace dmar {

namespace {

struct Insertion {
    std::size_t index = 0;
    double cost = std::numeric_limits<double>::infinity();
};

struct TaskCandidate {
    Position task;
    double regret = 0.0;
    std::size_t eligible_agents = 0;
    std::vector<std::optional<Insertion>> insertions;
};

double leg_cost(const GridEnvironment& environment, Position from, Position to) {
    const auto distance = environment.shortest_distance(from, to);
    return distance.has_value() ? static_cast<double>(*distance) : std::numeric_limits<double>::infinity();
}

Insertion cheapest_insertion(
    const GridEnvironment& environment, const Route& route, Position task) {
    Insertion best;
    for (std::size_t index = 0; index <= route.tasks.size(); ++index) {
        Route candidate = route;
        candidate.tasks.insert(candidate.tasks.begin() + static_cast<std::ptrdiff_t>(index), task);
        const double cost = route_cost(environment, candidate);
        if (cost < best.cost) best = Insertion{index, cost};
    }
    return best;
}

}  // namespace

double route_cost(const GridEnvironment& environment, const Route& route) {
    double total = 0.0;
    Position current = route.start;
    for (const Position task : route.tasks) {
        total += leg_cost(environment, current, task);
        current = task;
    }
    return total;
}

double cheapest_insertion_delta(const GridEnvironment& environment, const Route& route, Position task) {
    return cheapest_insertion(environment, route, task).cost - route_cost(environment, route);
}

double task_regret(const std::vector<double>& deltas) {
    if (deltas.size() < 2) return 0.0;
    std::vector<double> sorted = deltas;
    std::sort(sorted.begin(), sorted.end());
    return sorted[1] - sorted[0];
}

double cluster_pressure(std::size_t known_unresolved_tasks, int remaining_capacity) {
    if (remaining_capacity <= 0) return 0.0;
    return static_cast<double>(known_unresolved_tasks) / static_cast<double>(remaining_capacity);
}

std::vector<Assignment> capacity_weighted_assign(
    const GridEnvironment& environment,
    const std::vector<Agent>& agents,
    const std::vector<std::size_t>& participating_agents,
    const std::vector<Position>& tasks,
    double alpha) {
    if (alpha < 0.0 || alpha > 1.0) return {};
    int total_capacity = 0;
    std::vector<int> provisional_capacity(agents.size(), 0);
    for (const std::size_t index : participating_agents) {
        provisional_capacity[index] = agents[index].can_perform_task()
            ? agents[index].remaining_capacity
            : 0;
        total_capacity += provisional_capacity[index];
    }
    if (total_capacity == 0) return {};

    std::vector<Route> routes;
    routes.reserve(agents.size());
    for (const Agent& agent : agents) routes.push_back(Route{agent.position, {}});

    std::vector<Position> pending = tasks;
    std::vector<Assignment> result;
    while (!pending.empty()) {
        std::vector<double> current_route_costs(agents.size(), 0.0);
        for (const std::size_t index : participating_agents) {
            if (provisional_capacity[index] > 0) {
                current_route_costs[index] = route_cost(environment, routes[index]);
            }
        }

        std::vector<TaskCandidate> ordering;
        for (const Position task : pending) {
            std::vector<double> deltas;
            std::vector<std::optional<Insertion>> insertions(agents.size());
            for (const std::size_t index : participating_agents) {
                if (provisional_capacity[index] <= 0) continue;
                const Insertion insertion = cheapest_insertion(environment, routes[index], task);
                const double delta = insertion.cost - current_route_costs[index];
                if (!std::isfinite(delta)) continue;
                deltas.push_back(delta);
                insertions[index] = insertion;
            }
            if (!deltas.empty()) {
                ordering.push_back(TaskCandidate{
                    task, task_regret(deltas), deltas.size(), std::move(insertions)});
            }
        }
        if (ordering.empty()) break;
        // Spec 4: tasks with a single eligible agent go first (no alternative exists), then
        // tasks with larger regret, then a deterministic positional tie-break.
        std::sort(ordering.begin(), ordering.end(), [](const TaskCandidate& left, const TaskCandidate& right) {
            const bool left_single = left.eligible_agents == 1;
            const bool right_single = right.eligible_agents == 1;
            if (left_single != right_single) return left_single;
            if (left.regret != right.regret) return left.regret > right.regret;
            return PositionLess{}(left.task, right.task);
        });
        const TaskCandidate& selected = ordering.front();
        const Position task = selected.task;

        std::optional<Assignment> best;
        std::size_t best_insertion = 0;
        for (const std::size_t index : participating_agents) {
            if (provisional_capacity[index] <= 0) continue;
            if (!selected.insertions[index]) continue;
            const Insertion insertion = *selected.insertions[index];
            const double delta = insertion.cost - current_route_costs[index];
            if (!std::isfinite(delta)) continue;
            const double factor = std::pow(static_cast<double>(total_capacity) /
                                               static_cast<double>(provisional_capacity[index]), alpha);
            const Assignment candidate{
                index, task, delta, delta * factor, selected.regret, routes[index].tasks, {}};
            if (!best.has_value() || candidate.weighted_cost < best->weighted_cost ||
                (candidate.weighted_cost == best->weighted_cost && index < best->agent_index)) {
                best = candidate;
                best_insertion = insertion.index;
            }
        }
        if (!best.has_value()) break;
        routes[best->agent_index].tasks.insert(
            routes[best->agent_index].tasks.begin() + static_cast<std::ptrdiff_t>(best_insertion), task);
        best->route_after = routes[best->agent_index].tasks;
        --provisional_capacity[best->agent_index];
        --total_capacity;
        result.push_back(*best);
        pending.erase(std::find(pending.begin(), pending.end(), task));
    }
    return result;
}

}  // namespace dmar