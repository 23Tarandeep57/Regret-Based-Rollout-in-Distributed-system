Proposed solution details - https://docs.google.com/document/d/1iT5MjyGeGwM8nVkE8rHLhFULIbla51f7MTbxYFSnWcs/edit?usp=sharing

This project extends the problem studied in the paper:
https://arxiv.org/abs/2305.15596

This repository benchmarks Greedy exploration, DMAR from the paper, and the
proposed capacity-aware CA-DMAR-R variant.

## Requirements

- CMake 3.16 or newer
- A C++17 compiler

## Run the benchmarks

From the repository root:

    chmod +x run_benchmark.sh
    ./run_benchmark.sh

The runner builds `dmar_benchmark`. With no mode argument it runs `standard`,
generating nine CSV files in the repository root, named
`benchmark-<side>x<side>-alpha-<alpha>.csv`. Benchmark results are generated
locally and are not checked in.

The runner accepts a mode so all experiment commands live in one script:

```bash
./run_benchmark.sh standard              # default; complete standard dataset
./run_benchmark.sh capacity-spread       # three capacity profiles at alpha=0.5
./run_benchmark.sh capacity-alpha-matrix # three profiles at alpha=0, 0.5, 1
./run_benchmark.sh all                   # run all benchmark modes
```

`standard` creates the nine standard CSVs and includes the `dmar_le` rows. The
two capacity modes each write three separate 30x30 CSVs.
`capacity-spread` uses alpha 0.5; its results overlap with the alpha 0.5 slice
of `capacity-alpha-matrix`. The matrix mode computes `dmar_le` once per
capacity profile and reuses those rows at each alpha; it recomputes only
CA-DMAR-R for each alpha. `all` runs standard and both capacity modes.

Default settings:

- `standard`: 5 instances, 3 runs per instance, sides 10/20/30, radii 1-8,
  5,000 rounds maximum, and alpha 0.25/0.5/0.75
- capacity modes: 10 instances, 3 runs per instance, 30x30 maps, radii 1-8,
  5,000 rounds maximum, and 10 agents with 5 tasks per agent

## Mode definitions

For CA-DMAR-R, the exhausted-agent mode controls what an agent does after its
remaining capacity reaches zero:

- mode 0: the exhausted agent continues random exploration
- mode 1: the exhausted agent stops moving, but still participates in
  clustering and map aggregation
- mode 2: the exhausted agent uses frontier exploration

The benchmark script uses exhausted-agent mode 1. This enforces the capacity
constraint: an exhausted agent is not dispatched for task completion or task
movement, but remains available to contribute observations and map
aggregation. Non-CA algorithms keep exhausted agents stationary.

## The SOAC mode controls cluster membership behavior:

- mode 0: current capacity-aware SOAC policy
- mode 1: communication-only membership for exhausted agents
- mode 2: original-style membership with eligible agents planning tasks
- mode 3: original-style membership with all cluster members planning

## The assignment mode controls task assignment:

- mode 0: capacity-weighted assignment
- mode 1: greedy capacity-constrained assignment

The benchmark script uses SOAC mode 0 and assignment mode 0.

Each standard output file contains only its named map size, and the runner now
limits each invocation to that size rather than recalculating smaller maps.
The executable prints progress to stderr and CSV data to stdout.

The script avoids redundant alpha runs: Greedy, DMAR, and `dmar_le` are
computed once and reused, while CA-DMAR-R is computed separately for each
alpha. The executable's 14th positional argument, `algorithm_mode`, controls
this selection:
`0` runs all algorithms, `1` runs only CA-DMAR-R, and `2` runs only the
non-CA baselines; `3` runs only `dmar_le`; `4` runs `dmar_le` and CA-DMAR-R.

The executable's 15th positional argument sets a custom tasks-per-agent ratio.
For example, the following direct invocation runs the 30x30, 10-agent,
10-tasks-per-agent uniform-capacity scenario:

```bash
./build/dmar_benchmark 30 5 3 5000 8 0.5 1 0 0 0 0 -1 0 0 10 30 10 0
```

### Environment variables

`INSTANCES`, `RUNS`, `MAX_ROUNDS`, and `MAX_SENSING_RADIUS` override the
defaults for any mode. For example:

    INSTANCES=10 RUNS=5 MAX_ROUNDS=5000 MAX_SENSING_RADIUS=8 ./run_benchmark.sh standard

The full benchmark can take a long time, especially for 30x30 maps.

## Meaning of rounds

One round is one actual movement step. Rollout algorithms form clusters,
aggregate maps, assign tasks, and plan complete trajectories at the start of
a planning epoch, then execute one control per agent per physical round until
the plans finish or the run stops. Greedy chooses controls and replans every
round.

The rollout horizon estimates cost-to-go during planning. Those hypothetical
steps do not increment the reported rounds and do not cap trajectory execution.

## Meaning of Regret 0_o
Same as life :<
Regret measures how much a task depends on its best agent. For each task, the algorithm estimates the extra route cost of assigning it to each eligible agent.

| Task | Extra cost for A | Extra cost for B | Regret |
|------|-----------------:|-----------------:|-------:|
| X    | 4                | 5                | 1      |
| Y    | 2                | 12               | 10     |

Task Y has higher regret: A is much better for it, so the algorithm assigns Y first to A. That leaves B available for X. If X went to A first, Y might be forced onto B, making the total estimated cost much higher.

***regret prioritizes which task to assign next; the capacity-weighted cost helps choose which agent gets it.***


## Algorithm pseudocode

The following summarizes one planning epoch and its physical execution
steps. `DMAR-LE` uses the
exhausted-agent leader restriction but skips CA-DMAR-R's capacity-pressure
joining and capacity-weighted task assignment.

    while unresolved tasks remain and round limit is not reached:
        elect leaders from agents that see tasks
        for CA-DMAR-R and DMAR-LE, exclude agents with zero capacity as leaders
        create one cluster per elected leader

        repeat for psi recruitment iterations:
            for each unclustered agent:
                find clusters that are within communication range
                    and below the child limit
                if one or more clusters are joinable:
                    DMAR-LE: choose the lowest leader ID
                    CA-DMAR-R: choose the highest task-pressure cluster
                    add the agent to the chosen cluster

        for each remaining unclustered agent that sees multiple clusters:
            merge those clusters, retaining the lowest leader ID

        for each cluster:
            aggregate the members' locally observed maps
            collect known unresolved tasks reachable by eligible members

            if CA-DMAR-R:
                initialize an empty task route at each agent's position
                while tasks and provisional capacity remain:
                    compute each task's insertion-cost deltas
                    prioritize single-agent tasks, then larger regret
                    assign the selected task to the agent minimizing
                        insertion_delta * (current_total_capacity /
                                           agent_provisional_capacity)^alpha
                    insert the task into that agent's temporary route
                    decrement provisional agent capacity

            run sequential rollout with the cluster's current task knowledge
            at each predicted state, select the next joint control
            continue planning until known tasks are completed or progress stops

        if DMAR, DMAR-LE, or CA-DMAR-R:
            while cached trajectory steps remain, tasks remain, and
                  the round limit allows:
                for each clustered agent:
                    execute its cached control for this physical step,
                        or wait if its trajectory has ended
                choose exploration controls for unclustered agents
                apply all agents' controls for one physical round
                complete tasks reached and update observations
                increment the physical-round counter
        else:  # Greedy
            choose controls and execute one movement step
            update observations and increment physical rounds
        re-form clusters at the next planning epoch

The temporary task routes in CA-DMAR-R guide task assignment; they are
preferences, not fixed paths or hard ownership. DMAR, DMAR-LE, and CA-DMAR-R
now generate controls across successive predicted states and execute the
resulting per-agent trajectories before forming clusters again. The rollout
horizon estimates cost-to-go at each predicted state; it does not cap the
executed trajectory. Capacity-constrained rollout agents wait after their
predicted remaining capacity reaches zero, and actual task completion remains
capacity-checked. Newly discovered tasks are included at the next planning
epoch, though an agent may complete one if its current trajectory reaches it.
This is not a full reproduction of the paper's distributed synchronized
protocol. During the special cluster-merging phase above, the merge rule uses
leader ID rather than capacity pressure.

## Important CSV fields

- movement_cost: total agent-cell movements during a run
- rounds: actual simulation steps used
- planning_epochs: number of planning cycles started
- rollout_invocations: calls to the rollout planner
- map_aggregations: number of per-cluster local-map aggregations
- task_assignments: assignment operations by CA-DMAR-R, including reassignments
- runtime_ms: wall-clock duration of the simulation call
- completed_tasks: tasks completed before stopping
- unresolved_tasks: tasks remaining at the end
- rejected_assignments: assignment requests rejected by the capacity-aware
  policy
- remaining_capacity: total task capacity remaining at the end
- exhausted_movement: movement made by exhausted agents
- exhausted_clustered_movement: movement made by exhausted agents while
  clustered
- tasks_seen_by_exhausted_agents: tasks observed by exhausted agents

In stop mode, an agent with zero remaining capacity can still participate in
clustering and map aggregation, but is not dispatched for movement or task
completion. Other exhausted-agent exploration modes allow movement while
capacity checks still prevent task completion.

## Standard benchmark results

The standard EDA analyzes nine CSVs: 12,960 rows across 45 independent
map-layout/task-density instances (15 per grid size), eight sensing radii,
three runs per scenario, and a 5,000-round cap. Rollout algorithms plan
complete trajectories in planning epochs and execute the cached controls over
physical rounds. The EDA bootstraps across the 45 independent instances;
radii and repeated runs of the same layout are not treated as independent.

| Algorithm | Completion | Mean unresolved tasks | Mean rounds | Mean movement |
|---|---:|---:|---:|---:|
| Greedy | 58.3% | 1.132 | 2,864 | 3,069 |
| DMAR | 63.1% | 0.797 | 2,654 | 3,163 |
| DMAR-LE | 81.5% | 0.343 | 1,969 | 3,422 |
| CA-DMAR-R | 82.1% | 0.328 | 1,882 | 3,268 |

CA-DMAR-R completion is 19.0 percentage points above DMAR (95% bootstrap
CI: 14.3 to 23.6 points). Against DMAR-LE, the difference is only 0.6 points
(95% CI: -1.1 to 2.2; Wilcoxon p = 0.33), so this experiment does not show a
reliable completion improvement over that ablation. Across paired scenarios,
CA-DMAR-R and DMAR-LE both finish in 76.6%; only CA-DMAR-R finishes in 5.4%,
only DMAR-LE in 4.8%, and neither finishes in 13.1%.

Among matched scenarios where both CA-DMAR-R and DMAR-LE finish, the
CA-DMAR-R/DMAR-LE ratio is 0.811 for movement (95% bootstrap CI: 0.759-0.867)
and 0.836 for rounds (CI: 0.782-0.894). Task-serving movement is similar
(ratio 0.993, CI: 0.976-1.010).

CA-DMAR-R results by alpha:

| α | Completion | Mean unresolved tasks | Mean rounds | Mean movement |
|---:|---:|---:|---:|---:|
| 0.25 | 81.9% | 0.328 | 1,881 | 3,271 |
| 0.50 | 81.9% | 0.326 | 1,886 | 3,269 |
| 0.75 | 82.3% | 0.331 | 1,878 | 3,264 |

Completion and rounds do not differ significantly across these alpha values
(Friedman tests across per-instance results: p = 0.905 and p = 0.584,
respectively). Across the three alpha values, 86.7% of scenarios have
identical movement cost and 98.4% have the same completion outcome. Equal
per-agent capacities at 0.5 and 1 task per agent leave no choice for the
capacity-weighting rule; the 2-tasks-per-agent scenarios are where its
capacity preference can affect assignment.

All failed runs reached the 5,000-round cap. Completion rates therefore
describe whether a run finished, while mean rounds and movement include
right-censored failures. Interpret those cost means alongside completion and
the paired finisher-only comparisons above. Capacity violations are zero.
In this dataset, exhausted-agent movement occurs in 43.6% of rows,
exhausted-agent clustered rounds in 69.4%, and exhausted agents appear in
cluster memberships in 99.1%. `rounds_with_clusters` counts cluster-rounds
and can exceed `rounds`; it is not the number of physical rounds with any
cluster.

The experiment uses fixed `soac_mode`, `assignment_mode`, and
`exhausted_exploration`; it does not isolate the effect of those settings.
See `docs/exploratory_paths.md` for proposed diagnostics and ablations.

## capacity-alpha matrix results

These are the current full-trajectory results analyzed in
[heterogeneous_capacity_alpha_eda.ipynb](./heterogeneous_capacity_alpha_eda.ipynb).
Each capacity profile has 10 instances, 3 runs per instance, 8 sensing radii,
and 240 rows per algorithm and α (4,320 rows total). Every scenario uses a
30×30 map, 10 agents, and 50 tasks. Initial total capacities are 56 for
heterogeneous (6 units of slack), 54 for moderate-spread (4 units), and 73 for
high-spread (23 units).

Completion and cap-hit figures are percentages. Mean rounds and movement are
averages over all runs, including runs that reached the 5,000-round cap.

| Capacity profile | α | DMAR-LE completion / cap hit | CA-DMAR-R completion / cap hit | Mean rounds (LE / CA) | Mean movement (LE / CA) |
|---|---:|---:|---:|---:|---:|
| Heterogeneous | 0 | 72.50 / 27.50 | 74.58 / 25.42 | 2938.57 / 2858.79 | 6018.16 / 5731.10 |
| Heterogeneous | 0.5 | 72.50 / 27.50 | 74.58 / 25.42 | 2938.57 / 2938.20 | 6018.16 / 5967.61 |
| Heterogeneous | 1 | 72.50 / 27.50 | 72.92 / 27.08 | 2938.57 / 2992.62 | 6018.16 / 5920.18 |
| High-spread | 0 | 97.08 / 2.92 | 97.50 / 2.50 | 1376.43 / 1339.46 | 5640.13 / 5522.57 |
| High-spread | 0.5 | 97.08 / 2.92 | 97.50 / 2.50 | 1376.43 / 1377.55 | 5640.13 / 5742.24 |
| High-spread | 1 | 97.08 / 2.92 | 97.50 / 2.50 | 1376.43 / 1381.82 | 5640.13 / 5821.31 |
| Moderate-spread | 0 | 82.50 / 17.50 | 83.33 / 16.67 | 2549.57 / 2486.78 | 7535.40 / 7587.45 |
| Moderate-spread | 0.5 | 82.50 / 17.50 | 82.50 / 17.50 | 2549.57 / 2606.57 | 7535.40 / 7753.26 |
| Moderate-spread | 1 | 82.50 / 17.50 | 81.25 / 18.75 | 2549.57 / 2566.02 | 7535.40 / 7698.93 |

The alpha effect is profile-dependent: CA-DMAR-R completion is stable across
α for high-spread capacities, while the moderate-spread profile is highest at
α = 0 and decreases as α rises. they do not establish one universally best α.
