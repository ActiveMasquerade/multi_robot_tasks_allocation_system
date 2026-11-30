# Multi-Robot Task Allocation System (ROS 2)

A ROS 2 Humble fleet manager for TurtleBot3 robots in Gazebo. It takes
terminal-to-terminal transport tasks ("go to `terminal_1`, then deliver to
`terminal_5`"), assigns them to robots, and runs each assignment on that
robot's own namespaced Nav2 stack. Each allocation cycle runs the
**Hungarian algorithm** on travel cost, so the nearest robots get the work.
Terminals are **reserved**, so two robots never claim the same one.
**Priorities with aging** stop old tasks from starving. If a robot fails, times out or loses its executor, the manager releases its terminals and re-queues the task.

![Four robots executing tasks in RViz](docs/images/rviz_fleet.png)

---

## Architecture

```mermaid
flowchart LR
    U([User / planner]) -- "/input_tasks (Task)<br>/input_tasks_prioritized (PrioritizedTask)" --> TM

    subgraph Central
        LR[Location Registry]
        TM[Task Manager<br>allocation · reservations · retries · metrics]
    end

    LR -- "/locations (LocationArray, latched)" --> TM
    LR -- "/locations" --> EX
    LR -- "/location_markers (RViz)" --> RV([RViz])

    subgraph "Per robot (namespace /robotN)"
        EX[Task Executor<br>state machine]
        NAV[Nav2 stack<br>AMCL · planner · controller]
    end

    TM -- "/robotN/task (TaskCommand)" --> EX
    TM -- "/robotN/cancel (String)" --> EX
    EX -- "/robotN/feedback (TaskFeedback)" --> TM
    EX -- "/robotN/state (RobotState heartbeat, 1 Hz)" --> TM
    EX -- "navigate_to_pose (action)" --> NAV
    NAV -- "/robotN/amcl_pose" --> TM
    TM -- "/fleet_metrics (JSON)" --> M([Metrics])
```

| Node | Package | Role |
|---|---|---|
| `location_registry` | `fleet_common` | Loads `locations.yaml` and publishes terminals and idle spots on a latched topic, plus RViz markers. |
| `task_manager` | `fleet_management` | Queues and validates tasks, reserves terminals, allocates tasks to robots, handles failures and timeouts, and publishes metrics. |
| `task_executor` (one per robot) | `fleet_management` | Turns a task into Nav2 goals: start → end → idle. Reports progress and failures, and sends a heartbeat. |

**Executor state machine**

```
IDLE → GOING_TO_START → GOING_TO_END → GOING_TO_IDLE → IDLE
            │                 │               │
            └──── failure / timeout / cancel ─┴──→ RETURNING → IDLE
```

Feedback statuses: `<start terminal>`, `<end terminal>` and `IDLE` on
success; `FAILED`, `TIMEOUT`, `REJECTED` or `CANCELLED` otherwise.

---

## Features

- Centralised allocation with distributed, namespaced execution
- **Batch allocation, optimal on cost.** The Hungarian method, falling back to greedy without scipy.
- **Pluggable cost function.** Euclidean distance by default, with a hook for a Nav2 path-length cost.
- Terminal **reservations**, kept consistent within a batch
- Optional task **priority** with **aging**
- **Failure handling.** Terminals are released, the task is re-queued up to a retry limit, and a robot that fails repeatedly is taken out of service.
- **Per-task timeout** and **executor heartbeats**, so a dead executor is detected
- **Metrics:** throughput, average wait and execution time, per-robot idle %, plus a per-task CSV
- Selectable strategy (`hungarian`, `greedy`, `fifo` = the v1 behaviour) for A/B comparisons
- The launch files are generated from `robots.yaml`, so adding a robot takes one config entry
- Unit tests that need neither ROS nor Gazebo

---

## How allocation works

The task manager runs an allocation cycle when:

- a task arrives (after a 0.3 s batching window, so a burst of tasks is solved together)
- a robot becomes idle
- a terminal is released
- the 1 Hz timer fires

Each cycle has two stages
(`fleet_management/allocation.py`, which has no ROS dependency):

1. **Choosing tasks (fairness).** Queued tasks are ranked by *effective
   priority*:

       effective_priority = priority + aging_rate × seconds_waiting

   Ties are broken FIFO. Going down that list, a task is selected only if
   both its terminals are free and not already claimed by another task in
   this batch. At most one task is selected per idle robot.
2. **Matching robots (efficiency).** The cost matrix `C[robot][task]` is the
   travel cost from the robot's current AMCL pose to the task's start
   terminal. `scipy.optimize.linear_sum_assignment` solves it optimally,
   including when the numbers of robots and tasks differ. If scipy is
   missing, the manager uses a greedy cheapest-pair heuristic instead. A
   robot that failed a task may not take it again for `retry_cooldown`
   seconds. After that it gets a large cost penalty on that task, so retries
   prefer other robots.

Terminal conflicts can't be expressed in an assignment matrix. So stage 1
decides **which** tasks run and stage 2 decides **who** runs them.

**Cost function.** The default is `euclidean_cost(terminals)`. Any
`Callable[[RobotCandidate, TaskCandidate], float]` works as a cost, for
example a Nav2 `ComputePathToPose` plan length (see
[NEXT_STEPS.md](NEXT_STEPS.md)).

**Reservations.** When a task is assigned, both its terminals are reserved.
The start terminal is released once the robot reaches the end terminal. The
end terminal is released once the robot is back at its idle spot. A failed
task releases both.

## Failure handling

| Event | Detected by | Manager reaction |
|---|---|---|
| Nav2 goal fails or is rejected | executor → `FAILED` | Releases the task's terminals and re-queues it (`retries + 1`). The robot goes to `RECOVERING` while it drives home, then `IDLE`. |
| Goal takes longer than `nav_goal_timeout` (executor, 120 s) | executor → `TIMEOUT` | Same as above |
| Task takes longer than `task_timeout` (manager, 300 s) | manager | Sends `/robotN/cancel`, then same as above |
| Executor dies (no heartbeat for `heartbeat_timeout`, 5 s) | manager | Re-queues the task and marks the robot `OFFLINE` until heartbeats resume. If the robot comes back still running the old task, it is told to cancel. |
| Executor restarted mid-task (reports `IDLE` while the manager has it `BUSY`) | manager | Re-queues the task, or completes it if it was already delivered |
| Executor not idle / unknown terminal | executor → `REJECTED` | Re-queues the task. The robot stays `IDLE`. |
| `max_consecutive_failures` (3) failures in a row | manager | Robot → `UNAVAILABLE`; it gets no more tasks |
| Task re-queued more than `max_retries` (3) times | manager | The task is dropped and an error is logged |
| Robot fails *after* delivering, on its way home | executor → `FAILED` | The task still counts as completed and is not re-queued |

Robots stay `OFFLINE` until their executor's first heartbeat, so tasks are
never sent to an executor that isn't running.

---

## Setup

### Prerequisites

- Ubuntu 22.04 with **ROS 2 Humble**
- **Nav2**, **Gazebo Classic 11**, **TurtleBot3**

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-gazebo-ros-pkgs ros-humble-turtlebot3-gazebo \
  ros-humble-tf-transformations python3-scipy python3-pytest
```

`python3-scipy` is optional. Without it, allocation falls back to greedy.

> Not on Ubuntu (e.g. openSUSE, Fedora, macOS)? Run everything in a
> container based on `osrf/ros:humble-desktop` with the packages above.
> That's how the screenshots in this README were produced: headless with
> Xvfb.

### Build

```bash
mkdir -p ~/fleet_ws/src && cd ~/fleet_ws/src
git clone https://github.com/ActiveMasquerade/multi_robot_tasks_allocation_system.git
cd ~/fleet_ws
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
```

### Run

**Terminal 1** starts the simulation: Gazebo, the map server, and one Nav2 stack per robot. The
robots are spawned one after another; wait until all of them are up.

```bash
ros2 launch fleet_launch gazebo_multi_nav2_world.launch.py
```

**Terminal 2** starts the fleet layer: the location registry, the task manager, and one executor per robot.

```bash
ros2 launch fleet_launch fleet_manager.launch.py
# options: strategy:=hungarian|greedy|fifo  metrics_csv:=/tmp/tasks.csv
#          executors:=false  (then start executors yourself, see below)
```

To see each executor's log in its own terminal, run the manager with
`executors:=false` and start each executor by hand:

```bash
ros2 run fleet_management task_executor --ros-args -r __ns:=/robot1 \
  -p use_sim_time:=true
```

**Optional:** RViz view of the map, terminals, robot poses and plans:

```bash
rviz2 -d $(ros2 pkg prefix fleet_launch)/share/fleet_launch/rviz/fleet_view.rviz
```

### Send tasks

```bash
# one or more tasks: task_id:start:end[:priority]
ros2 run fleet_management send_tasks T1:terminal_1:terminal_5 \
  T2:terminal_2:terminal_6 URGENT:terminal_3:terminal_4:10

# or with plain topics
ros2 topic pub --once /input_tasks fleet_interfaces/msg/Task \
  "{task_id: T1, start_location: terminal_1, end_location: terminal_5}"
ros2 topic pub --once /input_tasks_prioritized fleet_interfaces/msg/PrioritizedTask \
  "{task_id: T9, start_location: terminal_2, end_location: terminal_6, priority: 5}"
```

The terminals (`terminal_1` … `terminal_8`) and idle spots are defined in
`fleet_common/resource/locations.yaml`.

### Add a robot

1. Add an entry to `fleet_common/resource/robots.yaml` (id, idle location,
   spawn pose).
2. Add its idle location to `fleet_common/resource/locations.yaml`.
3. To colour it in RViz, add a group to `fleet_launch/rviz/fleet_view.rviz`.

Both launch files generate everything else from `robots.yaml`.

### Tests

```bash
cd ~/fleet_ws/src/multi_robot_tasks_allocation_system/fleet_management
python3 -m pytest test/test_allocation.py test/test_fleet_state.py   # no ROS needed
colcon test --packages-select fleet_management                       # + flake8/pep257
```

---

## Demo

![Gazebo world](docs/images/gazebo_world.png)

<!-- TODO: add a demo GIF/video, e.g. docs/images/demo.gif -->
> 🎥 *Demo video coming soon.*

---

## Metrics

The task manager logs a `Metrics:` line every 30 s (`metrics_period`). It
also publishes the same JSON on `/fleet_metrics` and logs a final summary on
shutdown:

```bash
ros2 topic echo /fleet_metrics
```

| Field | Meaning |
|---|---|
| `completed` / `dropped` / `queued` / `active` | Task counts |
| `throughput_per_min` | Tasks delivered per minute since the manager started |
| `avg_wait_s` | Mean time from *queued* to *assigned* (the last assignment, if the task was retried) |
| `avg_exec_s` | Mean time from *assigned* to *delivered at the end terminal* |
| `robot_idle_pct` | Per robot: % of online time spent `IDLE` |
| `robot_state` | Current manager-side state of each robot |

With `metrics_csv:=/path/file.csv`, one row per delivered task is appended
with `queued_at`, `assigned_at`, `picked_at`, `completed_at`, the robot,
priority, retries and strategy. All times are ROS time, which is simulation
time with `use_sim_time`.

**Comparing v1 and v2:** run the same task script with `strategy:=fifo` (the
original first-idle-robot behaviour), `strategy:=greedy` and
`strategy:=hungarian`, each with its own CSV, then compare throughput and
waiting times.

---

## Configuration

Task manager parameters (set them with `--ros-args -p name:=value`, or in the launch file):

| Parameter | Default | Description |
|---|---|---|
| `allocation_strategy` | `hungarian` | `hungarian`, `greedy` or `fifo` |
| `allocation_period` | `1.0` | Seconds between periodic allocation cycles |
| `batch_window` | `0.3` | How long to collect new tasks before allocating them (s) |
| `aging_rate` | `0.1` | Priority points gained per second of waiting |
| `task_timeout` | `300.0` | Maximum time from assignment to delivery (s) |
| `heartbeat_timeout` | `5.0` | Executor considered dead after this long without a heartbeat (s) |
| `max_retries` | `3` | Re-queues before a task is dropped |
| `retry_cooldown` | `30.0` | How long a robot is kept off a task it just failed (s) |
| `max_consecutive_failures` | `3` | Failures before a robot becomes `UNAVAILABLE` |
| `require_heartbeat` | `true` | Only assign to robots whose executor is alive |
| `metrics_period` / `metrics_csv` | `30.0` / `""` | Metrics logging interval (s) and per-task CSV path |

Task executor parameters: `idle_location` (defaults to `idle_N` for
`robotN`), `nav_goal_timeout` (120 s), `heartbeat_period` (1 s),
`server_wait_timeout` (10 s).

---

## Repository layout

```
fleet_interfaces/   messages: Task, PrioritizedTask, TaskCommand, TaskFeedback,
                    RobotState, Location, LocationArray
fleet_common/       location_registry, map, robots.yaml, locations.yaml
fleet_management/   task_manager, task_executor, send_tasks,
                    allocation.py + fleet_state.py (pure, unit-tested)
fleet_launch/       Gazebo + multi-robot Nav2 launch, fleet_manager launch,
                    Nav2 params, models, worlds, RViz config
fleet_description/  TurtleBot3 models and URDFs
```

---

## Known limitations

- **No traffic control.** Only terminals are reserved, not the space between
  them. Robots see each other as ordinary obstacles. In narrow passages two
  robots can block each other or touch, and a deadlock is only resolved by
  the task timeout. Zone/corridor reservations are the next step (see the roadmap).
- **Startup with many Nav2 stacks.** With the default Fast DDS, one robot's
  Nav2 bringup occasionally failed on startup (service timeouts). Using
  CycloneDDS fixed it in testing:
  `sudo apt install ros-humble-rmw-cyclonedds-cpp` and
  `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` in every terminal.
- The Euclidean cost ignores walls, so the "nearest" robot is not always the
  quickest one.

## Roadmap

See [NEXT_STEPS.md](NEXT_STEPS.md) for details.

- [ ] Demo video in this README
- [ ] Corridor/zone reservations (traffic control)
- [ ] Time-windowed reservations → multi-agent path finding (e.g. CBS)
- [ ] Battery model, with charging stations as reservable resources
- [ ] Nav2 path-length cost instead of Euclidean distance
- [ ] PDDL task planning with PlanSys2 feeding the allocator (task DAG frontier, replan on failure)
- [ ] Optional natural language → PDDL goals via an LLM
- [ ] Sim-to-real on physical TurtleBot3s
- [ ] Benchmarks: v1 (FIFO) vs v2 (Hungarian)

## Notes

This project is a learning-focused exploration of multi-robot system design
and task coordination in ROS 2. The emphasis is on architecture, modularity
and robustness rather than hardware-specific optimisation.
