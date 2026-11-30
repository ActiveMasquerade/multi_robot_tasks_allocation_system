# Next steps / roadmap

Ordered roughly by how much each item builds on the current allocator.

## 1. Traffic control: corridor / zone reservations
Terminals are already reservable resources. Extend the same idea to map
**zones and corridors** (polygons in `locations.yaml`): a robot must hold a
zone before entering it. This removes head-on deadlocks in narrow passages
that Nav2's local planner cannot resolve on its own.

## 2. Time-windowed reservations → MAPF
Reservations are currently "held until released". Attach **time windows**
(estimated arrival/departure from path length and speed) so two tasks can
share a terminal or corridor at different times. The natural end state is a
**multi-agent path finding** layer, e.g. Conflict-Based Search (CBS) or
Priority-Based Search over a roadmap graph, which hands conflict-free paths
(or waypoint timings) to each robot's Nav2 stack.

## 3. Battery model + charging stations
Add a simple battery model per robot (drain per metre and per second idle).
Charging stations become **reservable resources** like terminals, the cost
function penalises low-battery robots, and the allocator inserts
"go charge" tasks when a robot falls below a threshold.

## 4. Nav2 path-length cost
`allocation.CostFunction` is pluggable. Replace the Euclidean estimate with
the length of a Nav2 `ComputePathToPose` plan (computed asynchronously and
cached per robot/terminal pair, Euclidean as fallback while the cache warms
up). This matters once walls make straight-line distance misleading.

## 5. Task planning with PDDL (PlanSys2)
Model the domain in PDDL (robots, terminals, items, `pick`/`drop`/`move`)
and let **PlanSys2** produce a plan. The plan becomes a **task DAG**; the
current *frontier* (tasks whose predecessors are done) is streamed into the
allocator's queue. On failure the allocator reports back and PlanSys2
replans from the current state.

## 6. Natural language → PDDL goals (optional)
Use an LLM to turn requests like "move the parts from terminal 1 to
terminals 5 and 6, terminal 5 first" into PDDL goals, validated against the
domain before they reach the planner.

## 7. Sim-to-real on physical TurtleBot3s
- Per-robot namespaces and `ROS_DOMAIN_ID` / DDS discovery setup.
- Real map from SLAM, real terminal coordinates.
- Tune AMCL/Nav2 for the real sensors; keep heartbeats and timeouts on,
  since network drop-outs are much more common than in simulation.

## 8. Benchmarks: v1 vs v2
The manager supports `strategy:=fifo` (v1 behaviour), `greedy` and
`hungarian`, and writes per-task timestamps with `metrics_csv:=...`.
Build a scripted benchmark (fixed seed, N random tasks, fixed arrival rate)
and compare throughput, average wait and robot idle % across strategies and
fleet sizes; publish the plots in the README.
