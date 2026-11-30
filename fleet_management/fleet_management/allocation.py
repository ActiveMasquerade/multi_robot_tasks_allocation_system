"""
Pure task-allocation logic (no ROS dependency).

One allocation cycle works in two stages:

1. **Task selection** - choose which queued tasks may start now.  Tasks are
   ranked by *effective priority* (``priority + aging_rate * wait``) and then
   FIFO.  A task is selected only if both of its terminals are free and not
   already claimed by another task selected in the same batch.  At most one
   task per idle robot is selected.
2. **Robot matching** - match idle robots to the selected tasks so that the
   total travel cost is minimal (Hungarian algorithm via
   ``scipy.optimize.linear_sum_assignment``).  If scipy is not installed a
   greedy nearest-pair heuristic is used instead.

Terminal conflicts cannot be expressed in a plain assignment matrix, so
fairness (stage 1) decides *which* tasks run and optimality (stage 2) decides
*who* runs them.
"""

from dataclasses import dataclass
import math
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Set, Tuple

try:
    from scipy.optimize import linear_sum_assignment
    HAVE_SCIPY = True
except ImportError:  # pragma: no cover - exercised via monkeypatch in tests
    linear_sum_assignment = None
    HAVE_SCIPY = False


Point = Tuple[float, float]

#: Cost used when a robot's position is unknown.  Large but finite, so such
#: robots are still used when nobody better is available.
UNKNOWN_POSE_COST = 1.0e6

#: Cost placed on forbidden (robot, task) pairs; such pairs are never returned.
FORBIDDEN_COST = 1.0e12

STRATEGIES = ('hungarian', 'greedy', 'fifo')


@dataclass(frozen=True)
class RobotCandidate:
    """An idle robot that can receive a task."""

    robot_id: str
    position: Optional[Point] = None


@dataclass(frozen=True)
class TaskCandidate:
    """A queued terminal-to-terminal task."""

    task_id: str
    start: str
    end: str
    priority: int = 0
    queued_at: float = 0.0


@dataclass(frozen=True)
class Assignment:
    """Result of allocation: ``robot_id`` should execute ``task_id``."""

    robot_id: str
    task_id: str
    cost: float


CostFunction = Callable[[RobotCandidate, TaskCandidate], float]
AllowedFunction = Callable[[RobotCandidate, TaskCandidate], bool]


def euclidean_cost(terminal_positions: Dict[str, Point]) -> CostFunction:
    """
    Build a cost function: straight-line distance robot -> task start.

    This is the default cost.  Any callable with the same signature
    (e.g. a Nav2 ``ComputePathToPose`` path length) can replace it.
    """
    def cost(robot: RobotCandidate, task: TaskCandidate) -> float:
        start = terminal_positions.get(task.start)
        if robot.position is None or start is None:
            return UNKNOWN_POSE_COST
        return math.hypot(start[0] - robot.position[0],
                          start[1] - robot.position[1])
    return cost


def effective_priority(task: TaskCandidate, now: float,
                       aging_rate: float) -> float:
    """Return priority plus aging bonus (``aging_rate`` per second waited)."""
    return task.priority + aging_rate * max(0.0, now - task.queued_at)


def select_tasks(tasks: Iterable[TaskCandidate], free_terminals: Set[str],
                 max_tasks: int, now: float = 0.0,
                 aging_rate: float = 0.0,
                 use_priority: bool = True) -> List[TaskCandidate]:
    """
    Pick up to ``max_tasks`` tasks that can start without terminal conflicts.

    :param use_priority: rank by effective priority (else plain FIFO).
    """
    if use_priority:
        def key(t: TaskCandidate):
            return (-effective_priority(t, now, aging_rate),
                    t.queued_at, t.task_id)
    else:
        def key(t: TaskCandidate):
            return (t.queued_at, t.task_id)

    claimed: Set[str] = set()
    selected: List[TaskCandidate] = []
    for task in sorted(tasks, key=key):
        if len(selected) >= max_tasks:
            break
        needed = {task.start, task.end}
        if needed <= free_terminals and not (needed & claimed):
            selected.append(task)
            claimed |= needed
    return selected


def solve_hungarian(cost: Sequence[Sequence[float]]) -> List[Tuple[int, int]]:
    """Optimal (row, col) pairs for a possibly rectangular cost matrix."""
    if not cost or not cost[0]:
        return []
    rows, cols = linear_sum_assignment(cost)
    return [(int(r), int(c)) for r, c in zip(rows, cols)]


def solve_greedy(cost: Sequence[Sequence[float]]) -> List[Tuple[int, int]]:
    """Repeatedly take the globally cheapest remaining (row, col) pair."""
    pairs = sorted(
        (c, r, k) for r, row in enumerate(cost) for k, c in enumerate(row))
    used_r: Set[int] = set()
    used_c: Set[int] = set()
    result = []
    for _, r, k in pairs:
        if r not in used_r and k not in used_c:
            result.append((r, k))
            used_r.add(r)
            used_c.add(k)
    return result


def allocate(robots: Sequence[RobotCandidate],
             tasks: Sequence[TaskCandidate],
             free_terminals: Set[str],
             cost_fn: CostFunction,
             now: float = 0.0,
             aging_rate: float = 0.0,
             strategy: str = 'hungarian',
             allowed: Optional[AllowedFunction] = None) -> List[Assignment]:
    """
    Run one allocation cycle.

    :param robots: idle robots, in configuration order.
    :param tasks: queued tasks.
    :param free_terminals: terminals not reserved by any active task.
    :param cost_fn: travel cost for a (robot, task) pair.
    :param strategy: ``hungarian`` (optimal; falls back to greedy without
        scipy), ``greedy`` (nearest pair first) or ``fifo`` (v1 behaviour:
        robots in config order take the oldest feasible task, no cost).
    :param allowed: optional predicate; a robot is never given a task for
        which it returns False (e.g. a task it failed moments ago).
    :return: assignments; every robot and terminal appears at most once.
    """
    if strategy not in STRATEGIES:
        raise ValueError(f'Unknown allocation strategy: {strategy}')
    if not robots or not tasks:
        return []

    def ok(robot: RobotCandidate, task: TaskCandidate) -> bool:
        return allowed is None or allowed(robot, task)

    # tasks that no idle robot may take must not hold terminals or slots
    tasks = [t for t in tasks if any(ok(r, t) for r in robots)]

    if strategy == 'fifo':
        selected = select_tasks(tasks, free_terminals, len(robots),
                                use_priority=False)
        result = []
        for robot in robots:
            for task in selected:
                if ok(robot, task):
                    result.append(Assignment(robot.robot_id, task.task_id,
                                             cost_fn(robot, task)))
                    selected.remove(task)
                    break
        return result

    selected = select_tasks(tasks, free_terminals, len(robots),
                            now, aging_rate)
    if not selected:
        return []

    matrix = [[cost_fn(r, t) if ok(r, t) else FORBIDDEN_COST
               for t in selected] for r in robots]
    if strategy == 'hungarian' and HAVE_SCIPY:
        pairs = solve_hungarian(matrix)
    else:
        pairs = solve_greedy(matrix)

    return [Assignment(robots[r].robot_id, selected[c].task_id, matrix[r][c])
            for r, c in pairs if matrix[r][c] < FORBIDDEN_COST]
