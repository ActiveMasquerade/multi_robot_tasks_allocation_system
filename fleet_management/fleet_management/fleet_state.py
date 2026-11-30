"""
Pure fleet bookkeeping for the Task Manager (no ROS dependency).

Tracks robots, the task queue, terminal reservations, failures/retries,
timeouts, heartbeats and metrics.  The ROS node feeds it events and
timestamps and performs the side effects returned by its methods
(publishing task commands and cancel requests).
"""

from dataclasses import dataclass, field
import logging
from typing import Callable, Dict, List, Optional, Tuple

from fleet_management.allocation import (
    Assignment, CostFunction, Point, RobotCandidate, TaskCandidate, allocate)


# Robot states (manager view)
IDLE = 'IDLE'
BUSY = 'BUSY'
RECOVERING = 'RECOVERING'      # failed/cancelled, executor returning home
OFFLINE = 'OFFLINE'            # no heartbeat
UNAVAILABLE = 'UNAVAILABLE'    # too many consecutive failures

# Executor feedback statuses (besides terminal names)
STATUS_IDLE = 'IDLE'
STATUS_FAILED = 'FAILED'
STATUS_TIMEOUT = 'TIMEOUT'
STATUS_REJECTED = 'REJECTED'
STATUS_CANCELLED = 'CANCELLED'
FAILURE_STATUSES = (STATUS_FAILED, STATUS_TIMEOUT, STATUS_REJECTED)

# Heartbeat states (mirror RobotState.msg constants)
HB_IDLE = 0
HB_BUSY = 1
HB_PARKED = 2
HB_ERROR = 3


@dataclass
class TaskRecord:
    """A task and its lifecycle timestamps."""

    task_id: str
    start: str
    end: str
    priority: int = 0
    queued_at: float = 0.0
    assigned_at: Optional[float] = None
    picked_at: Optional[float] = None
    completed_at: Optional[float] = None
    robot_id: Optional[str] = None
    retries: int = 0
    #: robot_id -> time it last failed this task
    failed_robots: Dict[str, float] = field(default_factory=dict)

    def candidate(self) -> TaskCandidate:
        """Return the allocation view of this task."""
        return TaskCandidate(self.task_id, self.start, self.end,
                             self.priority, self.queued_at)


@dataclass
class RobotRecord:
    """Manager-side view of one robot."""

    robot_id: str
    idle_location: str
    state: str = OFFLINE
    task_id: Optional[str] = None
    position: Optional[Point] = None
    last_heartbeat: Optional[float] = None
    consecutive_failures: int = 0
    state_since: float = 0.0
    idle_time: float = 0.0
    online_time: float = 0.0


@dataclass
class FleetConfig:
    """Tunable behaviour of :class:`FleetState`."""

    strategy: str = 'hungarian'
    aging_rate: float = 0.1
    task_timeout: float = 300.0
    heartbeat_timeout: float = 5.0
    max_retries: int = 3
    max_consecutive_failures: int = 3
    require_heartbeat: bool = True
    #: a robot that failed a task may not retry it for this long (s) ...
    retry_cooldown: float = 30.0
    #: ... and afterwards it is penalised by this extra cost (metres)
    failed_robot_penalty: float = 1000.0


@dataclass
class Actions:
    """Side effects the ROS layer must perform after an update."""

    assignments: List[Tuple[Assignment, TaskRecord]] = field(
        default_factory=list)
    cancels: List[Tuple[str, str]] = field(default_factory=list)


class FleetState:
    """Robots, tasks and terminal reservations, plus allocation."""

    def __init__(self, robots: Dict[str, str], terminals: List[str],
                 config: Optional[FleetConfig] = None,
                 logger: Optional[logging.Logger] = None,
                 now: float = 0.0) -> None:
        """
        Create the fleet state.

        :param robots: robot_id -> idle location id, in config order.
        :param terminals: known terminal ids (all free initially).
        """
        self.config = config or FleetConfig()
        self.log = logger or logging.getLogger('fleet_state')
        initial = OFFLINE if self.config.require_heartbeat else IDLE
        self.robots: Dict[str, RobotRecord] = {
            rid: RobotRecord(rid, idle, state=initial, state_since=now)
            for rid, idle in robots.items()}
        self.terminals: Dict[str, Optional[str]] = {t: None for t in terminals}
        self.queue: List[TaskRecord] = []
        self.active: Dict[str, TaskRecord] = {}
        self.completed: List[TaskRecord] = []
        self.dropped: List[TaskRecord] = []
        self.started_at = now
        self.on_completed: Optional[Callable[[TaskRecord], None]] = None

    # ------------------------------------------------------------------
    # helpers
    # ------------------------------------------------------------------
    def _set_robot_state(self, robot: RobotRecord, state: str,
                         now: float, reason: str = '') -> None:
        if robot.state == state:
            return
        self._accumulate(robot, now)
        self.log.info(f'[{robot.robot_id}] {robot.state} -> {state}'
                      + (f' ({reason})' if reason else ''))
        robot.state = state

    def _accumulate(self, robot: RobotRecord, now: float) -> None:
        dt = max(0.0, now - robot.state_since)
        if robot.state != OFFLINE:
            robot.online_time += dt
            if robot.state == IDLE:
                robot.idle_time += dt
        robot.state_since = now

    def _reserve(self, terminal: str, task_id: str) -> None:
        self.terminals[terminal] = task_id

    def _release(self, terminal: str, task_id: str) -> None:
        if self.terminals.get(terminal) == task_id:
            self.terminals[terminal] = None
            self.log.info(f'Released terminal {terminal} (task {task_id})')

    def free_terminals(self) -> set:
        """Return terminal ids that are not reserved."""
        return {t for t, owner in self.terminals.items() if owner is None}

    # ------------------------------------------------------------------
    # inputs
    # ------------------------------------------------------------------
    def add_task(self, task_id: str, start: str, end: str,
                 priority: int = 0, now: float = 0.0) -> Tuple[bool, str]:
        """Validate and queue a task.  Returns (accepted, reason)."""
        if start == end:
            return False, 'identical start and end'
        unknown = [t for t in (start, end) if t not in self.terminals]
        if unknown:
            return False, f'unknown terminal(s) {unknown}'
        known = {t.task_id for t in self.queue} | set(self.active)
        if task_id in known:
            return False, 'duplicate task id'
        self.queue.append(TaskRecord(task_id, start, end, priority, now))
        self.log.info(f'Queued task {task_id}: {start} -> {end} '
                      f'(priority {priority}, queue size {len(self.queue)})')
        return True, ''

    def update_position(self, robot_id: str, position: Point) -> None:
        """Store the latest known robot position (map frame)."""
        if robot_id in self.robots:
            self.robots[robot_id].position = position

    def on_heartbeat(self, robot_id: str, hb_state: int, task_id: str,
                     now: float) -> Actions:
        """Handle an executor heartbeat (RobotState message)."""
        actions = Actions()
        robot = self.robots.get(robot_id)
        if robot is None:
            return actions
        robot.last_heartbeat = now

        # Executor works on a task the manager no longer associates with it
        # (e.g. re-queued after timeout or offline): ask it to stop.
        if task_id and task_id != robot.task_id:
            actions.cancels.append((robot_id, task_id))

        if robot.state == OFFLINE:
            self.log.info(f'[{robot_id}] heartbeat received')
            if hb_state == HB_IDLE and not task_id:
                self._set_robot_state(robot, IDLE, now, 'online')
            else:
                self._set_robot_state(robot, RECOVERING, now, 'online, busy')
        elif robot.state == RECOVERING and hb_state == HB_IDLE \
                and not task_id:
            self._set_robot_state(robot, IDLE, now, 'recovered')
        elif robot.state == BUSY and hb_state == HB_IDLE and not task_id:
            # Executor is idle but we think it is busy: it was restarted (or
            # its final feedback is still in flight).  Allow a grace period.
            task = self.active.get(robot.task_id or '')
            if task is None:
                self._set_robot_state(robot, IDLE, now, 'no active task')
            elif task.assigned_at is not None and \
                    now - task.assigned_at > self.config.heartbeat_timeout:
                if task.completed_at is not None:
                    self._finish(task, robot, now)
                    self._set_robot_state(robot, IDLE, now,
                                          f'task {task.task_id} done')
                else:
                    self._fail(task, robot, 'EXECUTOR_RESTARTED', now)
        return actions

    def on_feedback(self, robot_id: str, task_id: str, status: str,
                    now: float) -> Actions:
        """Handle a TaskFeedback message from an executor."""
        actions = Actions()
        task = self.active.get(task_id)
        robot = self.robots.get(robot_id)
        if robot is None or task is None or task.robot_id != robot_id:
            self.log.debug(f'Ignoring feedback {status} for task {task_id} '
                           f'from {robot_id}')
            return actions

        if status == task.start and task.picked_at is None:
            task.picked_at = now
            self.log.info(f'[{robot_id}] reached start {task.start} '
                          f'(task {task_id})')
        elif status == task.end and task.completed_at is None:
            task.completed_at = now
            self._release(task.start, task_id)
            robot.consecutive_failures = 0
            self.completed.append(task)
            self.log.info(f'[{robot_id}] delivered task {task_id} at '
                          f'{task.end}')
            if self.on_completed:
                self.on_completed(task)
        elif status == STATUS_IDLE:
            self._finish(task, robot, now)
            self._set_robot_state(robot, IDLE, now, f'task {task_id} done')
        elif status in FAILURE_STATUSES or status == STATUS_CANCELLED:
            self._fail(task, robot, status, now)
        else:
            self.log.warning(f'Unknown status {status!r} from {robot_id} '
                             f'for task {task_id}')
        return actions

    def _finish(self, task: TaskRecord, robot: RobotRecord,
                now: float) -> None:
        self._release(task.start, task.task_id)
        self._release(task.end, task.task_id)
        self.active.pop(task.task_id, None)
        robot.task_id = None

    def _fail(self, task: TaskRecord, robot: RobotRecord, reason: str,
              now: float) -> None:
        """Release reservations, re-queue (if not delivered), park robot."""
        self.log.warning(f'[{robot.robot_id}] task {task.task_id} {reason}')
        self._finish(task, robot, now)

        if task.completed_at is None:
            if reason != STATUS_REJECTED:
                robot.consecutive_failures += 1
            task.failed_robots[robot.robot_id] = now
            self._requeue(task, reason)
        else:
            # failed on the way home after delivering: task is done
            robot.consecutive_failures += 1

        if robot.consecutive_failures >= self.config.max_consecutive_failures:
            self._set_robot_state(
                robot, UNAVAILABLE, now,
                f'{robot.consecutive_failures} consecutive failures')
        elif reason == STATUS_REJECTED:
            # executor never started the task; it is still idle
            self._set_robot_state(robot, IDLE, now, 'task rejected')
        else:
            self._set_robot_state(robot, RECOVERING, now, reason)

    def _requeue(self, task: TaskRecord, reason: str) -> None:
        task.retries += 1
        task.robot_id = None
        task.assigned_at = None
        task.picked_at = None
        if task.retries > self.config.max_retries:
            self.dropped.append(task)
            self.log.error(f'Task {task.task_id} dropped after '
                           f'{task.retries - 1} retries ({reason})')
            return
        self.queue.append(task)
        self.log.info(f'Re-queued task {task.task_id} '
                      f'(retry {task.retries}/{self.config.max_retries})')

    # ------------------------------------------------------------------
    # periodic checks
    # ------------------------------------------------------------------
    def check_timeouts(self, now: float) -> Actions:
        """Detect dead executors and over-running tasks."""
        actions = Actions()
        for robot in self.robots.values():
            if robot.state == OFFLINE or not self.config.require_heartbeat:
                continue
            last = robot.last_heartbeat
            if last is not None and \
                    now - last > self.config.heartbeat_timeout:
                task = self.active.get(robot.task_id or '')
                if task is not None:
                    self._fail(task, robot, 'EXECUTOR_LOST', now)
                self._set_robot_state(robot, OFFLINE, now,
                                      'heartbeat timeout')

        for task in list(self.active.values()):
            if task.completed_at is not None or task.assigned_at is None:
                continue
            if now - task.assigned_at > self.config.task_timeout:
                robot = self.robots[task.robot_id]
                actions.cancels.append((robot.robot_id, task.task_id))
                self._fail(task, robot, STATUS_TIMEOUT, now)
        return actions

    # ------------------------------------------------------------------
    # allocation
    # ------------------------------------------------------------------
    def allocate(self, cost_fn: CostFunction, now: float) -> Actions:
        """Assign queued tasks to idle robots; reserve their terminals."""
        actions = Actions()
        idle = [RobotCandidate(r.robot_id, r.position)
                for r in self.robots.values() if r.state == IDLE]
        if not idle or not self.queue:
            return actions

        by_id = {t.task_id: t for t in self.queue}
        penalty = self.config.failed_robot_penalty
        cooldown = self.config.retry_cooldown

        def cost(robot: RobotCandidate, task: TaskCandidate) -> float:
            extra = penalty if robot.robot_id in \
                by_id[task.task_id].failed_robots else 0.0
            return cost_fn(robot, task) + extra

        def allowed(robot: RobotCandidate, task: TaskCandidate) -> bool:
            failed_at = by_id[task.task_id].failed_robots.get(robot.robot_id)
            return failed_at is None or now - failed_at >= cooldown

        result = allocate(idle, [t.candidate() for t in self.queue],
                          self.free_terminals(), cost, now,
                          self.config.aging_rate, self.config.strategy,
                          allowed)
        for a in result:
            task = by_id[a.task_id]
            robot = self.robots[a.robot_id]
            self.queue.remove(task)
            task.robot_id = a.robot_id
            task.assigned_at = now
            self.active[task.task_id] = task
            robot.task_id = task.task_id
            self._reserve(task.start, task.task_id)
            self._reserve(task.end, task.task_id)
            self._set_robot_state(robot, BUSY, now,
                                  f'task {task.task_id}, cost {a.cost:.2f}')
            actions.assignments.append((a, task))
        return actions

    # ------------------------------------------------------------------
    # metrics
    # ------------------------------------------------------------------
    def metrics(self, now: float) -> dict:
        """Throughput, wait times and robot utilisation so far."""
        for robot in self.robots.values():
            self._accumulate(robot, now)
        elapsed = max(1e-9, now - self.started_at)
        waits = [t.assigned_at - t.queued_at for t in self.completed
                 if t.assigned_at is not None]
        durations = [t.completed_at - t.assigned_at for t in self.completed
                     if t.assigned_at is not None]
        idle_pct = {
            r.robot_id: round(100.0 * r.idle_time / r.online_time, 1)
            if r.online_time > 0 else None
            for r in self.robots.values()}
        return {
            'elapsed_s': round(elapsed, 1),
            'completed': len(self.completed),
            'dropped': len(self.dropped),
            'queued': len(self.queue),
            'active': len(self.active),
            'throughput_per_min': round(60.0 * len(self.completed) / elapsed,
                                        3),
            'avg_wait_s': round(sum(waits) / len(waits), 2) if waits else None,
            'avg_exec_s': (round(sum(durations) / len(durations), 2)
                           if durations else None),
            'robot_idle_pct': idle_pct,
            'robot_state': {r.robot_id: r.state
                            for r in self.robots.values()},
            'strategy': self.config.strategy,
        }
