"""Unit tests for failure handling, retries, timeouts and metrics."""

import pytest

from fleet_management.allocation import euclidean_cost
from fleet_management.fleet_state import (
    BUSY, HB_BUSY, HB_IDLE, IDLE, OFFLINE, RECOVERING, UNAVAILABLE,
    FleetConfig, FleetState)


TERMINALS = {'t1': (0.0, 0.0), 't2': (5.0, 0.0), 't3': (0.0, 5.0),
             't4': (5.0, 5.0)}
COST = euclidean_cost(TERMINALS)


def make_fleet(**cfg):
    fleet = FleetState({'r1': 'idle_1', 'r2': 'idle_2'}, list(TERMINALS),
                       FleetConfig(**cfg))
    for rid in fleet.robots:
        fleet.on_heartbeat(rid, HB_IDLE, '', now=0.0)
    return fleet


def assign_one(fleet, now=1.0):
    fleet.add_task('T1', 't1', 't2', now=0.0)
    actions = fleet.allocate(COST, now)
    assert len(actions.assignments) == 1
    return actions.assignments[0][0].robot_id


def test_robots_offline_until_heartbeat():
    fleet = FleetState({'r1': 'idle_1'}, list(TERMINALS))
    assert fleet.robots['r1'].state == OFFLINE
    fleet.add_task('T1', 't1', 't2')
    assert fleet.allocate(COST, 0.0).assignments == []
    fleet.on_heartbeat('r1', HB_IDLE, '', 1.0)
    assert fleet.robots['r1'].state == IDLE
    assert len(fleet.allocate(COST, 1.0).assignments) == 1


def test_invalid_tasks_rejected():
    fleet = make_fleet()
    assert not fleet.add_task('a', 't1', 't1')[0]
    assert not fleet.add_task('b', 't1', 'nowhere')[0]
    assert fleet.add_task('c', 't1', 't2')[0]
    assert not fleet.add_task('c', 't3', 't4')[0]


def test_batch_assigns_all_idle_robots():
    fleet = make_fleet()
    fleet.add_task('T1', 't1', 't2')
    fleet.add_task('T2', 't3', 't4')
    actions = fleet.allocate(COST, 1.0)
    assert len(actions.assignments) == 2
    assert all(r.state == BUSY for r in fleet.robots.values())
    assert fleet.free_terminals() == set()


def test_happy_path_releases_terminals_in_order():
    fleet = make_fleet()
    rid = assign_one(fleet)
    fleet.on_feedback(rid, 'T1', 't1', 2.0)
    assert fleet.terminals['t1'] == 'T1'
    fleet.on_feedback(rid, 'T1', 't2', 3.0)
    assert fleet.terminals['t1'] is None      # left the start terminal
    assert fleet.terminals['t2'] == 'T1'
    fleet.on_feedback(rid, 'T1', 'IDLE', 4.0)
    assert fleet.free_terminals() == set(TERMINALS)
    assert fleet.robots[rid].state == IDLE
    assert [t.task_id for t in fleet.completed] == ['T1']


@pytest.mark.parametrize('status', ['FAILED', 'TIMEOUT'])
def test_failure_releases_and_requeues(status):
    fleet = make_fleet()
    rid = assign_one(fleet)
    fleet.on_feedback(rid, 'T1', status, 2.0)

    assert fleet.free_terminals() == set(TERMINALS)
    assert [t.task_id for t in fleet.queue] == ['T1']
    assert fleet.queue[0].retries == 1
    assert fleet.robots[rid].state == RECOVERING
    assert fleet.active == {}

    # recovering robot becomes available again when its heartbeat says IDLE
    fleet.on_heartbeat(rid, HB_IDLE, '', 3.0)
    assert fleet.robots[rid].state == IDLE


def test_rejected_task_requeued_and_robot_stays_idle():
    fleet = make_fleet()
    rid = assign_one(fleet)
    fleet.on_feedback(rid, 'T1', 'REJECTED', 2.0)
    assert fleet.robots[rid].state == IDLE
    assert fleet.robots[rid].consecutive_failures == 0
    assert len(fleet.queue) == 1


def test_failure_after_delivery_is_not_requeued():
    fleet = make_fleet()
    rid = assign_one(fleet)
    fleet.on_feedback(rid, 'T1', 't1', 2.0)
    fleet.on_feedback(rid, 'T1', 't2', 3.0)
    fleet.on_feedback(rid, 'T1', 'FAILED', 4.0)   # failed going home
    assert fleet.queue == []
    assert fleet.free_terminals() == set(TERMINALS)
    assert len(fleet.completed) == 1


def test_retry_limit_drops_task():
    fleet = make_fleet(max_retries=2, max_consecutive_failures=99,
                       retry_cooldown=0.0)
    fleet.add_task('T1', 't1', 't2')
    for i in range(3):
        a = fleet.allocate(COST, float(i))
        rid = a.assignments[0][0].robot_id
        fleet.on_feedback(rid, 'T1', 'FAILED', float(i))
        fleet.on_heartbeat(rid, HB_IDLE, '', float(i))
    assert fleet.queue == []
    assert [t.task_id for t in fleet.dropped] == ['T1']


def test_repeated_failures_make_robot_unavailable():
    fleet = FleetState({'r1': 'idle_1'}, list(TERMINALS),
                       FleetConfig(max_consecutive_failures=2,
                                   max_retries=10, retry_cooldown=0.0))
    fleet.on_heartbeat('r1', HB_IDLE, '', 0.0)
    fleet.add_task('T1', 't1', 't2')
    for i in range(2):
        fleet.allocate(COST, float(i))
        fleet.on_feedback('r1', 'T1', 'FAILED', float(i))
        fleet.on_heartbeat('r1', HB_IDLE, '', float(i))
    assert fleet.robots['r1'].state == UNAVAILABLE
    assert fleet.allocate(COST, 5.0).assignments == []


def test_task_timeout_cancels_and_requeues():
    fleet = make_fleet(task_timeout=10.0)
    rid = assign_one(fleet, now=0.0)
    for rid_ in fleet.robots:
        fleet.on_heartbeat(rid_, HB_BUSY if rid_ == rid else HB_IDLE,
                           'T1' if rid_ == rid else '', 9.0)
    assert fleet.check_timeouts(9.0).cancels == []
    actions = fleet.check_timeouts(11.0)
    assert actions.cancels == [(rid, 'T1')]
    assert fleet.robots[rid].state == RECOVERING
    assert fleet.queue[0].task_id == 'T1'
    assert fleet.free_terminals() == set(TERMINALS)


def test_heartbeat_loss_marks_offline_and_requeues():
    fleet = make_fleet(heartbeat_timeout=5.0)
    rid = assign_one(fleet, now=0.0)
    other = next(r for r in fleet.robots if r != rid)
    fleet.on_heartbeat(other, HB_IDLE, '', 6.0)
    fleet.check_timeouts(6.0)
    assert fleet.robots[rid].state == OFFLINE
    assert fleet.robots[other].state == IDLE
    assert [t.task_id for t in fleet.queue] == ['T1']

    # executor comes back still driving the old task -> told to cancel
    actions = fleet.on_heartbeat(rid, HB_BUSY, 'T1', 7.0)
    assert actions.cancels == [(rid, 'T1')]
    assert fleet.robots[rid].state == RECOVERING


def test_stale_feedback_ignored():
    fleet = make_fleet()
    rid = assign_one(fleet)
    fleet.on_feedback(rid, 'T1', 'FAILED', 2.0)
    fleet.on_feedback(rid, 'T1', 'CANCELLED', 2.5)   # late, ignored
    assert len(fleet.queue) == 1


def test_metrics():
    fleet = make_fleet()
    rid = assign_one(fleet, now=2.0)     # waited 2 s
    fleet.on_feedback(rid, 'T1', 't1', 4.0)
    fleet.on_feedback(rid, 'T1', 't2', 6.0)
    fleet.on_feedback(rid, 'T1', 'IDLE', 8.0)
    m = fleet.metrics(10.0)
    assert m['completed'] == 1
    assert m['avg_wait_s'] == pytest.approx(2.0)
    assert m['avg_exec_s'] == pytest.approx(4.0)
    assert m['throughput_per_min'] == pytest.approx(6.0)
    # busy 2..8 s out of 10 s online -> 40 % idle
    assert m['robot_idle_pct'][rid] == pytest.approx(40.0)
    other = next(r for r in fleet.robots if r != rid)
    assert m['robot_idle_pct'][other] == pytest.approx(100.0)


def test_failed_task_prefers_another_robot():
    fleet = make_fleet()
    fleet.update_position('r1', (0.0, 0.0))     # r1 is nearest to t1
    fleet.update_position('r2', (5.0, 5.0))
    fleet.add_task('T1', 't1', 't2')
    first = fleet.allocate(COST, 1.0).assignments[0][0]
    assert first.robot_id == 'r1'
    fleet.on_feedback('r1', 'T1', 'FAILED', 2.0)
    fleet.on_heartbeat('r1', HB_IDLE, '', 3.0)   # r1 idle again
    second = fleet.allocate(COST, 3.0).assignments[0][0]
    assert second.robot_id == 'r2'


def test_robot_waits_cooldown_before_retrying_failed_task():
    fleet = FleetState({'r1': 'idle_1'}, list(TERMINALS),
                       FleetConfig(retry_cooldown=30.0))
    fleet.on_heartbeat('r1', HB_IDLE, '', 0.0)
    fleet.add_task('T1', 't1', 't2')
    fleet.add_task('T2', 't3', 't4')
    assert fleet.allocate(COST, 1.0).assignments[0][1].task_id == 'T1'
    fleet.on_feedback('r1', 'T1', 'FAILED', 2.0)
    fleet.on_heartbeat('r1', HB_IDLE, '', 3.0)
    # the only idle robot just failed T1: it gets T2 instead
    assert fleet.allocate(COST, 3.0).assignments[0][1].task_id == 'T2'
    fleet.on_feedback('r1', 'T2', 't3', 10.0)
    fleet.on_feedback('r1', 'T2', 't4', 11.0)
    fleet.on_feedback('r1', 'T2', 'IDLE', 12.0)
    assert fleet.allocate(COST, 20.0).assignments == []      # cooling down
    assert fleet.allocate(COST, 33.0).assignments[0][1].task_id == 'T1'


def test_restarted_executor_task_is_requeued():
    fleet = make_fleet(heartbeat_timeout=5.0)
    rid = assign_one(fleet, now=0.0)
    fleet.on_heartbeat(rid, HB_IDLE, '', 2.0)        # within grace: ignored
    assert fleet.robots[rid].state == BUSY
    fleet.on_heartbeat(rid, HB_IDLE, '', 6.0)        # executor restarted
    assert [t.task_id for t in fleet.queue] == ['T1']
    assert fleet.free_terminals() == set(TERMINALS)
    fleet.on_heartbeat(rid, HB_IDLE, '', 7.0)
    assert fleet.robots[rid].state == IDLE


def test_idle_heartbeat_after_delivery_finishes_task():
    fleet = make_fleet(heartbeat_timeout=5.0)
    rid = assign_one(fleet, now=0.0)
    fleet.on_feedback(rid, 'T1', 't1', 2.0)
    fleet.on_feedback(rid, 'T1', 't2', 4.0)
    fleet.on_heartbeat(rid, HB_IDLE, '', 9.0)    # final IDLE feedback lost
    assert fleet.robots[rid].state == IDLE
    assert fleet.robots[rid].consecutive_failures == 0
    assert fleet.queue == [] and fleet.free_terminals() == set(TERMINALS)
