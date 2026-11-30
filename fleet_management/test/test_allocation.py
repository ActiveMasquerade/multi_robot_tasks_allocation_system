"""Unit tests for the pure allocation module (no ROS required)."""

import pytest

from fleet_management import allocation
from fleet_management.allocation import (
    RobotCandidate, TaskCandidate, allocate, euclidean_cost, select_tasks,
    solve_greedy)


TERMINALS = {
    't_a': (0.0, 0.0),
    't_b': (10.0, 0.0),
    't_c': (0.0, 10.0),
    't_d': (10.0, 10.0),
    't_e': (5.0, 5.0),
    't_f': (20.0, 0.0),
}
COST = euclidean_cost(TERMINALS)
ALL_FREE = set(TERMINALS)


def total(assignments):
    return sum(a.cost for a in assignments)


def as_map(assignments):
    return {a.robot_id: a.task_id for a in assignments}


@pytest.mark.skipif(not allocation.HAVE_SCIPY, reason='needs scipy')
def test_hungarian_beats_greedy_on_crafted_case():
    # Costs: r1->s1 = 0.9, r1->s2 = 1.1, r2->s1 = 6.0, r2->s2 = 8.0
    # Greedy takes the cheapest pair r1->s1 first: 0.9 + 8.0 = 8.9
    # Optimal: r1->s2 + r2->s1 = 1.1 + 6.0 = 7.1
    terms = {'s1': (1.0, 0.0), 's2': (3.0, 0.0), 'x': (50, 50), 'y': (60, 60)}
    cost = euclidean_cost(terms)
    robots = [RobotCandidate('r1', (1.9, 0.0)),
              RobotCandidate('r2', (-5.0, 0.0))]
    tasks = [TaskCandidate('T1', 's1', 'x'), TaskCandidate('T2', 's2', 'y')]
    free = set(terms)

    greedy = allocate(robots, tasks, free, cost, strategy='greedy')
    optimal = allocate(robots, tasks, free, cost, strategy='hungarian')

    assert total(greedy) == pytest.approx(8.9)
    assert total(optimal) == pytest.approx(7.1)
    assert as_map(optimal) == {'r1': 'T2', 'r2': 'T1'}


def test_nearest_robot_is_chosen_not_first():
    robots = [RobotCandidate('far', (100.0, 100.0)),
              RobotCandidate('near', (0.5, 0.0))]
    tasks = [TaskCandidate('T', 't_a', 't_b')]
    fifo = allocate(robots, tasks, ALL_FREE, COST, strategy='fifo')
    best = allocate(robots, tasks, ALL_FREE, COST, strategy='hungarian')
    assert as_map(fifo) == {'far': 'T'}
    assert as_map(best) == {'near': 'T'}


def test_terminal_conflicts_respected_within_batch():
    robots = [RobotCandidate(f'r{i}', (0.0, 0.0)) for i in range(4)]
    tasks = [
        TaskCandidate('T1', 't_a', 't_b', queued_at=0),
        TaskCandidate('T2', 't_b', 't_c', queued_at=1),   # shares t_b
        TaskCandidate('T3', 't_c', 't_d', queued_at=2),
        TaskCandidate('T4', 't_d', 't_a', queued_at=3),   # shares t_d, t_a
    ]
    result = allocate(robots, tasks, ALL_FREE, COST)
    assigned = {a.task_id for a in result}
    assert assigned == {'T1', 'T3'}
    used = []
    for t in tasks:
        if t.task_id in assigned:
            used += [t.start, t.end]
    assert len(used) == len(set(used))


def test_reserved_terminals_block_tasks():
    robots = [RobotCandidate('r1', (0.0, 0.0))]
    tasks = [TaskCandidate('T1', 't_a', 't_b'),
             TaskCandidate('T2', 't_c', 't_d')]
    result = allocate(robots, tasks, ALL_FREE - {'t_b'}, COST)
    assert as_map(result) == {'r1': 'T2'}


def test_more_robots_than_tasks():
    robots = [RobotCandidate(f'r{i}', (float(i), 0.0)) for i in range(5)]
    tasks = [TaskCandidate('T1', 't_b', 't_c')]
    result = allocate(robots, tasks, ALL_FREE, COST)
    assert as_map(result) == {'r4': 'T1'}  # r4 at (4,0) nearest to t_b


def test_more_tasks_than_robots_assigns_all_robots():
    robots = [RobotCandidate('r1', (0.0, 0.0)),
              RobotCandidate('r2', (10.0, 10.0))]
    tasks = [TaskCandidate('T1', 't_a', 't_e'),
             TaskCandidate('T2', 't_d', 't_f'),
             TaskCandidate('T3', 't_b', 't_c')]
    result = allocate(robots, tasks, ALL_FREE, COST)
    assert len(result) == 2
    assert as_map(result) == {'r1': 'T1', 'r2': 'T2'}


def test_empty_inputs():
    assert allocate([], [TaskCandidate('T', 't_a', 't_b')], ALL_FREE,
                    COST) == []
    assert allocate([RobotCandidate('r', (0, 0))], [], ALL_FREE, COST) == []


def test_priority_wins_over_fifo():
    robots = [RobotCandidate('r1', (0.0, 0.0))]
    tasks = [TaskCandidate('old', 't_a', 't_b', priority=0, queued_at=0),
             TaskCandidate('urgent', 't_c', 't_d', priority=5, queued_at=1)]
    result = allocate(robots, tasks, ALL_FREE, COST, now=2.0, aging_rate=0)
    assert as_map(result) == {'r1': 'urgent'}


def test_aging_prevents_starvation():
    robots = [RobotCandidate('r1', (0.0, 0.0))]
    tasks = [TaskCandidate('old', 't_a', 't_b', priority=0, queued_at=0),
             TaskCandidate('new', 't_c', 't_d', priority=5, queued_at=99)]
    # after 100 s at 0.1/s the old task has effective priority 10 > 5.1
    result = allocate(robots, tasks, ALL_FREE, COST, now=100.0,
                      aging_rate=0.1)
    assert as_map(result) == {'r1': 'old'}


def test_fifo_strategy_ignores_priority():
    selected = select_tasks(
        [TaskCandidate('b', 't_c', 't_d', priority=9, queued_at=1),
         TaskCandidate('a', 't_a', 't_b', priority=0, queued_at=0)],
        ALL_FREE, 1, use_priority=False)
    assert [t.task_id for t in selected] == ['a']


def test_unknown_robot_pose_still_assigned_but_last_resort():
    robots = [RobotCandidate('lost', None), RobotCandidate('known', (9, 0))]
    tasks = [TaskCandidate('T', 't_b', 't_c')]
    assert as_map(allocate(robots, tasks, ALL_FREE, COST)) == {'known': 'T'}
    only_lost = allocate([RobotCandidate('lost', None)], tasks, ALL_FREE,
                         COST)
    assert as_map(only_lost) == {'lost': 'T'}


def test_fallback_to_greedy_without_scipy(monkeypatch):
    monkeypatch.setattr(allocation, 'HAVE_SCIPY', False)
    robots = [RobotCandidate('r1', (0.0, 0.0))]
    tasks = [TaskCandidate('T', 't_a', 't_b')]
    assert as_map(allocate(robots, tasks, ALL_FREE, COST)) == {'r1': 'T'}


def test_solve_greedy_rectangular():
    assert sorted(solve_greedy([[5, 1, 9]])) == [(0, 1)]
    assert sorted(solve_greedy([[5], [1], [9]])) == [(1, 0)]


def test_unknown_strategy_raises():
    with pytest.raises(ValueError):
        allocate([RobotCandidate('r', (0, 0))],
                 [TaskCandidate('T', 't_a', 't_b')], ALL_FREE, COST,
                 strategy='magic')


@pytest.mark.parametrize('strategy', ['hungarian', 'greedy', 'fifo'])
def test_forbidden_pairs_never_assigned(strategy):
    robots = [RobotCandidate('r1', (0.0, 0.0)), RobotCandidate('r2', (9, 9))]
    tasks = [TaskCandidate('T1', 't_a', 't_b'),
             TaskCandidate('T2', 't_c', 't_d', queued_at=1)]

    def allowed(r, t):
        return not (r.robot_id == 'r1' and t.task_id == 'T1')

    result = allocate(robots, tasks, ALL_FREE, COST, strategy=strategy,
                      allowed=allowed)
    assert ('r1', 'T1') not in {(a.robot_id, a.task_id) for a in result}
    greedy = strategy == 'greedy' or not allocation.HAVE_SCIPY
    if strategy == 'fifo' or not greedy:
        # (greedy takes r2->T2 first, leaving r1 nothing it may take)
        assert len(result) == 2


def test_task_nobody_may_take_does_not_block_others():
    robots = [RobotCandidate('r1', (0.0, 0.0))]
    tasks = [TaskCandidate('blocked', 't_a', 't_b', priority=9),
             TaskCandidate('other', 't_c', 't_d')]
    result = allocate(robots, tasks, ALL_FREE, COST,
                      allowed=lambda r, t: t.task_id != 'blocked')
    assert as_map(result) == {'r1': 'other'}
