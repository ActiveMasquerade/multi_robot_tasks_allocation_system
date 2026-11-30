#!/usr/bin/env python3
r"""
Publish one or more tasks to the Task Manager.

Usage (one or more tasks):
  ros2 run fleet_management send_tasks T1:terminal_1:terminal_5 \
      URGENT:terminal_3:terminal_4:10

Each argument is ``task_id:start:end[:priority]``.  Tasks with a priority go
to /input_tasks_prioritized, the others to /input_tasks.  The script waits
for the Task Manager to subscribe before publishing, so no task is lost.
"""

import sys
import time

import rclpy
from fleet_interfaces.msg import PrioritizedTask, Task


def parse(arg: str):
    """Return (task_id, start, end, priority or None)."""
    parts = arg.split(':')
    if len(parts) not in (3, 4):
        raise ValueError(f'Expected task_id:start:end[:priority], got {arg}')
    priority = int(parts[3]) if len(parts) == 4 else None
    return parts[0], parts[1], parts[2], priority


def main(args=None):
    rclpy.init(args=args)
    argv = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if not argv:
        print(__doc__)
        return
    tasks = [parse(a) for a in argv]

    node = rclpy.create_node('send_tasks')
    plain = node.create_publisher(Task, '/input_tasks', 10)
    prio = node.create_publisher(PrioritizedTask, '/input_tasks_prioritized',
                                 10)

    deadline = time.time() + 10.0
    needed = [p for p, used in ((plain, any(t[3] is None for t in tasks)),
                                (prio, any(t[3] is not None for t in tasks)))
              if used]
    while any(p.get_subscription_count() == 0 for p in needed):
        if time.time() > deadline:
            node.get_logger().error('Task Manager is not subscribed')
            return
        rclpy.spin_once(node, timeout_sec=0.1)

    for task_id, start, end, priority in tasks:
        if priority is None:
            msg = Task()
        else:
            msg = PrioritizedTask()
            msg.priority = priority
        msg.task_id, msg.start_location, msg.end_location = \
            task_id, start, end
        (plain if priority is None else prio).publish(msg)
        node.get_logger().info(
            f'Sent {task_id}: {start} -> {end}'
            + ('' if priority is None else f' (priority {priority})'))

    # give the middleware time to deliver before shutting down
    end_time = time.time() + 1.0
    while time.time() < end_time:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
