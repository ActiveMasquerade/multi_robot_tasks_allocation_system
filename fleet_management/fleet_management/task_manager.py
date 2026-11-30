#!/usr/bin/env python3

import csv
import json
import os

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String
from fleet_interfaces.msg import (
    Task, PrioritizedTask, TaskCommand, TaskFeedback, LocationArray,
    Location, RobotState
)
from ament_index_python.packages import get_package_share_directory
import yaml

from fleet_management.allocation import STRATEGIES, euclidean_cost
from fleet_management.fleet_state import Actions, FleetConfig, FleetState


class RosLoggerAdapter:
    """Expose an rclpy logger through the stdlib logging method names."""

    def __init__(self, logger):
        self._logger = logger
        self.debug = logger.debug
        self.info = logger.info
        self.warning = logger.warning
        self.error = logger.error


class TaskManager(Node):
    """
    Central allocator.

    Queues terminal-to-terminal tasks, reserves terminals, and assigns tasks
    to idle robots in batches (Hungarian by default).  Handles executor
    failures, task timeouts and lost heartbeats, and reports metrics.
    """

    def __init__(self):
        super().__init__("task_manager")

        pkg_share = get_package_share_directory("fleet_common")
        self.declare_parameter(
            "robots_file", os.path.join(pkg_share, "resource", "robots.yaml"))
        self.declare_parameter("allocation_strategy", "hungarian")
        self.declare_parameter("allocation_period", 1.0)
        self.declare_parameter("batch_window", 0.3)
        self.declare_parameter("aging_rate", 0.1)
        self.declare_parameter("task_timeout", 300.0)
        self.declare_parameter("heartbeat_timeout", 5.0)
        self.declare_parameter("max_retries", 3)
        self.declare_parameter("max_consecutive_failures", 3)
        self.declare_parameter("require_heartbeat", True)
        self.declare_parameter("metrics_period", 30.0)
        self.declare_parameter("metrics_csv", "")

        strategy = self.param("allocation_strategy")
        if strategy not in STRATEGIES:
            raise ValueError(
                f"allocation_strategy must be one of {STRATEGIES}")
        self.config = FleetConfig(
            strategy=strategy,
            aging_rate=float(self.param("aging_rate")),
            task_timeout=float(self.param("task_timeout")),
            heartbeat_timeout=float(self.param("heartbeat_timeout")),
            max_retries=int(self.param("max_retries")),
            max_consecutive_failures=int(
                self.param("max_consecutive_failures")),
            require_heartbeat=bool(self.param("require_heartbeat")),
        )

        self.robot_idle_locations = self.load_robots_from_yaml()
        self.fleet = None            # created once locations are known
        self.locations_msg = None    # held until the clock is valid
        self.batch_timer = None
        self.pending_tasks = []      # tasks received before locations
        self.cost_fn = None
        self.idle_positions = {}

        self.task_pubs = {}
        self.cancel_pubs = {}
        self.subs = []
        self.setup_robot_interfaces()

        self.input_sub = self.create_subscription(
            Task, "/input_tasks", self.input_callback, 10)
        self.prio_input_sub = self.create_subscription(
            PrioritizedTask, "/input_tasks_prioritized",
            self.input_callback, 10)

        qos = rclpy.qos.QoSProfile(
            depth=1,
            durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.locations_sub = self.create_subscription(
            LocationArray, "/locations", self.locations_callback, qos)

        self.metrics_pub = self.create_publisher(String, "/fleet_metrics", 10)
        self.csv_path = self.param("metrics_csv")

        self.create_timer(float(self.param("allocation_period")), self.tick)
        self.create_timer(float(self.param("metrics_period")),
                          self.report_metrics)

        self.get_logger().info(
            f"TaskManager ready with {len(self.robot_idle_locations)} robots "
            f"(strategy={strategy})"
        )

    def param(self, name):
        """Return a parameter value."""
        return self.get_parameter(name).value

    def now(self) -> float:
        """Return the current ROS time in seconds (sim time if enabled)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def clock_ready(self) -> bool:
        """With use_sim_time the clock reads 0 until /clock is received."""
        return self.get_clock().now().nanoseconds > 0

    # -----------------------------
    # YAML LOADING
    # -----------------------------
    def load_robots_from_yaml(self):
        with open(self.param("robots_file"), "r") as f:
            data = yaml.safe_load(f)
        return {entry["id"]: entry["idle_location"]
                for entry in data["robots"]}

    # -----------------------------
    # ROS INTERFACES
    # -----------------------------
    def setup_robot_interfaces(self):
        amcl_qos = rclpy.qos.QoSProfile(
            depth=1,
            durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
        )
        for robot_id in self.robot_idle_locations:
            self.task_pubs[robot_id] = self.create_publisher(
                TaskCommand, f"/{robot_id}/task", 10)
            self.cancel_pubs[robot_id] = self.create_publisher(
                String, f"/{robot_id}/cancel", 10)
            self.subs += [
                self.create_subscription(
                    TaskFeedback, f"/{robot_id}/feedback",
                    lambda msg, rid=robot_id: self.feedback_callback(
                        msg, rid),
                    10),
                self.create_subscription(
                    RobotState, f"/{robot_id}/state",
                    lambda msg, rid=robot_id: self.state_callback(msg, rid),
                    10),
                self.create_subscription(
                    PoseWithCovarianceStamped, f"/{robot_id}/amcl_pose",
                    lambda msg, rid=robot_id: self.pose_callback(msg, rid),
                    amcl_qos),
            ]

    # -----------------------------
    # CALLBACKS
    # -----------------------------
    def input_callback(self, msg):
        priority = int(getattr(msg, "priority", 0))
        if self.fleet is None:
            self.get_logger().info(
                f"Locations not received yet, holding task {msg.task_id}")
            self.pending_tasks.append((msg, priority, self.now()))
            return
        self.queue_task(msg, priority, self.now())
        # wait briefly so tasks arriving together are solved as one batch
        if self.batch_timer is None:
            self.batch_timer = self.create_timer(
                float(self.param("batch_window")), self.batch_window_done)

    def batch_window_done(self):
        self.batch_timer.cancel()
        self.destroy_timer(self.batch_timer)
        self.batch_timer = None
        self.run_allocation("new task(s)")

    def queue_task(self, msg, priority, stamp):
        ok, reason = self.fleet.add_task(
            msg.task_id, msg.start_location, msg.end_location,
            priority, stamp)
        if not ok:
            self.get_logger().warn(f"Rejected task {msg.task_id}: {reason}")

    def locations_callback(self, msg: LocationArray):
        if self.fleet is not None:
            return
        if not self.clock_ready():
            self.locations_msg = msg   # retried from tick()
            return

        terminals = {}
        for loc in msg.locations:
            point = (loc.pose.pose.position.x, loc.pose.pose.position.y)
            if loc.type == Location.TERMINAL:
                terminals[loc.id] = point
            elif loc.type == Location.IDLE:
                self.idle_positions[loc.id] = point

        self.fleet = FleetState(
            self.robot_idle_locations, list(terminals), self.config,
            RosLoggerAdapter(self.get_logger()), self.now())
        self.fleet.on_completed = self.record_completed
        self.cost_fn = euclidean_cost(terminals)

        # until AMCL reports a pose, assume each robot is at its idle spot
        for rid, idle in self.robot_idle_locations.items():
            if idle in self.idle_positions:
                self.fleet.update_position(rid, self.idle_positions[idle])

        self.get_logger().info(
            f"Registered terminals: {list(terminals.keys())}")

        for task_msg, priority, stamp in self.pending_tasks:
            self.queue_task(task_msg, priority, stamp or self.now())
        self.pending_tasks.clear()
        self.run_allocation("locations received")

    def feedback_callback(self, msg: TaskFeedback, robot_id: str):
        if self.fleet is None:
            return
        terminals_before = self.fleet.free_terminals()
        self.apply(self.fleet.on_feedback(
            robot_id, msg.task_id, msg.status, self.now()))
        if self.fleet.free_terminals() != terminals_before or \
                self.fleet.robots[robot_id].state == "IDLE":
            self.run_allocation(f"{robot_id} reported {msg.status}")

    def state_callback(self, msg: RobotState, robot_id: str):
        if self.fleet is None or not self.clock_ready():
            return
        was = self.fleet.robots[robot_id].state
        self.apply(self.fleet.on_heartbeat(
            robot_id, msg.state, msg.task_id, self.now()))
        if was != "IDLE" and self.fleet.robots[robot_id].state == "IDLE":
            self.run_allocation(f"{robot_id} became idle")

    def pose_callback(self, msg: PoseWithCovarianceStamped, robot_id: str):
        if self.fleet is not None:
            p = msg.pose.pose.position
            self.fleet.update_position(robot_id, (p.x, p.y))

    # -----------------------------
    # PERIODIC
    # -----------------------------
    def tick(self):
        if self.fleet is None:
            if self.locations_msg is not None and self.clock_ready():
                self.locations_callback(self.locations_msg)
            return
        self.apply(self.fleet.check_timeouts(self.now()))
        self.run_allocation()

    def report_metrics(self):
        if self.fleet is None:
            return
        metrics = self.fleet.metrics(self.now())
        self.get_logger().info(f"Metrics: {json.dumps(metrics)}")
        self.metrics_pub.publish(String(data=json.dumps(metrics)))

    def record_completed(self, task):
        if not self.csv_path:
            return
        new_file = not os.path.exists(self.csv_path)
        with open(self.csv_path, "a", newline="") as f:
            writer = csv.writer(f)
            if new_file:
                writer.writerow([
                    "task_id", "robot_id", "strategy", "priority", "retries",
                    "queued_at", "assigned_at", "picked_at", "completed_at"])
            writer.writerow([
                task.task_id, task.robot_id, self.config.strategy,
                task.priority, task.retries, task.queued_at,
                task.assigned_at, task.picked_at, task.completed_at])

    # -----------------------------
    # TASK ASSIGNMENT
    # -----------------------------
    def run_allocation(self, trigger: str = ""):
        if self.fleet is None:
            return
        actions = self.fleet.allocate(self.cost_fn, self.now())
        if actions.assignments and trigger:
            self.get_logger().info(f"Allocation triggered by: {trigger}")
        self.apply(actions)

    def apply(self, actions: Actions):
        """Publish the commands produced by the fleet state."""
        for assignment, task in actions.assignments:
            cmd = TaskCommand()
            cmd.task_id = task.task_id
            cmd.start_location = task.start
            cmd.end_location = task.end
            self.task_pubs[assignment.robot_id].publish(cmd)
            self.get_logger().info(
                f"Assigned task {task.task_id} ({task.start} -> {task.end}, "
                f"priority {task.priority}) to {assignment.robot_id} "
                f"[cost {assignment.cost:.2f}]"
            )
        for robot_id, task_id in actions.cancels:
            self.get_logger().warn(f"Cancelling task {task_id} on {robot_id}")
            self.cancel_pubs[robot_id].publish(String(data=task_id))


def main(args=None):
    rclpy.init(args=args)
    node = TaskManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.fleet is not None:
            node.get_logger().info(
                f"Final metrics: {json.dumps(node.fleet.metrics(node.now()))}")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
