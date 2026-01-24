#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus

from fleet_interfaces.msg import (
    TaskCommand,
    TaskFeedback,
    LocationArray,
    Location
)


class TaskExecutor(Node):
    def __init__(self):
        super().__init__("task_executor")

        self.my_robot_id = self.get_namespace().strip('/')
        self.my_idle_id = self.my_robot_id.replace("robot", "idle_")

        self.get_logger().info(f"Starting TaskExecutor for [{self.my_robot_id}]")

        # -----------------------------
        # NAV2 ACTION CLIENT
        # -----------------------------
        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            "navigate_to_pose"
        )

        # -----------------------------
        # INTERNAL STATE
        # -----------------------------
        self.state = "IDLE"
        self.current_task = None

        self.start_pose = None
        self.end_pose = None
        self.idle_pose = None

        self.terminals = {}
        self.idle_locations = {}
        self.locations_initialized = False

        # -----------------------------
        # ROS INTERFACES
        # -----------------------------
        self.task_sub = self.create_subscription(
            TaskCommand,
            "task",
            self.task_callback,
            10
        )

        self.feedback_pub = self.create_publisher(
            TaskFeedback,
            "feedback",
            10
        )

        qos = rclpy.qos.QoSProfile(
            depth=1,
            durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.locations_sub = self.create_subscription(
            LocationArray,
            "/locations",
            self.locations_callback,
            qos
        )

        self.get_logger().info("TaskExecutor ready and waiting")

    # ------------------------------------------------
    # UTILITIES
    # ------------------------------------------------
    def set_state(self, new_state):
        self.get_logger().info(
            f"State transition: {self.state} → {new_state}"
        )
        self.state = new_state

    # ------------------------------------------------
    # LOCATION REGISTRY CALLBACK
    # ------------------------------------------------
    def locations_callback(self, msg: LocationArray):
        if self.locations_initialized:
            return

        self.get_logger().info("Received locations registry")

        for loc in msg.locations:
            if loc.type == Location.TERMINAL:
                self.terminals[loc.id] = loc.pose
            elif loc.type == Location.IDLE:
                self.idle_locations[loc.id] = loc.pose

        if self.my_idle_id not in self.idle_locations:
            self.get_logger().error(
                f"My idle location [{self.my_idle_id}] not found"
            )
            return

        self.idle_pose = self.idle_locations[self.my_idle_id]
        self.locations_initialized = True

        self.get_logger().info(
            f"Loaded {len(self.terminals)} terminals and "
            f"{len(self.idle_locations)} idle locations"
        )

    # ------------------------------------------------
    # TASK CALLBACK
    # ------------------------------------------------
    def task_callback(self, msg: TaskCommand):
        self.get_logger().info(
            f"Received task [{msg.task_id}] "
            f"{msg.start_location} → {msg.end_location} "
            f"while in state [{self.state}]"
        )

        if not self.locations_initialized:
            self.get_logger().warn("Ignoring task: locations not initialized")
            return

        if self.state != "IDLE":
            self.get_logger().warn("Ignoring task: robot not IDLE")
            return

        self.current_task = msg
        self.start_pose = self.terminals[msg.start_location]
        self.end_pose = self.terminals[msg.end_location]
        self.idle_pose = self.idle_locations[self.my_idle_id]

        self.set_state("GOING_TO_START")
        self.send_nav_goal(self.start_pose)

    # ------------------------------------------------
    # NAVIGATION
    # ------------------------------------------------
    def send_nav_goal(self, pose):
        self.get_logger().info(
            f"Preparing navigation goal in state [{self.state}]"
        )

        self.get_logger().info("Waiting for Nav2 action server...")
        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Nav2 action server not available")
            self.set_state("IDLE")
            self.current_task = None
            return

        self.get_logger().info("Nav2 action server available")

        goal = NavigateToPose.Goal()
        goal.pose = pose

        self.get_logger().info("Sending navigation goal")
        self._send_goal_future = self.nav_client.send_goal_async(goal)
        self._send_goal_future.add_done_callback(self.goal_response_cb)

    def goal_response_cb(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error(
                f"Nav2 rejected goal in state [{self.state}]"
            )
            self.set_state("IDLE")
            self.current_task = None
            return

        self.get_logger().info(
            f"Nav2 accepted goal in state [{self.state}]"
        )

        self._result_future = goal_handle.get_result_async()
        self._result_future.add_done_callback(self.nav_result_cb)

    def nav_result_cb(self, future):
        result = future.result()
        status = result.status

        self.get_logger().info(
            f"Nav2 goal completed with status [{status}] "
            f"in state [{self.state}]"
        )

        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error("Navigation failed, aborting task")
            self.set_state("IDLE")
            self.current_task = None
            return

        if self.state == "GOING_TO_START":
            self.publish_feedback(self.current_task.start_location)
            self.set_state("GOING_TO_END")
            self.send_nav_goal(self.end_pose)

        elif self.state == "GOING_TO_END":
            self.publish_feedback(self.current_task.end_location)
            self.set_state("GOING_TO_IDLE")
            self.send_nav_goal(self.idle_pose)

        elif self.state == "GOING_TO_IDLE":
            self.publish_feedback("IDLE")
            self.set_state("IDLE")
            self.current_task = None

    # ------------------------------------------------
    # FEEDBACK
    # ------------------------------------------------
    def publish_feedback(self, status):
        msg = TaskFeedback()
        msg.task_id = self.current_task.task_id
        msg.robot_id = self.my_robot_id
        msg.status = status

        self.get_logger().info(
            f"Publishing feedback: task={msg.task_id}, status={status}"
        )

        self.feedback_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TaskExecutor()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
