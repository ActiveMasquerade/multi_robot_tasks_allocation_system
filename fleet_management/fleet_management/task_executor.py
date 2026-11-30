#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from std_msgs.msg import String

from fleet_interfaces.msg import (
    TaskCommand,
    TaskFeedback,
    LocationArray,
    Location,
    RobotState
)


class TaskExecutor(Node):
    """
    Per-robot executor.

    State machine::

        IDLE -> GOING_TO_START -> GOING_TO_END -> GOING_TO_IDLE -> IDLE
                     |                 |               |
                     +-- failure / timeout / cancel ---+--> RETURNING -> IDLE

    Feedback (``feedback`` topic): the start terminal id, the end terminal id
    and ``IDLE`` on success; ``FAILED``, ``TIMEOUT``, ``REJECTED`` or
    ``CANCELLED`` otherwise.  A ``RobotState`` heartbeat is published on
    ``state`` so the manager can detect a dead executor.
    """

    def __init__(self):
        super().__init__("task_executor")

        self.my_robot_id = self.get_namespace().strip('/')

        self.declare_parameter(
            "idle_location", self.my_robot_id.replace("robot", "idle_"))
        self.declare_parameter("nav_goal_timeout", 120.0)
        self.declare_parameter("heartbeat_period", 1.0)
        self.declare_parameter("server_wait_timeout", 10.0)

        self.my_idle_id = self.get_parameter("idle_location").value
        self.nav_goal_timeout = float(
            self.get_parameter("nav_goal_timeout").value)

        self.get_logger().info(
            f"Starting TaskExecutor for [{self.my_robot_id}] "
            f"(idle location [{self.my_idle_id}])")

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
        self.last_location = ""

        self.start_pose = None
        self.end_pose = None
        self.idle_pose = None

        self.terminals = {}
        self.idle_locations = {}
        self.locations_initialized = False

        # goal bookkeeping: callbacks of superseded goals are ignored
        self.goal_seq = 0
        self.goal_handle = None
        self.goal_sent_at = None
        self.pending_goal = None
        self.cancel_requested_at = None
        self.result_future = None

        # -----------------------------
        # ROS INTERFACES
        # -----------------------------
        self.task_sub = self.create_subscription(
            TaskCommand,
            "task",
            self.task_callback,
            10
        )

        self.cancel_sub = self.create_subscription(
            String,
            "cancel",
            self.cancel_callback,
            10
        )

        self.feedback_pub = self.create_publisher(
            TaskFeedback,
            "feedback",
            10
        )

        self.state_pub = self.create_publisher(
            RobotState,
            "state",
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

        self.create_timer(
            float(self.get_parameter("heartbeat_period").value),
            self.heartbeat)
        self.create_timer(1.0, self.check_goal_timeout)
        self.create_timer(0.2, self.poll_nav_server)

        self.get_logger().info("TaskExecutor ready and waiting")

    # ------------------------------------------------
    # UTILITIES
    # ------------------------------------------------
    def set_state(self, new_state):
        self.get_logger().info(
            f"State transition: {self.state} → {new_state}"
        )
        self.state = new_state

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def heartbeat(self):
        msg = RobotState()
        msg.robot_id = self.my_robot_id
        # after a failure the task is handed back, even while driving home
        working = self.current_task is not None and self.state != "RETURNING"
        msg.task_id = self.current_task.task_id if working else ""
        if not self.locations_initialized:
            msg.state = RobotState.ERROR
        elif self.state == "IDLE":
            msg.state = RobotState.IDLE
        elif self.state == "RETURNING":
            msg.state = RobotState.ERROR
        else:
            msg.state = RobotState.BUSY
        msg.location_id = self.last_location
        self.state_pub.publish(msg)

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

        reason = None
        if not self.locations_initialized:
            reason = "locations not initialized"
        elif self.state != "IDLE":
            reason = f"robot not IDLE ({self.state})"
        elif msg.start_location not in self.terminals or \
                msg.end_location not in self.terminals:
            reason = "unknown terminal"
        if reason:
            self.get_logger().warn(f"Rejecting task: {reason}")
            self.publish_feedback("REJECTED", msg.task_id)
            return

        self.current_task = msg
        self.start_pose = self.terminals[msg.start_location]
        self.end_pose = self.terminals[msg.end_location]
        self.idle_pose = self.idle_locations[self.my_idle_id]

        self.set_state("GOING_TO_START")
        self.send_nav_goal(self.start_pose)

    def cancel_callback(self, msg: String):
        if self.current_task is None or \
                msg.data != self.current_task.task_id or \
                self.state == "RETURNING":
            return
        self.get_logger().warn(f"Task [{msg.data}] cancelled by manager")
        self.abort_task("CANCELLED")

    # ------------------------------------------------
    # FAILURE HANDLING
    # ------------------------------------------------
    def abort_task(self, status):
        """Report the failure, then drive back to the idle location."""
        handle, self.goal_handle = self.goal_handle, None
        old_result, self.result_future = self.result_future, None
        self.pending_goal = None
        self.goal_sent_at = None
        self.goal_seq += 1          # ignore callbacks of the aborted goal

        if self.state == "RETURNING":
            # failed again on the way home (failure already reported):
            # give up and stay in place
            if handle is not None:
                handle.cancel_goal_async()
            self.finish_idle()
            return
        self.publish_feedback(status)
        self.set_state("RETURNING")

        if handle is None:
            self.send_nav_goal(self.idle_pose)
            return
        # Send the return goal only once the cancelled goal has finished:
        # Nav2 aborts a new goal that arrives while the old one is halting.
        seq = self.goal_seq
        self.cancel_requested_at = self.now()
        handle.cancel_goal_async()
        if old_result is not None:
            old_result.add_done_callback(
                lambda f, s=seq: self.return_after_cancel(s))

    def return_after_cancel(self, seq):
        if seq != self.goal_seq or self.state != "RETURNING" or \
                self.cancel_requested_at is None:
            return
        self.cancel_requested_at = None
        self.send_nav_goal(self.idle_pose)

    def finish_idle(self):
        self.pending_goal = None
        self.cancel_requested_at = None
        self.set_state("IDLE")
        self.current_task = None
        self.goal_handle = None
        self.goal_sent_at = None

    def check_goal_timeout(self):
        # cancel never acknowledged: go home anyway
        if self.cancel_requested_at is not None and \
                self.now() - self.cancel_requested_at > 5.0:
            self.get_logger().warn("Cancel not acknowledged, returning anyway")
            self.return_after_cancel(self.goal_seq)
            return
        if self.goal_sent_at is None or self.state == "IDLE":
            return
        if self.now() - self.goal_sent_at > self.nav_goal_timeout:
            self.get_logger().error(
                f"Navigation timed out after {self.nav_goal_timeout:.0f}s "
                f"in state [{self.state}]")
            # in RETURNING this gives up and goes IDLE in place
            self.abort_task("TIMEOUT")

    # ------------------------------------------------
    # NAVIGATION
    # ------------------------------------------------
    def send_nav_goal(self, pose):
        """
        Queue a goal; it is sent once the Nav2 server is available.

        Waiting is non-blocking (polled from a timer) so the heartbeat keeps
        running while Nav2 is still starting up.
        """
        self.goal_seq += 1
        wait = float(self.get_parameter("server_wait_timeout").value)
        self.pending_goal = (pose, self.goal_seq, self.now() + wait)

        self.get_logger().info(
            f"Preparing navigation goal in state [{self.state}]"
        )
        self.poll_nav_server()

    def poll_nav_server(self):
        if self.pending_goal is None:
            return
        pose, seq, deadline = self.pending_goal

        if not self.nav_client.server_is_ready():
            if self.now() > deadline:
                self.pending_goal = None
                self.get_logger().error("Nav2 action server not available")
                self.abort_task("FAILED")
            return

        self.pending_goal = None
        goal = NavigateToPose.Goal()
        goal.pose = pose

        self.get_logger().info("Sending navigation goal")
        self.goal_sent_at = self.now()
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(
            lambda f, s=seq: self.goal_response_cb(f, s))

    def goal_response_cb(self, future, seq):
        if seq != self.goal_seq:
            return
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error(
                f"Nav2 rejected goal in state [{self.state}]"
            )
            self.abort_task("FAILED")
            return

        self.get_logger().info(
            f"Nav2 accepted goal in state [{self.state}]"
        )
        self.goal_handle = goal_handle

        result_future = goal_handle.get_result_async()
        self.result_future = result_future
        result_future.add_done_callback(
            lambda f, s=seq: self.nav_result_cb(f, s))

    def nav_result_cb(self, future, seq):
        if seq != self.goal_seq:
            return
        status = future.result().status
        self.goal_handle = None
        self.result_future = None
        self.goal_sent_at = None

        self.get_logger().info(
            f"Nav2 goal completed with status [{status}] "
            f"in state [{self.state}]"
        )

        if self.state == "RETURNING":
            if status != GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().error(
                    "Could not return to idle location, staying in place")
            else:
                self.last_location = self.my_idle_id
            self.finish_idle()
            return

        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error("Navigation failed, aborting task")
            self.abort_task("FAILED")
            return

        if self.state == "GOING_TO_START":
            self.last_location = self.current_task.start_location
            self.publish_feedback(self.current_task.start_location)
            self.set_state("GOING_TO_END")
            self.send_nav_goal(self.end_pose)

        elif self.state == "GOING_TO_END":
            self.last_location = self.current_task.end_location
            self.publish_feedback(self.current_task.end_location)
            self.set_state("GOING_TO_IDLE")
            self.send_nav_goal(self.idle_pose)

        elif self.state == "GOING_TO_IDLE":
            self.last_location = self.my_idle_id
            self.publish_feedback("IDLE")
            self.finish_idle()

    # ------------------------------------------------
    # FEEDBACK
    # ------------------------------------------------
    def publish_feedback(self, status, task_id=None):
        msg = TaskFeedback()
        msg.task_id = task_id or self.current_task.task_id
        msg.robot_id = self.my_robot_id
        msg.status = status

        self.get_logger().info(
            f"Publishing feedback: task={msg.task_id}, status={status}"
        )

        self.feedback_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TaskExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
