#!/usr/bin/env python3
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from fleet_interfaces.msg import TaskFeedback

import rclpy
from rclpy.node import Node
from fleet_interfaces.msg import TaskCommand, LocationArray,Location


class TaskExecutor(Node):
    def __init__(self):
        super().__init__("task_executor")
        self.my_robot_id = self.get_namespace().strip('/')
        self.my_idle_id = self.my_robot_id.replace("robot", "idle_")
        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            "navigate_to_pose"
        )   
        self.state = "IDLE"
        self.terminals = {}
        self.idle_locations = {}
        self.locations_initialized = False

        self.current_task = None

        self.task_sub = self.create_subscription(
            TaskCommand,
            "task",          
            self.task_callback,
            10
        )
        qos = rclpy.qos.QoSProfile(
            depth=1,
            durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.locations = self.create_subscription(
            LocationArray,
            "/locations",
            self.locations_callback,
            qos
        )

        self.get_logger().info("TaskExecutor ready")

    def task_callback(self, msg: TaskCommand):
        self.get_logger().info(
            f"Received task {msg.task_id}: "
            f"{msg.start_location} → {msg.end_location}"
        )

        self.current_task = msg
    def locations_callback(self, msg: LocationArray):
        if self.locations_initialized:
            return

        for loc in msg.locations:
            if loc.type == Location.TERMINAL:
                self.terminals[loc.id] = loc.pose

            elif loc.type == Location.IDLE:
                self.idle_locations[loc.id] = loc.pose

        self.locations_initialized = True

        self.get_logger().info(
            f"Loaded {len(self.terminals)} terminals "
            f"and {len(self.idle_locations)} idle locations"
        )

def main(args=None):
    rclpy.init(args=args)
    node = TaskExecutor()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
