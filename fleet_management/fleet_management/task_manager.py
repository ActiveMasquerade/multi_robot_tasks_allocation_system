#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from fleet_interfaces.msg import Task, TaskCommand, TaskFeedback, LocationArray, Location
from ament_index_python.packages import get_package_share_directory
import yaml
import os


class TaskManager(Node):
    def __init__(self):
        super().__init__("task_manager")

        self.active_tasks = []
        self.tasks_queue = []
        self.robots = {}

        self.task_pubs = {}
        self.feedback_subs = {}

        self.terminals = {}
        self.locations_initialized = False

        self.load_robots_from_yaml()
        self.setup_robot_interfaces()
      
        self.input_sub = self.create_subscription(
            Task,
            "/input_tasks",
            self.input_callback,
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

        self.get_logger().info(f"TaskManager ready with {len(self.robots)} robots")

    # -----------------------------
    # YAML LOADING
    # -----------------------------
    def load_robots_from_yaml(self):
        pkg_share = get_package_share_directory("fleet_common")
        yaml_path = os.path.join(pkg_share, "resource", "robots.yaml")

        with open(yaml_path, "r") as f:
            data = yaml.safe_load(f)

        for entry in data["robots"]:
            self.robots[entry["id"]] = {
                "state": "IDLE",
                "idle_location": entry["idle_location"]
            }

    # -----------------------------
    # ROS INTERFACES
    # -----------------------------
    def setup_robot_interfaces(self):
        for robot_id in self.robots.keys():
            self.task_pubs[robot_id] = self.create_publisher(
                TaskCommand,
                f"/{robot_id}/task",
                10
            )

            self.feedback_subs[robot_id] = self.create_subscription(
                TaskFeedback,
                f"/{robot_id}/feedback",
                lambda msg, rid=robot_id: self.feedback_callback(msg, rid),
                10
            )

    # -----------------------------
    # CALLBACKS
    # -----------------------------
    def input_callback(self, msg: Task):
        if msg.start_location == msg.end_location:
            self.get_logger().warn(
                f"Task {msg.task_id} has identical start and end"
            )
            return

        self.tasks_queue.append(msg)

        if self.locations_initialized:
            self.assign_task()

    def locations_callback(self, msg: LocationArray):
        if self.locations_initialized:
            return

        for loc in msg.locations:
            if loc.type == Location.TERMINAL:
                self.terminals[loc.id] = "FREE"

        self.locations_initialized = True

        self.get_logger().info(
            f"Registered terminals: {list(self.terminals.keys())}"
        )

        self.assign_task()

    def feedback_callback(self, msg: TaskFeedback, robot_id: str):
        task_id = msg.task_id
        status = msg.status

        task = None
        for t in self.active_tasks:
            if t["id"] == task_id and t["robot"] == robot_id:
                task = t
                break

        if task is None:
            self.get_logger().warn(
                f"Feedback for unknown task {task_id} from {robot_id}"
            )
            return

        if status == task["start"]:
            self.get_logger().info(
                f"{robot_id} reached start terminal {status}"
            )

        elif status == task["end"]:
            self.terminals[task["start"]] = "FREE"
            self.get_logger().info(
                f"Freed start terminal {task['start']}"
            )

        elif status == "IDLE":
            self.terminals[task["end"]] = "FREE"
            self.robots[robot_id]["state"] = "IDLE"
            self.active_tasks.remove(task)

            self.get_logger().info(
                f"Task {task_id} completed by {robot_id}"
            )

            self.assign_task()

        else:
            self.get_logger().warn(
                f"Unknown status '{status}' from {robot_id} for task {task_id}"
            )

    # -----------------------------
    # TASK ASSIGNMENT
    # -----------------------------
    def assign_task(self):
        if not self.tasks_queue:
            return

        for robot_id, info in self.robots.items():
            if info["state"] != "IDLE":
                continue

            for i, task in enumerate(self.tasks_queue):
                start = task.start_location
                end = task.end_location

                if start not in self.terminals or end not in self.terminals:
                    self.get_logger().warn(
                        f"Task {task.task_id} references unknown terminal"
                    )
                    continue

                if self.terminals[start] == "FREE" and self.terminals[end] == "FREE":
                    self.robots[robot_id]["state"] = "BUSY"
                    self.terminals[start] = "OCCUPIED"
                    self.terminals[end] = "OCCUPIED"

                    cmd = TaskCommand()
                    cmd.task_id = task.task_id
                    cmd.start_location = start
                    cmd.end_location = end

                    self.task_pubs[robot_id].publish(cmd)

                    self.active_tasks.append({
                        "id": task.task_id,
                        "robot": robot_id,
                        "start": start,
                        "end": end
                    })

                    self.get_logger().info(
                        f"Assigned task {task.task_id} to {robot_id}"
                    )

                    self.tasks_queue.pop(i)
                    return

   

def main(args=None):
    rclpy.init(args=args)
    node = TaskManager()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
