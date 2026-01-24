#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from fleet_interfaces.msg import Location, LocationArray
import yaml
from tf_transformations import quaternion_from_euler
from ament_index_python.packages import get_package_share_directory
import os


class LocationRegistry(Node):

    def __init__(self):
        super().__init__('location_registry')

        pkg_share = get_package_share_directory('fleet_common')
        default_yaml = os.path.join(pkg_share, 'resource', 'locations.yaml')

        self.declare_parameter('config_file', default_yaml)

        self.publisher = self.create_publisher(
            LocationArray,
            '/locations',
            rclpy.qos.QoSProfile(
                depth=1,
                durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL
            )
        )

        locations = self.load_locations()
        self.publish_locations(locations)

        self.get_logger().info(f'Published {len(locations)} locations')

    def load_locations(self):
        config_path = self.get_parameter(
            'config_file').get_parameter_value().string_value

        if not os.path.isfile(config_path):
            raise RuntimeError(f'Location file not found: {config_path}')

        with open(config_path, 'r') as f:
            data = yaml.safe_load(f)

        locations = []

        for entry in data['locations']:
            loc = Location()
            loc.id = entry['id']
            loc.type = (
                Location.TERMINAL
                if entry['type'] == 'TERMINAL'
                else Location.IDLE
            )

            pose = PoseStamped()
            pose.header.frame_id = entry.get('frame', 'map')
            pose.pose.position.x = entry['pose']['x']
            pose.pose.position.y = entry['pose']['y']
            pose.pose.position.z = 0.0

            yaw = entry['pose'].get('yaw', 0.0)
            q = quaternion_from_euler(0.0, 0.0, yaw)
            pose.pose.orientation.x = q[0]
            pose.pose.orientation.y = q[1]
            pose.pose.orientation.z = q[2]
            pose.pose.orientation.w = q[3]

            loc.pose = pose
            locations.append(loc)

        return locations

    def publish_locations(self, locations):
        msg = LocationArray()
        msg.locations = locations
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = LocationRegistry()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
