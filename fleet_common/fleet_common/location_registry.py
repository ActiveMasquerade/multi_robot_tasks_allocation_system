#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from fleet_interfaces.msg import Location, LocationArray
from visualization_msgs.msg import Marker, MarkerArray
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

        self.marker_publisher = self.create_publisher(
            MarkerArray,
            '/location_markers',
            rclpy.qos.QoSProfile(
                depth=1,
                durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL
            )
        )

        locations = self.load_locations()
        self.publish_locations(locations)
        self.publish_markers(locations)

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

    def publish_markers(self, locations):
        """Publish RViz markers: terminals as green discs, idle spots blue."""
        markers = MarkerArray()
        for i, loc in enumerate(locations):
            is_terminal = loc.type == Location.TERMINAL
            disc = Marker()
            disc.header.frame_id = loc.pose.header.frame_id
            disc.ns = 'locations'
            disc.id = 2 * i
            disc.type = Marker.CYLINDER
            disc.pose = loc.pose.pose
            disc.scale.x = disc.scale.y = 0.35
            disc.scale.z = 0.02
            disc.color.a = 0.8
            disc.color.r = 0.1
            disc.color.g = 0.7 if is_terminal else 0.3
            disc.color.b = 0.2 if is_terminal else 0.9

            label = Marker()
            label.header.frame_id = loc.pose.header.frame_id
            label.ns = 'location_labels'
            label.id = 2 * i + 1
            label.type = Marker.TEXT_VIEW_FACING
            label.pose.position.x = loc.pose.pose.position.x
            label.pose.position.y = loc.pose.pose.position.y + 0.3
            label.pose.position.z = 0.3
            label.scale.z = 0.18
            label.color.a = label.color.r = label.color.g = 1.0
            label.color.b = 1.0
            label.text = loc.id
            markers.markers += [disc, label]
        self.marker_publisher.publish(markers)


def main():
    rclpy.init()
    node = LocationRegistry()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
