#!/usr/bin/env python3
"""Show stored parking positions and headings while they are being re-registered."""

import math
from pathlib import Path
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray
import yaml


def draw_waypoints(route):
    """Create an arrow and an upright label for each map-frame waypoint."""
    markers = MarkerArray()
    for name, point in route['waypoints'].items():
        for kind in (Marker.ARROW, Marker.TEXT_VIEW_FACING):
            marker = Marker()
            marker.header.frame_id = route['frame_id']
            marker.ns = name
            marker.id = marker.type = kind
            marker.pose.position.x = float(point['x'])
            marker.pose.position.y = float(point['y'])
            marker.pose.position.z = 0.08
            marker.color.a = 1.0
            if kind == Marker.ARROW:
                yaw = point['yaw']
                marker.pose.orientation.z = math.sin(yaw / 2)
                marker.pose.orientation.w = math.cos(yaw / 2)
                marker.scale.x, marker.scale.y, marker.scale.z = 0.30, 0.055, 0.055
                marker.color.r, marker.color.g, marker.color.b = 0.0, 0.42, 0.92
            else:
                marker.pose.orientation.w = 1.0
                marker.pose.position.y -= 0.13
                marker.pose.position.z += 0.02
                marker.scale.z = 0.14
                marker.text = name.replace('pickup_', '').upper()
            markers.markers.append(marker)
    return markers


def main():
    """Refresh latched markers when the waypoint file changes."""
    path = Path(sys.argv[1])
    rclpy.init()
    node = Node('waypoint_markers')
    pub = node.create_publisher(
        MarkerArray, '/waypoint_review/markers',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    previous = None

    def refresh():
        nonlocal previous
        try:
            data = path.read_bytes()
            if data == previous:
                return
            message = draw_waypoints(yaml.safe_load(data))
            clear = Marker()
            clear.action = Marker.DELETEALL
            message.markers.insert(0, clear)
            pub.publish(message)
            previous = data
        except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as error:
            node.get_logger().error(str(error), throttle_duration_sec=5)

    node.create_timer(0.5, refresh)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
