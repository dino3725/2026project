#!/usr/bin/env python3
"""Capture a stopped robot's map pose for reviewing a waiting waypoint."""

import argparse
import json
import math
from pathlib import Path
import time


def summarize_poses(samples):
    """Return a circular mean only when a stopped pose remains stable."""
    if len(samples) < 10:
        raise ValueError('At least ten valid pose samples are required')
    if not all(math.isfinite(sample[key]) for sample in samples
               for key in ('x', 'y', 'yaw')):
        raise ValueError('Map pose contains non-finite values')
    x = sum(sample['x'] for sample in samples) / len(samples)
    y = sum(sample['y'] for sample in samples) / len(samples)
    yaw = math.atan2(
        sum(math.sin(sample['yaw']) for sample in samples),
        sum(math.cos(sample['yaw']) for sample in samples),
    )
    position_spread = max(math.hypot(sample['x'] - x, sample['y'] - y)
                          for sample in samples)
    yaw_spread = max(abs(math.atan2(math.sin(delta), math.cos(delta)))
                     for delta in (sample['yaw'] - yaw for sample in samples))
    if position_spread > 0.015 or yaw_spread > math.radians(3):
        raise ValueError('Map pose is not stable enough to register')
    return {
        'x': round(x, 6), 'y': round(y, 6), 'yaw': round(yaw, 6),
        'position_spread_m': round(position_spread, 6),
        'yaw_spread_deg': round(math.degrees(yaw_spread), 3),
        'samples': len(samples),
    }


def capture(output, count):
    """Observe TF, AMCL, and wheel odometry without publishing commands."""
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    class PoseObserver(Node):
        """Hold only the newest localization and odometry messages."""

        def __init__(self):
            super().__init__('waiting_pose_observer')
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.odom = None
            self.odom_at = 0.0
            self.amcl = None
            self.amcl_at = 0.0
            self.create_subscription(Odometry, '/odom', self.on_odom,
                                     qos_profile_sensor_data)
            self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                     self.on_amcl, 10)

        def on_odom(self, message):
            self.odom = message
            self.odom_at = time.monotonic()

        def on_amcl(self, message):
            self.amcl = message
            self.amcl_at = time.monotonic()

    rclpy.init()
    node = PoseObserver()
    samples = []
    deadline = time.monotonic() + 30.0
    try:
        while rclpy.ok() and time.monotonic() < deadline and len(samples) < count:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if (node.odom is None or node.amcl is None
                    or now - node.odom_at > 0.5 or now - node.amcl_at > 1.0
                    or node.amcl.header.frame_id != 'map'):
                samples.clear()
                continue
            twist = node.odom.twist.twist
            if (abs(twist.linear.x) > 0.01 or abs(twist.linear.y) > 0.01
                    or abs(twist.angular.z) > 0.03):
                samples.clear()
                continue
            try:
                transform = node.tf_buffer.lookup_transform('map', 'base_link', Time())
            except Exception:
                samples.clear()
                continue
            age = (node.get_clock().now() - Time.from_msg(
                transform.header.stamp)).nanoseconds / 1e9
            if not -0.1 <= age <= 0.5:
                samples.clear()
                continue
            point = transform.transform.translation
            q = transform.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            samples.append({'x': point.x, 'y': point.y, 'yaw': yaw})
            time.sleep(0.05)
        result = summarize_poses(samples)
        result['amcl_covariance_x'] = node.amcl.pose.covariance[0]
        result['amcl_covariance_y'] = node.amcl.pose.covariance[7]
        result['amcl_covariance_yaw'] = node.amcl.pose.covariance[35]
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps(result, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    """Record a read-only draft; review it before editing the route file."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path,
                        default=Path('log/waiting_pose_capture.json'))
    parser.add_argument('--samples', type=int, default=20)
    args = parser.parse_args()
    if args.samples < 10:
        parser.error('--samples must be at least 10')
    capture(args.output, args.samples)


if __name__ == '__main__':
    main()
