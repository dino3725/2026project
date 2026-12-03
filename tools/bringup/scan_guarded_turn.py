"""Rotate the folded base at the A staging point using current physical scan returns."""

import math
import time

import numpy as np
from geometry_msgs.msg import Twist
from rclpy.time import Time


def swept_scan_clear(points, turn):
    """Check live returns against the swept, padded HOME footprint in base_link."""
    if not np.isfinite(points).all() or not math.isfinite(turn):
        return False
    # Include braking and scan latency at the capped angular speed.
    sweep = math.copysign(min(abs(turn) + .04, .16), turn)
    for angle in np.linspace(0., sweep, 1 + math.ceil(abs(sweep) / .02)):
        c, s = math.cos(angle), math.sin(angle)
        x = points[:, 0]*c + points[:, 1]*s
        y = -points[:, 0]*s + points[:, 1]*c
        if np.any((x >= -.285) & (x <= .120) & (np.abs(y) <= .275)):
            return False
    return True


def run_turn(node, op, amount):
    if not math.isfinite(amount) or abs(amount) > math.pi:
        raise ValueError('Invalid staging turn angle')
    node._check_parked_drive(op)
    start = node._parking_odom()
    deadline = time.monotonic() + 5. + abs(amount)/.14
    node.get_logger().info(f'A in-place turn: live scan guard, odom goal={amount:.3f} rad')
    try:
        while time.monotonic() < deadline:
            with node._lock:
                node._ensure_active(op)
                if getattr(node, '_turn_pause', None):
                    raise RuntimeError('Stale lidar during staging turn')
                node._check_drive()
                if node._manual_drive_enabled:
                    raise RuntimeError('Manual drive enabled during staging turn')
                p = node._parking_odom()
                if math.dist(start[:2], p[:2]) > .025:
                    raise RuntimeError('Base translated during staging turn')
                remaining = math.remainder(start[2] + amount - p[2], math.tau)
                if abs(remaining) < .020:
                    break
                scan = node.turn_scan
                if scan is None or not 0 <= (node.get_clock().now() -
                        Time.from_msg(scan.header.stamp)).nanoseconds < 400_000_000:
                    raise RuntimeError('Stale lidar during staging turn')
                tf = node.tf_buffer.lookup_transform('base_link', scan.header.frame_id, Time()).transform
                q, t = tf.rotation, tf.translation
                heading = math.atan2(2*(q.w*q.z+q.x*q.y), 1.-2*(q.y*q.y+q.z*q.z))
                r = np.asarray(scan.ranges)
                a = heading + scan.angle_min + np.arange(len(r))*scan.angle_increment
                ok = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
                if np.count_nonzero(ok) < 10:
                    raise RuntimeError('Insufficient lidar returns during staging turn')
                points = np.column_stack((t.x+r[ok]*np.cos(a[ok]), t.y+r[ok]*np.sin(a[ok])))
                if not swept_scan_clear(points, remaining):
                    raise RuntimeError('Live lidar return inside swept HOME footprint')
                cmd = Twist()
                cmd.angular.z = math.copysign(min(.18, max(.065, .85*abs(remaining))), remaining)
                node.driving = True
                node.scan_turn_pub.publish(cmd)
            node._sleep_cancelable(.05, op)
        else:
            raise RuntimeError('Staging rotation timed out')
    finally:
        with node._lock:
            node.scan_turn_pub.publish(Twist())
            node._lock_navigation()
    end = time.monotonic()
    while time.monotonic() < end + 3.:
        node._ensure_active(op)
        if (node.stopped_since is not None and node.odom_at - max(node.stopped_since, end) >= .3
                and time.monotonic() - node.odom_at < .5):
            return
        node._sleep_cancelable(.05, op)
    raise RuntimeError('Could not verify stationary wheels after staging turn')
