#!/usr/bin/env python3
"""Estimate a stopped waiting pose by matching one laser scan to a saved map."""

import argparse
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from scipy.optimize import differential_evolution
import yaml


def load_distance_map(map_yaml):
    """Load an occupancy map as distance-to-nearest-wall metres."""
    config = yaml.safe_load(map_yaml.read_text())
    image = np.asarray(Image.open(map_yaml.parent / config['image']))
    occupied = image < 50
    distance = distance_transform_edt(~occupied) * float(config['resolution'])
    return distance, float(config['resolution']), tuple(config['origin'][:2])


def scan_points(ranges, angle_min, angle_increment):
    """Keep finite obstacle returns and reduce adjacent beam correlation."""
    values = np.asarray(ranges, dtype=float)
    angles = angle_min + np.arange(values.size) * angle_increment
    valid = np.isfinite(values) & (values >= 0.12) & (values <= 8.0)
    points = np.column_stack((values[valid] * np.cos(angles[valid]),
                              values[valid] * np.sin(angles[valid])))
    if points.shape[0] < 40:
        raise ValueError('Too few finite laser returns for map matching')
    step = max(1, points.shape[0] // 160)
    return points[::step]


def pose_score(pose, points, distance, resolution, origin):
    """Score transformed scan endpoints against occupied map cells."""
    x, y, yaw = pose
    cosine, sine = math.cos(yaw), math.sin(yaw)
    world_x = x + cosine * points[:, 0] - sine * points[:, 1]
    world_y = y + sine * points[:, 0] + cosine * points[:, 1]
    columns = np.floor((world_x - origin[0]) / resolution).astype(int)
    rows_from_bottom = np.floor((world_y - origin[1]) / resolution).astype(int)
    rows = distance.shape[0] - 1 - rows_from_bottom
    inside = ((rows >= 0) & (rows < distance.shape[0]) &
              (columns >= 0) & (columns < distance.shape[1]))
    residuals = np.full(points.shape[0], 0.75)
    residuals[inside] = distance[rows[inside], columns[inside]]
    residuals = np.minimum(residuals, 0.75)
    # Ignore the worst quarter: chairs and people may differ from the saved map.
    keep = max(30, int(residuals.size * 0.75))
    return float(np.mean(np.partition(residuals, keep - 1)[:keep]))


def estimate(points, distance, resolution, origin, near=None):
    """Run independent searches across the map or around a known prior."""
    height, width = distance.shape
    bounds = [
        (origin[0], origin[0] + width * resolution),
        (origin[1], origin[1] + height * resolution),
        (-math.pi, math.pi),
    ]
    if near is not None:
        bounds = [(value - radius, value + radius)
                  for value, radius in zip(near, (.22, .22, .30))]
    results = []
    for seed in (7, 19, 43):
        result = differential_evolution(
            pose_score, bounds,
            args=(points, distance, resolution, origin),
            seed=seed, popsize=18, maxiter=120, tol=1e-5, polish=True,
            workers=1,
        )
        results.append({'x': float(result.x[0]), 'y': float(result.x[1]),
                        'yaw': float(result.x[2]), 'score_m': float(result.fun)})
    best = min(results, key=lambda item: item['score_m'])
    agreement = [item for item in results
                 if math.hypot(item['x'] - best['x'], item['y'] - best['y']) < 0.15
                 and abs(math.atan2(math.sin(item['yaw'] - best['yaw']),
                                    math.cos(item['yaw'] - best['yaw']))) < 0.15]
    return best, results, len(agreement)


def receive_scans(count):
    """Read distinct, recent laser frames while parked."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = Node('waiting_pose_scan_reader')
    received = []

    def on_scan(message):
        stamp = message.header.stamp
        age = node.get_clock().now().nanoseconds - (stamp.sec * 10**9 + stamp.nanosec)
        if message.header.frame_id == 'base_scan' and 0 <= age <= 500_000_000:
            received.append(message)
    node.create_subscription(LaserScan, '/scan', on_scan,
                             qos_profile_sensor_data)
    deadline = node.get_clock().now().nanoseconds + int(10e9)
    while len(received) < count and node.get_clock().now().nanoseconds < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    if len(received) < count:
        raise RuntimeError('Insufficient fresh base_scan frames')
    return received


def receive_scan():
    """Read a single current laser frame."""
    return receive_scans(1)[0]


def match_scan(scan, distance, resolution, origin, near, check_global):
    """Estimate the base pose and flag ambiguous matches."""
    points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment)
    # base_scan is 24 mm behind base_link in the adopted robot model.
    points[:, 0] -= 0.024
    best, candidates, agreement = estimate(points, distance, resolution, origin, near=near)
    ambiguous = agreement < 2 or best['score_m'] > (.06 if near else .18)
    if near and check_global:
        _, global_candidates, _ = estimate(points, distance, resolution, origin)
        ambiguous = ambiguous or any(
            item['score_m'] <= best['score_m'] + .02
            and (math.hypot(item['x'] - best['x'], item['y'] - best['y']) > .25
                 or abs(math.remainder(item['yaw'] - best['yaw'], math.tau)) > .35)
            for item in global_candidates
        )
    stamp = scan.header.stamp
    report = {'scan_stamp_ns': stamp.sec * 10**9 + stamp.nanosec, 'best': best,
              'independent_search_agreement': agreement,
              'candidates': candidates, 'scan_points': int(points.shape[0])}
    return report, ambiguous


def main():
    """Estimate and print a draft pose; never modify the waypoint file."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, required=True)
    parser.add_argument('--output', type=Path,
                        default=Path('log/waiting_pose_estimate.json'))
    parser.add_argument('--near', nargs=3, type=float, metavar=('X', 'Y', 'YAW'))
    parser.add_argument('--scans', type=int, choices=(1, 3), default=1)
    args = parser.parse_args()
    scans = receive_scans(args.scans)
    grid = load_distance_map(args.map.resolve())
    # The caller monitors stationary odometry throughout this short scan batch.
    results = [match_scan(scan, *grid, args.near, check_global=(index == 0))
               for index, scan in enumerate(scans)]
    ambiguous = any(invalid for _, invalid in results)
    report = results[0][0] if args.scans == 1 else [report for report, _ in results]

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    if ambiguous:
        raise SystemExit('Pose estimate is ambiguous; waypoint was not changed')


if __name__ == '__main__':
    main()
