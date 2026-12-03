"""Locate a stationary robot using the scans captured when the B waypoint was taught."""

import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.optimize import differential_evolution
from scipy.spatial import cKDTree
import yaml

from estimate_waiting_pose import receive_scans, scan_points


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def reference_tree(points):
    ranges = np.linalg.norm(points, axis=1)
    pieces = [points[(ranges > .4) & (ranges < 6.)]]
    for a, b in zip(points, points[1:]):
        gap = np.linalg.norm(b - a)
        if .01 < gap < .16 and .4 < np.linalg.norm(a) < 6. and .4 < np.linalg.norm(b) < 6.:
            pieces.append(np.linspace(a, b, int(gap / .008) + 2))
    return cKDTree(np.vstack(pieces))


def match(points, tree, prior):
    ranges = np.linalg.norm(points, axis=1)
    points = points[(ranges > .4) & (ranges < 6.)]
    if len(points) < 45:
        raise ValueError('Insufficient fixed surroundings for B parking')

    def residual(pose):
        distances = tree.query(points @ rotation(pose[2]).T + pose[:2])[0]
        count = int(.72 * len(distances))
        return np.partition(distances, count)[:count].mean()

    bounds = [(p - r, p + r) for p, r in zip(prior, (.16, .16, .18))]
    fit = differential_evolution(residual, bounds, seed=8, popsize=7, maxiter=50, tol=.001)
    return [*fit.x, fit.fun]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, required=True)
    parser.add_argument('--near', nargs=3, required=True, type=float)
    parser.add_argument('--target', nargs=3, required=True, type=float)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    source = args.map.with_name(args.map.stem + '_pickup_b_scans.npz')
    metadata = yaml.safe_load(args.map.read_text())
    digest = hashlib.sha256((args.map.parent / metadata['image']).read_bytes()).hexdigest()
    with np.load(source, allow_pickle=False) as data:
        target = data['waypoint']
        if (not np.allclose(target, args.target, rtol=0., atol=1e-6)
                or str(data['map_sha256']) != digest
                or str(data['yaml_sha256']) != hashlib.sha256(args.map.read_bytes()).hexdigest()):
            raise ValueError('Taught B scans do not match the map and registered waypoint')
        references = [reference_tree(data[f'scan{i}']) for i in range(3)]
    r = rotation(target[2])
    relative = [*((args.near[:2] - target[:2]) @ r), math.remainder(
        args.near[2] - target[2], math.tau)]
    reports = []
    for scan in receive_scans(3):
        points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment)
        points[:, 0] -= .024  # base_scan origin in the same convention as the teaching scans
        fits = np.array([match(points, ref, relative) for ref in references])
        if (np.max(np.ptp(fits[:, :2], axis=0)) > .04 or np.ptp(fits[:, 2]) > .045
                or fits[:, 3].max() > .035):
            raise ValueError('Independent matches to the taught B scans disagree')
        x, y, yaw, error = np.median(fits, axis=0)
        world = target[:2] + r @ [x, y]
        stamp = scan.header.stamp
        reports.append({'scan_stamp_ns': stamp.sec * 10**9 + stamp.nanosec,
                        'independent_search_agreement': len(fits),
                        'best': dict(x=world[0], y=world[1], yaw=target[2]+yaw, score_m=error)})
    args.output.write_text(json.dumps(reports))


if __name__ == '__main__':
    main()
