"""Model clearance screening for a reviewed AirPods trial."""

import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from calibration_plan import JOINTS, fk
from review_grasp_segments import finger_slices, world_box
from screen_grasp_path import box_separation, envelopes, trajectory_samples


ROOT = Path(__file__).resolve().parents[2]


def screen(trajectory, phase, targets):
    """Measure gaps to the case and the reviewed support region."""
    xml = (ROOT / 'log/measured_model_20261111/measured.urdf').read_text()
    reference = (ROOT / 'docs/measurements/data/2026-11-17/grasp_algorithm_review'
                 / 'nominal_gripper_reference_v2.json')
    tcp = json.loads(reference.read_text())
    mount = yaml.safe_load((ROOT / 'src/vision_pkg/config/camera_mount.yaml').read_text())
    mount_rotation = Rotation.from_euler('xyz', mount['rpy_rad']).as_matrix()
    cam_center = mount_rotation.T @ np.array(mount['xyz_m']) + [0, -.0175, 0]
    cam_half = np.array([.02505, .09, .025]) / 2
    camera = ('camera', 'end_effector_link', mount_rotation,
              cam_center - cam_half, cam_center + cam_half)
    fixed = [body for body in envelopes(xml, tcp) if body[0].startswith('link')] + [camera]
    case = np.r_[targets['pick'][:2], .081]
    case_half = np.array([.045, .059, .022]) / 2
    support_center, support_half = np.array([.325, 0, .035]), np.array([.225, .25, .035])
    opening = .059 / 2 - .021 if phase == 'lift' else .019
    fingers = finger_slices(xml, opening)[0]
    qs, bound = trajectory_samples(trajectory['points'])
    bodies = fixed + fingers
    case_gap, support_gap = float('inf'), float('inf')
    initial = None
    clearance = []
    for q in qs:
        transforms = {link: fk(xml, dict(zip(JOINTS, q)), link)
                      for link in {body[1] for body in bodies}}
        ee = transforms['end_effector_link']
        if initial is None:
            initial = ee
        if phase == 'lift':
            delta = ee @ np.linalg.inv(initial)
            rotation = delta[:3, :3]
            center = rotation @ case + delta[:3, 3]
            clearance.append(center[2] - (abs(rotation) @ case_half)[2] - .07)
        else:
            rotation, center = np.eye(3), case
        for body in bodies:
            name, c, r, h = world_box(body, transforms)
            support_gap = min(support_gap, box_separation(c, r, h, support_center, support_half))
            if phase != 'lift' or not name.startswith('finger'):
                gap = box_separation(rotation.T @ (c - center), rotation.T @ r,
                                     h, np.zeros(3), case_half)
                case_gap = min(case_gap, gap)
    gaps = dict(support=support_gap*1000, case=case_gap*1000)
    if clearance:
        gaps.update(attached_lowest_above_support=min(clearance)*1000,
                    attached_final_above_support=clearance[-1]*1000)
    return dict(min_scanned_mm=gaps, max_robot_motion_between_samples_bound_mm=bound*1000)
