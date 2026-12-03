"""Compare settled encoder errors and produce bounded, pose-specific trial targets."""

import argparse
from collections import defaultdict
import json
from pathlib import Path

import numpy as np

from pose_diagnostics import ArmChain, JOINT_NAMES


MAX_CORRECTION_RAD = np.deg2rad(3.0)
MAX_STEP_RAD = np.deg2rad(2.0)


def settled_angles(samples):
    """Return the median of a finite, stationary window of joint feedback."""
    values = np.asarray(samples, dtype=float)
    if (values.ndim != 2 or values.shape[1] != 4 or len(values) < 5
            or not np.isfinite(values).all()
            or np.max(np.ptp(values, axis=0)) > np.deg2rad(0.35)):
        return None
    return np.median(values, axis=0)


def feedback_target(nominal, samples):
    """Allow one small corrective goal if the encoders settled off target."""
    actual = settled_angles(samples)
    if actual is None:
        return None
    error = np.asarray(nominal) - actual
    if np.max(abs(error)) > MAX_CORRECTION_RAD or np.max(abs(error)) < np.deg2rad(0.5):
        return None
    correction = np.where(abs(error) >= np.deg2rad(0.35), error, 0)
    return (np.asarray(nominal) + correction).tolist()


def next_tracking_target(nominal, commanded, samples, chain, previous=None):
    """Add settled residual to the last command within step and total limits."""
    nominal = np.asarray(nominal, dtype=float)
    commanded = np.asarray(commanded, dtype=float)
    if (nominal.shape != (4,) or commanded.shape != (4,)
            or not np.isfinite([nominal, commanded]).all()
            or np.max(abs(commanded - nominal)) > MAX_CORRECTION_RAD + 1e-9):
        raise ValueError('Invalid nominal or commanded joint positions')
    actual = settled_angles(samples)
    if actual is None:
        return dict(reason='unsettled_feedback', target=None)

    error = nominal - actual
    max_error = float(np.max(abs(error)))
    joint_error = float(np.rad2deg(np.linalg.norm(error)))
    xyz = chain.forward(np.array([nominal, actual]))[:, :3, 3]
    tool_error = float(np.linalg.norm(xyz[1] - xyz[0]) * 1000)
    result = dict(target=None, joint_error_deg=joint_error, model_error_mm=tool_error,
                  max_joint_error_deg=float(np.rad2deg(max_error)))
    if max_error <= np.deg2rad(0.5) and tool_error <= 6.0:
        return dict(result, reason='within_tolerance')
    if max_error > MAX_CORRECTION_RAD:
        return dict(result, reason='residual_exceeds_limit')
    if previous is not None:
        tool_gain = previous['model_error_mm'] - tool_error
        joint_gain = previous['joint_error_deg'] - joint_error
        if tool_gain < -0.5 or joint_gain < -0.2 or (tool_gain < 0.5 and joint_gain < 0.2):
            return dict(result, reason='insufficient_improvement')
    step = np.clip(error, -MAX_STEP_RAD, MAX_STEP_RAD)
    target = np.clip(commanded + step, nominal - MAX_CORRECTION_RAD,
                     nominal + MAX_CORRECTION_RAD)
    if np.max(abs(target - commanded)) < np.deg2rad(0.18):
        return dict(result, reason='correction_limit')
    return dict(result, reason='correct', target=target.tolist())


def pose_summaries(records, chain):
    """Use the first and last second of each completed four-second hold."""
    groups = defaultdict(list)
    for record in records:
        if record['phase']:
            groups[record['phase']].append(record)
    summaries = []
    for phase, group in sorted(groups.items()):
        events = {row['kind']: row for row in group if row['kind'] != 'controller'}
        if not {'requested', 'hold_start', 'hold_end'} <= events.keys():
            continue
        start, end = (events[key]['t'] for key in ('hold_start', 'hold_end'))
        target = np.array(events['requested']['target'])
        nominal = np.array(events['requested'].get('nominal', target))
        samples = []
        for row in group:
            if (row['kind'] != 'controller' or row['names'] != JOINT_NAMES
                    or not start <= row['t'] <= end):
                continue
            desired, actual = np.array(row['desired']), np.array(row['actual'])
            if (desired.shape == actual.shape == (4,)
                    and np.isfinite([desired, actual]).all()
                    and max(abs(desired - target)) <= 0.002):
                samples.append((row['t'], desired, actual))
        early = [actual for t, _, actual in samples if t <= start + 1.0]
        late = [(desired, actual) for t, desired, actual in samples if t >= end - 1.0]
        if len(early) < 5 or len(late) < 5:
            continue
        desired, actual = np.median(late, axis=0)
        early_actual = np.median(early, axis=0)
        xyz = chain.forward(np.array([nominal, actual]))[:, :3, 3]
        summaries.append(dict(
            phase=phase, pose=phase.split('_', 1)[1], nominal_rad=nominal.tolist(),
            desired_rad=desired.tolist(), actual_rad=actual.tolist(),
            tracking_error_deg=np.rad2deg(actual - desired).tolist(),
            drift_deg=np.rad2deg(actual - early_actual).tolist(),
            model_xyz_error_mm=((xyz[1] - xyz[0]) * 1000).tolist(),
            model_error_mm=float(np.linalg.norm(xyz[1] - xyz[0]) * 1000),
            samples_early=len(early), samples_late=len(late)))
    return summaries


def candidates(summaries):
    """Accept only consistent errors from repeat visits to a baseline pose."""
    groups = defaultdict(list)
    for row in summaries:
        if np.max(abs(np.array(row['desired_rad']) - row['nominal_rad'])) <= 0.002:
            groups[row['pose']].append(row)
    results = {}
    for name, rows in groups.items():
        if name == 'home' or len(rows) < 2:
            continue
        errors = np.array([row['tracking_error_deg'] for row in rows])
        drift = np.array([row['drift_deg'] for row in rows])
        median = np.median(errors, axis=0)
        eligible = ((np.ptp(errors, axis=0) <= 0.5)
                    & (np.max(abs(drift), axis=0) <= 0.35)
                    & (np.min(abs(errors), axis=0) >= 0.35)
                    & (np.min(errors, axis=0) * np.max(errors, axis=0) > 0))
        correction = np.clip(-np.deg2rad(np.where(eligible, median, 0)),
                             -MAX_CORRECTION_RAD, MAX_CORRECTION_RAD)
        if np.any(correction):
            results[name] = correction.tolist()
    return results


def iterative_comparisons(records, summaries):
    """Pair each final iterative decision with the original hold for that pose."""
    originals = {row['phase']: row for row in summaries}
    final = {}
    starts = {}
    for row in records:
        if row['kind'] == 'iterative_decision':
            final[row['phase'].split('_correction_', 1)[0]] = row
        elif row['kind'] == 'repeat_start':
            starts[row['phase']] = row['previous_pose']
    return [
        dict(phase=phase, last_phase=row['phase'], reason=row['reason'], steps=row['step'],
             previous_pose=starts.get(phase),
             before_model_error_mm=originals[phase]['model_error_mm'],
             after_model_error_mm=row.get('model_error_mm'),
             before_max_joint_error_deg=float(np.max(
                 abs(np.rad2deg(np.array(originals[phase]['actual_rad'])
                                - originals[phase]['nominal_rad'])))),
             after_max_joint_error_deg=row.get('max_joint_error_deg'))
        for phase, row in final.items() if phase in originals
    ]


def repeatability(comparisons):
    """Assess the five-trial gate independently for each start and target pose."""
    groups = defaultdict(list)
    for row in comparisons:
        if row['previous_pose'] is not None:
            key = row['previous_pose'] + '_to_' + row['phase'].split('_', 1)[1]
            groups[key].append(row)
    verdicts = {}
    for key, rows in groups.items():
        measured = [row for row in rows if row['after_model_error_mm'] is not None
                    and row['after_max_joint_error_deg'] is not None]
        passes = sum(row['after_model_error_mm'] <= 6.0
                     and row['after_max_joint_error_deg'] <= 0.5 for row in measured)
        verdicts[key] = dict(
            trials=len(rows), measured=len(measured), passed=passes,
            eligible=len(rows) == len(measured) == 5 and passes >= 4,
            position_regressions=sum(row['after_model_error_mm'] >
                                     row['before_model_error_mm'] for row in measured),
        )
    return verdicts


def main():
    """Write a report and optional trial offsets without connecting to ROS."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('journal', type=Path)
    parser.add_argument('urdf', type=Path)
    parser.add_argument('report', type=Path)
    args = parser.parse_args()
    records = [json.loads(line) for line in args.journal.read_text().splitlines()]
    chain = ArmChain(args.urdf.read_text())
    summaries = pose_summaries(records, chain)
    channels = defaultdict(set)
    for row in records:
        if row['kind'] == 'hardware':
            for name, values in row['values'].items():
                channels[name].update(values)
    comparisons = iterative_comparisons(records, summaries)
    report = dict(holds=summaries, correction_rad=candidates(summaries),
                  iterative_comparisons=comparisons, repeatability=repeatability(comparisons),
                  hardware_interfaces={key: sorted(value) for key, value in channels.items()},
                  sequence_complete=any(row['kind'] == 'complete' for row in records))
    args.report.write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    main()
