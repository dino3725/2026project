"""Regression cases for the B parking scan consensus."""

import math

import pytest

from pickup_localization import confirmed_scan_pose


@pytest.mark.parametrize('near,saved,expect_straight', [
    ((.365076, .049966, -.004642), (.319746, -.004652, -.029260), True),
    ((.355420, .093931, .000361), (.330277, -.029745, -.031095), False),
    ((.378907, .061360, -.024989), (.315070, -.004128, -.038674), True),
    ((.359311, .065782, -.014252), (.302086, -.004859, -.017494), True),
])
def test_dec03_a_entry_replay_on_static_mask(near, saved, expect_straight):
    """Reconstruct four parked snapshots; the live layered costmaps were not logged."""
    from pathlib import Path
    import cv2
    import numpy as np
    import yaml
    from pickup_localization import parking_entry_candidates, clear_parking_entry, move_footprint
    from pickup_marker import correction

    maps = Path(__file__).resolve().parents[2] / 'maps'
    meta = yaml.safe_load((maps / 'lab_remap_01_keepout.yaml').read_text())
    pixels = cv2.imread(str(maps / meta['image']), cv2.IMREAD_GRAYSCALE)
    grid = np.where(pixels[::-1] < 128, 254, 0).astype(np.uint8)
    axle = correction((3.067397, 2.720645, 1.606989), saved)
    home = [(.115, .27), (-.28, .27), (-.28, -.27), (.115, -.27)]
    corners = move_footprint(home, (0., 0., 0.), axle)
    def clear(target):
        return clear_parking_entry(grid, meta['resolution'], meta['origin'][:2], corners, axle, target)
    assert not clear(near)
    options = parking_entry_candidates(saved, near, near)
    assert any(clear(pose) for _, pose in options) == expect_straight


def test_a_entry_uses_marker_lateral_only_with_agreeing_views():
    from pickup_localization import parking_entry_candidates

    saved = (.30, 0., 0.)
    near = (.36, .065, -.014)
    assert parking_entry_candidates(saved, near, near)[0] == ('marker', near)
    assert parking_entry_candidates(saved, near, (.31, -.02, 0.)) == [
        ('registered line, marker range', (.36, 0., 0.)), ('registered', saved)]
    assert parking_entry_candidates(saved, None, None) == [('registered', saved)]


def reports():
    poses = [(3.4722, 2.6471, 1.6019), (3.4890, 2.6447, 1.6112),
             (3.5063, 2.6350, 1.5998)]
    return [{'best': dict(x=x, y=y, yaw=a, score_m=.02), 'scan_stamp_ns': i + 1,
             'independent_search_agreement': 3} for i, (x, y, a) in enumerate(poses)]


def test_b_real_stopped_scans_detect_bias_and_preserve_heading_wrap():
    data = reports()
    p = confirmed_scan_pose(data, (3.5769, 2.6833, 1.6136))
    assert p == pytest.approx((3.4890, 2.6447, 1.6019))
    for report, yaw in zip(data, (math.pi - .01, -math.pi, -math.pi + .01)):
        report['best']['yaw'] = yaw
    assert confirmed_scan_pose(data, (3.5769, 2.6833, math.pi))[2] == pytest.approx(math.pi)


@pytest.mark.parametrize('change', [
    {'scan_stamp_ns': 1}, {'independent_search_agreement': 1},
    {'x': 3.25}, {'x': 3.54}, {'yaw': 1.69}, {'score_m': .08}, {'y': float('nan')}])
def test_reject_duplicate_unreliable_or_inconsistent_scan(change):
    data = reports()
    target = data[-1] if next(iter(change)) in data[-1] else data[-1]['best']
    target.update(change)
    with pytest.raises(ValueError):
        confirmed_scan_pose(data, (3.5769, 2.6833, 1.6136))


def test_square_b_parking_locks_to_registered_arrival_circle():
    from pickup_localization import b_parking_step

    target = (0., 0., 0.)
    kind, amount = b_parking_step((-.30, .065, 0.), target)
    assert kind == 'spin' and -.48 <= amount < 0.
    assert b_parking_step((-.15, 0., 0.), target) == pytest.approx(('advance', .045))
    assert b_parking_step((-.028, .01, .01), target)[0] == 'done'
    assert b_parking_step((-.041, 0., 0.), target)[0] == 'advance'
    assert b_parking_step((-.03, .01, -.2), target)[0] == 'spin'
    assert b_parking_step((-.10, .05, 0.), target) == pytest.approx(('back_up', .14))

def test_replay_near_box_squares_before_short_advance():
    from pickup_localization import b_parking_step

    target = (0., 0., 0.)
    kind, amount = b_parking_step((-.163, .008, -.188), target)
    assert kind == 'spin' and amount == pytest.approx(.188)
    assert b_parking_step((-.163, .008, .01), target) == ('advance', .045)


@pytest.mark.parametrize('left,allowed', [(.017, True), (.09, False)])
def test_resume_requires_parked_scans_in_original_b_corridor(left, allowed):
    from pickup_localization import b_resume_seed

    data = [{'scan_stamp_ns': i, 'independent_search_agreement': 3,
             'best': {'x': -.15, 'y': left, 'yaw': -.19, 'score_m': .02}} for i in range(3)]
    if allowed:
        assert b_resume_seed(data, (-.15, 0., 0.), (0., 0., 0.)) == (-.15, left, -.19)
    else:
        with pytest.raises(ValueError):
            b_resume_seed(data, (-.15, 0., 0.), (0., 0., 0.))


def test_last_centimeters_follow_the_registered_radial_tolerance():
    from pickup_localization import b_parking_step

    target = (0., 0., 0.)
    kind, distance = b_parking_step((-.0447, .0271, -.003), target)
    assert kind == 'advance' and distance == pytest.approx(.0167)
    assert b_parking_step((-.028, .0271, -.003), target)[0] == 'done'
    assert b_parking_step((-.0447, .0355, -.003), target)[0] == 'back_up'


def test_distant_oblique_staging_uses_map_then_switches_to_parking_reference():
    from pickup_localization import near_b_reference

    b = (3.580114, 2.808877, 1.614272)
    assert not near_b_reference((3.5796, 2.4937, 1.0284), b)
    assert near_b_reference((3.5645, 2.6701, 1.4336), b)


def test_left_approach_corrects_early_and_centered_stop_spares_box_clearance():
    from pickup_localization import b_parking_step

    target = (0., 0., 0.)
    kind, rotation = b_parking_step((-.225, .021, 0.), target)
    assert kind == 'spin'
    assert rotation == pytest.approx(math.atan2(-.036, .09))
    kind, distance = b_parking_step((-.058, .021, 0.), target)
    assert kind == 'advance'
    assert math.hypot(-.058 + distance, .021) == pytest.approx(.037)
    assert distance < .030


def test_square_reference_corrects_lateral_error_away_from_fixed_box():
    from pickup_localization import b_centerline_actions

    target = (0., 0., 0.)
    assert b_centerline_actions((-.159, .002, -.398), target) == (('spin', .398),)
    for left in (-.03, .03):
        steer, advance, square = b_centerline_actions((-.24, left, 0.), target)
        assert left + advance[1] * math.sin(steer[1]) == pytest.approx(-.010)
        assert -.24 + advance[1] * math.cos(steer[1]) == pytest.approx(-.145)
        assert steer[1] + square[1] == pytest.approx(0.)
    assert b_centerline_actions((-.037, .024, -.029), target) == (('back_up', .15),)
    steer, advance, square = b_centerline_actions((-.163, .013, -.0349), target)
    heading = -.0349 + steer[1]
    assert -.163 + advance[1] * math.cos(heading) == pytest.approx(-.13)
    predicted_left = .013 + advance[1] * math.sin(heading)
    assert -.010 <= predicted_left < 0.
    assert heading + square[1] == pytest.approx(0.)
    steer, advance, square = b_centerline_actions((-.26, .115, 0.), target)
    assert steer == ('spin', -.48) and advance[1] > 0. and square == ('spin', .48)
    assert b_centerline_actions((-.034, 0., 0.), target) == ()


def test_nearly_centered_stopped_pose_has_a_short_straight_route_into_b():
    from pickup_localization import b_centerline_actions

    target = (0., 0., 0.)
    assert b_centerline_actions((-.136, .003, .012), target) == (('advance', .045),)
    assert b_centerline_actions((-.136, -.00075, .0084), target) == (('advance', .045),)
    assert b_centerline_actions((-.148, .009, -.0063), target) == (('advance', .020),)
    assert b_centerline_actions((-.146, .009, .0052), target) == (('advance', .020),)
    assert b_centerline_actions((-.136, .003, .08), target)[0][0] == 'spin'
    assert b_centerline_actions((-.041, .004, 0.), target)[0][1] < .006
    for forward, left, heading in [(-.038, .013, .022), (-.043, .014, .019)]:
        ((kind, distance),) = b_centerline_actions((forward, left, heading), target)
        assert kind == 'advance' and 0. < distance < .010
        assert math.hypot(forward + distance, left) == pytest.approx(.037)
    assert b_centerline_actions((-.036, .004, 0.), target) == ()


@pytest.mark.parametrize('pose,allowed', [
    ((-.143, .027, -.002), True), ((-.143, .058, 0.), False),
    ((-.143, .027, .20), False), ((-.26, .027, 0.), False)])
def test_one_more_centerline_pass_requires_measured_progress(pose, allowed):
    from pickup_localization import b_repeat_correction

    assert b_repeat_correction((-.135, .066, 0.), pose, (0., 0., 0.)) == allowed


def test_short_step_if_only_planning_reserve_is_missed():
    from pickup_localization import b_centerline_actions

    assert b_centerline_actions((-.107, .0104, .0122), (0., 0., 0.)) == (('advance', .020),)
    assert b_centerline_actions((-.107, .03, .0122), (0., 0., 0.))[0][0] == 'back_up'


def test_swept_footprint_checks_entire_cells_and_final_pose():
    import numpy as np
    from pickup_localization import clear_forward_footprint

    cells = np.zeros((50, 50), dtype=np.uint8)
    corners = [(0.11, 0.26), (-0.27, 0.26), (-0.27, -0.26), (0.11, -0.26)]
    def clear(d):
        return clear_forward_footprint(cells, .025, (-.5, -.5), corners, 0., d)

    assert clear(.03)
    cells[20, 25] = 254  # Near edge at x=0.125; center is still outside the endpoint.
    assert clear(.010)
    assert not clear(.020)
    cells[20, 25] = 255
    assert not clear(.020)


@pytest.mark.parametrize('layer,cost', [('global', 254), ('local', 255)])
def test_b_inflation_accepts_exact_goal_or_smallest_clear_setback(layer, cost):
    import numpy as np
    from pickup_localization import inflated_parking_entry, move_footprint

    # Same physical lane, with map +x pointing along odom +y.
    map_pose, odom_pose = (0., 0., 0.), (.10, .05, math.pi/2)
    home = [(.115, .27), (-.28, .27), (-.28, -.27), (.115, -.27)]
    corners = move_footprint(home, map_pose, odom_pose)
    target = (.30, 0., 0.)
    global_cells = np.full((100, 100), 253, dtype=np.uint8)
    local_cells = global_cells.copy()
    def choose():
        return inflated_parking_entry((global_cells, .025, (-.80, -.80)),
                                      (local_cells, .025, (-.80, -.80)),
                                      map_pose, odom_pose, corners, target, target)

    assert choose() == (target, 0.)
    if layer == 'global':
        global_cells[:, 48] = cost   # Barrier near edge at map x=.40.
    else:
        local_cells[50, :] = cost    # Barrier near edge at odom y=.45.
    entry, setback = choose()
    assert .015 <= setback <= .020
    assert entry == pytest.approx((.30 - setback, 0., 0.))
    if layer == 'global':
        global_cells[:, 46] = cost
    else:
        local_cells[48, :] = cost
    assert choose() is None


@pytest.mark.parametrize('distance,cell_x', [(.37, .45), (-.12, -.37)])
def test_full_straight_leg_rejects_an_obstacle_beyond_old_step(distance, cell_x):
    import math
    import numpy as np
    from pickup_localization import clear_forward_footprint

    grid = np.zeros((100, 100), dtype=np.uint8)
    corners = [(.11, .26), (-.28, .26), (-.28, -.36), (.11, -.36)]
    heading = math.pi if distance < 0. else 0.

    def clear(travel):
        return clear_forward_footprint(grid, .025, (-1., -1.), corners, heading, travel)

    assert clear(abs(distance))
    grid[40, int((1 + cell_x) / .025)] = 255
    assert clear(.045) and not clear(abs(distance))


@pytest.mark.parametrize('pose', [(.15, .026, 0.), (.15, 0., .11), (.40, 0., 0.), (-.02, 0., 0.)])
def test_straight_leg_rejects_drift_overshoot_and_wrong_direction(pose):
    from pickup_localization import straight_progress
    with pytest.raises(RuntimeError, match='corridor'):
        straight_progress((0., 0., 0.), pose, .36)
