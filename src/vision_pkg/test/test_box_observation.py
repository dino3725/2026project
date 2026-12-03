"""Check marker association and voting without a model or camera."""

from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from vision_pkg import box_observation as box


def test_crop_search_precedes_marker_read(monkeypatch):
    """Recover a full-image miss with a tile and associate it with the only visible ID."""
    image = np.zeros((90, 150, 3), dtype=np.uint8)
    image[0, 50] = 1
    events = []

    def markers(frame):
        events.append('markers')
        assert frame is image
        return {24: (55, 0, 95, 55)}

    def detect(frame):
        events.append('YOLO')
        if frame[0, 0, 0]:
            return [SimpleNamespace(x1=10., x2=30., y1=5., y2=20.)]
        return []

    monkeypatch.setattr(box, 'box_regions', markers)
    assert box.observe_frame(image, detect) == (24, 'crop')
    assert events == ['YOLO'] * 5 + ['markers']


@pytest.mark.parametrize('regions,expected', [
    ({23: (10, 10, 40, 60)}, (23, 'full')),
    ({24: (80, 10, 120, 70)}, (None, 'target_without_marker')),
    ({}, (None, 'target_without_marker')),
    ({23: (10, 10, 40, 60), 24: (0, 0, 50, 60)}, (None, 'ambiguous')),
])
def test_full_detection_precedes_association(monkeypatch, regions, expected):
    """The marker must belong to the detected can even when exactly one is visible."""
    events = []
    target = SimpleNamespace(x1=15., x2=35., y2=30.)
    monkeypatch.setattr(box, 'box_regions', lambda frame: events.append('markers') or regions)

    def detect(frame):
        events.append('YOLO')
        return [target]

    assert box.observe_frame(np.zeros((90, 150, 3)), detect) == expected
    assert events == ['YOLO', 'markers']


@pytest.mark.parametrize('marker_id', [23, 24])
def test_single_visible_marker_identifies_its_can(marker_id):
    """Use the real ArUco decoder with the other box entirely outside the image."""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if hasattr(cv2.aruco, 'generateImageMarker'):
        marker = cv2.aruco.generateImageMarker(dictionary, marker_id, 60)
    else:
        marker = cv2.aruco.drawMarker(dictionary, marker_id, 60)
    image = np.full((300, 500, 3), 255, dtype=np.uint8)
    image[170:230, 180:240] = marker[:, :, None]
    can = SimpleNamespace(x1=180., x2=240., y2=150.)
    assert box.observe_frame(image, lambda frame: [can]) == (marker_id, 'full')


def test_no_can_leaves_the_destination_unset(monkeypatch):
    """Skip marker association if neither full-frame nor tile inference finds a can."""
    monkeypatch.setattr(box, 'box_regions', lambda _: pytest.fail('unexpected marker read'))
    assert box.observe_frame(np.zeros((90, 150, 3)), lambda _: []) == (None, 'no_target')


@pytest.mark.parametrize('votes,expected', [
    ([23, 23, 23, 23, 'target_without_marker', 'no_target'], 23),
    ([24, 24, 24, 24, 24, 'ambiguous'], None),
    ([23, 24, 23, 23, 23, 23], None), ([24, 24, 24], None),
])
def test_vote_rejects_insufficient_or_conflicting_support(votes, expected):
    """Repeated detections must agree on one box."""
    assert box.box_decision(votes) == expected
