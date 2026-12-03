"""Check planar correction direction and yaw wrapping."""

import math
from types import SimpleNamespace

import cv2
from cv_bridge import CvBridge
import numpy as np
from rclpy.clock import ClockType
from rclpy.time import Time
from scipy.spatial.transform import Rotation

import pytest

from pickup_marker import MARKER_SIDE_M, MarkerObserver, compose, correction


def test_correction_recovers_desired_base_pose():
    """A fixed marker yields the full base offset, including yaw."""
    reference = (.36, -.05, math.pi)
    desired = (.05, -.02, .12)
    observed = compose(desired, reference)
    assert correction(observed, reference) == pytest.approx(desired)
    assert correction(reference, reference) == pytest.approx((0., 0., 0.))


@pytest.mark.parametrize('marker_id', [23, 24])
def test_marker_image_estimate_in_base_frame(marker_id):
    """A rendered marker is decoded and transformed at its image timestamp."""
    ns = SimpleNamespace
    observer = object.__new__(MarkerObserver)
    stamp = Time(seconds=5).to_msg()
    camera = np.array([[615., 0, 320], [0, 615, 240], [0, 0, 1]])
    observer.info = ns(header=ns(frame_id='camera'), width=640, height=480,
                       distortion_model='plumb_bob', k=camera.ravel(), d=[0.] * 5)
    transform = ns(rotation=ns(x=-.5, y=.5, z=-.5, w=.5),
                   translation=ns(x=0., y=0., z=0.))
    observer.node = ns(
        get_clock=lambda: ns(now=lambda: Time(seconds=5.15, clock_type=ClockType.ROS_TIME)),
        tf_buffer=ns(lookup_transform=lambda *args: ns(transform=transform)))
    observer.bridge = CvBridge()
    observer.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    observer.detector = None
    half = MARKER_SIDE_M / 2
    square = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]])
    rotation = Rotation.from_euler('xyz', [math.pi, .12, 0.]).as_rotvec()
    pixels, _ = cv2.projectPoints(square, rotation, np.array([.03, 0., .4]),
                                  camera, np.zeros(5))
    if hasattr(cv2.aruco, 'generateImageMarker'):
        marker = cv2.aruco.generateImageMarker(observer.dictionary, marker_id, 240)
    else:
        marker = cv2.aruco.drawMarker(observer.dictionary, marker_id, 240)
    placement = cv2.getPerspectiveTransform(
        np.float32([[0, 0], [239, 0], [239, 239], [0, 239]]),
        pixels.reshape(4, 2).astype(np.float32))
    image = observer.bridge.cv2_to_imgmsg(
        cv2.warpPerspective(marker, placement, (640, 480), borderValue=255), 'mono8')
    image.header.frame_id = 'camera'
    image.header.stamp = stamp
    assert observer.estimate(image, 47 - marker_id) is None
    pose = observer.estimate(image, marker_id)
    assert pose is not None
    assert pose[:2] == pytest.approx((.4, -.03), abs=.01)


def test_object_shift_is_in_base_frame_and_bounded():
    from pickup_marker import object_shift
    target = (.27, .01, .15)
    limits = (.025, .065, .04)
    assert object_shift((.31, -.01, .155), target, *limits) == pytest.approx((.04, -.02, 0))
    assert object_shift((.28, .01, .155), target, *limits) is None
    for observed in ((.35, .01, .15), (.27, .01, .21), (math.nan, .01, .15)):
        with pytest.raises(ValueError):
            object_shift(observed, target, *limits)


def test_marker_uses_five_distinct_exposures_with_available_transforms(monkeypatch):
    """A newer frame waiting for TF must not displace a usable exposure."""
    from collections import deque
    from threading import Lock
    import pickup_marker

    observer = object.__new__(MarkerObserver)
    observer.images = deque(maxlen=16)
    now = [10.]
    monkeypatch.setattr(pickup_marker.time, 'monotonic', lambda: now[0])

    def append_pair(*unused):
        now[0] += .07
        stamp = int(now[0] * 1000)
        for offset in (0, 1):
            msg = SimpleNamespace(header=SimpleNamespace(
                stamp=Time(nanoseconds=(stamp * 2 + offset) * 1000000).to_msg(),
                frame_id='camera'))
            observer.images.append((now[0] - .15, msg))

    ready = lambda base, frame, stamp: (stamp.nanoseconds // 1000000) % 2 == 0
    observer.node = SimpleNamespace(_lock=Lock(), _ensure_active=lambda op: None,
                                    _sleep_cancelable=append_pair,
                                    tf_buffer=SimpleNamespace(can_transform=ready))
    accepted = []
    def estimate(msg, marker_id):
        accepted.append(Time.from_msg(msg.header.stamp).nanoseconds)
        return (.4, .02, math.pi)
    observer.estimate = estimate
    append_pair()
    assert observer.observe(1, 23) == pytest.approx((.4, .02, math.pi))
    assert len(set(accepted)) == 5
