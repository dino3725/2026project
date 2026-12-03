"""Estimate a fixed pickup marker in the base frame and compute planar correction."""

from collections import deque
import math
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
from rclpy.time import Time
from scipy.spatial.transform import Rotation


MARKER_ID = 23
MARKER_SIDE_M = 0.06


class MarkerUnavailable(RuntimeError):
    """The stopped camera could not obtain a repeatable pose for the desired ID."""


def wrap(angle):
    """Normalize a yaw difference."""
    return math.atan2(math.sin(angle), math.cos(angle))


def compose(a, b):
    """Compose two planar poses."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c*b[0] - s*b[1], a[1] + s*b[0] + c*b[1], wrap(a[2]+b[2])


def correction(observed, reference):
    """Find the desired base pose relative to the currently stopped base."""
    c, s = math.cos(reference[2]), math.sin(reference[2])
    inverse = (-c*reference[0]-s*reference[1], s*reference[0]-c*reference[1], -reference[2])
    return compose(observed, inverse)


class MarkerObserver:
    """Record fresh image samples and transform detections at exposure time."""

    def __init__(self, node):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image

        self.node = node
        self.images = deque(maxlen=16)
        self.info = None
        self.bridge = CvBridge()
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector = (cv2.aruco.ArucoDetector(self.dictionary)
                         if hasattr(cv2.aruco, 'ArucoDetector') else None)
        prefix = '/realsense/d435i/color/'
        self.image_subscription = node.create_subscription(
            Image, prefix+'image_raw', self.receive_image, qos_profile_sensor_data,
            callback_group=node.callback_group)
        self.info_subscription = node.create_subscription(
            CameraInfo, prefix+'camera_info', self.receive_info, qos_profile_sensor_data,
            callback_group=node.callback_group)

    def close(self):
        """Stop receiving RGB frames when the departure observation is complete."""
        self.node.destroy_subscription(self.image_subscription)
        self.node.destroy_subscription(self.info_subscription)
        with self.node._lock:
            self.images.clear()

    def receive_image(self, message):
        with self.node._lock:
            self.images.append((time.monotonic(), message))

    def receive_info(self, message):
        self.info = message

    def estimate(self, message, marker_id=MARKER_ID):
        info = self.info
        stamp = Time.from_msg(message.header.stamp)
        age = (self.node.get_clock().now() - stamp).nanoseconds / 1e9
        if (info is None or not 0 <= age < .5 or info.header.frame_id != message.header.frame_id
                or (info.width, info.height) != (message.width, message.height)
                or info.distortion_model not in ('plumb_bob', 'rational_polynomial')
                or info.k[0] <= 0 or info.k[4] <= 0):
            return None
        gray = self.bridge.imgmsg_to_cv2(message, desired_encoding='mono8')
        if self.detector is None:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary)
        else:
            corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None or np.count_nonzero(ids == marker_id) != 1:
            return None
        pixels = corners[int(np.flatnonzero(ids.ravel() == marker_id)[0])].reshape(4, 2)
        if min(np.linalg.norm(pixels-np.roll(pixels, 1, axis=0), axis=1)) < 32:
            return None
        pixels = cv2.cornerSubPix(
            gray, pixels, (3, 3), (-1, -1),
            (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 25, .01))
        half = MARKER_SIDE_M/2
        square = np.array([[-half, half, 0], [half, half, 0],
                           [half, -half, 0], [-half, -half, 0]])
        camera = np.asarray(info.k).reshape(3, 3)
        distortion = np.asarray(info.d)
        success, rot, trans = cv2.solvePnP(
            square, pixels, camera, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not success or not .12 <= float(trans[2, 0]) <= 1.2:
            return None
        projected, _ = cv2.projectPoints(square, rot, trans, camera, distortion)
        if np.max(np.linalg.norm(projected.reshape(4, 2)-pixels, axis=1)) > 2.5:
            return None
        tf = self.node.tf_buffer.lookup_transform('base_link', message.header.frame_id, stamp)
        q, p = tf.transform.rotation, tf.transform.translation
        camera_rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
        position = camera_rotation.apply(trans.ravel()) + [p.x, p.y, p.z]
        normal = camera_rotation.apply(cv2.Rodrigues(rot)[0][:, 2])
        if math.hypot(*normal[:2]) < .85 or not np.isfinite(position).all():
            return None
        return float(position[0]), float(position[1]), math.atan2(normal[1], normal[0])

    def observe(self, operation_id, marker_id=MARKER_ID):
        """Require five recent and mutually consistent observations."""
        from tf2_ros import TransformException

        seen_ns, samples = -1, []
        last_valid = 0.0
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            self.node._ensure_active(operation_id)
            # Allow the arm TF at the exposure stamp to reach the buffer.
            with self.node._lock:
                frames = self.images.copy()
            now = time.monotonic()
            if now - last_valid > .5:
                samples.clear()
            image = None
            for arrived, msg in reversed(frames):
                stamp = Time.from_msg(msg.header.stamp)
                if (.10 <= now - arrived <= .45 and stamp.nanoseconds > seen_ns
                        and self.node.tf_buffer.can_transform('base_link', msg.header.frame_id, stamp)):
                    image = msg
                    seen_ns = stamp.nanoseconds
                    break
            if image is not None:
                try:
                    sample = self.estimate(image, marker_id)
                except (TransformException, cv2.error):
                    sample = None
                if sample is None:
                    samples.clear()
                else:
                    if samples and (math.dist(sample[:2], samples[0][:2]) > .015
                                    or abs(wrap(sample[2]-samples[0][2])) > .07):
                        samples.clear()
                    last_valid = now
                    samples.append(sample)
                    if len(samples) == 5:
                        return (
                            float(np.mean([item[0] for item in samples])),
                            float(np.mean([item[1] for item in samples])),
                            math.atan2(sum(math.sin(item[2]) for item in samples),
                                       sum(math.cos(item[2]) for item in samples)))
            self.node._sleep_cancelable(.06, operation_id)
        raise MarkerUnavailable(f'ArUco ID {marker_id} pose not stable or not visible')


def object_shift(point, taught, tolerance, max_xy, max_z):
    """Compute one translation in the stopped base frame from a repeatable can surface."""
    if (len(point) != 3 or len(taught) != 3 or not all(map(math.isfinite, (*point, *taught)))
            or not (0 < tolerance < max_xy) or not max_z > 0):
        raise ValueError('Invalid pickup object alignment data')
    dx, dy, dz = (a - b for a, b in zip(point, taught))
    distance = math.hypot(dx, dy)
    if abs(dz) > max_z or distance > max_xy:
        raise ValueError(f'Can outside taught correction range: xy={distance:.3f}, z={dz:+.3f} m')
    return None if distance <= tolerance else (dx, dy, 0.)
