"""Publish sparse depth returns for the low boxes in the empty-arm B parking trial."""

from array import array
import time

import numpy as np
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField


class DockDepth:
    def __init__(self, node):
        self.node = node
        self.info = None
        self.received = 0.
        self.last_attempt = 0.
        self.last_input = 0.
        self.last_frame_status = 'waiting for depth'
        self.publisher = node.create_publisher(
            PointCloud2, '/navigation/home_depth_obstacles', qos_profile_sensor_data)
        prefix = '/realsense/d435i/'
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.group = MutuallyExclusiveCallbackGroup()
        self.fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                       for i, name in enumerate(('x', 'y', 'z'))]
        node.create_subscription(CameraInfo, prefix + 'color/camera_info', self.on_info,
                                 latest, callback_group=self.group)
        node.create_subscription(Image, prefix + 'aligned_depth_to_color/image_raw', self.on_depth,
                                 latest, callback_group=self.group)

    def on_info(self, message):
        self.info = message

    def on_depth(self, message):
        now = time.monotonic()
        self.last_input = now
        if now - self.last_attempt < .15:
            return
        info = self.info
        if (info is None or message.encoding != '16UC1' or info.width != message.width
                or info.height != message.height or info.header.frame_id != message.header.frame_id
                or info.k[0] <= 0 or info.k[4] <= 0):
            self.last_frame_status = 'missing or incompatible camera calibration'
            return
        stamp = message.header.stamp
        age = self.node.get_clock().now().nanoseconds - (stamp.sec * 10**9 + stamp.nanosec)
        if not 0 <= age <= 400_000_000:
            self.last_frame_status = f'image age {age / 1e6:.0f} ms'
            return
        values = np.ndarray((message.height, message.width), buffer=message.data,
                            dtype='>u2' if message.is_bigendian else '<u2',
                            strides=(message.step, 2))[::6, ::6]
        y, x = np.where((values >= 100) & (values <= 1800))
        if len(x) < 100:
            self.last_frame_status = f'only {len(x)} valid depth returns'
            return
        z = values[y, x] * .001
        points = np.column_stack(((6*x - info.k[2])*z/info.k[0],
                                  (6*y - info.k[5])*z/info.k[4], z)).astype(np.float32)
        cloud = PointCloud2(header=message.header, height=1, width=len(points),
                            fields=self.fields, point_step=12, row_step=12*len(points),
                            is_dense=True)
        payload = array('B')
        payload.frombytes(points.astype('<f4', copy=False).tobytes())
        cloud.data = payload
        self.publisher.publish(cloud)
        self.last_attempt = now
        self.received = now
        self.last_frame_status = 'published'
