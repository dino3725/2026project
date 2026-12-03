"""Check what the B parking costmap receives from the depth camera."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from sensor_msgs.msg import CameraInfo, Image
from sensor_msgs_py.point_cloud2 import read_points_numpy

from dock_depth import DockDepth


def camera_inputs():
    node = Mock()
    node.get_clock.return_value.now.return_value.nanoseconds = 1_100_000_000
    projector = DockDepth(node)
    image = Image(width=120, height=90, encoding='16UC1', step=240)
    pixels = np.full((90, 120), 800, dtype='<u2')
    pixels[0, 0] = 0
    image.data = pixels.tobytes()
    image.header.frame_id = 'color_optical'
    image.header.stamp.sec = 1
    info = CameraInfo(width=120, height=90, header=image.header)
    info.k = [100., 0., 60., 0., 100., 48., 0., 0., 1.]
    projector.on_info(info)
    return projector, image


def test_cloud_has_calibrated_metric_coordinates_and_original_exposure():
    projector, image = camera_inputs()
    projector.on_depth(image)
    cloud = projector.publisher.publish.call_args.args[0]
    assert cloud.width == 299 and cloud.header == image.header
    points = read_points_numpy(cloud, field_names=['x', 'y', 'z'])
    np.testing.assert_allclose(points[0], [-.432, -.384, .8], atol=1e-6)
    assert projector.received > 0.


def test_stale_or_unregistered_image_cannot_refresh_parking_watchdog():
    projector, image = camera_inputs()
    image.header.stamp.sec = 0
    projector.on_depth(image)
    assert projector.last_input > 0.
    assert projector.last_frame_status == 'image age 1100 ms'
    image.header.stamp.sec = 1
    image.header.frame_id = 'another_frame'
    projector.info = SimpleNamespace(width=120, height=90, header=SimpleNamespace(frame_id='color_optical'))
    projector.on_depth(image)
    assert projector.received == 0.
    assert projector.last_frame_status == 'missing or incompatible camera calibration'
    projector.publisher.publish.assert_not_called()
