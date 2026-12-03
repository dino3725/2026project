"""Check candidate integration without loading a model or ROS hardware node."""

import importlib
import sys
import threading
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock

import numpy as np
import pytest
from rclpy.clock import ClockType
from rclpy.time import Time

from vision_pkg.vision_utils import Detection


@pytest.fixture
def module(monkeypatch):
    """Replace only the model dependency; use real ROS message definitions."""
    monkeypatch.setitem(sys.modules, 'ultralytics', SimpleNamespace(YOLO=object))
    module = importlib.import_module('vision_pkg.vision_node')
    yield module
    sys.modules.pop('vision_pkg.vision_node', None)


def fake_node(module, mode, depth):
    """Build a frame-processing context with a translation-only test TF."""
    rgb = SimpleNamespace(header=SimpleNamespace(frame_id='optical'))
    depth_msg = SimpleNamespace(encoding='16UC1')
    bridge = SimpleNamespace(imgmsg_to_cv2=lambda msg, desired_encoding:
                             depth if msg is depth_msg else np.zeros((31, 31, 3)))
    node = SimpleNamespace(
        bridge=bridge, localization_mode=mode, depth_scale=.001,
        depth_window_size=7, camera_frame='optical',
        _intrinsics_lock=threading.Lock(),
        _camera_intrinsics=module.CameraIntrinsics(100., 100., 15., 15.),
        find_target_detection=lambda *_: Detection('coke', .9, 1, 1, 29, 29),
        transform_point_to_base=lambda p, _: (p[0] + .1, p[1], p[2]),
    )
    return node, rgb, depth_msg


@pytest.mark.parametrize('target', ['airpod', 'coke', 'tissue', 'vaseline'])
def test_detection_uses_configured_image_size(module, target):
    """Use 640 for tissue and preserve the full input for other classes."""
    predict = Mock(return_value=[SimpleNamespace(boxes=[])])
    node = SimpleNamespace(
        model=SimpleNamespace(predict=predict),
        confidence_threshold=.5,
        inference_tensor_size=(736, 1280),
        tissue_inference_tensor_size=(640, 640),
    )
    node._predict_detections = module.VisionNode._predict_detections.__get__(node)
    frame = np.zeros((720, 1280, 3), dtype=np.uint8)

    assert module.VisionNode.find_target_detection(node, frame, target) is None

    expected = (640, 640) if target == 'tissue' else (736, 1280)
    assert predict.call_args.kwargs['imgsz'] == expected
    assert predict.call_args.kwargs['source'] is frame


def test_frontend_warms_after_each_image_size_switch(module, monkeypatch):
    """A changed model input must be warm before recognition starts."""
    fake_cuda = SimpleNamespace(is_available=lambda: False)
    monkeypatch.setitem(sys.modules, 'torch', SimpleNamespace(cuda=fake_cuda))
    frontend = importlib.import_module('vision_pkg.vision_node2')
    predict = Mock()
    node = SimpleNamespace(
        model=SimpleNamespace(predict=predict),
        confidence_threshold=.5,
        inference_tensor_size=(736, 1280),
        tissue_inference_tensor_size=(640, 640),
        _inference_warmup_lock=threading.Lock(),
        _last_warmed_inference_size=None,
        get_logger=Mock(return_value=Mock()),
    )

    try:
        frontend.VisionNode2._ensure_inference_warmed_up(node, 'tissue')
        frontend.VisionNode2._ensure_inference_warmed_up(node, 'tissue')
        assert predict.call_count == 1
        assert predict.call_args.kwargs['imgsz'] == (640, 640)
        frontend.VisionNode2._ensure_inference_warmed_up(node, 'coke')
        assert predict.call_count == 2
        assert predict.call_args.kwargs['imgsz'] == (736, 1280)
        frontend.VisionNode2._ensure_inference_warmed_up(node, 'tissue')
        assert predict.call_count == 3
        assert predict.call_args.kwargs['imgsz'] == (640, 640)
    finally:
        sys.modules.pop('vision_pkg.vision_node2', None)


@pytest.mark.parametrize('left,right', [('vaseline', 'coke'), ('airpod', 'tissue')])
@pytest.mark.parametrize('marker', [23, 24])
def test_box_service_votes_only_for_requested_object(module, monkeypatch, left, right, marker):
    """Identify the requested object's marker when both objects are visible."""
    from vision_pkg import box_observation

    monkeypatch.setitem(sys.modules, 'torch', SimpleNamespace())
    frontend = importlib.import_module('vision_pkg.vision_node2')
    monkeypatch.setattr(frontend.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(box_observation, 'box_regions', lambda _: {
        23: (0, 0, 40, 50), 24: (50, 0, 90, 50)})
    target = left if marker == 23 else right
    detections = [Detection(left, .9, 10, 10, 20, 30),
                  Detection(right, .95, 60, 10, 70, 30)]
    node = SimpleNamespace(
        _state_lock=threading.Lock(), _goal_reserved=False, _box_rgb=None,
        _box_frame_condition=MagicMock(), _validate_frame_age=lambda _: False,
        _ensure_inference_warmed_up=Mock(), _predict_detections=Mock(return_value=detections),
        bridge=Mock(), reset_recognition_state=Mock(), get_logger=Mock())
    stamps = iter(range(1, 7))

    def receive_frame(condition, timeout):
        node._box_rgb = SimpleNamespace(header=SimpleNamespace(
            stamp=SimpleNamespace(sec=1, nanosec=next(stamps))))
        return condition()

    node._box_frame_condition.wait_for.side_effect = receive_frame
    try:
        reply = frontend.VisionNode2.observe_target_box(
            node, target, None, SimpleNamespace(success=False, message=''))
        assert reply.success and reply.message == str(marker)
        node._ensure_inference_warmed_up.assert_called_once_with(target)
        assert [c.args[1] for c in node._predict_detections.call_args_list] == [target] * 6
    finally:
        sys.modules.pop('vision_pkg.vision_node2', None)


def test_candidate_propagates_actual_surface_ray_through_tf(module):
    """An offset valid patch changes X; legacy keeps the bounding-box ray."""
    depth = np.zeros((31, 31), dtype=np.uint16)
    depth[8:23, 8:12] = 300
    node, rgb, message = fake_node(module, 'candidate', depth)
    result = module.VisionNode._process_frame(node, rgb, message, 'coke')
    assert result.base_point[0] < .1
    assert 'source=inner' in result.surface_quality
    node.localization_mode = 'legacy'
    old = module.VisionNode._process_frame(node, rgb, message, 'coke')
    assert old.base_point == pytest.approx((.1, 0., .3))


def test_rejected_candidate_never_falls_back_silently_to_legacy(module):
    """Depth ambiguity must remain a failed observation in candidate mode."""
    depth = np.full((31, 31), 800, dtype=np.uint16)
    depth[:, :15] = 300
    node, rgb, message = fake_node(module, 'candidate', depth)
    node.transform_point_to_base = lambda *_: pytest.fail('TF should not be called')
    result = module.VisionNode._process_frame(node, rgb, message, 'coke')
    assert result.base_point is None
    assert result.error == 'ambiguous depth groups'


def test_unavailable_intrinsics_returns_failure(module):
    """No guessed focal lengths may be used when CameraInfo is missing."""
    node, rgb, message = fake_node(
        module, 'candidate', np.full((31, 31), 300, dtype=np.uint16))
    node._camera_intrinsics = None
    result = module.VisionNode._process_frame(node, rgb, message, 'coke')
    assert result.base_point is None
    assert result.error == 'CameraInfo unavailable'


def run_recognition(module, monkeypatch, detections, duplicate_stamps=False, latency=0.,
                    target_class='coke'):
    """Exercise the action loop with a deterministic clock and synthetic images."""
    clock = SimpleNamespace(now=100., index=0)
    monkeypatch.setattr(module, 'time', SimpleNamespace(
        monotonic=lambda: clock.now,
        sleep=lambda duration: setattr(clock, 'now', clock.now + duration)))
    monkeypatch.setattr(module.rclpy, 'ok', lambda: True)
    outcome = SimpleNamespace(succeeded=False, aborted=False, finished_at=None)
    goal = SimpleNamespace(
        is_cancel_requested=False,
        succeed=lambda: setattr(outcome, 'succeeded', True),
        abort=lambda: setattr(outcome, 'aborted', True))

    def wait(*args, **kwargs):
        clock.now += .1
        if clock.index >= len(detections):
            return None
        clock.index += 1
        stamp = 100.1 if duplicate_stamps else clock.now
        msg = SimpleNamespace(header=SimpleNamespace(
            stamp=Time(nanoseconds=round(stamp * 1e9)).to_msg()))
        return clock.index, msg, msg

    def process(*args):
        clock.now += latency
        detected = detections[clock.index - 1]
        return SimpleNamespace(
            detection=SimpleNamespace(confidence=.9) if detected else None,
            base_point=(.1, 0., .3) if detected else None,
            error='' if detected else 'target not detected', surface_quality='')

    def success(values):
        outcome.finished_at = clock.now
        return values

    def noop(*args, **kwargs):
        return None

    node = SimpleNamespace(
        localization_mode='candidate', stable_detection_duration=.3,
        tissue_stable_detection_duration=.1,
        localization_max_gap_sec=.5, localization_max_spread_m=.01,
        min_valid_samples=3, max_inference_rate_hz=100., recognition_timeout=2.,
        max_frame_age=.5, get_clock=lambda: SimpleNamespace(
            now=lambda: Time(nanoseconds=round(clock.now * 1e9),
                             clock_type=ClockType.ROS_TIME)),
        _wait_for_new_frame=wait, _process_frame=process,
        _record_observation=noop, _publish_feedback=noop, _log_frame_error=noop,
        _log_observation=noop, _log_final_point=noop, publish_debug_image=noop,
        _camera_stream_is_stale=lambda now: True,
        _success_result=success, _failure_result=lambda reason: reason)
    node._validate_frame_age = lambda msg: module.VisionNode._validate_frame_age(node, msg)
    node._required_stable_duration = lambda target: (
        module.VisionNode._required_stable_duration(node, target))
    result = module.VisionNode._run_recognition(node, goal, target_class)
    return outcome, result


def test_tissue_uses_own_stability_duration_in_action(module, monkeypatch):
    """Tissue can finish sooner while other targets keep the common duration."""
    tissue, _ = run_recognition(
        module, monkeypatch, [True] * 8, target_class='tissue')
    coke, _ = run_recognition(
        module, monkeypatch, [True] * 8, target_class='coke')
    assert tissue.succeeded and coke.succeeded
    assert tissue.finished_at < coke.finished_at


def test_action_restarts_stability_after_brief_detection_loss(module, monkeypatch):
    """Old pre-loss samples cannot complete the next detection immediately."""
    outcome, result = run_recognition(
        module, monkeypatch, [True, True, False] + [True] * 8)
    assert outcome.succeeded
    assert outcome.finished_at >= 100.7
    assert result == pytest.approx((.1, 0., .3, .9))


def test_action_duplicate_images_do_not_accumulate_evidence(module, monkeypatch):
    """New callback sequence numbers cannot make repeated images independent."""
    outcome, _ = run_recognition(module, monkeypatch, [True] * 12, duplicate_stamps=True)
    assert not outcome.succeeded
    assert outcome.aborted


def test_action_rejects_images_that_age_during_inference(module, monkeypatch):
    """A fresh input can be too old when the result becomes available."""
    outcome, _ = run_recognition(module, monkeypatch, [True] * 12, latency=.6)
    assert not outcome.succeeded
    assert outcome.aborted


def test_candidate_transforms_at_depth_time(module):
    """An aligned depth point uses the depth acquisition pose, not RGB time."""
    node, rgb, depth = fake_node(module, 'candidate', np.full((31, 31), 300, np.uint16))
    used = []
    node.transform_point_to_base = lambda p, msg: used.append(msg) or p
    module.VisionNode._process_frame(node, rgb, depth, 'coke')
    assert used == [depth]
