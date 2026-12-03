"""Manual driving with voice-queued coke pickup for the one-take demonstration."""

import time

from control_pkg.command_protocol import FETCH_ACTION, validate_voice_command
from control_pkg.control_node import ControlNode, OperationCancelled
from control_pkg.task_state import TaskState
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_srvs.srv import Trigger


class ManualDemoControl(ControlNode):
    """Keep navigation with the operator and run perception and grasp on demand."""

    def __init__(self):
        self.still_since = None
        self.last_odom = 0.
        self.centered_at = 0.
        super().__init__()
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.box_client = self.create_client(Trigger, '/vision/observe_coke_box',
                                             callback_group=self.callback_group)

    def on_odom(self, msg):
        now = time.monotonic()
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
        v = msg.twist.twist
        with self._lock:
            if (0 <= age <= .5 and abs(v.linear.x) <= .005 and abs(v.angular.z) <= .015):
                if self.still_since is None or now - self.last_odom > .5:
                    self.still_since = now
            else:
                self.still_since = None
            self.last_odom = now

    def parked(self):
        now = time.monotonic()
        return (self.still_since is not None and now - self.still_since >= .4
                and now - self.last_odom < .5 and now - self.centered_at < .3)

    def command_callback(self, msg):
        decision = validate_voice_command(msg.action, msg.target_class, ('coke',))
        if decision.action != FETCH_ACTION:
            return super().command_callback(msg)
        with self._lock:
            accepted = decision.accepted and self.state == TaskState.IDLE
            if accepted:
                self.current_target_class = 'coke'
                self._publish_target()
                self._set_state(TaskState.MANUAL_TO_PICKUP)
                self._restore_state_authority()
                reason = '콜라 요청 접수. 확인 위치에서 LB, 상자 앞에서 A를 누르세요.'
                self.get_logger().info(f'촬영 | {reason}')
            elif decision.accepted:
                reason = '작업 중입니다.'
            else:
                reason = decision.message
            self._publish_command_status(accepted, decision.action, decision.target_class, reason)

    def joy_callback(self, msg):
        with self._lock:
            self.centered_at = (time.monotonic() if len(msg.axes) >= 2 and
                                all(abs(a) <= .08 for a in msg.axes[:2]) else 0.)
            lb = 4
            observe = self._rising_edge(msg.buttons, lb) and sum(msg.buttons) == 1
            super().joy_callback(msg)
            if (observe and self.state == TaskState.MANUAL_TO_PICKUP
                    and not self._joy_disconnected and self.parked()):
                self._set_manual_drive(False, force=True)
                self._set_state(TaskState.OBSERVE_BOX)
                self._start_operation(self._observe_box)

    def _observe_box(self, operation_id):
        try:
            self._ensure_active(operation_id)
            if not self.box_client.service_is_ready():
                raise RuntimeError('상자 판별 서비스 준비 중')
            reply = self._wait_future(self.box_client.call_async(Trigger.Request()), operation_id,
                                      '상자 판별', 65.)
            box = {'23': 'A', '24': 'B'}.get(reply.message) if reply.success else None
            outcome = f'콜라 확인: 상자 {box}' if box else f'상자 미확인: {reply.message}'
        except OperationCancelled:
            return
        except Exception as exc:
            outcome = f'상자 미확인: {exc}'
        with self._lock:
            if self._operation_id != operation_id or self._stop_event.is_set():
                return
            self.get_logger().info(f'촬영 | {outcome}')
            self._set_state(TaskState.MANUAL_TO_PICKUP, operation_id)
            self._restore_state_authority()

    def _handle_recognition_request(self):
        if self.state == TaskState.MANUAL_TO_PICKUP and self.parked():
            self._begin_recognition('coke')
        else:
            self._restore_state_authority()

    def _handle_release_request(self):
        if self.parked():
            super()._handle_release_request()
        else:
            self._restore_state_authority()

    def palm_callback(self, msg):
        with self._lock:
            if not self.parked():
                self._palm_gate.reset()
                return
            super().palm_callback(msg)


def main():
    rclpy.init()
    node = ManualDemoControl()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
