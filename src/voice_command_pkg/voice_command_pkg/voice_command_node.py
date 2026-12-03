"""ROS2 node: microphone -> VAD -> Whisper -> Ollama -> /voice/robot_command."""

from __future__ import annotations

from pathlib import Path
import sys
import threading
import time
from typing import Any

from eated_interfaces.msg import RobotCommand
import rclpy
from rclpy.node import Node

from voice_command_pkg.command_protocol import command_payload, TOPIC_NAME
from voice_command_pkg.parameters import build_pipeline_config, DEFAULT_PARAMETERS
from voice_command_pkg.pipeline import PipelineError, VoiceCommandPipeline
from voice_command_pkg.stop_listener import listen_for_stop
from voice_command_pkg.transcript_rules import stop_command


class VoiceCommandNode(Node):
    """Run the blocking voice pipeline in a worker thread and publish results."""

    def __init__(self) -> None:
        super().__init__('voice_command_node')
        values = {
            name: self.declare_parameter(name, default).value
            for name, default in DEFAULT_PARAMETERS.items()
        }
        self.publish_enabled = bool(values.pop('publish_commands'))
        self.stop_model_dir = Path(values.pop('stop_model_dir')).expanduser()
        self.publish_lock = threading.Lock()
        self.last_stop = float('-inf')
        self.pipeline_config = build_pipeline_config(values)
        self.publisher = self.create_publisher(RobotCommand, TOPIC_NAME, 10)
        self.stop_event = threading.Event()
        self.stop_worker = threading.Thread(target=self._listen_for_stop, daemon=True)
        self.failed = False
        self.worker = threading.Thread(target=self._run_pipeline, daemon=True)
        if not self.publish_enabled:
            self.get_logger().warning('publish_commands=false: 명령을 발행하지 않습니다.')

    def start(self) -> None:
        if self.stop_model_dir.is_dir():
            self.stop_worker.start()
        else:
            self.get_logger().warning(f'독립 정지 모델 없음: {self.stop_model_dir}. 전사 후 정지만 사용합니다.')
        self.worker.start()

    def _listen_for_stop(self):
        try:
            listen_for_stop(self.stop_model_dir, self.stop_event,
                            lambda text: self._publish_current(stop_command(), text),
                            self.get_logger().info)
        except Exception as exc:
            self.get_logger().error(f'독립 정지 감지 실패: {exc}. 전사 후 정지만 사용합니다.')

    def _publish_current(self, command, text, utterance_start=None):
        """Serialize stop and discard results from speech that preceded it."""
        with self.publish_lock:
            if self.stop_event.is_set():
                return False
            if (command.get('action') != 'stop' and utterance_start is not None
                    and utterance_start <= self.last_stop):
                return False
            if command.get('action') == 'stop':
                self.last_stop = time.perf_counter()
            return self.publish_command(command, text)

    def publish_command(self, command: Any, transcript: str) -> bool:
        """Publish only validated fetch/stop commands; unknown is never published."""
        payload = command_payload(command)
        if payload is None:
            if command == {'action': 'unknown', 'object': ''}:
                self.get_logger().info('unknown 명령: 발행하지 않습니다.')
            return False
        if not isinstance(transcript, str):
            return False
        if not self.publish_enabled:
            return False

        action, target_class = payload
        message = RobotCommand()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = ''
        message.action = action
        message.target_class = target_class
        message.transcript = transcript
        self.publisher.publish(message)
        return True

    def _run_pipeline(self) -> None:
        try:
            pipeline = VoiceCommandPipeline(
                self.pipeline_config,
                publish_utterance=self._publish_current,
                log=self.get_logger().info,
                stop_event=self.stop_event,
            )
            pipeline.run_forever()
        except PipelineError as exc:
            self.failed = True
            self.get_logger().error(exc.describe())
        except Exception as exc:  # noqa: B902 - report any worker crash
            self.failed = True
            self.get_logger().error(f'음성 파이프라인 오류: {type(exc).__name__}: {exc}')

    def stop(self) -> None:
        self.stop_event.set()
        if self.stop_worker.is_alive():
            self.stop_worker.join(timeout=3.0)
        if self.worker.is_alive():
            # The capture loop checks stop_event every 30 ms frame; STT/LLM
            # calls in flight may take longer, so do not wait forever.
            self.worker.join(timeout=3.0)


def main(args: list[str] | None = None) -> int:
    rclpy.init(args=args)
    node = VoiceCommandNode()
    node.start()
    try:
        while rclpy.ok() and node.worker.is_alive():
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        failed = node.failed
        node.destroy_node()
        rclpy.try_shutdown()
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
