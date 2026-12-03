"""Exercise streaming stop events with PCM input and deterministic recognizer output."""

import io
import sys
import threading
from types import SimpleNamespace
from unittest.mock import Mock

from voice_command_pkg import stop_listener


def test_first_partial_stop_precedes_final_and_resets_between_utterances(monkeypatch):
    shutdown = threading.Event()
    events = iter([(False, '{"partial":"콜라"}'), (False, '{"partial":"멈춰"}'),
                   (True, '{"text":"멈춰"}'), (True, '{"text":"정지"}')])
    recognizer = Mock()

    def decode(block):
        final, result = next(events)
        recognizer.Result.return_value = recognizer.PartialResult.return_value = result
        return final

    recognizer.AcceptWaveform.side_effect = decode
    monkeypatch.setitem(sys.modules, 'vosk', SimpleNamespace(
        Model=Mock(), KaldiRecognizer=Mock(return_value=recognizer)))
    capture = SimpleNamespace(stdout=io.BytesIO(bytes(12800)))
    monkeypatch.setattr(stop_listener, 'start_capture', lambda source: capture)
    monkeypatch.setattr(stop_listener, 'get_default_source', lambda: 'test')
    monkeypatch.setattr(stop_listener.select, 'select', lambda *args: ([capture.stdout], [], []))
    cleanup = Mock()
    monkeypatch.setattr(stop_listener, 'stop_capture', cleanup)
    received = []

    def notify(text):
        received.append(text)
        if text == '정지':
            shutdown.set()

    stop_listener.listen_for_stop('test', shutdown, notify, Mock())
    assert received == ['멈춰', '정지']
    cleanup.assert_called_once_with(capture)
