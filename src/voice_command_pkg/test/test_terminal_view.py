"""Check screen updates without a running microphone or robot."""

from io import StringIO
from types import SimpleNamespace

from voice_command_pkg.terminal_view import TerminalView


def feed(view, message):
    data = f'[INFO] [123.456] [voice_command_node]: {message}\n'.encode()
    # Also split a multibyte Korean character across process I/O events.
    for byte in data:
        view.receive(SimpleNamespace(from_stdout=False, text=bytes([byte])))


def test_fixed_rows_keep_task_and_publication_while_background_speech_arrives():
    stream = StringIO()
    view = TerminalView(stream)
    feed(view, '[LATENCY] {"event":"published","action":"fetch","target_class":"coke"}')
    feed(view, '[FEEDBACK] event=robot_accepted 콜라 가져올게요.')
    feed(view, '[STT] 안녕하세요')
    feed(view, '[FEEDBACK] event=robot_busy 지금 작업 중이에요.')
    feed(view, '[LISTENING] 말씀해주세요.')
    previous = stream.getvalue()
    feed(view, '[LISTENING] 말씀해주세요.')
    assert stream.getvalue() == previous
    screen = previous.rsplit('\x1b[H\x1b[J', 1)[1]
    assert '작업 안내    콜라 가져올게요.' in screen
    assert '최근 발행    fetch 콜라' in screen
    assert '최근 인식    안녕하세요' in screen
    assert '알림    지금 작업 중이에요.' in screen
    feed(view, '[FEEDBACK] event=robot_error 로봇 상태를 확인하고 복구해 주세요.')
    assert view.rows['작업 안내'] == '로봇 상태를 확인하고 복구해 주세요.'


def test_speaker_readiness_stays_visible_while_listening():
    view = TerminalView(StringIO())
    feed(view, '[SPEAKER READY] mode=enforce calibrated=False development_override=True')
    feed(view, '[LISTENING] 말씀해주세요.')
    assert view.rows['화자 인증'] == '사용 중 (enforce)'
    feed(view, '[SPEAKER ERROR] fetch verification unavailable')
    assert view.rows['화자 인증'] == '준비 실패'
