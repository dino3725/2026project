"""Listen for Korean stop keywords on an independent local PCM stream."""

import json
import select
from pathlib import Path

from voice_command_pkg.audio_capture import get_default_source, SAMPLE_RATE, start_capture
from voice_command_pkg.audio_capture import stop_capture
from voice_command_pkg.transcript_rules import find_stop_keyword


def listen_for_stop(model_dir, shutdown, notify, log):
    """Report the first partial or final stop in each utterance, even during LLM work."""
    from vosk import KaldiRecognizer, Model

    path = Path(model_dir).expanduser()
    recognizer = KaldiRecognizer(Model(str(path)), SAMPLE_RATE)
    capture = start_capture(get_default_source())
    try:
        stream = capture.stdout
        log('독립 음성 정지 감지 준비 완료')
        reported = False
        while not shutdown.is_set():
            if not select.select([stream], [], [], .15)[0]:
                continue
            block = stream.read(3200)
            if not block:
                raise RuntimeError('정지 감지 마이크 스트림 종료')
            final = recognizer.AcceptWaveform(block)
            result = json.loads(recognizer.Result() if final else recognizer.PartialResult())
            text = result.get('text' if final else 'partial', '')
            if not reported and find_stop_keyword(text):
                notify(text)
                log(f'독립 정지 키워드 감지: {text}')
                reported = True
            if final:
                reported = False
    finally:
        stop_capture(capture)
