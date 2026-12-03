"""Display laptop voice-node events in fixed terminal rows."""

import json
import re
import shutil
import unicodedata

from voice_command_pkg.robot_feedback import OBJECT_NAMES


PROGRESS = {
    'robot_accepted', 'robot_searching', 'robot_carrying', 'robot_placing', 'robot_ready_again',
}
NODE_LINE = re.compile(r'^\[(\w+)\] \[[^\]]+\] \[voice_command_node\]: (.*)$')


def _fit(text, width):
    """Clip one printable line to terminal cells, including Korean double-width glyphs."""
    result = []
    for char in text:
        if not char.isprintable():
            continue
        width -= 2 if unicodedata.east_asian_width(char) in ('F', 'W') else 1
        if width < 0:
            break
        result.append(char)
    return ''.join(result)


class TerminalView:
    """Consume process output in the launcher without blocking the voice worker."""

    def __init__(self, stream):
        self.stream = stream
        self.partial = {}
        self.rows = {
            '작업 안내': '대기 중', '로봇 상태': '확인 중', '음성 입력': '준비 중',
            '화자 인증': '—', '최근 인식': '—', '최근 발행': '—', '알림': '—',
        }
        self.last_frame = None

    def receive(self, event):
        """Keep incomplete lines and UTF-8 characters separate per process stream."""
        pending = self.partial.get(event.from_stdout, b'') + event.text
        lines = pending.split(b'\n')
        self.partial[event.from_stdout] = lines.pop()
        for raw in lines:
            self.update(raw.decode('utf-8', errors='replace').rstrip('\r'))
        self.draw()

    def update(self, line):
        match = NODE_LINE.match(line)
        if not match:
            if 'Error:' in line or 'Exception:' in line:
                self.rows['알림'] = line.strip()
            return
        level, message = match.groups()
        tag, _, value = message.partition('] ')
        tag = tag.lstrip('[')
        if level in ('ERROR', 'FATAL', 'WARN'):
            self.rows['알림'] = message
        elif tag == 'FEEDBACK':
            event, _, text = value.partition(' ')
            if event.removeprefix('event=') in PROGRESS:
                self.rows['작업 안내'] = text
                self.rows['알림'] = '—'
            else:
                self.rows['알림'] = text
                if event in ('event=robot_stop_sent', 'event=robot_stop_accepted',
                             'event=robot_error'):
                    self.rows['작업 안내'] = text
        elif tag == 'ROBOT CONNECTION':
            self.rows['로봇 상태'] = '연결 확인 중'
            self.rows['작업 안내'] = '현재 상태를 기다리고 있어요.'
        elif tag == 'ROBOT STATE':
            state = value.rsplit(' -> ', 1)[-1]
            self.rows['로봇 상태'] = '확인 중' if state == 'None' else state
        elif tag == 'LATENCY':
            try:
                data = json.loads(value)
            except ValueError:
                return
            if isinstance(data, dict) and data.get('event') == 'published':
                target = OBJECT_NAMES.get(data.get('target_class'), '')
                self.rows['최근 발행'] = (str(data.get('action', '')) + ' ' + target).strip()
        elif tag == 'SPEAKER READY':
            self.rows['화자 인증'] = ('사용 중 (enforce)'
                                  if 'mode=enforce' in value.split() else '관찰 모드 (shadow)')
        elif tag == 'SPEAKER ERROR':
            self.rows['화자 인증'] = '준비 실패'
            self.rows['알림'] = value
        elif tag == 'STT':
            self.rows['최근 인식'] = value
        elif tag == 'VOICE START':
            self.rows['음성 입력'] = '듣는 중'
        elif tag == 'LISTENING':
            self.rows['음성 입력'] = value
        elif tag in ('LLM READY', 'LLM WARMUP'):
            self.rows['음성 입력'] = value.partition(' wall_seconds=')[0]
        elif tag == 'GUIDANCE' or tag.endswith('ERROR'):
            self.rows['알림'] = value

    def draw(self):
        """Rewrite fixed rows only when visible content or terminal dimensions change."""
        width, height = shutil.get_terminal_size()
        width, height = width or 80, height or 24
        lines = ['EATED 음성 명령'] + [f'{key}    {value}' for key, value in self.rows.items()]
        frame = '\r\n'.join(_fit(line, width - 1) for line in lines[:max(1, height - 1)])
        if frame != self.last_frame:
            self.stream.write('\x1b[H\x1b[J' + frame + '\r\n')
            self.stream.flush()
            self.last_frame = frame
