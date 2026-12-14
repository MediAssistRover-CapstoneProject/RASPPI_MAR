"""Fixed Vietnamese prompts. Rebuild after editing via python3 -m mediassist.sos_phrases."""
from hashlib import sha256
from pathlib import Path


def sos_text(phase, fall):
    if phase == 'UNCONFIRMED':
        return 'Tôi chưa xác nhận được yêu cầu trợ giúp. Nếu có thể, hãy gọi nhân viên y tế gần nhất.'
    if phase == 'WAITING':
        return ('Tôi đã gửi cảnh báo nghi ngã. Xin chờ nhân viên y tế kiểm tra.' if fall else
                'Tôi đã gửi yêu cầu trợ giúp. Xin chờ nhân viên y tế tiếp nhận.')
    if phase == 'REMINDER':
        return ('Cảnh báo vẫn đang chờ nhân viên y tế kiểm tra.' if fall else
                'Tôi vẫn đang chờ nhân viên y tế trả lời cuộc gọi.')
    if phase == 'ACKNOWLEDGED':
        return 'Nhân viên y tế đã tiếp nhận yêu cầu của bạn.'
    message = {
        'NO_RESPONDER': 'Đã gửi cảnh báo. Hiện chưa có nhân viên trực được phân công.',
        'NO_ANSWER': ('Chưa có nhân viên mở camera kiểm tra.' if fall else
                      'Chưa có nhân viên trả lời cuộc gọi.'),
        'DECLINED': 'Nhân viên trực chưa thể nhận yêu cầu lúc này.',
        'UNAVAILABLE': ('Không thể kết nối camera với nhân viên y tế.' if fall else
                        'Không thể kết nối cuộc gọi với nhân viên y tế.'),
    }[phase]
    return message + ' Nếu có thể, hãy nhờ người ở gần hỗ trợ.'


def recording_path(phase, fall):
    text = sos_text(phase, fall)
    kind = 'fall' if fall and text != sos_text(phase, False) else 'sos'
    digest = sha256(text.encode('utf-8')).hexdigest()[:12]
    return Path(__file__).with_name('sos_audio') / f'{kind}_{phase.lower()}_{digest}.wav'


def recordings():
    for phase in ('WAITING', 'REMINDER', 'ACKNOWLEDGED', 'UNCONFIRMED', 'NO_RESPONDER',
                  'NO_ANSWER', 'DECLINED', 'UNAVAILABLE'):
        yield phase, False
        if sos_text(phase, True) != sos_text(phase, False):
            yield phase, True


def build():
    from .speech import offline_wpm
    import subprocess
    import tempfile
    import wave
    for phase, fall in recordings():
        target = recording_path(phase, fall)
        target.parent.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=target.parent) as tmp:
            path = Path(tmp) / 'voice.wav'
            subprocess.run(['espeak-ng', '-v', 'vi', '-s', str(offline_wpm()), '-a', '100', '-w', str(path), '--stdin'],
                           input=sos_text(phase, fall).encode('utf-8'), check=True)
            with wave.open(str(path), 'rb') as reader:
                duration = reader.getnframes() / reader.getframerate()
                if not 0.25 < duration < 12 or reader.getsampwidth() != 2 or reader.getnchannels() != 1:
                    raise ValueError(f'Invalid SOS recording: {target.name}')
            path.replace(target)
            print(f'{target.name} {duration:.2f}s')


if __name__ == '__main__':
    build()
