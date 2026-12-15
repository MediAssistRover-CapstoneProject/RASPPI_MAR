"""One conversation's stationary walking directions. Only VoiceActions may dispatch an escort."""
import asyncio
import logging
import re
import uuid

from .contracts import StepError
from .voice_actions import words, session_context, refuses_navigation, SHORT_CONFIRMATIONS, NATURAL_CONFIRMATION

QUESTION = 'Bạn đã biết đường đi chưa?'
OFFER = 'Bạn có muốn tôi dẫn đến đó không?'
FINISH = 'Cảm ơn bạn. Chúc bạn một ngày tốt lành!'
UNAVAILABLE = 'Tôi chưa thể tính đường lúc này. Bạn vui lòng hỏi nhân viên hỗ trợ.'
ERRORS = {
    'NOT_READY': 'Tôi chưa sẵn sàng để chỉ đường lúc này.',
    'NOT_LOCALIZED': 'Tôi chưa xác định được vị trí hiện tại. Bạn vui lòng hỏi nhân viên hỗ trợ.',
    'ORIGIN_BLOCKED': 'Tôi chưa xác định được lối đi từ vị trí hiện tại. Bạn vui lòng hỏi nhân viên hỗ trợ.',
    'MAP_CHANGED': 'Bản đồ hoặc vị trí khởi tạo đã thay đổi. Bạn vui lòng hỏi lại sau khi robot định vị.',
    'DESTINATION_UNAVAILABLE': 'Tôi chưa tìm thấy địa điểm công khai này. Bạn vui lòng nói lại tên điểm đến.',
    'NO_PATH': 'Tôi chưa tìm được lối đi phù hợp. Bạn vui lòng nhờ nhân viên hướng dẫn.',
}
YES = re.compile(r'(?:(?:da|vang|toi|minh|em|co|ok|u|uh) )*(?:(?:da )?(?:biet|hieu|ro|nho|nam duoc)'
                 r'(?: cach di| duong di| duong)?(?: roi)?|co|roi|vang|da|duoc roi|ok|okay|yes|cam on)'
                 r'(?: a| nhe| cam on| ban| mar| robot)*')
NO = re.compile(r'(?:(?:da|toi|minh|em|khong|van) )*(?:chua|khong|khong biet|khong hieu|'
                r'khong ro|khong nho|no|not yet|(?:ban |xin |lam on )?(?:noi|doc|nhac|chi|huong dan) lai)'
                r'(?: biet| hieu| nghe| ro| nho| duong| di| cho| giup| toi| minh| mot lan| nua| voi| a| nhe|'
                r' noi lai| nhac lai| doc lai| ban| duoc khong)*')
ESCORT_THERE = re.compile(r'(?:(?:da|co|vang|thoi|ban|mar|robot|hay|xin|lam on|vui long|toi muon) )*'
                          r'(?:dan|dua) (?:toi |minh |em )?(?:(?:den|toi|qua|sang) (?:do|day|phong do|cho do)|di)'
                          r'(?: luon| di| nhe| voi| a| giup toi)*')
SELF_WALK_WORDS = frozenset('thoi khong toi minh em ban robot cu muon hay can xin giup cho di tu dan dua '
                            'chay chi duong den do phong cach loi la duoc roi nhe a voi'.split())
DIRECTION = {'STRAIGHT': 'Đi thẳng', 'LEFT': 'Rẽ trái', 'RIGHT': 'Rẽ phải', 'UTURN': 'Quay lại'}


def result(text, intent='DIRECTIONS_REQUEST', *, end=False, action=None):
    return dict(intent=intent, confidence=1., sources=[], speech_text=text, action=action, end_session=end)


def utterances(route):
    """Keep each maneuver whole and validate the entire response before starting playback."""
    name = route['destination']
    if not isinstance(name, str) or not name.strip() or len(name) > 160:
        raise ValueError('destination')
    if not isinstance(route['steps'], list) or not route['steps']:
        raise ValueError('steps')
    parts = ['Bạn hãy đứng bên cạnh tôi và nhìn cùng hướng với tôi nhé.']
    total = 0
    for step in route['steps']:
        direction = step['direction']
        cm = step['distanceCm']
        if type(cm) is not int or not 1 <= cm <= 10_000_000:
            raise ValueError('distance')
        total += cm
        turn = DIRECTION[direction]
        angle = step.get('turnDegrees', 90)
        if type(angle) is not int or not 0 <= angle <= 180:
            raise ValueError('turn')
        if direction in ('LEFT','RIGHT') and abs(angle - 90) > 5:
            turn += f' khoảng {angle} độ'
        if direction != 'STRAIGHT':
            turn += ', đi tiếp'
        parts.append(f'{turn} khoảng {cm} xăng-ti-mét.')
    if total != route['totalDistanceCm']:
        raise ValueError('total distance')
    parts.append(f'Bạn sẽ đến {name}.')
    chunks = []
    for sentence in parts:
        if chunks and len(chunks[-1]) + 1 + len(sentence) <= 500:
            chunks[-1] += ' ' + sentence
        else:
            chunks.append(sentence)
    return chunks


class DirectionsDialog:
    def __init__(self, actions, session_id, descriptor):
        self.actions = actions
        self.sid = session_id
        self.session = descriptor
        self.state = None
        self.destination = None
        self.action = None
        self.repeats = 0
        self.silence = 0

    @property
    def waiting(self):
        return self.state in ('WAITING_DIRECTION_CONFIRMATION', 'OFFERING_ESCORT')

    def silence_prompt(self):
        self.silence += 1
        if self.silence > 1:
            self.actions.pending = None
            self.state = 'COMPLETED'
            return None
        return OFFER if self.state == 'OFFERING_ESCORT' else QUESTION

    async def start(self, action, speak, *, repeat=False):
        # A former offer is local consent state only. Never remove the durable dispatch receipt.
        self.actions.pending = None
        self.state = 'REPEATING_DIRECTIONS' if repeat else 'GIVING_DIRECTIONS'
        self.repeats = self.repeats + 1 if repeat else 0
        self.silence = 0
        self.action = action
        self.destination = None
        try:
            if not self.session or self.session['initialization']['revision'] <= 0:
                return self.fail(ERRORS['NOT_LOCALIZED'])
            configured = self.actions.be.cfg.get('navigation_session')
            if configured and any(configured[key] != self.session[field] for key,field in (
                    ('session_id','sessionId'), ('map_id','mapId'), ('map_asset_hash','mapAssetHash'))):
                return self.fail(ERRORS['MAP_CHANGED'])
            route = await asyncio.to_thread(self.actions.be.walking_directions, self.sid, self.session, action)
            if not isinstance(route, dict) or route.get('status') not in ('FOUND', 'AT_DESTINATION'):
                return self.fail(ERRORS.get(route.get('status'), UNAVAILABLE) if isinstance(route,dict) else UNAVAILABLE)
            endpoint_id = str(uuid.UUID(route['endpointId']))
            if action.get('endpoint_id') and endpoint_id != action['endpoint_id']:
                return self.fail(UNAVAILABLE)
            if not isinstance(route.get('destination'),str) or not 1<=len(route['destination'].strip())<=160:
                return self.fail(UNAVAILABLE)
            if route['status'] == 'AT_DESTINATION':
                self.state = 'COMPLETED'
                return result(f"Bạn đang ở ngay {route['destination']} rồi ạ.", end=True)
            chunks = utterances(route)
            self.destination = dict(kind='NAVIGATE', endpoint_id=endpoint_id,
                                    destination_label=route['destination'], directions_context=session_context(self.session))
        except (StepError, OSError, ValueError, TypeError, AttributeError, KeyError) as exc:
            logging.info('VOICE_DIRECTIONS_UNAVAILABLE code=%s', getattr(exc, 'code', type(exc).__name__))
            return self.fail(UNAVAILABLE)
        if repeat:
            await speak('Để tôi hướng dẫn lại chậm hơn nhé.')
        for chunk in chunks:
            await speak(chunk, slow=repeat)
        if repeat:
            await asyncio.sleep(3)
        self.state = 'WAITING_DIRECTION_CONFIRMATION'
        answer = result(QUESTION, 'DIRECTIONS_REPEAT' if repeat else 'DIRECTIONS_REQUEST', action=action)
        answer['history_text'] = ' '.join(chunks + [QUESTION])
        return answer

    def fail(self, message):
        self.state = None
        self.action = self.destination = None
        return result(message, 'DIRECTIONS_UNAVAILABLE')

    async def offer(self):
        try:
            prompt = await asyncio.to_thread(self.actions.prepare, self.destination, self.sid)
        except (StepError, OSError):
            prompt = UNAVAILABLE
            self.actions.pending = None
        if self.actions.pending is None:
            return self.fail(prompt)
        self.state = 'OFFERING_ESCORT'
        self.silence = 0
        return result(OFFER, 'ESCORT_OFFER', action=self.destination)

    async def followup(self, text, speak):
        """Return None to let the ordinary conversation process a new question or confirmed escort."""
        command = words(text)
        pending = self.actions.pending
        self.silence = 0
        walking = re.search(r'\b(?:tu di|chi (?:cho |giup )?(?:toi |minh )?(?:cach di|duong|loi))\b', command)
        if pending and not pending.get('staff_navigation') and walking and not re.search(
                r'\b(?:dung|khong can|khong muon) (?:chi|tu di)\b', command):
            if not SELF_WALK_WORDS.issuperset(command.split()):
                # A new place may accompany a refusal. Resolve it before replying.
                self.actions.pending = None
                self.state = None
                return None
            if not self.session or session_context(self.session) != pending['context']:
                self.actions.pending = None
                return self.fail(ERRORS['MAP_CHANGED'])
            return await self.start(dict(kind='GIVE_DIRECTIONS', endpoint_id=pending['body']['endpointId']), speak)
        if self.state == 'WAITING_DIRECTION_CONFIRMATION':
            if YES.fullmatch(command):
                self.state = 'COMPLETED'
                return result(FINISH, 'DIRECTIONS_UNDERSTOOD', end=True)
            if ESCORT_THERE.fullmatch(command):
                return await self.offer()
            if NO.fullmatch(command) or command in ('chi duong lai', 'chi lai duong di', 'toi tu di khong can dan'):
                if self.repeats >= 2:
                    return await self.offer()
                return await self.start(self.action, speak, repeat=True)
        elif self.state == 'OFFERING_ESCORT':
            if refuses_navigation(text) or command in ('khong can', 'thoi', 'khong can dau', 'khong cam on'):
                self.actions.pending = None
                self.state = 'COMPLETED'
                return result(FINISH, 'ESCORT_DECLINED', end=True)
            if command in SHORT_CONFIRMATIONS or NATURAL_CONFIRMATION.fullmatch(command):
                # Only this separate offer may reach the existing confirmation and idempotency checks.
                self.state = None
                return None
            self.actions.pending = None
        self.state = None
        return None
