"""Pi only acts on staff duty facts verified by the backend."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mediassist.voice_chat import staff_voice_result


class StaffVoiceQuestionTests(unittest.TestCase):
    def test_verified_destination_can_be_offered_for_confirmation(self):
        result=staff_voice_result(dict(code='STAFF_NAVIGATION_READY',
            answer='Nhân viên Thanh đang trực tại Phòng điều dưỡng.',
            endpointId='44444444-4444-4444-8444-444444444444',
            destinationLabel='Phòng điều dưỡng'),
            'Bạn dẫn tôi đến phòng của nhân viên Thanh nhé')
        self.assertEqual(result['action']['destination_label'],'Phòng điều dưỡng')
        self.assertIn('Bạn có muốn tôi dẫn đến đó không?',result['action']['confirmation_prompt'])

    def test_off_duty_staff_does_not_create_navigation_action(self):
        result=staff_voice_result(dict(code='STAFF_OFF_DUTY',
            answer='Nhân viên Thanh không trong ca trực.',
            endpointId=None,destinationLabel=None),
            'Cho mình gặp chị Thanh nhé')
        self.assertIsNone(result['action'])


if __name__ == '__main__':
    unittest.main()
