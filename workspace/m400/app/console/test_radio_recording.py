import threading
import unittest
from unittest.mock import Mock, patch

from console.radio_recording import RadioRecording


class RecordingSessionTests(unittest.TestCase):
    def test_expired_poll_ends_without_error_or_starting_the_microphone(self):
        recorder = RadioRecording(Mock(), Mock(), threading.Lock())
        with patch('console.radio_recording.Listener') as listener:
            result = recorder.poll({'recording_id':'expired','after':0})
        self.assertFalse(result['listening'])
        self.assertEqual(result['events'], [])
        self.assertEqual(result['reason'], 'recording_session_expired')
        listener.assert_not_called()

    def test_old_session_poll_cannot_end_a_new_session(self):
        recorder = RadioRecording(Mock(), Mock(), threading.Lock())
        capture = Mock()
        recorder.current = ('new-session', capture)
        result = recorder.poll({'recording_id':'old-session','after':0})
        self.assertFalse(result['listening'])
        capture.stopped.set.assert_not_called()
        self.assertEqual(recorder.current[0], 'new-session')


if __name__ == '__main__':
    unittest.main()
