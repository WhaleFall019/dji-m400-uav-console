import base64
import unittest
from unittest.mock import Mock
from console.audio_uploads import AudioUploads


class AudioUploadTests(unittest.TestCase):
    def test_repeated_chunk_is_not_appended_twice(self):
        recognize = Mock(return_value={'raw_text':'后退一米'})
        uploads = AudioUploads(recognize)
        upload = uploads.request({'op':'begin','size':6})
        first = {'op':'chunk',**upload,'data':base64.b64encode(b'abc').decode()}
        self.assertEqual(uploads.request(first)['offset'],3)
        self.assertEqual(uploads.request(first)['offset'],3)
        uploads.request({'op':'chunk',**upload,'offset':3,'data':base64.b64encode(b'def').decode()})
        self.assertEqual(uploads.request({'op':'finish',**upload})['raw_text'],'后退一米')
        recognize.assert_called_once_with(b'abcdef')

    def test_incomplete_or_reordered_audio_cannot_reach_recognizer(self):
        recognize = Mock()
        uploads = AudioUploads(recognize)
        upload = uploads.request({'op':'begin','size':6})
        for request in ({'op':'finish',**upload},
                        {'op':'chunk',**upload,'offset':3,'data':'YWJj'}):
            with self.assertRaises(ValueError):uploads.request(request)
        recognize.assert_not_called()

    def test_size_and_invalid_base64_are_rejected(self):
        uploads = AudioUploads(Mock(),maximum=10)
        for size in (0,11,True,'6'):
            with self.assertRaises(ValueError):uploads.request({'op':'begin','size':size})
        upload = uploads.request({'op':'begin','size':6})
        with self.assertRaises(ValueError):uploads.request({'op':'chunk',**upload,'data':'!bad'})

    def test_priority_cancellation_invalidates_remaining_chunks(self):
        recognize = Mock()
        uploads = AudioUploads(recognize)
        upload = uploads.request({'op':'begin','size':3})
        uploads.clear()
        with self.assertRaises(ValueError):uploads.request({'op':'chunk',**upload,'data':'YWJj'})
        recognize.assert_not_called()


if __name__ == '__main__':
    unittest.main()
