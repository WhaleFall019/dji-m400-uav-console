import math
import os
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

from .device_microphone import DeviceMicrophone
from .mic3_usb_capture import RATE, audio_samples, wav_data


def pcm24(frames):
    return b''.join(value.to_bytes(3, 'little', signed=True) for frame in frames for value in frame)


class Mic3FormatTests(unittest.TestCase):
    def test_four_tracks_keep_frame_count_and_signed_samples(self):
        raw = pcm24([(4194304, -4194304, -8388608, 8388607),
                     (0, 2097152, 4194304, -2097152)])
        channel3, rms = audio_samples(raw, '3', 4)
        self.assertEqual(list(channel3), [-1.0, 0.5])
        self.assertAlmostEqual(rms[2], math.sqrt(0.625))
        mixed, _ = audio_samples(raw, 'mix', 4)
        self.assertEqual(len(mixed), 2)
        self.assertAlmostEqual(mixed[0], -1 / (8388608 * 4))
        self.assertEqual(mixed[1], 0.125)

    def test_stereo_keeps_existing_left_right_and_mix(self):
        raw = pcm24([(4194304, -2097152), (-8388608, 0)])
        self.assertEqual(list(audio_samples(raw, 'left')[0]), [0.5, -1.0])
        self.assertEqual(list(audio_samples(raw, 'right')[0]), [-0.25, 0.0])
        self.assertEqual(list(audio_samples(raw, 'mix')[0]), [0.125, -0.5])

    def test_four_channel_wav_duration_is_not_doubled(self):
        frames = RATE // 100
        wav, _ = wav_data(pcm24([(0, 0, 0, 0)] * frames), 'mix', 4)
        self.assertEqual(wav[:4], b'RIFF')
        self.assertEqual(struct.unpack_from('<H', wav, 22)[0], 1)
        self.assertEqual(struct.unpack_from('<I', wav, 24)[0], RATE)
        self.assertEqual(struct.unpack_from('<I', wav, 44)[0], frames)
        self.assertEqual(struct.unpack_from('<I', wav, 52)[0], frames * 4)
        self.assertEqual(len(wav), 56 + frames * 4)

    def test_incomplete_frames_and_unavailable_tracks_are_rejected(self):
        with self.assertRaises(ValueError):
            audio_samples(b'\x00' * 6, 'mix', 4)
        with self.assertRaises(ValueError):
            audio_samples(pcm24([(0, 0)]), '4', 2)

    def test_four_channel_receiver_is_seen_before_container_binding(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            device = root / 'usb' / '1-2.1'
            device.mkdir(parents=True)
            (device / 'idVendor').write_text('2ca3\n')
            (device / 'idProduct').write_text('4115\n')
            with patch.dict(os.environ, {}, clear=True):
                microphone = DeviceMicrophone(alsa=root / 'alsa', usb=root / 'usb')
            self.assertEqual(microphone.status(), 'usb_only')
            (device / 'idProduct').write_text('9999\n')
            self.assertEqual(microphone.status(), 'missing')


if __name__ == '__main__':
    unittest.main()
