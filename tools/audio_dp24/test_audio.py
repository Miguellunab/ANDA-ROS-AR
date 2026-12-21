from argparse import Namespace
from array import array
import unittest
from anda_audio import beat, blocks, from_s32, MAX, RATE
import struct


class Audio(unittest.TestCase):
    def test_full_range(self):
        a = [-(2**31), -255, 0, 256, 2**31 - 1, 65535]
        x = from_s32(struct.pack("<6i", *a))
        self.assertEqual(struct.unpack("<6i", x), tuple(v >> 8 for v in a))

    def test_envelopes(self):
        for style in ["madera", "pulso", "gota"]:
            v = array("i", beat(style, 0.2))
            self.assertEqual(v[0::2], v[1::2])
            self.assertEqual((v[0], v[-1]), (0, 0))
            self.assertTrue(MAX * 0.1 < max(v) <= MAX * 0.2)

    def test_timing(self):
        opt = Namespace(
            mode="metro", seconds=901, bpm=117.3, style="madera", level=0.14, hz=None
        )
        frames = 0
        for i, x in enumerate(blocks(opt)):
            self.assertAlmostEqual(frames, i * 60 * RATE / opt.bpm, delta=0.50001)
            frames += len(x) // 8
        self.assertEqual(frames, 901 * RATE)

    def test_tone(self):
        for t in [0.01, 0.02, 0.47, 1.25]:
            opt = Namespace(mode="tono", seconds=t, level=0.24, hz=750)
            pcm = b"".join(blocks(opt))
            self.assertEqual(len(pcm), round(t * RATE) * 8)
            self.assertEqual(pcm[:8] + pcm[-8:], bytes(16))

    def test_ramp(self):
        import os
        from unittest.mock import patch

        opt = Namespace(
            mode="metro", seconds=3, bpm=100, style="gota", level=0.68, hz=None
        )
        with patch.dict(os.environ, {"ANDA_RAMPA": "1"}):
            peaks = [max(array("i", x)) for x in blocks(opt)]
        self.assertEqual(len(peaks), 5)
        self.assertEqual(peaks[3], peaks[4])
        for peak, gain in zip(peaks, [0.3, 0.52, 0.75]):
            self.assertAlmostEqual(peak / peaks[3], gain, places=5)
