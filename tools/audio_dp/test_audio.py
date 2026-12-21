import argparse
import unittest
from array import array

from anda_audio import RATE, blocks


class Audio(unittest.TestCase):
    def test_length_and_stereo(self):
        for mode in ['metro','tono']:
            for seconds in [.01,1,1.25,9.789]:
                args = argparse.Namespace(mode=mode,hz=660,seconds=seconds,level=.06,bpm=113.7)
                pcm = array('h',b''.join(blocks(args)))
                self.assertEqual(len(pcm),2*round(seconds*RATE))
                self.assertEqual(pcm[::2],pcm[1::2])
                self.assertTrue(0<max(pcm)<=1967)

    def test_phase(self):
        args = argparse.Namespace(mode='metro',hz=750,seconds=901,level=.06,bpm=119.7)
        frames = 0
        for n, data in enumerate(blocks(args)):
            self.assertAlmostEqual(frames,n*60*RATE/args.bpm,delta=.50001)
            self.assertEqual(data[-40:],bytes(40))
            frames += len(data)//4
        self.assertEqual(frames,901*RATE)


if __name__=='__main__':
    unittest.main()
