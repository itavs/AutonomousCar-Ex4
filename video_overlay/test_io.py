"""Small synthetic timing checks; no private videos or simulator needed."""

from fractions import Fraction
from pathlib import Path
import tempfile
import unittest

import av
import numpy as np

from .io import Sample, VideoWriter, read_video, stamp, verify


class TimingChecks(unittest.TestCase):
    def test_variable_timing_and_last_duration(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'vfr.mp4'
            expected = []
            writer = None
            for i, (pts, duration) in enumerate([(0, 13), (13, 36), (49, 6), (55, 27)]):
                rgb = np.full((48, 64, 3), [30+i*50, 50, 120], dtype=np.uint8)
                sample = Sample(i, av.VideoFrame.from_ndarray(rgb, format='rgb24'),
                                pts, duration, Fraction(1, 600))
                expected.append(stamp(sample))
                writer = writer or VideoWriter(path, sample)
                writer.write(sample.frame, sample)
            writer.close()
            result = verify(path, expected)
            self.assertEqual(result['frames'], 4)
            self.assertEqual(result['max_pts_error_s'], 0)
            self.assertEqual(result['last_frame_duration_s'], 27/600)
            self.assertEqual(result['total_presentation_s'], 82/600)
            decoded = list(read_video(path))
            means = [s.frame.to_ndarray(format='rgb24')[:, :, 0].mean() for s in decoded]
            self.assertTrue(all(a < b for a, b in zip(means, means[1:])))
            wrong = expected.copy()
            wrong[1] = (Fraction(20, 600), *wrong[1][1:])
            with self.assertRaisesRegex(ValueError, 'timing mismatch'):
                verify(path, wrong)

    def test_corrupt_input_is_an_error(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'broken.mp4'
            path.write_bytes(b'not a video')
            with self.assertRaises(av.error.FFmpegError):
                list(read_video(path))

    def test_truncated_tail_is_not_extended_to_look_complete(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'truncated.mp4'
            writer = None
            for i in range(30):
                frame = av.VideoFrame.from_ndarray(np.full((48,64,3),i*5,np.uint8),format='rgb24')
                sample = Sample(i,frame,i*24,24,Fraction(1,600))
                writer = writer or VideoWriter(path,sample)
                writer.write(frame,sample)
            writer.close()
            path.write_bytes(path.read_bytes()[:-150])
            with self.assertRaises((ValueError,av.error.FFmpegError)):
                list(read_video(path))


if __name__ == '__main__':
    unittest.main(verbosity=2)
