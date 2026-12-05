"""Focused task-6 checks; no private footage, simulator or display required."""

from dataclasses import asdict
from fractions import Fraction
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import av
import numpy as np
from PIL import Image, ImageDraw

from .__main__ import process
from .analysis import Analysis, LaneAnalyzer, wheel_percent
from .io import Sample, VideoWriter, read_video
from .render import overlay


def fixture(offset=0):
    image = Image.new('RGB', (320,180), (190,160,100))
    draw = ImageDraw.Draw(image)
    left, right = [], []
    for y in range(80,180):
        center = 160+offset*(180-y)/100
        half = (y-75)*1.4
        left.append((center-half,y))
        right.append((center+half,y))
    draw.polygon(left+right[::-1],fill=(27,31,39))
    return np.asarray(image)


class OverlayChecks(unittest.TestCase):
    def test_wheel_mapping(self):
        self.assertEqual([wheel_percent(s) for s in [-2,-1,0,1,2]],[0,0,50,100,100])

    def test_direction_determinism_and_recovery(self):
        a, b = LaneAnalyzer(), LaneAnalyzer()
        for i, frame in enumerate([fixture(-35),fixture(35),np.zeros((180,320,3),np.uint8),fixture(0)]):
            r = a.update(frame,i*.1)
            self.assertEqual(asdict(r),asdict(b.update(frame,i*.1)))
            if i==0:
                self.assertLess(r.wheel,50)
            if i==2:
                self.assertEqual((r.status,r.wheel,r.speed),('INVALID',None,0))
            if i==3:
                self.assertNotEqual(r.status,'INVALID')

    def test_invalid_never_draws_candidate_center(self):
        rgb = np.full((180,320,3),20,np.uint8)
        invalid = Analysis('INVALID','test',[(10,110,False),(300,175,False)],[],None,0,0,0,20)
        marked = np.asarray(overlay(rgb,invalid,3,.12))
        np.testing.assert_array_equal(marked[90:],rgb[90:])
        self.assertTrue(np.any(marked[:80] != rgb[:80]))

    def test_frame_decision_and_encoded_correspondence(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root/'input.mp4'
            writer = None
            for i,(pts,duration) in enumerate([(0,17),(17,43),(60,25)]):
                rgb = np.full((180,320,3),[30+i*50,40,50],np.uint8)
                s = Sample(i,av.VideoFrame.from_ndarray(rgb,format='rgb24'),pts,duration,Fraction(1,600))
                writer = writer or VideoWriter(source,s)
                writer.write(s.frame,s)
            writer.close()
            with redirect_stdout(io.StringIO()):
                summary = process(source,root/'output')
            self.assertEqual(summary['validation']['max_pts_error_s'],0)
            rows = [json.loads(s) for s in (root/'output/decisions.jsonl').read_text().splitlines()]
            frames = list(read_video(root/'output/overlay.mp4'))
            self.assertEqual([r['frame'] for r in rows],[0,1,2])
            self.assertEqual([r['pts'] for r in rows],[s.pts for s in frames])
            red = [s.frame.to_ndarray(format='rgb24')[100:,:,0].mean() for s in frames]
            self.assertTrue(red[0]<red[1]<red[2])

    def test_read_and_write_failures_never_publish_a_video(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with self.assertRaises(Exception):
                process(root/'missing.mp4',root/'missing-output')
            self.assertFalse((root/'missing-output/overlay.mp4').exists())
            self.assertFalse(json.loads((root/'missing-output/failure.json').read_text())['validated'])
            frame = av.VideoFrame.from_ndarray(fixture(),format='rgb24')
            sample = Sample(0,frame,0,24,Fraction(1,600))
            writer = VideoWriter(root/'source.mp4',sample)
            writer.write(frame,sample)
            writer.close()
            with patch('video_overlay.__main__.VideoWriter.write',side_effect=OSError('simulated write failure')):
                with self.assertRaisesRegex(OSError,'simulated write failure'):
                    process(root/'source.mp4',root/'write-output')
            self.assertFalse((root/'write-output/overlay.mp4').exists())
            self.assertIn('simulated write failure',(root/'write-output/failure.json').read_text())


if __name__ == '__main__':
    unittest.main(verbosity=2)
