"""Small projected late-horizon fixtures, no private files required."""
import time
import unittest

import cv2
import numpy as np

from physical_camera.board import BoardAnalyzer, markings
from physical_camera.observation import Calibration, Observer
from .kappa import evaluate, stats


def track(dashes=True, edges=True):
    im = np.full((180,320,3),155,np.uint8)
    im[:120] = 90
    if edges:
        for sign in (-1,1):
            cv2.line(im,(160+40*sign,128),(160+130*sign,179),(10,)*3,1)
    if dashes:
        for y,w,h in [(130,3,4),(137,4,5),(151,6,10),(176,6,8)]:
            im[y-h//2:y+h//2,160-w//2:160+w//2] = 15
    return im


def observe(im, mode='kappa', size=(1280,720)):
    rgb = cv2.resize(im,size)
    return Observer(Calibration(detector=mode)).process(
        dict(received=time.perf_counter(),attempt=1,sequence=1,image=rgb),0)


class CameraProfileTests(unittest.TestCase):
    def test_crop_is_opt_in_and_overridable(self):
        for name in ('board','continuation','original'):
            self.assertEqual(Calibration(detector=name).top,0)
        self.assertEqual(Calibration(detector='kappa').top,.30)
        self.assertEqual(Calibration(detector='kappa',top=0).top,0)

    def test_short_thin_chain_without_edges(self):
        im = track(edges=False)
        for mode in ('board','continuation'):
            self.assertIsNone(observe(im,mode).analysis)
        for size in ((1280,720),(848,478)):
            a = observe(im,size=size).analysis
            self.assertEqual(a.status,'PARTIAL')
            self.assertTrue(a.marks)
            self.assertAlmostEqual(a.wheel,50,delta=2)

    def test_no_dashes_and_no_road(self):
        a = observe(track(dashes=False)).analysis
        self.assertEqual(a.reason,'edges')
        self.assertFalse(a.marks)
        self.assertIsNone(observe(track(False,False)).analysis)

    def test_slanted_stroke_has_low_box_fill(self):
        im = track(False,False)
        cv2.line(im,(120,145),(147,165),(10,)*3,3)
        self.assertFalse(markings(im)[0])
        self.assertEqual(len(markings(im,kappa=True)[0]),1)
        self.assertIsNone(BoardAnalyzer(kappa=True).update(im,0).wheel)

    def test_same_grid_and_missing_denominators(self):
        cfg = Calibration(detector='kappa')
        label = (80,160,240,'S',[])
        hit = evaluate(observe(track()),label,cfg)
        self.assertLess(hit['normalized'],1)
        loss = evaluate(observe(track(False,False)),label,cfg)
        summary = stats([hit,loss])
        self.assertEqual((summary['usable'],summary['visible'],summary['scored']), (1,2,1))
        self.assertEqual(summary['edges'],4)

    def test_debug_keeps_evidence_after_rejection(self):
        debug = {}
        a = BoardAnalyzer().update(track(edges=False),0,debug=debug)
        self.assertIsNone(a.wheel)
        self.assertTrue(debug['rejection'])
        self.assertIn('shape',debug['reasons'])
        self.assertGreater(debug['ink'].sum(),0)
