"""Synthetic camera checks requiring neither recordings nor a vehicle."""
import unittest

import cv2
import numpy as np

from .board import BoardAnalyzer


def track(edges=(-1, 1), dash=True, shift=0, bend=0, width=1):
    rgb = np.full((180, 320, 3), 218, np.uint8)
    for y in range(100, 180):
        x = round(160 + shift + bend*((170-y)/60)**2)
        radius = round(width*(22 + 1.25*(y-100)))
        for sign in edges:
            cv2.line(rgb, (x+sign*radius-2, y), (x+sign*radius+2, y), (16,)*3)
        if dash and any(start <= y < start+size for start,size in
                        [(111,3), (119,4), (132,6), (151,10)]):
            rgb[y,x-3:x+3] = 16
    return rgb


class BoardTests(unittest.TestCase):
    def test_marking_combinations(self):
        for sides, dash in [((-1,1),True), ((-1,1),False), ((1,),True), ((),True)]:
            with self.subTest(sides=sides, dash=dash):
                a = BoardAnalyzer().update(track(sides,dash), 0)
                self.assertEqual(a.status, 'VALID' if len(sides)==2 else 'PARTIAL')
                self.assertEqual(bool(a.marks), dash)
                self.assertAlmostEqual(a.wheel, 50, delta=1)
                self.assertTrue(all(abs(x-160)<2 for x,_,_ in a.centers))

    def test_noise_shadow_and_alignment(self):
        noise = np.random.default_rng(20).normal(0, 6, (180,320,1))
        for width,shift in [(.8, -22), (1.2, 18)]:
            rgb = track(width=width, shift=shift).astype(float)
            rgb[:, :170] *= .62
            a = BoardAnalyzer().update(np.clip(rgb+noise,0,255).astype('uint8'),0)
            self.assertTrue(a.centers)
            self.assertLess(max(abs(x-160-shift) for x,_,_ in a.centers), 4)

    def test_curve_direction_and_speed(self):
        for sign in (-1,1):
            a = BoardAnalyzer().update(track(bend=42*sign), 0)
            self.assertGreater((a.wheel-50)*sign, 5)
            self.assertLess(a.speed, BoardAnalyzer().update(track(),0).speed)

    def test_adjacent_parallel_track(self):
        rgb = track(width=.8)
        rgb[:, :60] = track(shift=-130,width=.8)[:, :60]
        a = BoardAnalyzer().update(rgb, 0)
        self.assertTrue(a.centers)
        self.assertTrue(all(abs(x-160)<3 for x,_,_ in a.centers))

    def test_occlusion_and_reacquisition(self):
        model = BoardAnalyzer()
        model.update(track(bend=-32),0)
        for i, rgb in enumerate([track((),False), track((1,),False), np.zeros_like(track())]):
            a = model.update(rgb, .04*(i+1))
            self.assertEqual((a.status,a.wheel,a.speed,a.centers), ('INVALID',None,0,[]))
        self.assertGreater(model.update(track(bend=36), .4).wheel, 55)
