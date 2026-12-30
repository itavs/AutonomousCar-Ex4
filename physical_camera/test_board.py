"""Synthetic camera checks requiring neither recordings nor a vehicle."""
import unittest

import cv2
import numpy as np

from .board import BoardAnalyzer, recover_thin_borders, straight_pairs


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
    def test_short_dash_pair_requires_complete_independent_straight(self):
        rows = {y:[153-w,153+w] for y in range(160,110,-5) for w in [45+1.2*(y-115)]}
        marks = [(155,131),(155,115)]
        self.assertEqual(len(straight_pairs(rows,marks,153)),10)
        for bad in ([],[70],[70,140,230],[30,250],[100,260]):
            self.assertFalse(straight_pairs(rows|{145:bad},marks,153))
        self.assertFalse(straight_pairs(rows,[(140,131),(140,115)],153))
        self.assertFalse(straight_pairs(rows,[(158,131),(150,115)],153))

    def test_faint_distant_dash_requires_two_strokes_and_measured_borders(self):
        for edges,x,expected in [((-1,1),160,3),((-1,1),169,2),((-1,),160,2)]:
            image = track(edges,dash=False,width=1.15)
            image[133:144,157:163] = 16
            image[117:121,158:162] = 16
            image[107:111,x:x+2] = 16
            image[107,x+1] = 218
            result = BoardAnalyzer(kappa=True).update(image,0)
            self.assertEqual(len(result.marks),expected)
            self.assertEqual(result.status,'VALID' if expected==3 else 'PARTIAL')
            self.assertEqual(len(BoardAnalyzer().update(image,0).marks),2)


    def test_fragmented_edge_requires_anchored_continuous_ink(self):
        def recover(ink):
            rows = {y:[60+160-y] for y in range(170,109,-5)}
            for y in (170,165,160,155):
                rows[y].append(260+y-160)
            rows[120].append(232)
            recover_thin_borders(rows, ink)
            return rows

        ink = np.zeros((180,320),np.uint8)
        for y in range(110,161):
            ink[y,100+y] = 1
        self.assertEqual(recover(ink)[120], [100,220,232])
        dots = np.zeros_like(ink)
        dots[::5] = ink[::5]
        self.assertEqual(recover(dots)[120], [100,232])
        ink[130,232] = 1  # Two plausible continuations.
        self.assertEqual(recover(ink)[120], [100,232])
        ink[130] = 0
        self.assertEqual(recover(ink)[120], [100,232])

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
