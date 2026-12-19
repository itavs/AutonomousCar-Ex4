"""Offline shadow checks with projected lane shifts and no vehicle communication."""

from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from vehicle_control.straight_vision import SyntheticStraight
from .calibrate import load_reference, render, save
from .observation import Observer
from .shadow import COUNT, PROFILE, Road, Shadow, Stationary, measure


class CalibrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        image = SyntheticStraight(None).image

        def pose(dx):
            # Translate the lane at y=145 while preserving its vanishing point.
            slope = dx*4/(2.8*70)
            transform = np.float32([[1, slope, -slope*427], [0, 1, 0]])
            pixels = cv2.warpAffine(image, transform, (1280,720), borderMode=cv2.BORDER_REPLICATE)
            return Observer(PROFILE).process(dict(image=pixels, sequence=1, attempt=1,
                                                  received=time.perf_counter()), 0)

        cls.center, cls.left, cls.right = map(pose, [0, 25, -25])

    def setUp(self):
        self.enterContext(patch('socket.socket', side_effect=AssertionError('Network disabled')))
        self.ui = Stationary()
        self.seq = 0

    def push(self, obs, n=1):
        for _ in range(n):
            self.seq += 1
            self.ui.observe(replace(obs, sequence=self.seq, received=self.seq*.04))

    def capture(self, key, obs):
        self.ui.begin(key)
        self.push(obs, COUNT)

    def test_center_and_both_physical_sides_render_save_and_reload(self):
        self.capture('C', self.center)
        self.push(self.center)
        self.assertEqual(self.ui.proposal.correction_pct, 0.)
        self.capture('L', self.left)
        self.assertGreater(self.ui.checks['L'].correction_pct, 0.)
        self.capture('R', self.right)
        self.assertLess(self.ui.checks['R'].correction_pct, 0.)
        view = render(self.right, self.ui, 'FILE')
        self.assertEqual(view.shape, (722, 960, 3))
        with TemporaryDirectory() as root:
            path = save(self.ui, Path(root))
            self.assertEqual(self.ui.reference, load_reference(path))
            self.ui.begin('C')
            self.assertFalse(self.ui.checks)
            self.assertIsNone(self.ui.proposal)
            self.assertIsNone(save(self.ui, Path(root)))

    def test_no_wrong_side_motion_duplicates_or_stale_capture(self):
        self.ui.begin('C')
        for _ in range(COUNT):
            self.ui.observe(self.center)
        self.assertEqual(len(self.ui.samples), 1)
        self.push(replace(self.center, state='STALE'))
        self.assertEqual(self.ui.samples, [])
        self.push(self.center, COUNT-1)
        self.push(self.left)
        self.assertIsNone(self.ui.reference)
        self.capture('C', self.center)
        self.capture('L', self.right)
        self.assertFalse(self.ui.checks)
        self.push(replace(self.center, state='reconnecting'))
        self.assertIsNone(self.ui.proposal)

    def test_rejects_bad_edges_conflicts_and_turns(self):
        a = self.center.analysis
        edges = [(l, r, y, y == 145, mr) for l,r,y,ml,mr in a.boundaries]
        for changes in [dict(conflict=True), dict(direction='L'), dict(status='PARTIAL'),
                        dict(boundaries=edges), dict(boundaries=[])]:
            self.assertIsNone(measure(replace(a, **changes)))

    def test_heading_sign_jitter_limits_loss_and_history_reset(self):
        ref = Road(160, 160, 175, 100)
        ctrl = Shadow()
        for i in range(100):
            jitter = (-1)**i
            p = ctrl.update(replace(ref, near=160+jitter, far=160+jitter), ref, .04*i, 1)
            self.assertEqual(p.correction_pct, 0.)
        for sign in (1, -1):
            p = ctrl.update(replace(ref, far=160+sign*6), ref, 5., 2+sign)
            self.assertGreater(sign*p.correction_pct, 0.)
        extreme = replace(ref, near=240, far=240)
        self.assertEqual(ctrl.update(extreme, ref, 6., 4).correction_pct, 25)
        mild = replace(ref, near=170, far=170)
        fresh = Shadow().update(mild, ref, 0., 1)
        self.assertGreater(ctrl.update(mild, ref, 6.04, 4).correction_pct, fresh.correction_pct)
        self.assertEqual(ctrl.update(mild, ref, 6.08, 5), fresh)
        self.assertIsNone(ctrl.update(None, ref, 6.12, 5))
        self.assertEqual(ctrl.update(mild, ref, 6.16, 5), fresh)
        self.assertIsNone(ctrl.update(mild, ref, 6.16, 5))
        self.assertIsNone(ctrl.update(mild, None, 6.20, 5))
