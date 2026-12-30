"""Offline checks for the single-source candidate."""
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import cv2

from physical_camera.observation import Observation
from simulation.board_loop import AXIS, Board, Car
from .racing import AppRaceLink, RaceVision
from .single import KappaGeometry, SingleController


class SingleTests(unittest.TestCase):
    def test_memory_only(self):
        for flags in (dict(physical=True), dict(anchor=True), dict(board_core=True)):
            with self.assertRaisesRegex(ValueError, "memory-only"):
                AppRaceLink(Mock(), seconds=12, single_core=True, **flags)

    def test_policy(self):
        c = SingleController(AXIS)
        for sign in (-1, 1):
            self.assertGreater(sign*c.steering(0, sign*35, sign, False), 0)
            self.assertEqual(c.steering(sign*22, 0, 0, False), sign*4)
        self.assertEqual(c.steering(0, 0, 0, False), 0)
        self.assertEqual(c.throttle(dict(limited=False, bend=True)), 142)
        self.assertEqual(c.throttle(dict(limited=False, bend=False)), 146)
        self.assertEqual(c.throttle(dict(limited=True, bend=False)), 138)
        with self.assertRaisesRegex(ValueError, 'fresh'):
            c.sample(dict(lane_age_ms=100), 1., [], 0.)

    @patch('vehicle_control.anchor._engine', side_effect=AssertionError)
    @patch('socket.socket', side_effect=AssertionError)
    def test_only_current_paint(self, sock, engine):
        with TemporaryDirectory() as tmp:
            v = RaceVision(Mock(), Path(tmp)/'frames', AXIS, clock=lambda:1.)
            link = AppRaceLink(v, seconds=12, align=True, edge_align=True, single_core=True)
            self.assertIsInstance(link.pd, SingleController)
            image = Board(1., 2.4, AXIS).view(Car(0, 1.))
            grid = cv2.resize(image[108:], (320, 180), interpolation=cv2.INTER_AREA)
            a = KappaGeometry().update(grid, 1.)
            obs = Observation(1, 1, 1., image, a, 0., a.status, grid=grid)
            v.publish(obs)
            self.assertFalse(v.latest[0].problem)
            self.assertEqual(v.latest[0].proposal.correction_pct, 0.)
            for i, change in enumerate([dict(state='STALE'), dict(analysis=None),
                                        dict(analysis=replace(a, conflict=True))], 2):
                v.publish(replace(obs, sequence=i, received=1.+i*.04, **change))
                self.assertTrue(v.latest[0].problem)
                self.assertIsNone(v.latest[0].proposal)
