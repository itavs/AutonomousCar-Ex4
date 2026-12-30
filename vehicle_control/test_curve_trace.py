"""Synthetic paint only. No transport or camera."""
import unittest
from unittest.mock import patch

import numpy as np
import cv2
from types import SimpleNamespace

from physical_camera.shadow import Road
from .board_core import stripes
from .curve_trace import CurveTrace, _paired, measure
from .sharp_curve import detect_arc


AXIS = Road(160, 160, 173, 97)


def paint(sign, dash=True, offset=0):
    grid = np.full((180, 320, 3), 200, np.uint8)
    for y in range(100, 166):
        half = round(86 + 1.27*(y-145))
        bend = round(max(0, 135-y)**2*.033)
        marks = [160-half+min(sign, 0)*bend, 160+half+max(sign, 0)*bend]
        if dash and y not in (125, 150):
            marks.append(160+sign*bend)
        for x in marks:
            x += offset
            if 1 <= x < 319:
                grid[y, x-1:x+2] = 15
    return grid


class CurveTraceTests(unittest.TestCase):
    @staticmethod
    def clipped_turn():
        grid = np.full((180, 320, 3), 200, np.uint8)
        cv2.line(grid, (146, 110), (292, 179), (15,)*3, 2)
        for y in (115, 133, 154):
            cv2.line(grid, (y-64, y), (y-54, y+10), (15,)*3, 4)
        return grid

    def test_center_strokes_are_not_a_second_boundary(self):
        grid = self.clipped_turn()
        for image, direction in ((grid, -1), (grid[:, ::-1], 1)):
            fit = detect_arc(image, AXIS)
            self.assertEqual(fit.direction, direction)
            self.assertIsNone(fit.inner)
            self.assertGreater(fit.proposal.heading_px*direction, 0)
            self.assertGreater(fit.proposal.correction_pct*direction, 0)
            self.assertTrue(fit.confirmed_by(SimpleNamespace(arc=fit)))
            opposite = detect_arc(image[:, ::-1], AXIS)
            self.assertFalse(fit.confirmed_by(SimpleNamespace(arc=opposite)))

    def test_arc_needs_separated_marks_and_outer_rail(self):
        grid = self.clipped_turn()
        grid[:, 140:] = 200
        self.assertIsNone(detect_arc(grid, AXIS))
        grid = self.clipped_turn()
        cv2.line(grid, (51, 115), (100, 164), (15,)*3, 4)
        self.assertIsNone(detect_arc(grid, AXIS))
        self.assertIsNone(detect_arc(paint(0), AXIS))

    def test_adjacent_stripe_does_not_replace_the_current_road(self):
        for sign in (-1, 1):
            grid = paint(sign)
            grid[110:145, 5:8] = 15
            self.assertIsNone(_paired(stripes(grid), AXIS))
            fit = measure(grid, AXIS)
            self.assertEqual(fit.turn, sign)
            self.assertAlmostEqual(fit.road.near, 160)
            self.assertGreater(sign * fit.proposal.heading_px, 0)

    def test_reconfirmation_requires_current_paint_and_expires(self):
        grid = paint(0)
        for y in range(100, 166):
            grid[y] = np.roll(grid[y], round((y-145)*.6), axis=0)
        for missing in (False, True):
            tracker = CurveTrace()
            for t in (0., .04):
                tracker.update(paint(-1), AXIS, t)
            with patch(__package__ + '.curve_trace.measure', return_value=None):
                if missing:
                    self.assertIsNone(tracker.update(np.zeros_like(grid), AXIS, .08))
                else:
                    for t in (.08, .12, .16):
                        self.assertEqual(tracker.update(grid, AXIS, t).turn, -1)
                self.assertIsNone(tracker.update(grid, AXIS, .20))

    def test_both_directions_release_and_loss(self):
        for sign in (-1, 1):
            tracker = CurveTrace()
            self.assertIsNone(tracker.update(paint(sign), AXIS, 0))
            for i in range(1, 31):
                fit = tracker.update(paint(sign), AXIS, i*.04)
                self.assertEqual(fit.turn, sign)
                self.assertGreaterEqual(fit.proposal.correction_pct*sign, 4)
            straight = tracker.update(paint(0), AXIS, 1.24)
            self.assertEqual(straight.proposal.correction_pct, 0)
            self.assertIsNone(tracker.update(None, AXIS, 1.28))
            self.assertIsNone(tracker.update(paint(sign), AXIS, 1.32))
            self.assertIsNone(tracker.update(paint(sign), AXIS, 1.52))

    def test_insufficient_or_conflicting_paint(self):
        self.assertIsNone(measure(paint(-1, dash=False), AXIS))
        self.assertIsNone(measure(paint(1, offset=100), AXIS))
        tracker = CurveTrace()
        tracker.update(paint(-1), AXIS, 0)
        self.assertIsNone(tracker.update(paint(1), AXIS, .04))
