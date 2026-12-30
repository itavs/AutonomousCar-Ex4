"""Offline-only paper board regression tests."""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np

from physical_camera.shadow import Road
from .board_core import BoardCore, BoardPD
from .racing import AppRaceLink


AXIS = Road(158.55, 158.66, 173.29, 96.57)


def board(direction, shift=0):
    image = np.full((180, 320, 3), 180, np.uint8)
    for y in range(100, 166):
        width = AXIS.width + (y-145)*(AXIS.width-AXIS.far_width)/30
        center = AXIS.x(y) + shift + direction * max(0, 145-y)**2 / 36
        for side, color in ((-1, 25), (1, 135), (0, 20)):
            if side or y % 20 < 10:
                x = round(center + side*width/2)
                cv2.line(image, (x-1, y), (x+1, y), (color,)*3)
    return image


class BoardTests(unittest.TestCase):
    def test_widening_turn_needs_two_edges_and_current_far_ink(self):
        for sign in (-1, 1):
            tracker = BoardCore(AXIS)
            tracker.direction = sign
            prediction = [160.,160+sign*12,160+sign*60]
            rows = [[] for _ in range(14)]
            for i in range(8):
                center = 160+sign*4*(i-4)
                half = 110-3*(i-4)
                rows[i] = [(center-half,1.), (center+sign*(i+8),1.), (center+half,1.)]
            rows[9] = [(160+sign*45,1.)]
            rows[11] = [(160+sign*85,1.)]
            with patch('vehicle_control.board_core.stripes', return_value=rows):
                fit = tracker.widening_turn(None,prediction)
                self.assertIsNotNone(fit)
                self.assertEqual(fit[0][2],160+sign*65)
                rows[11] = []
                self.assertIsNone(tracker.widening_turn(None,prediction))
                rows[11] = [(160+sign*85,1.)]
                for row in rows[:8]:
                    row.pop()
                self.assertIsNone(tracker.widening_turn(None,prediction))

    def test_small_growing_drift_requires_agreement_and_releases(self):
        for sign in (-1, 1):
            core = BoardCore(AXIS)
            def correction(x, far, rate):
                core.velocity[0] = sign*rate
                p = core.control(AXIS.near+sign*x, AXIS.far+sign*far,
                                 1., False, 0, 0., None)
                return sign*p.proposal.correction_pct
            self.assertGreaterEqual(correction(5, 4, 7), 4.)
            self.assertLess(correction(5, 4, -7), 4.)
            self.assertLess(correction(5, -2, 7), 4.)
            self.assertLess(correction(2, 2, 7), 4.)
            # Small motion with conflicting perspective should not prime
            # a correction before the response can be distinguished.
            self.assertLess(correction(5, 2, 3), 4.)

    def test_outside_offset_only_boosts_confirmed_entry(self):
        core = BoardCore(AXIS)
        for sign in (-1, 1):
            near = AXIS.near+sign*29
            far = AXIS.far+sign*34
            p = core.control(near, far, 1., True, sign, 0., None)
            self.assertGreater(p.severity, 0.)
            self.assertLessEqual(p.severity, .5)
            self.assertEqual(core.control(near, far, 1., True, 0, 0., None).severity, 0.)
            opposing = core.control(near, AXIS.far+sign*15, 1., True, -sign, .5, None)
            self.assertEqual(opposing.corner, 0)
            self.assertTrue(opposing.bend)

    def test_contrast_and_confirmation_in_both_directions(self):
        for direction in (-1, 1):
            tracker = BoardCore(AXIS)
            rgb = board(direction)
            self.assertFalse(tracker.update(None, 0., lambda: rgb).corner)
            p = tracker.update(None, .04, lambda: rgb)
            self.assertEqual(p.corner, direction)
            self.assertGreater(p.proposal.correction_pct*direction, 4.)
            self.assertFalse(tracker.update(None, .31, lambda: rgb).corner)

    def test_predictions_cannot_replace_paint(self):
        tracker = BoardCore(AXIS)
        for i in range(5):
            self.assertIsNotNone(tracker.update(None, i*.04, lambda: board(-1)))
        self.assertIsNone(tracker.update(None, .2, lambda: np.full_like(board(0), 180)))
        self.assertFalse(tracker.update(None, .24, lambda: board(-1)).corner)
        self.assertIsNone(tracker.update(None, .28))

    def test_straight_and_deviation_gate(self):
        for shift in (0, 43, -43):
            tracker = BoardCore(AXIS)
            for i in range(4):
                p = tracker.update(None, i*.04, lambda: board(0, shift))
                if shift:
                    self.assertIsNone(p)
                    self.assertEqual(tracker.rejection, "excessive deviation")
                else:
                    self.assertFalse(p.corner)

    def test_chain_requires_current_paired_edges_and_matching_direction(self):
        tracker = BoardCore(AXIS)
        tracker.direction = -1
        prediction = [160., 147., 108.]
        marks = [(164, 150), (138, 130), (108, 115)]
        pairs = [(60, 260, y, False, False) for y in (145, 150, 155, 160)]
        observation = SimpleNamespace(conflict=False, direction='L',
                                      marks=marks, boundaries=pairs)
        self.assertIsNotNone(tracker.dash_chain(observation, prediction))
        for change in (dict(conflict=True), dict(direction='R'), dict(marks=marks[:2]),
                       dict(boundaries=pairs[:2]), dict(marks=marks[:2]+[(153,115)])):
            bad = SimpleNamespace(**(vars(observation) | change))
            self.assertIsNone(tracker.dash_chain(bad, prediction))

    def test_no_steering_on_expired_or_limited_observation(self):
        pd = BoardPD(AXIS)
        with self.assertRaisesRegex(ValueError, 'fresh'):
            pd.sample(dict(lane_age_ms=100), 1., [], 0.)
        self.assertEqual(pd.sample(dict(lane_age_ms=0, limited=True), 1., [], 0.), 0.)

    def test_confirmed_preview_tapers_without_repeated_recentering(self):
        for sign in (-1, 1):
            pd, history = BoardPD(AXIS), []
            for i in range(12):
                e = dict(frame_sequence=i, lane_age_ms=10., limited=False,
                         lateral_px=-10.*sign, heading_px=7.*sign, corner=sign,
                         preview_direction=sign, correction_pct=4.25*sign, bend=True)
                turn = pd.sample(e, i/20, history, .25)
                pd.accepted(i/20, turn)
                history.append(turn)
            self.assertEqual(history[0], .25*sign)
            self.assertEqual(history[-1], .125*sign)
            self.assertTrue(all(0 < sign*u <= .25 for u in history))
            self.assertEqual(pd.sample(dict(e, limited=True), .6, history, .25), 0.)

    def test_bad_grid_or_clock_clears_prior(self):
        tracker = BoardCore(AXIS)
        self.assertIsNotNone(tracker.update(None, 1., lambda: board(1)))
        self.assertIsNone(tracker.update(None, 1., lambda: board(1)))
        self.assertIsNone(tracker.update(None, float('nan'), lambda: board(1)))
        self.assertIsNone(tracker.update(None, 2., lambda: board(1).astype(float)))
        self.assertFalse(tracker.update(None, 3., lambda: board(1)).corner)

    def test_conflicting_straight_pulse_cannot_reverse_into_lock(self):
        pd = BoardPD(AXIS)
        e = dict(frame_sequence=1, lane_age_ms=0., limited=False,
                 lateral_px=-6., heading_px=16., corner=1, bend=True,
                 correction_pct=5., severity=.3)
        self.assertEqual(pd.sample(e, 1., [-.25], .5), 0.)
        with self.assertRaisesRegex(ValueError, 'reversal'):
            pd.sample(dict(e, frame_sequence=2), 1.05, [-.5], .5)

    def test_trim_is_bounded_and_requires_fresh_straight_evidence(self):
        for side in (-1, 1):
            pd = BoardPD(AXIS)
            e = dict(lateral_px=9*side, heading_px=-2*side, lane_age_ms=20,
                     limited=False, bend=False, correction_pct=4.25*side, drift=True)
            for i in range(50):
                e['frame_sequence'] = i
                pd._predict(e,i*.05)
                pd.accepted(i*.05,0.)
            self.assertAlmostEqual(pd.trim, side*.125)
            pd._predict(dict(e, frame_sequence=50, bend=True),2.5)
            self.assertAlmostEqual(pd.trim, side*.125)
            self.assertEqual(pd.sample(dict(e, limited=True),2.55,[],0.),0.)
            self.assertEqual(pd.trim,0.)

    def test_prediction_weights_earlier_accepted_steering_more(self):
        def projected(start):
            pd = BoardPD(AXIS)
            pd.accepted(start,.25)
            pd.accepted(start+.05,0.)
            e = dict(lateral_px=9, heading_px=0, lane_age_ms=20,
                     frame_sequence=1, bend=False)
            pd._predict(e,1.)
            return e['predicted_offset']
        self.assertLess(projected(.82),projected(.94))

    def test_parallel_offset_starts_early_only_when_diverging(self):
        core = BoardCore(AXIS)
        for speed in (-1.5,1.5):
            core.velocity[0] = speed
            p = core.control(AXIS.near-9.5,AXIS.far-7.5,1.,False,0,0.,None)
            self.assertEqual(p.proposal.correction_pct<=-4,speed<0)

    def test_no_physical_opt_in_during_evaluation(self):
        with patch('socket.socket', side_effect=AssertionError):
            with self.assertRaisesRegex(ValueError, 'offline'):
                AppRaceLink(None, seconds=12, physical=True, board_core=True)
