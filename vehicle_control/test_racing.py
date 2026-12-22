"""Race timing, lane continuity and actuator checks with memory output only."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from physical_camera.shadow import Road
from .control import SafetyController
from .model import VehicleConfig
from .protocol import IPHONE_THROTTLE
from .racing import LapCounter, RaceLink, RaceVision, Tracker, RacePulses, detect, dictionary, marker_image


REF = Road(160,160,175,100)


def lane(delta=0, turn=0, state='VALID'):
    pairs = []
    for y in range(120,150,5):  # E.5 failure geometry omits row 115
        x = 160+delta+turn*(145-y)/30
        w = 175-2.5*(145-y)
        pairs.append((x-w/2,x+w/2,y,False,False))
    return SimpleNamespace(status=state, direction='R' if turn>0 else 'L' if turn<0 else 'S',
                           conflict=False,boundaries=pairs,samples=[(160,145),(160+turn,115)])


class RaceTests(unittest.TestCase):
    def test_missing_row_recovery_and_loss(self):
        tracker = Tracker(REF)
        self.assertIsNotNone(tracker.update(lane(),0))
        self.assertTrue(tracker.update(lane(state='PARTIAL'),.04).limited)
        self.assertFalse(tracker.update(lane(),.08).limited)
        self.assertTrue(tracker.update(lane(state='PARTIAL'),.15).limited)
        self.assertIsNone(tracker.update(lane(state='PARTIAL'),.26))
        self.assertIsNone(tracker.update(None,.30))

    def test_turn_preview_both_signs(self):
        for sign in (-1,1):
            path = Tracker(REF).update(lane(turn=sign*20),1.)
            self.assertTrue(path.bend)
            self.assertGreater(sign*path.proposal.correction_pct,4.)

    def test_closed_loop_with_delayed_turn_response(self):
        tracker, policy = Tracker(REF), RacePulses()
        history = []
        offset = 0.
        for i in range(1200):
            # Synthetic lateral disturbance on alternate bends and a 200 ms lag.
            if i >= 4:
                offset -= history[i-4]*24
            if i % 100 == 10:
                offset += 16 if i % 200 < 100 else -16
            bend = (9 if i % 200 < 100 else -9) if 10 <= i%100 < 15 else 0
            estimate = tracker.update(lane(offset,bend),i/20)
            e = dict(frame_sequence=i, limited=estimate.limited, **vars(estimate.proposal))
            history.append(policy.sample(e))
            self.assertLess(abs(offset), 22.)
            if i%100==99:
                self.assertLess(abs(offset), 5.)
        self.assertIn(-.25,history)
        self.assertIn(.25,history)

    def test_lap_order_debounce_loss_and_clock(self):
        detector = cv2.aruco.ArucoDetector(dictionary())
        laps = LapCounter()
        laps.start = 10
        for elapsed,code in [(1,0),(2,0),(8,1),(14,0),(16,0),(25,1),(34,0),(55,1),(61,0)]:
            rgb = np.zeros((720,1280,3),dtype=np.uint8)
            rgb[60:188,440:568] = marker_image(code,96)[:,:,None]
            self.assertEqual(detect(detector,rgb),code)
            while laps.last is not None and laps.last+.1 < min(70,10+elapsed):
                laps.observe(laps.last+.1,None,True)
            for j in range(3):
                laps.observe(10+elapsed+j*.04,code,elapsed!=25)
        stats = laps.stats()
        self.assertEqual(len(stats['crossings']),2)
        self.assertEqual(stats['provisional_laps'],1)
        self.assertAlmostEqual(stats['average_s'],14.04)

    def test_pulses_no_chatter_and_unresponsive_stop(self):
        policy = RacePulses()
        turns = []
        with self.assertRaisesRegex(ValueError,'no corrective response'):
            for i in range(30):
                turns.append(policy.sample(dict(frame_sequence=i,correction_pct=8.,limited=False,
                                                lateral_px=20.,heading_px=0.)))
        self.assertEqual(turns.count(.25),6)

    def test_minute_and_adaptive_payloads(self):
        self.enterContext(patch('socket.socket',side_effect=AssertionError))
        path = Path(self.enterContext(TemporaryDirectory()))/'run'
        now = 0.
        vision = RaceVision(Mock(),path,REF,clock=lambda:now)
        link = RaceLink(vision,clock=lambda:now)
        link.open()
        packets = []
        link._socket.sendto = lambda p,_: packets.append(p) or len(p)
        c = SafetyController(link,VehicleConfig(max_throttle=1.,max_steering=.25,expiry_s=.1),
                             trial_seconds=15,clock=lambda:now)
        self.addCleanup(c.shutdown)
        def evidence():
            bend = .51 < now < .80
            return 1,dict(frame_sequence=int(now*25),gate='straight',progress_age_ms=.04,
                          bend=bend,limited=False,correction_pct=7. if bend else 0.,
                          lateral_px=0.,heading_px=12. if bend else 0.)
        with patch.object(RaceVision,'__call__',side_effect=evidence):
            self.assertTrue(c.arm(focused=True,keys=set()).armed)
            c.straight_tick(focused=True,keys=set())
            for i in range(12001):
                now = i*.005
                c.check()
                if not c.armed:
                    break
                c.straight_tick(focused=True,keys=set(),start=i==0)
            self.assertFalse(c.armed)
            self.assertFalse(c.arm(focused=True,keys=set()).armed)
        self.assertAlmostEqual(link.neutral_at,59.98)
        active = [p for p in packets if p[10]!=128]
        self.assertEqual(len(active),1200)
        self.assertEqual(tuple(p[10] for p in active[:8]),IPHONE_THROTTLE[:-1])
        self.assertEqual({p[10] for p in active[8:]},{135,137,138})
        self.assertEqual([p[9] for p in active].count(144),3)
        self.assertTrue(all(p[14]==p[9]^p[10]^128 for p in active))
        self.assertEqual([p[9:11] for p in packets[-3:]],[bytes([128,128])]*3)
