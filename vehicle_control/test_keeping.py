"""E.5 offline feedback, timing, calibration and fail-closed tests."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from physical_camera.continuation import ContinuationAnalyzer
from physical_camera.observation import Observation
from physical_camera.shadow import PROFILE, Road
from .control import SafetyController
from .keeping import LaneVision, Pulses, validated_axis
from .model import VehicleConfig, VehicleCommand
from .protocol import SLOW_THROTTLE
from .straight_vision import SyntheticRoll
from .transport import KeepingTransport, MOTOR_INPUT_TTL_S


class KeepingTests(unittest.TestCase):
    def setUp(self):
        self.enterContext(patch('socket.socket', side_effect=AssertionError('Forbidden')))
        self.enterContext(patch('vehicle_control.straight_vision.time.sleep'))
        self.tmp = Path(self.enterContext(TemporaryDirectory()))
        self.source = SyntheticRoll(None)
        self.trace = ContinuationAnalyzer(kappa=True)
        self.now = 0.
        self.reference = Road(160,160,177,103)
        feed = Mock()
        feed.status.return_value = dict(phase='live', attempts=1)
        self.vision = LaneVision(feed, self.tmp/'clip', self.reference, clock=lambda:self.now)
        self.link = KeepingTransport(self.vision, clock=lambda:self.now)
        self.link.open()
        self.c = SafetyController(self.link, VehicleConfig(max_throttle=1., max_steering=.25,
                                  expiry_s=MOTOR_INPUT_TTL_S), trial_seconds=15, clock=lambda:self.now)
        self.addCleanup(self.c.shutdown)
        self.seq = 0
        self.packets = []
        self.link._socket.sendto = lambda p,addr: self.packets.append(p) or len(p)

    def frame(self, shift=0, loss=False):
        self.seq += 1
        im = self.source.read()[1]
        # Independent moving texture for progress, separate from lane perturbations.
        texture = im == 130
        im[texture] = 155
        if shift:
            slope = shift*4/(2.8*70)
            transform = np.float32([[1,slope,-slope*427],[0,1,0]])
            im = cv2.warpAffine(im, transform, (1280,720), borderMode=cv2.BORDER_REPLICATE)
        for col in range(496, 792, 32):
            for row in range(492+self.source.shift, 718, 52):
                patch = im[row:row+10, col:col+10]
                patch[patch == 155] = 126
        x,y,w,h = PROFILE.region(im)
        a = self.trace.update(cv2.resize(im[y:y+h,x:x+w], (320,180), interpolation=cv2.INTER_AREA), self.now)
        obs = Observation(self.seq,1,self.now,im,None if loss else a,0.,'INVALID' if loss else a.status)
        self.vision.publish(obs)
        self.vision.displayed = self.vision.saved = self.vision.latest[1],self.now

    def start(self):
        for i in range(4):
            self.now = i*.04
            self.frame()
        self.assertTrue(self.c.arm(focused=True, keys=set()).armed)
        self.c.straight_tick(focused=True,keys=set())
        self.c.straight_tick(focused=True,keys=set(),start=True)
        self.assertEqual(self.link.active_packets,1)

    def test_feedback_delayed_200ms_both_directions(self):
        self.start()
        shift = 0
        for ms in range(5,6001,5):
            self.now = (120+ms)/1000
            if ms in (400,3000):
                shift = 24 if ms == 400 else -24
            if ms >= 200 and ms % 50 == 0:
                # Synthetic plant only. Each delayed turn sample reduces error by 7 px.
                shift -= self.link.history[(ms-200)//50]*28
            if ms % 40 == 0:
                self.frame(shift)
            self.c.check()
            if self.c.armed:
                self.c.straight_tick(focused=True,keys=set())
            else:
                break
        self.assertEqual(self.c.latest.reason, 'motor timeout')
        self.assertLessEqual(self.link.neutral_at-self.link.pulse_at,6)
        self.assertEqual(self.link.history.count(.25),3)
        self.assertEqual(self.link.history.count(-.25),3)
        drive = [p for p in self.packets if p[10]!=128]
        self.assertEqual(tuple(p[10] for p in drive),SLOW_THROTTLE[:-1])
        self.assertTrue(all(p[9] in (112,128,144) and p[14]==p[9]^p[10]^128 for p in drive))
        self.assertEqual([p[9:11] for p in self.packets[-3:]],[bytes([128,128])]*3)
        self.assertFalse(self.c.arm(focused=True,keys=set()).armed)

    def test_stale(self):
        self.start()
        for i in range(1,46):
            self.now = .12+i*.005
            self.c.check()
            if not self.c.armed:
                break
            self.c.straight_tick(focused=True,keys=set())
        self.assertEqual(self.c.latest.reason,'camera lost or stale')
        self.assertEqual(self.link.last_packet[9:11],bytes([128,128]))

    def test_loss(self):
        self.start()
        self.now += .04
        self.frame(loss=True)
        self.c.check()
        self.assertFalse(self.c.armed)
        self.assertEqual(self.link.last_packet[9:11],bytes([128,128]))

    def test_excessive_deviation(self):
        self.start()
        self.now += .04
        self.frame(24)
        self.vision.reference = Road(140,145,177,103)
        self.now += .04
        self.frame(24)
        self.c.check()
        self.assertEqual(self.c.latest.reason,'excessive deviation')

    def test_emergency(self):
        self.start()
        self.c.straight_tick(focused=True,keys={'space'})
        self.assertTrue(self.c.emergency)
        self.assertFalse(self.c.armed)
        self.assertEqual(self.link.last_packet[9:11],bytes([128,128]))

    def test_focus_loss(self):
        self.start()
        self.c.straight_tick(focused=False,keys=set())
        self.assertFalse(self.c.armed)
        self.assertEqual(self.link.last_packet[9:11],bytes([128,128]))

    def test_watchdog(self):
        self.start()
        self.now += .11
        self.c.check()
        self.assertFalse(self.c.armed)
        self.assertEqual(self.c.latest.reason, 'watchdog expired')
        self.assertEqual(self.link.last_packet[9:11],bytes([128,128]))

    def test_cannot_arm_off_center(self):
        for i in range(4):
            self.now = i*.04
            self.frame(24)
        self.assertFalse(self.c.arm(focused=True, keys=set()).armed)
        self.assertFalse(self.packets)

    def test_forged_turn(self):
        self.start()
        with self.assertRaises(PermissionError):
            self.link._packet(VehicleCommand(.25,3/18),.19)

    def test_stationary_and_panning_do_not_count_as_progress(self):
        image = np.random.default_rng(1).integers(0,256,(110,160),dtype=np.uint8)
        self.assertFalse(self.vision.advancing(image,image))
        self.assertFalse(self.vision.advancing(image,np.roll(image,3,axis=1)))

    def test_persistence_and_response_limits(self):
        for values, reason in [([6]*30,'no corrective response'),
                               ([6]*11+[-6]*11+[6]*11,'oscillation')]:
            policy = Pulses()
            with self.assertRaisesRegex(ValueError,reason):
                for seq, value in enumerate(values):
                    policy.sample(dict(frame_sequence=seq,correction_pct=value))
        policy = Pulses()
        for i in range(20):
            self.assertEqual(policy.sample(dict(frame_sequence=i,correction_pct=(-1)**i*6)),0)
            self.assertEqual(policy.sample(dict(frame_sequence=i,correction_pct=6)),0)

    def test_invalid_calibration_sign(self):
        path = self.tmp/'axis.json'
        check = dict(lateral_px=20,heading_px=0,correction_pct=1000/177)
        data = dict(mode='stationary_shadow',profile=vars(PROFILE),reference=vars(self.reference),
                    checks=dict(L=check,R=check),samples_per_pose=25,control_enabled=False)
        path.write_text(json.dumps(data))
        with self.assertRaises(ValueError):
            validated_axis(path)
