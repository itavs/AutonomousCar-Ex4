"""Full-frame policy tests without the optional package, camera or UDP."""
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from physical_camera.observation import Observation
from physical_camera.shadow import Road
from .anchor import Decision, measured_dashes
from .racing import AppRaceLink, RaceVision

AXIS = Road(160., 160., 170., 95.)
CENTER = Decision('TRACKING', 50., 20., AXIS, 0)
LEFT = Decision('TRACKING', 12., 16., Road(156., 120., 170., 95.), 0)


class DashGeometryTests(unittest.TestCase):
    def test_outside_stripe_must_clear_both_planes(self):
        import cv2
        from .dash_boundary import clearance
        points = np.array([(74,340),(55,298),(20,279)])
        image = np.full((270,480,3),200,np.uint8)
        self.assertIsNone(clearance(image,AXIS,points,-1))
        cv2.line(image,(310,226),(370,263),(20,20,20),2)
        self.assertLess(clearance(image,AXIS,points,-1).offset,0)
        self.assertIsNone(clearance(image,AXIS,points[:2],-1))
        image.fill(200)
        cv2.line(image,(205,226),(268,263),(20,20,20),2)
        self.assertIsNone(clearance(image,AXIS,points,-1))

    def test_dash_controller(self):
        from .mobilcar import dash_command
        self.assertEqual(dash_command(AXIS,AXIS),50.)
        for offset in (15,100):
            left = dash_command(AXIS,replace(AXIS,far=160-offset))
            self.assertTrue(0 <= left < 50)
            self.assertEqual(dash_command(AXIS,replace(AXIS,far=160+offset)),100-left)
        with self.assertRaises(ValueError):
            dash_command(AXIS,replace(AXIS,near=float('nan')))
        with self.assertRaisesRegex(ValueError,'memory-only'):
            AppRaceLink(None,seconds=12,physical=True,dash_core=True)

    def test_projected_dashes_correct_both_rows(self):
        points = [(100,330),(80,292),(60,246)]
        r = measured_dashes(AXIS,points)
        self.assertEqual((r.near,r.far),(45.,35.))
        self.assertEqual((r.width,r.far_width),(AXIS.width,AXIS.far_width))

    def test_no_extrapolation_or_branch_after_apex(self):
        points = [(100,330),(80,292),(70,280),(200,300),(240,266)]
        r = measured_dashes(AXIS,points)
        self.assertEqual((r.near,r.far),(45.,AXIS.far))
        self.assertIsNone(measured_dashes(None,points))

    def test_reject_unreliable_chains(self):
        for points in ([(100,330),(80,292)], [(100,330),(80,292),(float('nan'),246)],
                       [(100,330),(400,292),(60,246)], [(100,330),(80,260),(60,246)],
                       [(100,330),(80,292),(-1,246)]):
            self.assertIs(measured_dashes(AXIS,points),AXIS)


class MobilcarTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        for name in ('socket.socket', 'physical_camera.observation.ContinuationAnalyzer',
                     'vehicle_control.racing.Tracker.update'):
            guard = patch(name, side_effect=AssertionError(name))
            guard.start()
            self.addCleanup(guard.stop)
        feed = Mock()
        feed.status.return_value = dict(phase='live', attempts=1)
        self.v = RaceVision(feed, Path(tmp.name)/'frames', AXIS, clock=lambda:self.now)
        with patch('vehicle_control.anchor.Anchor') as factory:
            self.link = AppRaceLink(self.v, seconds=12, mobilcar=True,
                                    physical=False, clock=lambda:self.now)
            factory.assert_called_once_with(AXIS, native=True)
        self.engine = self.v.anchor
        self.engine.pipe.last.curve = SimpleNamespace(confident=True, e_far=-.4,
                                                       centre=np.zeros((3,2)))
        self.engine.pipe.curve.cl.to_image.return_value = (
            np.array([324.,312.,240.]), np.array([340.,311.,269.]))
        self.rgb = np.full((360,640,3), 185, np.uint8)
        self.seq = 0

    def step(self, decision, state='IMAGE', attempt=1):
        self.seq += 1
        self.now = self.seq*.04
        self.engine.step.return_value = decision
        self.v.publish(Observation(self.seq, attempt, self.now, self.rgb, None, 0., state))
        frame, epoch, _ = self.v.latest
        self.v.saved = self.v.displayed = (epoch,self.now)
        return frame

    def test_full_image_and_single_policy(self):
        stamp = perf_counter()
        obs = self.v.observer.process(dict(image=self.rgb, sequence=1, attempt=1,
                                           received=stamp),stamp)
        self.assertIs(obs.image, self.rgb)
        self.assertEqual(obs.state,'IMAGE')
        self.assertFalse(self.step(CENTER).problem)
        self.assertIs(self.engine.step.call_args.args[0],self.rgb)
        self.v.driving = True
        self.link.active_packets = 20
        for _ in range(8):
            frame = self.step(LEFT)
        ok, self.link.evidence = self.v()
        self.assertTrue(ok)
        self.assertEqual(frame.estimate.corner, -1)
        turn = self.link.correction()
        self.assertLess(turn,0.)
        self.link._check_steering(turn)
        self.assertEqual(self.link.sequence[20],142)
        self.now += .3
        self.assertIsNone(self.v()[0])

    def test_inside_limit_mirrors_both_directions(self):
        for side in (-1,1):
            e = dict(corner=side, correction_pct=16*side, mobilcar=True)
            self.assertEqual(AppRaceLink.corner_target(dict(e,lateral_px=0)),.625)
            self.assertEqual(AppRaceLink.corner_target(dict(e,lateral_px=-14*side)),.25)

    def test_dash_cruise_and_missing_paint(self):
        self.v.dash_core = self.v.driving = True
        self.link.active_packets = 20
        cue = self.engine.pipe.last.curve
        cue.source = 'center'
        cue.chain = cue.centre
        for _ in range(6):
            self.step(replace(LEFT,wheel=95.,speed=16.))
        ok,self.link.evidence = self.v()
        self.assertTrue(ok)
        self.assertLess(self.link.correction(),0.)
        self.assertEqual(self.link.sequence[20],146)
        cue.source = 'none'
        self.assertIsNone(self.step(LEFT).proposal)

    def test_no_blind_hold_or_restart(self):
        hold = replace(LEFT, state='HOLD')
        self.assertTrue(self.step(hold).problem)
        self.v.driving = True
        self.step(LEFT)
        self.step(LEFT)
        self.assertFalse(self.step(hold).problem)
        self.assertFalse(self.step(hold).problem)
        self.assertTrue(self.step(hold).problem)
        self.step(LEFT)
        self.step(LEFT)
        self.assertTrue(self.step(hold,attempt=2).problem)

    def test_loss_conflict_and_bounds(self):
        self.v.driving = True
        self.step(LEFT)
        self.step(LEFT)
        self.engine.pipe.last.curve.confident = False
        self.assertTrue(self.step(replace(LEFT,state='HOLD')).problem)
        for d in (replace(LEFT,road=None), replace(LEFT,state='LOST'), replace(LEFT,tier=3),
                  replace(LEFT,wheel=float('nan')), replace(LEFT,speed=0.),
                  replace(LEFT,road=replace(AXIS,near=220.))):
            self.assertIsNone(self.step(d).proposal)
        self.assertEqual(self.step(replace(LEFT,wheel=95.)).proposal.correction_pct,0)
        self.assertTrue(self.step(CENTER,state='STALE').problem)
