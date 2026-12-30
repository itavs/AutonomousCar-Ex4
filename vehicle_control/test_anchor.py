"""Offline boundary tests for the selectable image-space driver."""
from dataclasses import replace
from tempfile import TemporaryDirectory
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
from types import SimpleNamespace

import cv2
import numpy as np

from physical_camera.observation import Observation
from physical_camera.shadow import Road
from .anchor import Anchor, Decision, DirectLimiter, direct_path, trace_bend
from .install_anchor import ROOT
from .racing import AppRaceLink, RaceVision, RaceFrame
from .straight_vision import StraightVision

AXIS = Road(160,160,175,100)
LEFT = Decision('TRACKING',0.,20.5,Road(150,112,175,100),0)


class AnchorTests(unittest.TestCase):
    def test_perspective_trace_requires_independent_paint(self):
        for sign in (-1,1):
            a = SimpleNamespace(conflict=False,status='PARTIAL',
                                marks=((160,145),(160+sign*35,125)))
            g = np.full((180,320,3),205,np.uint8)
            self.assertIsNone(trace_bend(a,AXIS,lambda:g))
            cv2.line(g,(160-sign*105,150),(160-sign*30,120),(15,15,15),3)
            t = trace_bend(a,AXIS,lambda:g)
            self.assertEqual(t.sign,sign)
            self.assertTrue(t.follows(t))
            self.assertFalse(t.follows(replace(t,rail=t.rail+27)))
            self.assertFalse(t.follows(replace(t,sign=-sign)))
            a.marks = ((120,145),(131,125))
            self.assertIsNone(trace_bend(a,AXIS,lambda:g))

    def test_easing_only_reduces_matching_lock(self):
        from .anchor import BendTrace
        turn = LEFT.estimate(AXIS,LEFT)
        trace = BendTrace(-1,160,120,250,-40)
        self.assertEqual(trace.ease_inside(turn,AXIS).proposal.correction_pct,-6.)
        self.assertEqual(replace(trace,center=175).ease_inside(turn,AXIS).proposal.correction_pct,-4.)
        self.assertIs(replace(trace,sign=1).ease_inside(turn,AXIS),turn)
        mild = replace(turn,proposal=replace(turn.proposal,correction_pct=-4.))
        self.assertEqual(trace.ease_inside(mild,AXIS),mild)

    def test_outer_rail_crossing_ahead_requires_near_clearance(self):
        from .anchor import BendTrace, bend_position, bend_recovery
        for sign in (-1,1):
            a = SimpleNamespace(conflict=False,status='PARTIAL',boundaries=(),
                                marks=((160+sign*100,170),(160+sign*102,145),(160+sign*124,125)))
            trace = BendTrace(sign,160+sign*102,160+sign*124,160+sign*7,sign*50)
            def measure(end):
                grid = np.full((180,320,3),195,np.uint8)
                cv2.line(grid,(160+sign*7,145),(160-sign*end,175),(10,10,10),3)
                return bend_position(a,AXIS,trace,lambda:grid)
            inside = measure(80)
            self.assertTrue(inside and inside.safe)
            for edge in (-6,8,35):
                pose = measure(edge)
                self.assertFalse(pose and pose.safe)
            z = replace(LEFT,road=Road(trace.center,trace.dash,175,100),wheel=50+sign*30)
            def fit(current,previous):
                return bend_recovery(AXIS,trace,inside,previous,current,z)
            self.assertEqual(fit(z,inside).proposal.correction_pct,4*sign)
            self.assertIsNone(fit(z,None))
            self.assertIsNone(fit(replace(z,state='HOLD'),inside))
            self.assertIsNone(fit(replace(z,wheel=50-sign*30),inside))
            self.assertIsNone(fit(z,replace(inside,safe=False)))

    def test_position_checks_are_memory_only(self):
        with TemporaryDirectory() as tmp, patch('vehicle_control.anchor.Anchor'), \
                patch('socket.socket',side_effect=AssertionError('No network')):
            for physical in (True,False):
                vision = RaceVision(Mock(),Path(tmp)/str(physical),AXIS)
                AppRaceLink(vision,physical=physical,seconds=12,anchor=True,
                            clear_area=physical,independent_cutoff=physical,
                            direct=True,align=True,edge_align=True)
                self.assertEqual(vision.offline_pose,not physical)

    def test_local_flow_rejects_freeze_pan_and_uniform_translation(self):
        from .anchor import BendTrace
        trace = BendTrace(-1,150,105,245,-40)
        dy = np.arange(2.,5.,.25)
        flow = np.column_stack((9+dy,dy))
        self.assertTrue(RaceVision.bend_flow(flow,trace))
        for other in (None,flow[:4],np.zeros_like(flow),flow*[1,0],
                      np.tile([13.,3.],(10,1)),flow*[-1,1]):
            self.assertFalse(RaceVision.bend_flow(other,trace))

    def test_direct_gain_requires_two_matching_requests_and_curve_paint(self):
        for side in (-1,1):
            road = Road(160+side*4,160+side*36,175,100)
            current = Decision('TRACKING',50+15*side,20.,road,0)
            rows = [(road.x(y)-w/2,road.x(y)+w/2,y,False,False)
                    for y,w in ((150,186),(145,175),(140,162),(135,150),(125,125))]
            marks = [(road.x(y),y) for y in (150,135,120)]
            a = SimpleNamespace(status='VALID',direction='L' if side<0 else 'R',
                                conflict=False,boundaries=rows,marks=marks)
            def path(prev):
                return direct_path(a,AXIS,current.estimate(AXIS,prev),current,prev)
            self.assertEqual(path(current).proposal.correction_pct,8*side)
            self.assertEqual(path(None).proposal.correction_pct,4*side)
            self.assertEqual(path(replace(current,wheel=50+25*side)).proposal.correction_pct,4*side)
            a.status = 'PARTIAL'
            self.assertEqual(path(current).proposal.correction_pct,4*side)
            a.conflict = True
            self.assertIsNone(path(current))
            a.conflict = False
            a.boundaries = rows[2:]
            self.assertIsNone(path(current))

    def test_direct_limiter_preserves_freshness_and_reversal_interlocks(self):
        limiter = DirectLimiter(AXIS)
        e = dict(lane_age_ms=20,frame_sequence=12,lateral_px=-4,heading_px=-32,
                 correction_pct=-8,limited=False,bend=True,anchor_wheel=35.)
        with patch('vehicle_control.pd.RoadPD._demand',side_effect=AssertionError('duplicate PD')):
            self.assertEqual(limiter.sample(e,1.,[],.5),-.25)
            self.assertAlmostEqual(e['pd_raw'],-.3)
        with self.assertRaisesRegex(ValueError,'fresh'):
            limiter.sample(dict(e,lane_age_ms=100),1.05,[],.5)
        with self.assertRaisesRegex(ValueError,'reversal'):
            limiter.sample(dict(e,frame_sequence=13),1.05,[.125],.5)
        with self.assertRaisesRegex(ValueError,'Invalid Anchor'):
            limiter.sample(dict(e,anchor_wheel=float('nan')),1.1,[],.5)

    def test_corridor_needs_current_pairs_and_consistent_history(self):
        with TemporaryDirectory() as tmp:
            v = RaceVision(Mock(),Path(tmp)/'frames',AXIS)
            road = Road(135,138,200,115)
            pose = replace(LEFT,road=road).estimate(AXIS,None)
            prior = SimpleNamespace(road=road,problem='',state='VALID',single_edge=None,
                                    paired_handoff=False,edge_correction=False)
            rows = [(125-w/2,125+w/2,y,False,False)
                    for y,w in ((145,220),(140,202),(135,186),(130,170),(125,155))]
            a = SimpleNamespace(status='VALID',conflict=False,direction='S',boundaries=rows)
            self.assertEqual(v.tracked_corridor(a,pose,prior),(15,235))
            for change in (dict(boundaries=rows[1:]),dict(conflict=True),dict(direction='L'),
                           dict(boundaries=[(0,180,145,False,False)]+rows[1:]),
                           dict(status='PARTIAL')):
                bad = SimpleNamespace(**(vars(a)|change))
                self.assertIsNone(v.tracked_corridor(bad,pose,prior))
            prior.road = replace(road,near=150)
            self.assertIsNone(v.tracked_corridor(a,pose,prior))

    def test_confirmed_outward_drift_prepares_early_correction(self):
        with TemporaryDirectory() as tmp, patch('vehicle_control.anchor.Anchor') as factory:
            v = RaceVision(Mock(),Path(tmp)/'frames',AXIS)
            AppRaceLink(v,physical=False,seconds=12,anchor=True,align=True)
            v.driving = True
            grid = np.zeros((180,320,3),np.uint8)
            for seq,x in enumerate((157,154,156),1):
                rows = [(x-w/2,x+w/2,y,False,False) for y,w in
                        ((145,175),(140,162),(135,150),(130,137),(125,125),(115,100))]
                a = SimpleNamespace(status='VALID',direction='S',conflict=False,
                                    boundaries=rows,marks=[(x,145),(x,125)])
                factory.return_value.step.return_value = replace(LEFT,wheel=43,road=Road(x,x,175,100))
                v.publish(Observation(seq,1,.04*seq,grid,a,0.,'VALID',grid=grid))
                self.assertEqual(v.latest[0].proposal.correction_pct,-4 if seq==2 else 0)

    def test_launch_resolves_small_midpoint_bias_only_with_agreeing_paint(self):
        with TemporaryDirectory() as tmp:
            v = RaceVision(Mock(),Path(tmp)/'frames',AXIS)
            decision = Decision('TRACKING',46.,20.,Road(157,158,220,125),0)
            rows = [(x-w/2,x+w/2,y,False,False) for y,x,w in
                    ((150,144,236),(145,145,220),(140,146,204),
                     (135,147,188),(125,149,157),(115,150,125))]
            a = SimpleNamespace(status='VALID',direction='S',conflict=False,
                                marks=[(157,150),(158,124),(158,111)],boundaries=rows)
            self.assertIsNone(v.launch_straight(a,decision))
            pose = v.launch_straight(a,decision,midpoint_bias=True)
            self.assertEqual(pose.proposal.lateral_px,-3)
            self.assertFalse(v.aligned(dict(lateral_px=-15,heading_px=5,limited=False,bend=False)))
            for marks in (a.marks[:2],[(145,150),(146,124),(147,111)]):
                a.marks = marks
                self.assertIsNone(v.launch_straight(a,decision,midpoint_bias=True))

    def test_wide_straight_needs_independent_center_and_both_rails(self):
        from .straight_trial import alignment_hint
        with TemporaryDirectory() as tmp:
            v = RaceVision(Mock(),Path(tmp)/'frames',AXIS)
            road = Road(160,160,226,129)
            decision = Decision('TRACKING',50.,20.,road,0)
            pairs = [(160-w/2,160+w/2,y,False,False) for y,w in
                     ((150,242),(145,226),(140,210),(135,194),(125,161),(115,129))]
            a = SimpleNamespace(status='VALID',direction='S',conflict=False,
                                marks=[(160,150),(160,120)],boundaries=pairs)
            self.assertIsNotNone(v.launch_straight(a,decision))
            self.assertIn('Borders seen',alignment_hint(a,AXIS))
            for update in (dict(conflict=True),dict(direction='L'),dict(boundaries=pairs[1:]),
                           dict(marks=[(161,145),(160,140)]),dict(marks=[(173,150),(160,120)])):
                bad = SimpleNamespace(**(vars(a)|update))
                self.assertIsNone(v.launch_straight(bad,decision))
            self.assertIsNone(v.launch_straight(a,replace(decision,state='HOLD')))

    def test_setup_wait_does_not_extend_slot_or_expiry(self):
        from .control import SafetyController
        from .model import VehicleCommand
        link = SimpleNamespace(lane=SimpleNamespace(anchor=object()), setup_slot=0,
                               setup_frame=1, evidence={'frame_sequence':1},
                               iphone_sequence=True, duration_s=12.)
        c = SimpleNamespace(transport=link, steering_limit=1., throttle_limit=1.,
                            integrated=False, straight=True, race=True, sequence_index=1,
                            latest=SimpleNamespace(reason='motor pulse'), pulse_end=13.,
                            motor_window=SimpleNamespace(next_at=1.05), last_tick=1.,
                            deadline=1.1, turn_end=None, _deadline=lambda t:t+.1, _stop=Mock())
        request = VehicleCommand(0,1.)
        self.assertIs(SafetyController._motor_sample(c,request,1.052,1.052),c.latest)
        self.assertEqual((c.last_tick,c.deadline,c.motor_window.next_at),(1.,1.1,1.05))
        SafetyController._motor_sample(c,request,1.076,1.076)
        c._stop.assert_called_once_with('sequence slot missed')

    def test_single_skip_requires_fresh_stable_geometry(self):
        with TemporaryDirectory() as tmp:
            v = RaceVision(Mock(),Path(tmp)/'frames',AXIS,clock=lambda:1.09)
            v.anchor = Mock()
            v.driving = True
            z = replace(LEFT,road=AXIS,wheel=50)
            p = z.estimate(AXIS,None)
            analysis = SimpleNamespace(conflict=False,boundaries=[(72,248,145,False,False)])
            obs = Observation(10,1,1.,None,analysis,0.,'VALID')
            first = RaceFrame(**vars(obs),road=AXIS,proposal=p.proposal,problem='',
                              marker=None,estimate=p,anchor_result=z,has_cues=True)
            after = replace(first,sequence=12,received=1.07)
            for change in (dict(attempt=2),dict(sequence=13),dict(sequence=10),
                           dict(received=1.11),dict(state='STALE'),dict(has_cues=False),
                           dict(road=replace(AXIS,near=172)),dict(single_edge='right'),
                           dict(estimate=replace(p,bend=True)),dict(problem='lost'),
                           dict(anchor_result=replace(z,state='HOLD'))):
                with self.subTest(change=change):
                    v.latest = first,1,4
                    StraightVision.publish(v,replace(after,**change))
                    self.assertGreater(v.latest[1],1)
            v.latest = first,1,4
            StraightVision.publish(v,after)
            self.assertEqual(v.latest[1:],(1,5))
            StraightVision.publish(v,replace(after,sequence=14,received=1.089))
            self.assertGreater(v.latest[1],1)

    def test_clear_straight_has_one_driving_solution(self):
        with TemporaryDirectory() as tmp, patch('vehicle_control.anchor.Anchor') as factory:
            v = RaceVision(Mock(),Path(tmp)/'frames',AXIS)
            AppRaceLink(v,physical=False,seconds=12,anchor=True,align=True)
            v.driving = v.ground = True
            factory.return_value.step.return_value = replace(LEFT,road=AXIS,wheel=50)
            grid = np.zeros((180,320,3),np.uint8)
            pairs = [(160-w/2,160+w/2,y,False,False)
                     for y,w in ((145,175),(140,162),(135,150),(125,125),(115,100))]
            a = SimpleNamespace(status='VALID',direction='S',marks=[(160,145),(160,125)],
                                conflict=False,boundaries=pairs)
            with patch.object(v.tracker,'update',side_effect=AssertionError('duplicate tracker')):
                v.publish(Observation(1,1,.04,grid,a,0.,'VALID',grid=grid))
            self.assertFalse(v.latest[0].problem)
            self.assertTrue(factory.return_value.step.call_args.kwargs['straight'])

    def test_velocity_envelope_and_hold(self):
        for state in ('LOST','HOLD','unknown'):
            held = replace(LEFT,state=state)
            self.assertEqual(held.drive,128)
            self.assertIsNone(held.estimate(AXIS,LEFT))
        for v, byte in ((0,128),(10,138),(16,142),(20,146),(22,146)):
            self.assertEqual(replace(LEFT,speed=v).drive,byte)

    def test_confirmation_and_centering(self):
        self.assertEqual(LEFT.estimate(AXIS,None).corner,0)
        self.assertEqual(LEFT.estimate(AXIS,LEFT).corner,-1)
        right = replace(LEFT,wheel=100.,road=Road(170,208,175,100))
        self.assertEqual(right.estimate(AXIS,LEFT).corner,0)
        self.assertEqual(right.estimate(AXIS,right).corner,1)
        centered = replace(LEFT,road=AXIS,wheel=39.)
        self.assertEqual(centered.estimate(AXIS,LEFT).proposal.correction_pct,0.)
        self.assertIsNone(replace(LEFT,tier=3).estimate(AXIS,LEFT))

    def test_closed_gate_without_fresh_tracking(self):
        with TemporaryDirectory() as tmp, patch('vehicle_control.anchor.Anchor') as factory:
            vision = RaceVision(Mock(),Path(tmp)/'frames',AXIS)
            AppRaceLink(vision,physical=False,seconds=12,anchor=True,align=True)
            vision.driving = True
            factory.return_value.step.return_value = replace(LEFT,state='HOLD')
            grid = np.zeros((180,320,3),np.uint8)
            vision.publish(Observation(1,1,.04,grid,None,0.,'INVALID',grid=grid))
            self.assertTrue(vision.latest[0].problem)
            vision.publish(Observation(2,1,.08,None,None,0.,'STALE'))
            self.assertTrue(vision.latest[0].problem)
            self.assertEqual(factory.return_value.step.call_count,1)

    @unittest.skipUnless((ROOT/'src').exists(), 'Optional controller not installed')
    def test_engine_reset_no_network(self):
        with patch('socket.socket',side_effect=AssertionError('Network access')):
            driver = Anchor(AXIS)
            original = driver.pipe
            blank = np.full((360,640,3),180,np.uint8)
            self.assertEqual(driver.step(blank,1.,True).drive,128)
            self.assertEqual(driver.step(blank,2.,True).drive,128)
            self.assertIsNot(driver.pipe,original)
