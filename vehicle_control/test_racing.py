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
from .road_path import (RoadPath, RoadEstimate, bend_severity, curved_corridor,
                        offset_corridor, quadratic, wrapping_corridor)
from .racing import CalibrationVision, SteeringCalibration, preview_turn, TRACK_LIMIT
from physical_camera.observation import Observation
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
    def test_faded_outer_stripe_needs_fresh_paint_and_expires(self):
        rgb = np.full((180,320,3), 155, dtype=np.uint8)
        rows = {}
        for y in range(155,129,-5):
            x = 252 + round(1.4*(y-145))
            rows[y] = [75-.3*(y-145)]
            rgb[y,x-1:x+2] = 113
            rgb[y,x+7:] = (100,94,79)
        a = SimpleNamespace(status='PARTIAL', conflict=False, direction='L',
                            marks=[(159,144),(137,124),(118,115)],
                            samples=[(159,145),(137,124),(102,109)],
                            boundaries=[], edge_rows=rows, strokes=[])
        def path():
            p = RoadPath(REF)
            p.resolve_offset = True
            p.last = (1.,160)
            p.strong = 1.
            p.confirmed = -1
            p.pending = (1.,-1,160,15)
            return p
        p = path()
        for t in (1.04,1.09,1.14):
            self.assertEqual(p.update(a,t,lambda:rgb).corner,-1)
        self.assertIsNone(p.update(a,1.18,lambda:rgb))
        self.assertIsNone(path().update(a,1.04))
        blank = rgb.copy()
        blank[145] = 155
        self.assertIsNone(path().update(a,1.04,lambda:blank))
        self.assertIsNone(path().update(a,1.04,lambda:rgb[:,:,::-1]))
        a.conflict = True
        self.assertIsNone(path().update(a,1.04,lambda:rgb))

    def test_distant_dash_after_flat_third_mark_still_needs_directional_agreement(self):
        a = lane(turn=-30)
        a.samples = [(120,145),(120,128),(81,105)]
        a.marks = [(117,172),(120,146),(120,128),(117,117),(99,110)]
        a.extension = [(81,105)]
        a.conflict = True
        a.edge_rows = dict(zip(range(160,114,-5), [
            [23,236],[29,230],[36,223],[42,216],[48,210],
            [55,204],[62,198],[68,192],[74,186],[68,180]]))
        self.assertEqual(offset_corridor(a,REF,131,-1).corner,-1)
        a.marks[3] = (138,117)
        self.assertIsNone(offset_corridor(a,REF,131,-1))

    def test_recover_split_chain_only_with_unique_paint_and_full_borders(self):
        a = lane(turn=-30,state='PARTIAL')
        a.direction = 'S'
        a.samples = [(124,145),(125,135),(125,135)]
        a.marks = [(122,160),(125,135)]
        a.edge_rows = dict(zip(range(160,114,-5), [
            [27,244],[35,238],[43,233],[51,228],[59,222],
            [66,218],[64,212],[60,207],[54,202],[41,196]]))
        a.boundaries = []
        paint = [*a.marks,(106,120),(86,112)]
        path = RoadPath(REF)
        path.resolve_offset = True
        path.last, path.strong, path.confirmed = (0.,139.),0.,-1
        a.strokes = paint
        for t in (.04,.12,.20):
            self.assertTrue(path.update(a,t).measured_chain)
        for bad in (paint[:-1],paint+[(114,118)],paint[:2]+[(143,120),(158,112)]):
            a.strokes = bad
            self.assertFalse(offset_corridor(a,REF,139,-1).measured_chain)
        a.strokes = paint
        with patch.dict(a.edge_rows,{115:[41]}):
            self.assertFalse(offset_corridor(a,REF,139,-1).measured_chain)
        self.assertIsNone(offset_corridor(a,REF,139,0))
        self.assertIsNone(path.update(None,.24))
        self.assertIsNone(path.update(a,.28))

    def test_offset_conflict_requires_two_borders_and_agreeing_distant_paint(self):
        a = lane(turn=-30)
        a.samples = [(122,145),(124,124),(88,108)]
        a.marks = [(116,168),(123,142),(124,124)]
        a.extension = [(107,115),(88,108)]
        a.conflict = True
        a.edge_rows = dict(zip(range(160,114,-5), [
            [20,238],[28,232],[36,228],[44,222],[52,218],
            [60,212],[68,208],[73,202],[68,198],[60,193]]))
        def fit(sign=-1):
            return offset_corridor(a,REF,133,sign)
        self.assertGreater(fit().offset_curve,25)
        self.assertIsNone(fit(0))
        self.assertIsNone(fit(1))
        for row,xs in [(120,[68]),(120,[68,211]),(115,[60,64]),(130,[])]:
            with patch.dict(a.edge_rows,{row:xs}):
                self.assertIsNone(fit())
        a.extension[-1] = (142,108)
        self.assertIsNone(fit())
        a.extension[-1] = (88,108)
        a.marks[1] = (210,142)
        self.assertIsNone(fit())

    def test_offset_partial_cannot_renew_strong_timestamp(self):
        a = lane(turn=-40,state='PARTIAL')
        a.samples = [(123,145),(108,118),(69,106)]
        a.marks = [(119,173),(124,148),(108,118),(89,110)]
        a.edge_rows = dict(zip(range(160,114,-5), [
            [27,242],[35,236],[43,232],[50,226],[58,221],
            [66,216],[73,211],[70,206],[64,201],[52,196]]))
        a.boundaries = []
        path = RoadPath(REF)
        path.resolve_offset = True
        path.last, path.strong, path.confirmed = (0.,138.),0.,-1
        self.assertEqual(path.update(a,.04).corner,-1)
        self.assertEqual(path.update(a,.12).corner,-1)
        self.assertEqual(path.strong,0.)
        self.assertIsNone(path.update(a,.17))

    def test_partial_bend_needs_current_dashes_between_both_edges(self):
        a = lane(turn=-50,state='PARTIAL')
        a.samples = [(152,145),(119,123),(74,111)]
        a.marks = [(180,170),(144,138),(119,123),(96,115)]
        a.edge_rows = dict(zip(range(160,120,-5), [
            [52,284],[54,274],[53,262],[52,250],
            [51,238],[48,225],[44,212],[36,198]]))
        def fit():
            return curved_corridor(a,-1,REF,150,require_dashes=True)
        self.assertIsNotNone(fit())
        with patch.dict(a.edge_rows,{130:[44]}):
            self.assertIsNone(fit())
        with patch.dict(a.edge_rows,{145:[52,201]}):
            self.assertIsNone(fit())
        a.marks[1] = (168,138)
        self.assertIsNone(fit())
        a.marks.pop()
        self.assertIsNone(fit())

    def test_opposite_near_offset_requires_fresh_far_chain_to_reacquire(self):
        for sign in (-1,1):
            a = lane(turn=sign*45)
            a.marks = a.samples = [(160-sign*12,158),(160+sign*8,132),(160+sign*30,120)]
            tr = Tracker(REF,app_range=True)
            tr.path.update = Mock(return_value=RoadEstimate(
                73-sign*14,247-sign*14,-sign*.6,sign*42,sign*22,sign,False))
            with patch('vehicle_control.racing.bend_severity',return_value=1.):
                for t in (0,.04):
                    self.assertEqual(tr.update(a,t).proposal.correction_pct,0)
                self.assertGreater(sign*tr.update(a,.08).proposal.correction_pct,0)
                self.assertGreater(tr.update(a,.12).severity,.5)
                a.conflict = True
                self.assertEqual(tr.update(a,.16).severity,0)
                a.conflict = False
                self.assertEqual(tr.update(a,.5).proposal.correction_pct,0)

    def test_wrapping_turn_needs_dashes_and_continuous_current_edges(self):
        a = lane(turn=-40,state='PARTIAL')
        a.marks = [(161,155),(132,133),(113,121)]
        a.edge_rows = dict(zip(range(160,119,-5), [
            [60,305],[60,297],[60,290],[59,282],[57,275],
            [54,268],[50,259],[35],[23]]))
        self.assertIsNotNone(wrapping_corridor(a,-1,REF,171))
        self.assertIsNone(wrapping_corridor(a,1,REF,171))
        self.assertIsNone(wrapping_corridor(a,-1,REF,150))
        for y,xs in [(125,[]),(125,[35,39]),(145,[59]),(120,[46])]:
            with patch.dict(a.edge_rows,{y:xs}):
                self.assertIsNone(wrapping_corridor(a,-1,REF,171))
        a.marks.pop()
        self.assertIsNone(wrapping_corridor(a,-1,REF,171))

    def test_bend_gain_requires_current_two_sided_shape_and_confirmed_turn(self):
        from .racing import AppRaceLink
        from .protocol import app_steering
        for sign in (-1,1):
            a = lane(turn=sign*46)
            a.marks = a.samples = [(160,145),(160+sign*12,125),(160+sign*46,110)]
            def rows(deflection):
                result = {}
                for y in range(160,109,-5):
                    w = 87+1.25*(y-145)
                    pair = [160-w,160+w]
                    pair[int(sign>0)] += sign*deflection*(max(0,140-y)/20)**2
                    result[y] = pair
                return result
            levels = []
            for severity in (0,15,24):
                a.edge_rows = rows(severity)
                levels.append(bend_severity(a,sign))
            self.assertEqual(levels,[0.,.5,1.])
            tr = Tracker(REF,app_range=True)
            tr.path.update = Mock(return_value=RoadEstimate(
                73+sign*5,247+sign*5,-sign*.4,sign*46,sign*22,sign,False))
            self.assertEqual(tr.update(a,0).severity,0.)
            p = tr.update(a,.04)
            target = AppRaceLink.corner_target(dict(correction_pct=p.proposal.correction_pct,
                                                     severity=p.severity))
            self.assertEqual(app_steering(sign*target),32 if sign<0 else 223)
            tr.path.update.return_value = RoadEstimate(
                73-sign*8,247-sign*8,-sign*.5,sign*46,sign*22,sign,False)
            self.assertAlmostEqual(tr.update(a,.06).severity,9/17)
            a.conflict = True
            self.assertEqual(tr.update(a,.08).severity,0.)
            a.conflict = False
            self.assertEqual(tr.update(a,.12).severity,0.)
            self.assertEqual(tr.update(a,.36).severity,0.)
            a.edge_rows[130].append(100)
            self.assertEqual(bend_severity(a,sign),0.)
            a.edge_rows = rows(0)
            a.edge_rows[125][int(sign>0)] += sign*12
            self.assertEqual(bend_severity(a,sign),0.)

    def test_app_drift_needs_outward_trend_and_resets(self):
        for sign in (-1,1):
            tr = Tracker(REF,app_range=True)
            for i in range(4):
                p = tr.update(lane(delta=sign*(2+i)),i*.05)
            self.assertTrue(p.drift)
            self.assertGreaterEqual(sign*p.proposal.correction_pct,4)
            self.assertFalse(tr.update(lane(delta=sign*4),.20).drift)
            self.assertIsNone(tr.update(None,.25))
            self.assertFalse(tr.update(lane(delta=sign*6),.30).drift)
            self.assertFalse(tr.update(lane(),.35).drift)
            self.assertFalse(Tracker(REF).update(lane(delta=sign*16),0).drift)

    def test_drift_pulse_is_bounded_and_requires_fresh_support(self):
        evidence = dict(limited=False, bend=False, drift=True, corner=0,
                        lateral_px=-12.,heading_px=-2.,correction_pct=-6.)
        p = RacePulses()
        self.assertEqual([p.sample(dict(evidence,frame_sequence=i)) for i in range(11)],
                         [0.,-.25,-.25,-.25]+[0.]*7)
        for fault in (dict(drift=False),dict(limited=True),dict(frame_sequence=1),
                      dict(correction_pct=0.),dict(correction_pct=6.)):
            p = RacePulses()
            p.sample(dict(evidence,frame_sequence=0))
            self.assertEqual(p.sample(dict(evidence,frame_sequence=1)),-.25)
            self.assertEqual(p.sample({**evidence,'frame_sequence':2,**fault}),0.)

    def test_app_corner_compensates_for_perspective_without_relaxing_loss(self):
        for sign in (-1,1):
            a = lane(turn=sign*30)
            center = REF.near+sign*30
            a.marks = a.samples = [(center,145),(center+sign*3,128),(center+sign*34,110)]
            tr = Tracker(REF,app_range=True)
            def bend(heading, limited=False):
                return RoadEstimate(center-87,center+87,-sign*heading/30,
                                    sign*34,sign*25,sign,limited)
            tr.path.update = Mock(side_effect=[bend(-3),bend(-18),bend(-3,True),None])
            self.assertGreaterEqual(sign*tr.update(a,0).proposal.correction_pct,4)
            self.assertEqual(tr.update(a,.04).proposal.correction_pct,0)
            self.assertTrue(tr.update(a,.08).limited)
            self.assertFalse(tr.hold)
            self.assertIsNone(tr.update(None,.12))

    def test_edge_clipping_still_needs_eight_measured_pairs(self):
        a = lane(turn=-30)
        a.marks = a.samples = [(116,145),(94,128),(30,110)]
        rows = [(16,271),(19,264.5),(21.5,258.5),(23.5,252),(25,246),
                (25,240),(24,233.5),(22.5,227.5),(19,221.5),(214.5,)]
        a.edge_rows = {170-5*i:xs for i,xs in enumerate(rows)}
        self.assertIsNotNone(curved_corridor(a,-1,REF,134))
        for y,xs in [(170,(271,)),(135,()),(130,(19,21,221)),(125,(21,214))]:
            with patch.dict(a.edge_rows,{y:xs}):
                self.assertIsNone(curved_corridor(a,-1,REF,134))

    def test_connected_inner_border_reaches_margin_at_next_scanline(self):
        # A bend may enter the image margin at row 120 rather than 125.
        rows = [(26,261),(29,254.5),(32,248.5),(34,242.5),(36,236.5),
                (36,231.5),(35,224.5),(32,219),(27,212.5),(13.5,206)]
        for sign in (-1,1):
            def mirror(x):
                return x if sign<0 else 319-x
            a = lane(turn=sign*20)
            a.marks = a.samples = [(mirror(x),y) for x,y in [(123,145),(97,124),(58,111)]]
            a.edge_rows = {165-5*i:sorted(map(mirror,xs)) for i,xs in enumerate(rows)}
            prev = mirror(137)
            self.assertIsNotNone(curved_corridor(a,sign,REF,prev))
            for broken in [(),(1,206),(13,16,206),(30,206),(26,206)]:
                with patch.dict(a.edge_rows,{120:sorted(map(mirror,broken))}):
                    self.assertIsNone(curved_corridor(a,sign,REF,prev))

    def test_inner_edge_leaves_view_but_turn_still_has_measured_support(self):
        rows = [(15,250),(19,244),(22,238),(24,232),(26,227),
                (26.5,221),(26,215),(24,210),(19.5,204),(198,)]
        for sign in (-1,1):
            a = lane(turn=sign*20)
            mirror = lambda x: x if sign<0 else 319-x
            a.marks = a.samples = [(mirror(x),y) for x,y in [(113,145),(88,123),(51,111)]]
            a.edge_rows = {165-5*i:sorted(map(mirror,xs)) for i,xs in enumerate(rows)}
            prev = mirror(127)
            self.assertIsNotNone(curved_corridor(a,sign,REF,prev))
            self.assertIsNone(curved_corridor(a,sign,REF,prev+15))
            for y,xs in [(125,()),(125,(18,19)),(130,(24,)),(145,(26,260)),
                         (135,(12,215)),(120,(22,198)),(125,(float('nan'),))]:
                with patch.dict(a.edge_rows,{y:sorted(map(mirror,xs))}):
                    self.assertIsNone(curved_corridor(a,sign,REF,prev))

    def test_current_paint_required_beyond_dash_cutoff(self):
        a = lane(state='PARTIAL')
        a.direction = 'L'
        a.marks = [(155,146),(129,128)]
        a.samples = [*a.marks,(85,113)]
        pairs = [(64,299),(65,292),(65,284),(64,277),(62,270),(59,262),(54,254),(42,246)]
        a.edge_rows = {160-5*i:xs for i,xs in enumerate(pairs)}
        a.edge_rows[120] = (25,)
        self.assertIsNotNone(curved_corridor(a,-1,REF,171))
        self.assertIsNone(curved_corridor(a,1,REF,171))
        self.assertIsNone(curved_corridor(a,-1,REF,140))
        for y, xs in [(120,()),(120,(25,29)),(145,(64,)),(130,(54,280))]:
            with patch.dict(a.edge_rows,{y:xs}):
                self.assertIsNone(curved_corridor(a,-1,REF,171))

    def test_crossing_arc_requires_current_boundaries_and_prior_turn(self):
        from .road_path import crossing_arc
        rows = {155:[84,284], 150:[87,277], 145:[90,270], 140:[90,262],
                135:[89,255], 130:[86,248], 125:[81], 120:[74]}
        a = SimpleNamespace(status='PARTIAL', direction='L', conflict=False,
                            samples=[(171,145),(133,118),(117,111)],
                            marks=[(182,153),(133,118)], edge_rows=rows)
        arc = crossing_arc(a,-1,REF,179)
        self.assertTrue(arc.crossing_arc)
        self.assertIsNone(crossing_arc(a,1,REF,179))
        self.assertIsNone(crossing_arc(a,-1,REF,160))
        for y, xs in [(145,[90]), (125,[81,83]), (120,[85]), (155,[84,315])]:
            a.edge_rows = {**rows, y:xs}
            self.assertIsNone(crossing_arc(a,-1,REF,179))
        a.edge_rows = rows
        a.conflict = True
        self.assertIsNone(crossing_arc(a,-1,REF,179))
        a.conflict = False
        tr = Tracker(REF,app_range=True)
        start = RoadEstimate(75,255,.65,-45,-20,-1,False)
        approach = RoadEstimate(83,263,.65,-45,-20,-1,False)
        tr.path.update = Mock(side_effect=[arc,start,approach,arc,None])
        self.assertEqual(tr.update(a,0).proposal.correction_pct,0)
        for t in (.04,.08,.12):
            self.assertLessEqual(tr.update(a,t).proposal.correction_pct,-4)
        self.assertIsNone(tr.update(None,.16))
        self.assertEqual(tr.hold,0)

    def test_app_turn_survives_near_midpoint_crossing_and_releases(self):
        for sign in (-1,1):
            tr = Tracker(REF,app_range=True)
            a = lane(turn=sign*20)
            def estimate(x, h, preview, corner):
                center = REF.near+sign*x
                return RoadEstimate(center-87,center+87,-sign*h/30,sign*preview,
                                    sign*25,corner,False)
            tr.path.update = Mock(side_effect=[estimate(6,5,22,sign),
                                               estimate(-14,6,44,sign),
                                               estimate(-4,14,20,0),
                                               estimate(0,0,0,0)])
            for t in (0,.04,.08):
                p = tr.update(a,t)
                self.assertEqual(p.corner,sign)
                self.assertGreaterEqual(p.proposal.correction_pct*sign,4)
            p = tr.update(lane(),.12)
            self.assertEqual((p.corner,p.proposal.correction_pct),(0,0.))

    def test_fixed_left_pulse_and_abort(self):
        self.enterContext(patch('socket.socket', side_effect=AssertionError))
        for ms, fault in [(50,None), (100,None), (150,None), (500,None), (500,'camera'),
                          (500,'stall'), (500,'focus'), (500,'emergency')]:
            with self.subTest(ms=ms, fault=fault):
                self.run_calibration(ms, fault)

    def test_open_loop_arc(self):
        self.enterContext(patch('socket.socket', side_effect=AssertionError))
        for fault in (None, 'camera', 'stall', 'focus', 'emergency'):
            for level, seconds in ((.25, 6), (.375, 6), (.375, 12), (.375, 20)):
                with self.subTest(fault=fault, level=level, seconds=seconds):
                    self.run_calibration(None, fault, level, seconds)

    def test_app_measurement_schedule_and_interlocks(self):
        self.enterContext(patch('socket.socket', side_effect=AssertionError))
        for fault in (None, 'camera', 'stall', 'focus', 'emergency'):
            with self.subTest(fault=fault):
                self.run_calibration(None, fault, .375, 4, measurement=True)

    def run_calibration(self, ms, fault, level=.25, seconds=6, measurement=False):
        from .racing import LeftArc, MeasuredArc
        from .race_record import arc_stats
        arc = ms is None
        path = Path(self.enterContext(TemporaryDirectory()))/'run'
        now = 0.
        vision = CalibrationVision(Mock(), path, REF, clock=lambda: now)
        link = (MeasuredArc(vision, clock=lambda: now) if measurement else
                LeftArc(vision, steering_limit=level, seconds=seconds, clock=lambda: now) if arc else
                SteeringCalibration(vision, pulse_ms=ms, clock=lambda: now))
        link.open()
        packets = []
        link._socket.sendto = lambda p, _: packets.append((now,p)) or len(p)
        c = SafetyController(link, VehicleConfig(max_throttle=1., max_steering=level, expiry_s=.1),
                             trial_seconds=15, clock=lambda: now)
        self.addCleanup(c.shutdown)
        def evidence():
            if now>=1.025 and fault=='camera':
                return None, dict(gate='camera lost or stale')
            return 1, dict(frame_sequence=int(now*25), gate='camera ready',
                           progress_age_ms=501 if now>=1.025 and fault=='stall' else 40)
        with patch.object(CalibrationVision, '__call__', side_effect=evidence):
            self.assertTrue(c.arm(focused=True, keys=set()).armed)
            c.straight_tick(focused=True, keys=set())
            for i in range(seconds*200+10 if arc else 410):
                now = i*.005
                if i == 205 and fault == 'emergency':
                    c.stop('emergency', emergency=True)
                c.check()
                if not c.armed:
                    break
                c.straight_tick(focused=not (i>=205 and fault=='focus'), keys=set(), start=i==0)
            self.assertFalse(c.armed)
            self.assertFalse(c.arm(focused=True, keys=set()).armed)
        active = [(t,p) for t,p in packets if p[10]!=128]
        if arc:
            left = 80 if measurement else 104 if level == .375 else 112
            cycles = {4:6, 6:10, 12:22, 20:38}[seconds]
            expected = [left] if fault else ([left]*9+[128])*cycles
            events = [dict(memory_s=t, packet_hex=p.hex()) for t,p in packets]
            stats = arc_stats(events, 'memory_s', level, seconds, measurement=measurement)
            self.assertEqual(stats['target_cycles'], cycles)
            groups = stats['pulses']
            with self.assertRaises(ValueError):
                arc_stats(events, 'memory_s', .25 if level == .375 else .375)
            self.assertEqual(len(groups), 1 if fault else cycles)
            if not fault:
                for group in groups:
                    self.assertTrue(group['centered_under_power'])
                    self.assertAlmostEqual(group['handoff_ms'], 450, delta=6)
        else:
            n = 1 if fault else ms//50
            expected = [112]*n+([] if fault else [128]*(20-n))
        self.assertEqual([p[9] for t,p in active], [128]*20+expected)
        self.assertEqual(tuple(p[10] for t,p in active), IPHONE_THROTTLE[:-1]+((146 if measurement else 138),)*(len(active)-8))
        self.assertEqual(packets[-1][1][9:11], bytes([128,128]))
        if fault:
            self.assertLess(link.neutral_at, 1.05)
        elif arc:
            self.assertAlmostEqual(link.neutral_at, seconds-.02)
        else:
            self.assertAlmostEqual(active[20+n][0]-active[20][0], ms/1000, delta=.006)
            self.assertAlmostEqual(link.neutral_at, 1.98)

    def test_extended_pulse_requires_calibration_or_confirmed_corner(self):
        path = Path(self.enterContext(TemporaryDirectory()))
        vision = CalibrationVision(Mock(), path/'cal', REF)
        with self.assertRaises(ValueError):
            SteeringCalibration(vision, pulse_ms=550)
        link = SteeringCalibration(vision, pulse_ms=500)
        self.assertEqual(link.max_turn_slots, 10)
        race = RaceLink(RaceVision(Mock(), path/'race', REF))
        race.history = [.25]*3
        race.evidence = dict(limited=False, correction_pct=14., bend=False)
        with self.assertRaises(PermissionError):
            race._check_steering(.25)
        link.active_packets = link.start_slot + 10
        with self.assertRaises(PermissionError):
            link._check_steering(-.25)

    def test_calibration_accepts_missing_lane_but_requires_live_preview_and_recording(self):
        feed = Mock()
        feed.status.return_value = dict(phase='live', attempts=1)
        path = Path(self.enterContext(TemporaryDirectory()))/'run'
        vision = CalibrationVision(feed, path, REF, clock=lambda: now)
        with self.assertRaises(ValueError):
            RaceLink(vision)
        link = SteeringCalibration(vision, pulse_ms=50)
        image = np.zeros((360,640,3), dtype=np.uint8)
        for i in range(5):
            now = i*.04
            vision.publish(Observation(i, 1, now, image, None, 1., 'INVALID'))
            vision.displayed = vision.saved = (1, now)
        self.assertEqual(link.check_lane(), 1)
        vision.saved = None
        self.assertIsNone(link.check_lane())
        vision.saved = (1, now)
        vision.displayed = None
        self.assertIsNone(link.check_lane())
        vision.displayed = (1, now)
        feed.status.return_value['attempts'] = 2
        self.assertIsNone(link.check_lane())
        feed.status.return_value['attempts'] = 1
        now += .21
        self.assertIsNone(link.check_lane())

    def test_quadratic_join_at_different_depths(self):
        for y0 in (125,130,140):
            for sign in (-1,1):
                points = [(y,sign*.04*max(0,y0-y)**2) for y in range(145,109,-5)]
                self.assertAlmostEqual(quadratic(points),points[-1][1])

    def test_approach_requires_consistent_strokes_and_connected_border(self):
        for sign in (-1,1):
            a = lane(turn=sign*4)
            a.direction = 'S'
            a.samples = a.marks = [(160,145),(160,123),(160+sign*6,110)]
            a.boundaries.append((66.25,253.75,150,False,False))
            a.edge_rows = {y:[l,r] for l,r,y,_,_ in a.boundaries}
            for y, shift in [(115,6),(110,15)]:
                a.edge_rows[y] = [160+sign*(4*(145-y)/30+87.5+1.25*(y-145)+shift)]
            tr = RoadPath(REF)
            got = [tr.update(a,i*.04).approach for i in range(3)]
            self.assertEqual(got, [0,0,sign])
            self.assertEqual(tr.update(a,.5).approach, 0)
            a.edge_rows[115] = []
            for i in range(4):
                self.assertEqual(tr.update(a,.54+i*.04).approach, 0)
            a.edge_rows[115] = [160+sign*60]
            a.marks = [(160,145),(160,123),(160,110)]
            for i in range(4):
                self.assertEqual(tr.update(a,.8+i*.04).approach, 0)

    def test_preview_cannot_override_opposition_or_missing_progress(self):
        for sign in (-1,1):
            base = dict(limited=False, bend=False, corner=0, lateral_px=-9*sign,
                        heading_px=5*sign, correction_pct=0., progress_age_ms=30.)
            for change in (dict(limited=True), dict(corner=-sign), dict(lateral_px=19.),
                           dict(heading_px=-sign*5), dict(correction_pct=-3*sign),
                           dict(progress_age_ms=None), dict(progress_age_ms=201.)):
                e = {**base, **change}
                preview_turn(e, sign, REF.width)
                self.assertNotIn('approach', e)
            policy = RacePulses()
            turns = []
            for i in range(9):
                e = dict(base, frame_sequence=i, brief=True)
                preview_turn(e, sign, REF.width)
                turns.append(policy.sample(e))
            self.assertEqual(turns, [0.,.25*sign]+[0.]*7)

    def test_branch_requires_connected_ink_and_independent_strokes(self):
        for sign in (-1,1):
            tr = RoadPath(REF)
            a = lane()
            a.marks = ()
            a.samples = [(160,145),(160,130),(160+15*sign,115)]
            a.direction = 'R' if sign>0 else 'L'
            a.edge_rows = {}
            a.boundaries = []
            for y in range(155,119,-5):
                half = (175+2.5*(y-145))/2
                turn = .045*(145-y)**2
                x = 160+sign*(half+turn)
                a.edge_rows[y] = [160-half,160+half,x]
                l,r = 160-half,160+half
                if y==120:
                    if sign>0:
                        r = x
                    else:
                        l = x
                a.boundaries.append((l,r,y,False,False))
            a.strokes = ()
            self.assertIsNone(tr.update(a,0))
            a.strokes = [(160+12*sign,131),(160+28*sign,117),(160+45*sign,110)]
            self.assertEqual(tr.update(a,.04).corner,0)
            self.assertEqual(tr.update(a,.08).corner,sign)
            a.edge_rows[130] = []
            self.assertIsNone(tr.update(a,.12))
            self.assertIsNone(tr.update(None,.16))

    def test_bad_samples_cannot_reuse_last_path(self):
        tr = RoadPath(REF)
        a = lane()
        self.assertIsNotNone(tr.update(a,0))
        a.samples[-1] = (float('nan'),115)
        self.assertIsNone(tr.update(a,.04))
        self.assertIsNone(tr.update(lane(state='PARTIAL'),.08))

    def test_level_entry_with_subpixel_jitter_and_two_bending_strokes(self):
        for sign in (-1, 1):
            a = lane()
            a.boundaries.append((66.25,253.75,150,False,False))
            a.direction = 'R' if sign > 0 else 'L'
            a.conflict = True
            a.marks = [(160,150), (160-.03*sign,124), (160+6*sign,111)]
            a.extension = [(160+20*sign,105)]
            a.samples = [a.marks[0],a.marks[1],a.extension[0]]
            tr = Tracker(REF)
            self.assertIsNone(tr.update(a,0))
            for i in range(1,9):
                p = tr.update(a,i*.04)
                self.assertEqual(p.corner,sign)
                self.assertGreater(sign*p.proposal.correction_pct,4)
            for bad in ([(160,150),(160-6*sign,124),(160+6*sign,111)],
                        [(160,150),(160,124),(160,111)]):
                a.marks = bad
                self.assertIsNone(tr.update(a,.6))
                self.assertIsNone(tr.update(a,.64))
            a.marks = [(160,150),(160,124),(160+6*sign,111)]
            a.boundaries.pop()
            self.assertIsNone(tr.update(a,.68))
            self.assertIsNone(tr.update(a,.72))
            a.boundaries.append((66.25,253.75,150,False,False))
            a.marks[-1] = (160+2*sign,115)
            a.extension = [(160+8*sign,108),a.samples[-1]]
            self.assertIsNone(tr.update(a,.76))
            self.assertEqual(tr.update(a,.80).corner,sign)

    def test_compensate_turn_only_with_coherent_pan_and_forward_flow(self):
        flow = np.tile([16.,3.],(10,1))
        bg = np.tile([15.,0.],(10,1))
        self.assertFalse(RaceVision.forward_flow(flow))
        self.assertTrue(RaceVision.turning_progress(flow,bg,-1))
        self.assertTrue(RaceVision.turning_progress(flow*[-1,1],-bg,1))
        for other in (None,-bg,bg+[0,3],np.zeros_like(bg),np.vstack([bg,-bg])):
            self.assertFalse(RaceVision.turning_progress(flow,other,-1))
        self.assertFalse(RaceVision.turning_progress(bg,bg,-1))
        self.assertFalse(RaceVision.turning_progress(flow,bg,0))

    def test_opposing_far_edges_can_only_bridge_a_dense_near_corridor(self):
        a = lane()
        a.boundaries.append((66.25,253.75,150,False,False))
        a.samples = a.marks = [(160,145),(160,123),(138,105)]
        a.direction, a.conflict = 'L', True
        tr = Tracker(REF)
        with patch('vehicle_control.road_path.border_curve',
                   return_value=[(-1,-14.,2),(1,12.,2)]):
            self.assertIsNone(tr.update(a,0))
        tr.update(lane(),.04)
        with patch('vehicle_control.road_path.border_curve',
                   return_value=[(-1,-14.,2),(1,12.,2)]):
            p = tr.update(a,.08)
            self.assertTrue(p.near_only and p.limited)
            self.assertFalse(p.corner or p.approach)
            self.assertIsNone(tr.update(a,.15))
        tr.update(lane(),.19)
        a.boundaries.pop()
        with patch('vehicle_control.road_path.border_curve',
                   return_value=[(-1,-14.,2),(1,12.,2)]):
            self.assertIsNone(tr.update(a,.23))

    def test_near_only_requires_recent_support_and_measured_edges(self):
        a = lane(state='PARTIAL')
        a.marks = [(160,145),(160,125),(160,110)]
        a.boundaries = [(72.5-1.25*d,247.5+1.25*d,145+d,False,False)
                        for d in (0,5,10,15)]
        tr = Tracker(REF)
        self.assertIsNone(tr.update(a,0))
        tr.update(lane(),.04)
        p = tr.update(a,.08)
        self.assertTrue(p.near_only and p.limited)
        self.assertFalse(p.corner or p.approach)
        self.assertIsNone(tr.update(a,.15))
        tr.update(lane(),.19)
        a.boundaries[1]=(105,250,150,False,False)
        self.assertIsNone(tr.update(a,.23))

    def test_short_window_needs_relative_motion_and_valid_support(self):
        image = np.zeros((360,640,3),np.uint8)
        for dt,road,background,limited,ok in (
                (.134,4,-2,False,True),(.134,4,4,False,False),
                (.134,0,0,False,False),(.134,4,None,False,False),
                (.11,4,-2,False,False),(.134,4,-2,True,False)):
            vision = RaceVision(Mock(),Path(self.enterContext(TemporaryDirectory()))/'run',REF)
            vision.edge_align = True
            def flow(prev,current):
                dy = background if prev.shape[0]==210 else road
                return None if dy is None else np.tile([0.,dy],(12,1))
            vision.road_flow = flow
            for t in (0.,dt):
                obs = SimpleNamespace(image=image,received=t,estimate=SimpleNamespace(limited=limited))
                vision.latest = obs,1,10
                vision.update_progress(obs)
            self.assertEqual(vision.progress is not None,ok)

    def test_clipped_straight_needs_matched_pairs_and_inward_marks(self):
        from .racing import clipped_straight
        for sign in (-1,1):
            def flip(x):
                return x if sign>0 else 319-x
            a = lane(state='PARTIAL')
            a.direction = 'L' if sign>0 else 'R'
            a.marks = [(flip(234),161),(flip(224),128)]
            a.boundaries = []
            a.edge_rows = {}
            for y in range(115,161,5):
                xs = [108-.8*(y-145)]
                if y<=145:
                    xs.append(318+2.2*(y-145))
                row = sorted(map(flip,xs))
                a.edge_rows[y] = row
                if 125<=y<=145:
                    a.boundaries.append((*row,y,False,False))
            self.assertGreater(sign*clipped_straight(a,REF).proposal.correction_pct,0)
            for change in (dict(conflict=True),dict(marks=a.marks[:1]),
                           dict(boundaries=a.boundaries[:-1]),
                           dict(edge_rows={**a.edge_rows,120:[80,160,260]}),
                           dict(edge_rows={**a.edge_rows,155:[]})):
                self.assertIsNone(clipped_straight(SimpleNamespace(**(vars(a)|change)),REF))

    def test_perspective_offset_requires_same_side_at_both_depths(self):
        from .racing import PathEstimate, straight_offset
        from physical_camera.shadow import Proposal
        for sign in (-1,1):
            a = lane()
            a.marks = [(160+sign*6,y) for y in (140,120,110)]
            a.boundaries = []
            for y in range(115,146,5):
                mid = 160+sign*(18-(145-y)/5)
                half = (175+(y-145)*2.5)/2
                a.boundaries.append((mid-half,mid+half,y,False,False))
            p = PathEstimate(Road(160+18*sign,160+12*sign,175,100),
                             Proposal(18*sign,-6*sign,5*sign),False,False,None,None)
            self.assertTrue(straight_offset(a,REF,p))
            for change in (dict(direction='L'),dict(status='PARTIAL'),dict(conflict=True),
                           dict(marks=[(160-sign*4,140)]),dict(boundaries=a.boundaries[1:])):
                self.assertFalse(straight_offset(SimpleNamespace(**(vars(a)|change)),REF,p))

    def test_centered_dash_requires_a_confirmed_straight(self):
        from .racing import centered_straight, PathEstimate
        from physical_camera.shadow import Proposal
        a = lane()
        a.marks = [(155,157),(159,128),(163,114)]
        a.boundaries = []
        for y in range(115,161,5):
            w = 175+(y-145)*2.5
            x = 160+16*w/175
            a.boundaries.append((x-w/2,x+w/2,y,False,False))
        p = PathEstimate(Road(176,169,175,100),Proposal(16,-7,3),False,False,88.5,263.5)
        self.assertLess(abs(centered_straight(a,REF,p).proposal.lateral_px),.08*REF.width)
        for bad in (dict(direction='L'),dict(conflict=True),dict(marks=a.marks[:2]),
                    dict(boundaries=a.boundaries[:-1]),dict(marks=[(190,y) for _,y in a.marks])):
            self.assertIsNone(centered_straight(SimpleNamespace(**(vars(a)|bad)),REF,p))

    def test_overlapping_progress_windows_and_epoch_reset(self):
        path = Path(self.enterContext(TemporaryDirectory()))/'run'
        vision = RaceVision(Mock(),path,REF)
        texture = np.random.default_rng(5).integers(0,256,(360,640,3),dtype=np.uint8)

        def tick(i, shift, epoch=1):
            image = cv2.warpAffine(texture,np.float32([[1,0,0],[0,1,shift]]),(640,360))
            obs = SimpleNamespace(image=image,received=i*.04)
            vision.latest = obs,epoch,10
            vision.update_progress(obs)

        for i in range(8):
            tick(i,i*.16)
        self.assertEqual(vision.progress,(1,.28))
        self.assertTrue(vision.slow_sample[2])
        for i in range(8,30):
            tick(i,7*.16)
        self.assertLess(vision.progress[1],.5)
        tick(30,5,2)
        self.assertIsNone(vision.progress)
        self.assertIsNone(vision.slow_sample)

    def test_app_progress_requires_whole_window_and_stops_on_freeze(self):
        vision = RaceVision(Mock(),Path(self.enterContext(TemporaryDirectory()))/'run',REF)
        vision.tracker.app_range = True
        image = np.zeros((360,640,3),np.uint8)
        def tick(i):
            obs = SimpleNamespace(image=image,received=i*.04,
                                  estimate=SimpleNamespace(limited=False,corner=0))
            vision.latest = obs,1,10
            vision.update_progress(obs)
        forward = np.tile([5.,3.],(12,1))
        with patch.object(vision,'road_flow',side_effect=[forward]*4+[None]):
            for i in range(4):
                tick(i)
                self.assertIsNone(vision.progress)
            tick(4)
            self.assertEqual(vision.progress,(1,.16))
        for i in range(5,26):
            tick(i)
        self.assertEqual(vision.progress,(1,.16))

    def test_low_flow_never_overrides_partial_support_or_launch(self):
        path = Path(self.enterContext(TemporaryDirectory()))/'run'
        link = RaceLink(RaceVision(Mock(),path,REF))
        for i in range(11):
            link.active_packets = i
            link.evidence = dict(creeping=True,limited=i==9,bend=True,
                                 correction_pct=0.,frame_sequence=i)
            link.correction()
        self.assertEqual(tuple(link.sequence[:8]),IPHONE_THROTTLE[:-1])
        self.assertEqual(link.sequence[8:11],[138,135,138])

    def test_edge_only_approach_with_curved_inner_border(self):
        for sign in (-1, 1):
            a = lane()
            a.marks = ()
            a.samples = [(160,145), (160,130), (160+14*sign,105)]
            a.boundaries = []
            for y in range(160,109,-5):
                half = (175+2.5*(y-145))/2
                curl = {115:7, 110:20}.get(y,0)
                a.boundaries.append((160-half-(curl if sign<0 else 0),
                                     160+half+(curl if sign>0 else 0),y,False,False))
            tr = Tracker(REF)
            self.assertEqual(tr.update(a,0).corner,0)
            p = tr.update(a,.04)
            self.assertEqual(p.corner,sign)
            for i in range(2,6):
                p = tr.update(a,i*.04)
            self.assertGreater(sign*p.proposal.correction_pct,4)
            a.boundaries.pop(-2)
            self.assertIsNone(tr.update(a,.24))

    def test_corner_requires_matching_dash_and_edge_over_time(self):
        for sign in (-1, 1):
            tr = Tracker(REF)
            a = lane()
            a.samples = a.marks = [(160,145), (160,130), (160+24*sign,108)]
            a.conflict = True
            self.assertIsNone(tr.update(a,0))
            a.boundaries = [(l-shift if sign < 0 else l, r+shift if sign > 0 else r,
                             y, False, False)
                            for l,r,y,_,_ in a.boundaries for shift in [max(0,130-y)]]
            self.assertIsNone(tr.update(a,.04))
            p = tr.update(a,.08)
            self.assertEqual(p.corner, sign)
            self.assertGreater(sign*p.proposal.correction_pct,4)
            self.assertIsNone(tr.update(a,.4))
            self.assertIsNone(tr.update(None,.44))
            self.assertIsNone(tr.update(a,.48))

    def test_widening_curve_needs_confirmed_turn_and_current_paint(self):
        a = lane()
        a.direction = 'L'
        a.marks = a.samples = [(153,145),(121,123),(78,110)]
        a.edge_rows = {135:[59,251],130:[56,245],125:[49,238],120:[33,230],115:[15]}
        rows = [(62,287),(63,280),(64,273),(64,265),(63,258),(61,251),(57,243)]
        a.boundaries = [(l,r,160-5*i,False,False) for i,(l,r) in enumerate(rows)]
        tr = Tracker(REF)
        tr.update(a,0)
        self.assertEqual(tr.update(a,.04).corner,-1)
        a.boundaries.pop()
        self.assertIsNone(Tracker(REF).update(a,.08))
        self.assertEqual(tr.update(a,.08).corner,-1)
        a.boundaries.pop()
        a.status = 'PARTIAL'
        self.assertEqual(tr.update(a,.12).corner,-1)
        self.assertIsNone(tr.update(a,.25))
        a.status = 'VALID'
        self.assertIsNone(tr.update(a,.29))

        for fault in ('ambiguous','opposite','conflict'):
            a.boundaries = [(l,r,160-5*i,False,False) for i,(l,r) in enumerate(rows)]
            a.direction, a.conflict, a.edge_rows[125] = 'L',False,[49,238]
            tr = Tracker(REF)
            tr.update(a,0)
            self.assertEqual(tr.update(a,.04).corner,-1)
            a.boundaries.pop()
            if fault=='ambiguous':
                a.edge_rows[125].append(44)
            elif fault=='opposite':
                a.direction = 'R'
            else:
                a.conflict = True
            self.assertIsNone(tr.update(a,.08))

    def test_horizon_outlier_does_not_destroy_supported_calibration_band(self):
        a = lane()
        a.marks = [(160,145), (160,125), (160,110)]
        a.boundaries.extend([(110,210,115,False,False), (104,204,110,False,False)])
        p = Tracker(REF).update(a,0)
        self.assertAlmostEqual(p.proposal.correction_pct,0)
        a.boundaries[3] = (80,205,135,False,False)
        self.assertIsNone(Tracker(REF).update(a,0))

    def test_short_dash_chain_requires_connected_measured_near_edges(self):
        a = lane(turn=-20)
        a.marks = a.samples = [(163,140),(163,133),(143,109)]
        rows = [(81,240),(87,234),(93,228),(99,221),(103,216),(103,210),(98,204)]
        a.boundaries = [(l,r,140-5*i,False,False) for i,(l,r) in enumerate(rows)]
        a.edge_rows = {y:(l,r) for l,r,y,_,_ in a.boundaries}
        a.edge_rows.update({145:(75,246),150:(69,252),155:(62,258),160:(56,264)})

        def follow():
            path = RoadPath(REF)
            path.update(lane(),0)
            return path.update(a,.04)

        self.assertIsNone(RoadPath(REF).update(a,0))
        self.assertAlmostEqual(follow().left,75,delta=1)
        for broken in [(), (69,), (69,180,252), (60,252), (float('nan'),252)]:
            with self.subTest(broken=broken):
                a.edge_rows[150] = broken
                self.assertIsNone(follow())

    def test_far_edge_jump_does_not_contaminate_near_only_fit(self):
        for sign in (-1,1):
            a = lane()
            a.marks = a.samples = [(160,145),(161,122),(160,111)]
            a.boundaries = []
            for y in range(160,114,-5):
                half = (175+2.5*(y-145))/2
                jump = 18 if y<=120 else 0
                a.boundaries.append((160-half-(jump if sign<0 else 0),
                                     160+half+(jump if sign>0 else 0),y,False,False))
            tr = Tracker(REF)
            self.assertIsNone(tr.update(a,0))
            tr.update(lane(),.04)
            p = tr.update(a,.08)
            self.assertTrue(p.near_only and p.limited)
            self.assertAlmostEqual(p.road.near,160)
            self.assertFalse(p.corner or p.approach)
            self.assertIsNone(tr.update(a,.15))
            tr.update(lane(),.19)
            a.boundaries[3] = (85,260,145,False,False)
            self.assertIsNone(tr.update(a,.23))

    def test_unlinked_paint_only_bridges_a_recent_straight(self):
        a = lane()
        a.boundaries.extend([(66.25,253.75,150,False,False),
                             (110,210,115,False,False),(103,204,110,False,False)])
        a.strokes = [(152,140),(154,122),(154,111)]
        tr = Tracker(REF)
        self.assertIsNone(tr.update(a,0))
        self.assertIsNotNone(tr.update(lane(),.04))
        self.assertTrue(tr.update(a,.08).limited)
        self.assertFalse(tr.update(lane(),.12).limited)
        for t in (.16,.20,.24,.27):
            self.assertTrue(tr.update(a,t).limited)
        self.assertIsNone(tr.update(a,.29))
        tr.update(lane(),.32)
        a.strokes.pop()
        self.assertIsNone(tr.update(a,.36))

    def test_drift_prediction_is_bounded_and_resets_on_loss(self):
        tr = Tracker(REF)
        for i in range(6):
            p = tr.update(lane(2*i),i*.04)
        self.assertAlmostEqual(p.proposal.lateral_px,10)
        self.assertLessEqual(p.proposal.correction_pct,(.85*12-3)*100/REF.width)
        tr.update(None,.24)
        self.assertEqual(tr.update(lane(),.28).proposal.correction_pct,0)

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
            e = dict(frame_sequence=i, limited=estimate.limited, bend=estimate.bend,
                     **vars(estimate.proposal))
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
                turns.append(policy.sample(dict(frame_sequence=i,correction_pct=8.,limited=False,bend=True,
                                                lateral_px=20.,heading_px=0.)))
        self.assertEqual(turns.count(.25),6)

    def test_long_turn_requires_continuing_visual_support(self):
        for sign in (-1, 1):
            for change in (dict(limited=True), dict(bend=False), dict(corner=0),
                           dict(heading_px=0.), dict(correction_pct=9.*sign),
                           dict(frame_sequence=4), dict(corner=-sign)):
                policy = RacePulses()
                e = dict(limited=False, bend=True, corner=sign, brief=False,
                         correction_pct=14.*sign, lateral_px=5.*sign, heading_px=18.*sign)
                for i in range(5):
                    turn = policy.sample(dict(e, frame_sequence=i))
                    self.assertEqual(turn, .25*sign if i else 0.)
                self.assertEqual(policy.sample({**e, 'frame_sequence':5, **change}), 0.)
                for i in range(6,13):
                    self.assertEqual(policy.sample(dict(e, frame_sequence=i)), 0.)

    def test_extended_turn_deadline_and_neutral(self):
        self.enterContext(patch('socket.socket', side_effect=AssertionError))
        for stall in (False, True):
            now = 0.
            path = Path(self.enterContext(TemporaryDirectory()))/'run'
            vision = RaceVision(Mock(), path, REF, clock=lambda: now)
            link = RaceLink(vision, seconds=6, clock=lambda: now)
            link.open()
            packets = []
            link._socket.sendto = lambda p, _: packets.append((now, p)) or len(p)
            c = SafetyController(link, VehicleConfig(max_throttle=1., max_steering=.25, expiry_s=.1),
                                 trial_seconds=15, clock=lambda: now)
            self.addCleanup(c.shutdown)
            def evidence():
                turn = .5 <= now < 1.1
                return 1, dict(frame_sequence=int(now*25), gate='straight', progress_age_ms=20,
                               bend=turn, corner=-int(turn), limited=False, brief=not turn,
                               correction_pct=-14.*turn, lateral_px=-5.*turn, heading_px=-18.*turn)
            with patch.object(RaceVision, '__call__', side_effect=evidence):
                self.assertTrue(c.arm(focused=True, keys=set()).armed)
                c.straight_tick(focused=True, keys=set())
                for i in range(260):
                    now = i*.005
                    c.check()
                    if not c.armed:
                        break
                    if not stall or now <= 1.0:
                        c.straight_tick(focused=True, keys=set(), start=i==0)
                self.assertEqual(c.armed, not stall)
            left = [t for t,p in packets if p[9]==112]
            self.assertEqual(len(left), 10)
            t, p = next((t,p) for t,p in packets if t>left[-1])
            self.assertLessEqual(t-left[0], .50001)
            self.assertEqual(p[9], 128)
            self.assertEqual(p[10]==128, stall)

    def test_edge_includes_boundary_pixel_and_excludes_outside(self):
        from .racing import edge_position, edge_path
        for sign in (-1,1):
            for distance in (87,88,89):
                center = 160+sign*distance
                a = lane(0)
                a.marks = [(center,150),(center,120)]
                a.boundaries = []
                for y in range(125,146,5):
                    half = 88+1.25*(y-145)
                    a.boundaries.append((center-half,center+half,y,False,False))
                self.assertEqual(edge_position(a,REF),distance<=88)
                self.assertEqual(edge_path(a,REF) is not None,distance<=88)
                a.marks = []
                self.assertIsNone(edge_path(a,REF))
        self.assertIsNone(edge_position(None,REF))

    def test_prestart_stop_reports_actual_reason_without_a_pulse(self):
        from .race_record import stop_summary
        events = [dict(armed=True,reason='motor ready'),
                  dict(armed=False,reason='excessive deviation'),
                  dict(armed=False,reason='shutdown')]
        self.assertEqual(stop_summary(events,0),('before drive: excessive deviation',None))
        self.assertEqual(stop_summary(events[2:],0),('not armed',None))
        self.assertEqual(stop_summary(events,1),('no confirmed local neutral handoff',None))
        events[1]['since_pulse_ms'] = 550
        self.assertEqual(stop_summary(events,1),('excessive deviation',.55))

    def test_split_stripe_needs_agreement_on_distance_and_contrast(self):
        from .racing import recheck_far_stripes
        previous = SimpleNamespace(left=100,right=270)
        rows = [(y,100-(y-145),270+(y-145)) for y in range(125,156,5)]
        rows.append((115,130,231))
        ink = [[] for _ in range(14)]
        with patch('vehicle_control.board_core.stripes',return_value=ink):
            for closer,other,expected in ((1.,.55,241),(.55,1.,231),(1.,1.,231)):
                ink[10] = [(241,closer),(237.5,other)]
                self.assertEqual(recheck_far_stripes(rows,lambda:None,previous)[-1][2],expected)

    def test_far_stripe_swap_needs_unique_current_ink_and_stable_near_pair(self):
        from .racing import edge_path
        for sign in (-1,1):
            center = 160+sign*60
            a = lane()
            a.marks = [(center,150),(center,120)]
            a.boundaries = []
            for y in range(115,156,5):
                half = 87.5+1.25*(y-145)
                a.boundaries.append((center-half,center+half,y,False,False))
            prior = edge_path(a,REF)
            self.assertIsNotNone(prior)
            l,r,*rest = a.boundaries[0]
            a.boundaries[0] = (l+10 if sign<0 else l,r-10 if sign>0 else r,*rest)
            self.assertIsNone(edge_path(a,REF))
            grid = np.full((180,320,3),220,np.uint8)
            def current():
                return grid
            self.assertIsNone(edge_path(a,REF,current,previous=prior))
            x = int(r if sign>0 else l)
            grid[115,x-1:x+2] = 20
            self.assertIsNone(edge_path(a,REF,current))
            self.assertIsNotNone(edge_path(a,REF,current,previous=prior))
            grid[115,x-1:x+2] = 220
            grid[115,[x-2,x+2]] = 20
            self.assertIsNone(edge_path(a,REF,current,previous=prior))
            grid[115,x-2:x+3] = 20
            a.boundaries = a.boundaries[:-2]
            self.assertIsNone(edge_path(a,REF,current,previous=prior))

    def test_crossing_dash_requires_converging_measured_borders(self):
        from .racing import edge_path
        for sign in (-1,1):
            a = lane(50*sign)
            x = 160+50*sign
            for y in (150,155,160):
                w = 175+2.5*(y-145)
                a.boundaries.append((x-w/2,x+w/2,y,False,False))
            a.marks = [(x,119),(x,133),(x,164)]
            prior = edge_path(a,REF)
            a.marks[-1] = (x-14*sign,165.7)
            self.assertIsNone(edge_path(a,REF))
            self.assertIsNotNone(edge_path(a,REF,previous=prior))
            closer = lane(48*sign)
            closer.marks = [(x,119),(x,150)]
            self.assertIsNone(edge_path(a,REF,previous=edge_path(closer,REF)))
            for bad in ([(x,119),(x,133)],[(x,119),(x,133),(x+20,166)],
                        [(x,119),(x,133),(x,171)]):
                a.marks = bad
                self.assertIsNone(edge_path(a,REF,previous=prior))
            a.marks = [(x,119),(x,133),(x,166)]
            a.boundaries.pop()
            self.assertIsNone(edge_path(a,REF,previous=prior))

    def test_paired_progress_between_packets_cannot_revive_expired_alignment(self):
        from .racing import AppRaceLink
        self.enterContext(patch('socket.socket',side_effect=AssertionError))
        now = 0.
        vision = RaceVision(Mock(),Path(self.enterContext(TemporaryDirectory()))/'run',REF)
        lane_feed = self.enterContext(patch.object(RaceVision,'__call__'))
        link = AppRaceLink(vision,seconds=12,align=True,edge_align=True,
                           physical=False,clock=lambda:now,board_core=False)
        link.started_session = 1
        link.pulse_at = 0.
        link.history.append(.25)
        e = dict(frame_sequence=1,alignment=1,edge_correction=True,three_cues=True,
                 lateral_px=55.,lane_age_ms=8,progress_age_ms=10)
        link._check_recovery(e)
        for seq in (2,3,4):
            now = .8+seq*.04
            lane_feed.return_value = (1,dict(e,frame_sequence=seq,lateral_px=51.))
            self.assertEqual(link.check_lane(),1)
        self.assertGreater(link.edge_deadline,1.)
        now = link.edge_deadline
        lane_feed.return_value = (1,dict(e,frame_sequence=5,lateral_px=44.))
        link.check_lane()
        with self.assertRaisesRegex(ValueError,'Edge correction timeout'):
            link._check_recovery(link.evidence)

    def test_oblique_straight_requires_linear_far_borders_and_dash_chord(self):
        from .racing import edge_path
        for sign in (-1,1):
            a = lane(39*sign,12*sign)
            a.boundaries = []
            a.edge_rows = {}
            for y in range(105,161,5):
                center = 160+sign*(39+.4*(145-y))
                half = (175+2.5*(y-145))/2
                a.edge_rows[y] = [center-half,center+half]
                a.boundaries.append((center-half,center+half,y,False,False))
            a.marks = [(160+sign*x,y) for x,y in [(16,160),(29,134),(38,119),(45,111)]]
            self.assertIsNone(edge_path(a,REF))
            fit = edge_path(a,REF,diagonal=sign)
            self.assertGreater(sign*fit.proposal.correction_pct,0)
            a.edge_rows[105][int(sign>0)] += sign*10
            self.assertIsNone(edge_path(a,REF,diagonal=sign))
            a.edge_rows[105][int(sign>0)] -= sign*10
            a.marks[-1] = (160+sign*36,111)
            self.assertIsNone(edge_path(a,REF,diagonal=sign))

    def test_offset_turn_needs_both_curvature_and_dashes(self):
        from .racing import offset_turn
        for sign in (-1,1):
            def flip(x):
                return x if sign<0 else 320-x
            a = lane()
            a.direction = 'L' if sign<0 else 'R'
            a.boundaries = []
            for y,l,r in zip(range(120,146,5),[60,58,53,47,38,31],[186,190,194,198,204,208]):
                a.boundaries.append((*sorted((flip(l),flip(r))),y,False,False))
            a.marks = [(flip(124),148),(flip(123),124),(flip(110),112)]
            p = SimpleNamespace(bend=True,limited=False,near_only=False,approach=0,
                proposal=SimpleNamespace(correction_pct=7*sign,lateral_px=40*sign),
                road=SimpleNamespace(near=flip(120)),corner=sign)
            self.assertEqual(offset_turn(a,REF,p),sign)
            a.conflict = True
            self.assertFalse(offset_turn(a,REF,p))
            a.conflict = False
            a.boundaries.pop(1)
            self.assertFalse(offset_turn(a,REF,p))

    def test_bottom_dash_needs_a_local_measured_pair(self):
        from .racing import edge_path
        for direction in (-1,1):
            a = lane(20*direction)
            center = 160+20*direction
            a.marks = [(center,119),(center,134),(center,166.3)]
            self.assertIsNone(edge_path(a,REF))
            a.boundaries.append((center-112,center+112,165,False,True))
            self.assertIsNone(edge_path(a,REF))
            a.boundaries[-1] = (center-112,center+112,165,False,False)
            self.assertIsNotNone(edge_path(a,REF))
            a.marks[-1] = (center+12,166.3)
            self.assertIsNone(edge_path(a,REF))

    def test_edge_exit_latches_emergency(self):
        self.enterContext(patch('socket.socket', side_effect=AssertionError))
        from .racing import AppRaceLink
        vision = RaceVision(Mock(),Path(self.enterContext(TemporaryDirectory()))/'run',REF)
        link = AppRaceLink(vision,seconds=12,align=True,edge_align=True,physical=False)
        link.open()
        controller = SafetyController(link,VehicleConfig(max_steering=1.,max_throttle=1.,expiry_s=.1),
                                      trial_seconds=15)
        with patch.object(RaceVision,'__call__',return_value=(1,dict(gate='straight',
                          limited=False,bend=False,lateral_px=0,heading_px=0))):
            self.assertTrue(controller.arm(focused=True,keys=set()).armed)
        with patch.object(RaceVision,'__call__',return_value=(None,dict(gate='axis outside lane'))):
            controller.check()
            self.assertFalse(controller.armed)
            self.assertTrue(controller.emergency)
            self.assertEqual(link.last_packet[9:11],bytes([128,128]))
        controller.shutdown()

    def test_heading_degrees_are_independent_of_lateral_percentage(self):
        from .racing import image_heading
        for sign in (-1,1):
            self.assertAlmostEqual(image_heading(sign*30*np.tan(np.radians(22))),sign*22)

    def test_three_spaced_points_need_consistent_dashes_and_a_near_row(self):
        from .racing import two_cue_path
        for sign in (-1,1):
            a = lane(state='PARTIAL')
            center = 160+sign*16
            a.marks = [(center,y) for y in (155,135,115)]
            a.boundaries = []
            for y in (115,130,145):
                x = center-sign*(175+2.5*(y-145))/2
                a.boundaries.append((x,None,y,False,True) if sign>0 else (None,x,y,True,False))
            self.assertGreater(sign*two_cue_path(a,REF).proposal.correction_pct,0)
            self.assertIsNone(two_cue_path(a,REF,bottom=True))
            for change in (dict(boundaries=a.boundaries[:2]),dict(marks=a.marks[:2]),
                           dict(conflict=True),dict(marks=[(center+30,y) for _,y in a.marks])):
                self.assertIsNone(two_cue_path(SimpleNamespace(**(vars(a)|change)),REF))

    def test_two_cue_fit_requires_independent_compatible_paint(self):
        from .racing import two_cue_path
        for sign in (-1,1):
            obs = lane(0, state='PARTIAL')
            obs.marks = [(170,150),(170,120)]
            obs.boundaries = []
            for y in range(115,156,5):
                edge = 170+sign*(175+(y-145)*2.5)/2
                obs.boundaries.append((edge,None,y,False,True) if sign<0 else
                                      (None,edge,y,True,False))
            fit = two_cue_path(obs,REF)
            self.assertAlmostEqual(fit.road.near,170)
            for bad in (dict(conflict=True),dict(marks=[(170,150)]),
                        dict(boundaries=[]), dict(marks=[(265,150),(260,120)])):
                self.assertIsNone(two_cue_path(SimpleNamespace(**(vars(obs)|bad)),REF))

    def test_bottom_crossing_is_directional_and_needs_multiple_rows(self):
        from .racing import two_cue_path, edge_position
        from .straight_trial import contact_hint
        for sign,side in ((1,'RIGHT'),(-1,'LEFT')):
            obs = lane(state='PARTIAL')
            obs.marks = [(160+sign*(83+.28*(y-145)),y) for y in (113,123,142,171)]
            obs.boundaries = []
            for y in range(110,171,5):
                x = 160+sign*(9-.95*(y-145))
                obs.boundaries.append((x,None,y,False,True) if sign>0 else
                                      (None,x,y,True,False))
            self.assertFalse(edge_position(obs,REF))
            self.assertIsNone(two_cue_path(obs,REF))
            self.assertGreater(sign*two_cue_path(obs,REF,bottom=True).proposal.correction_pct,0)
            self.assertIn(side,contact_hint(obs,REF,'axis outside lane'))
            for bad in (dict(conflict=True),dict(marks=obs.marks[:2]),
                        dict(boundaries=obs.boundaries[:-2])):
                self.assertIsNone(two_cue_path(SimpleNamespace(**(vars(obs)|bad)),REF,bottom=True))

    def test_offset_recovery_before_centered_launch(self):
        from .racing import AppRaceLink
        self.enterContext(patch('socket.socket', side_effect=AssertionError))
        for sign in (-1,1):
            # At 60% the observed border must still independently include the axis.
            for offset,gap,expected in ((25,.5,True),(42,.5,True),(90,.5,False),
                                        (105,.62,True),(105.01,.62,False)):
                now = 0.
                feed = Mock()
                feed.status.return_value = dict(phase='live',attempts=1)
                vision = RaceVision(feed,Path(self.enterContext(TemporaryDirectory()))/'run',
                                    REF,clock=lambda:now)
                link = AppRaceLink(vision,seconds=12,align=True,edge_align=True,
                                   physical=False,board_core=False,clock=lambda:now)
                vision.ground = True
                link.open()
                controller = SafetyController(link,VehicleConfig(max_steering=1.,max_throttle=1.,expiry_s=.1),
                                              clock=lambda:now,trial_seconds=15)
                a = lane(state='PARTIAL')
                center = 160+sign*offset
                a.marks = [(center,y) for y in (115,140,165)]
                a.boundaries = []
                for y in range(115,171,5):
                    x = center-sign*gap*(175+2.5*(y-145))
                    a.boundaries.append((x,None,y,False,True) if sign>0 else
                                        (None,x,y,True,False))
                with patch.object(vision.tracker,'update',return_value=None):
                    for i in range(8):
                        now = i*.05
                        vision.publish(Observation(i+1,1,now,np.zeros((180,320,3),np.uint8),a,0.,a.status))
                        _,ep,_ = vision.latest
                        vision.saved=vision.displayed=(ep,now)
                        if i==5:
                            self.assertEqual(controller.arm(focused=True,keys=set()).armed,expected)
                        if expected and i>=5:
                            controller.straight_tick(focused=True,keys=set(),start=i==6)
                            self.assertTrue(controller.armed,controller.latest)
                            if i==5: continue
                            wheel,drive = link.last_packet[9:11]
                            self.assertGreater(sign*(wheel-128),0)
                            self.assertEqual(drive,128 if i==6 else 131)
                if expected:
                    self.assertIsNotNone(link.edge_start)
                    for bad in (dict(three_cues=False,lateral_px=0),
                                dict(three_cues=True,lateral_px=TRACK_LIMIT*REF.width+.01)):
                        with self.assertRaisesRegex(ValueError,'Edge support lost'):
                            link._check_recovery(bad)
                    handoff = dict(single_edge=link.recovery_side,lateral_px=sign*TRACK_LIMIT*REF.width)
                    link._check_recovery(handoff)
                    self.assertIsNone(link.edge_start)
                    self.assertEqual(handoff['alignment_phase'],'tracking')
                    self.assertIsNotNone(link.recovery_start)
                    for seq in (9,10):
                        link._check_recovery(dict(three_cues=True,lateral_px=3,frame_sequence=seq))
                        self.assertEqual(link.recovery_start is None,seq==10)
                    self.assertIsNone(link.edge_start)
                controller.shutdown()

    def test_continue_edge_remeasures_current_paint(self):
        from .racing import refit_edge
        for sign in (-1,1):
            center = 160+sign*60
            previous = SimpleNamespace(road=Road(center,center,175,100),
                                       single_edge='left' if sign>0 else 'right')
            rows = {y:[center-sign*(175+2.5*(y-145))/2] for y in range(110,171,5)}
            def paint(grid,*,kappa,strokes):
                strokes.append((center,147))
                return [(center,115),(center,125)],rows
            with patch('physical_camera.board.markings',side_effect=paint):
                self.assertIsNotNone(refit_edge(None,previous.road,previous.single_edge,REF))
                self.assertIsNone(refit_edge(None,previous.road,previous.single_edge,REF,launch=True))
                rows[145] = []
                self.assertIsNone(refit_edge(None,previous.road,previous.single_edge,REF))
            blank = np.full((180,320,3),200,np.uint8)
            self.assertIsNone(refit_edge(blank,previous.road,previous.single_edge,REF))

    def test_partial_pair_handoff_needs_both_current_stripes_and_dash_continuity(self):
        from .racing import reacquire_pair
        for sign in (-1,1):
            center = 160+sign*16
            previous = Road(center,center,175,100)
            a = lane(state='PARTIAL')
            a.marks = [(center,165),(center,134),(center,120)]
            a.boundaries = []
            image = np.full((180,320,3),220,np.uint8)
            for y in range(110,166):
                half = (175+2.5*(y-145))/2
                l,r = round(center-half),round(center+half)
                image[y,l-2:l+3] = image[y,r-2:r+3] = 20
                if y%5==0:
                    a.boundaries.append((l,r if 140<=y<=155 else None,y,False,not 140<=y<=155))
            fit = reacquire_pair(a,image,previous,REF)
            self.assertIsNotNone(fit)
            self.assertAlmostEqual(fit.proposal.lateral_px,sign*16)
            for bad in (dict(conflict=True),dict(direction='L'),dict(marks=a.marks[:2])):
                self.assertIsNone(reacquire_pair(SimpleNamespace(**(vars(a)|bad)),image,previous,REF))
            self.assertIsNone(reacquire_pair(a,image,REF,REF))
            image[:,center:] = 220
            self.assertIsNone(reacquire_pair(a,image,previous,REF))

    def test_retry_partial_edge_checks_fresh_pixels_not_prior_commands(self):
        from .racing import AppRaceLink
        self.enterContext(patch('socket.socket',side_effect=AssertionError))
        now = 0.
        feed = Mock()
        feed.status.return_value = dict(phase='live',attempts=1)
        vision = RaceVision(feed,Path(self.enterContext(TemporaryDirectory()))/'run',
                            REF,clock=lambda:now)
        AppRaceLink(vision,seconds=12,align=True,edge_align=True,physical=False,
                    board_core=False,clock=lambda:now)
        vision.ground = True
        a = lane(state='PARTIAL')
        a.marks = ((212,152),(211,129),(210,115))
        a.centers = [(212,145,True)]
        a.boundaries = []
        image = np.full((180,320,3),220,np.uint8)
        for y in range(110,166):
            half = (175+2.5*(y-145))/2
            l,r = round(212-half),round(212+half)
            image[y,l-2:l+3] = image[y,r-2:r+3] = 20
            if y%5==0:
                a.boundaries.append((l,r if y==145 else None,y,False,y!=145))
        def publish(i,grid):
            vision.publish(Observation(i,1,now,grid,a,0.,a.status,grid=grid))
            return vision.latest[0]
        with patch.object(vision.tracker,'update',return_value=None):
            first = publish(1,image)
            self.assertTrue(first.paired_handoff)
            self.assertFalse(first.confirmed_diagonal)
            now = .04
            self.assertEqual(publish(2,image).confirmed_diagonal,1)
            vision.driving = True
            a.conflict,a.direction,a.extension = True,'R',((230,110),)
            now = .08
            self.assertEqual(publish(3,image).confirmed_diagonal,1)
            now = .12
            self.assertTrue(publish(4,np.zeros_like(image)).problem)
            now = .16
            self.assertTrue(publish(5,image).problem)
            vision.driving = False
            now = .20
            a.extension = ()
            self.assertTrue(publish(6,image).problem)
            a.conflict,a.direction = False,'S'
            now = .24
            self.assertTrue(publish(7,image).paired_handoff)
            vision.driving = True
            now = .45
            self.assertTrue(publish(8,image).problem)

    def test_one_edge_point_requires_current_paired_paint_and_dash_history(self):
        from .racing import reacquire_pair
        for sign in (-1,1):
            center = 160+sign*12
            prior = Road(center,center,175,100)
            a = lane(state='PARTIAL')
            a.marks = [(center,162),(center,133),(center,118)]
            image = np.full((180,320,3),220,np.uint8)
            for y in range(110,170):
                half = (175+2.5*(y-145))/2
                for x in (round(center-half),round(center+half)):
                    image[y,x-2:x+3] = 20
            a.boundaries = ([(center-87.5,None,145,False,True)] if sign>0 else
                            [(None,center+87.5,145,True,False)])
            fit = reacquire_pair(a,image,prior,REF,previous_trace=(center,0))
            self.assertIsNotNone(fit)
            self.assertIsNone(reacquire_pair(a,image,prior,REF,previous_trace=(center+9,0)))
            self.assertIsNone(reacquire_pair(a,np.zeros_like(image),prior,REF))
            a.marks = a.marks[:1]
            self.assertIsNone(reacquire_pair(a,image,prior,REF))

    def test_heading_survives_single_pair_single_tracking_transition(self):
        from .racing import AppRaceLink
        self.enterContext(patch('socket.socket',side_effect=AssertionError))
        for sign in (-1,1):
            now = 0.
            feed = Mock()
            feed.status.return_value = dict(phase='live',attempts=1)
            vision = RaceVision(feed,Path(self.enterContext(TemporaryDirectory()))/'run',
                                REF,clock=lambda:now)
            link = AppRaceLink(vision,seconds=12,align=True,edge_align=True,
                               physical=False,board_core=False,clock=lambda:now)
            vision.ground = vision.driving = True
            center = 160+sign*30
            a = lane(state='PARTIAL')
            a.marks = [(center,165),(center,134),(center,120)]
            a.boundaries = []
            pair = np.full((180,320,3),220,np.uint8)
            for y in range(110,171):
                half = (175+2.5*(y-145))/2
                l,r = round(center-half),round(center+half)
                pair[y,l-2:l+3] = pair[y,r-2:r+3] = 20
                if y%5==0:
                    a.boundaries.append((l,None,y,False,True) if sign>0 else (None,r,y,True,False))
            single = pair.copy()
            if sign>0:
                single[:,center:] = 220
            else:
                single[:,:center] = 220
            with patch.object(vision.tracker,'update',return_value=None):
                for i,grid in enumerate((single,single,single,pair,pair,single),1):
                    now = i*.04
                    current = a
                    if i in (4,5):
                        current = lane(30*sign,state='PARTIAL')
                        current.marks = a.marks
                    vision.publish(Observation(i,1,now,grid,current,0.,current.status,grid=grid))
                    frame,epoch,_ = vision.latest
                    vision.saved=vision.displayed=(epoch,now)
                    self.assertEqual(frame.paired_handoff,i in (4,5))
                    if i>=3:
                        session,e = vision()
                        self.assertTrue(session)
                        self.assertEqual(e['alignment'],sign)
                        link._check_recovery(e)
                        self.assertEqual(link.recovery_start is None,i==5)

    def test_mid_dash_and_stationary_recheck(self):
        from .racing import refit_edge
        road = Road(220,220,175,100)
        rows = {y:[220-(175+2.5*(y-145))/2] for y in range(110,171,5)}
        middle = [(220,125)]
        dashes = [(220,113),(220,150)]
        def paint(grid,*,kappa,strokes):
            strokes.extend(middle)
            return dashes,rows
        with patch('physical_camera.board.markings',side_effect=paint):
            self.assertIsNotNone(refit_edge(None,road,'left',REF))
            self.assertIsNone(refit_edge(None,road,'left',REF,launch=True))
            middle.append((221,128))
            self.assertIsNone(refit_edge(None,road,'left',REF))
            middle.clear()
            self.assertIsNone(refit_edge(None,road,'left',REF))
            dashes.append((220,125))
            self.assertIsNotNone(refit_edge(None,road,'left',REF,launch=True))
            rows[145] = [165.]
            self.assertIsNone(refit_edge(None,road,'left',REF,launch=True))

    def test_edge_extension_needs_fresh_measured_progress_and_expires_at_send(self):
        from .racing import AppRaceLink
        self.enterContext(patch('socket.socket', side_effect=AssertionError))
        for fault in ('stale','repeat','no flow','flat','worse','plateau','cap'):
            now = 0.
            vision = RaceVision(Mock(),Path(self.enterContext(TemporaryDirectory()))/'run',REF)
            link = AppRaceLink(vision,seconds=12,align=True,edge_align=True,
                               physical=False,clock=lambda:now)
            for i in range(100 if fault=='cap' else 20):
                now = i*.05
                error = .55 if fault=='flat' else .55-i*(.0032 if fault=='cap' else .007)
                e = dict(single_edge='left',alignment=1,edge_correction=True,
                         lateral_px=error*REF.width,frame_sequence=1 if fault=='repeat' else i+1,
                         lane_age_ms=110 if fault=='stale' else 10,
                         progress_age_ms=None if fault=='no flow' else 25)
                link._check_recovery(e)
            if fault=='worse':
                with self.assertRaisesRegex(ValueError,'worsening'):
                    link._check_recovery(dict(e,lateral_px=.55*REF.width,frame_sequence=21))
                continue
            if fault=='plateau':
                self.assertGreater(link.edge_deadline,1.)
                deadline = link.edge_deadline
                for i in range(20,28):
                    now = i*.05
                    link._check_recovery(dict(e,frame_sequence=i+1))
                self.assertEqual(link.edge_deadline,deadline)
            else:
                self.assertEqual(link.edge_deadline,5. if fault=='cap' else 1.)
            now = link.edge_deadline
            with self.assertRaisesRegex(ValueError,'Edge correction timeout'):
                link._check_recovery(e)
            link.evidence = e
            with self.assertRaisesRegex(PermissionError,'Edge correction expired'):
                link._check_steering(.25)

    def test_two_cue_deadline_and_handoff(self):
        from .racing import AppRaceLink
        now = 0.
        vision = RaceVision(Mock(),Path(self.enterContext(TemporaryDirectory()))/'run',REF)
        link = AppRaceLink(vision,seconds=12,align=True,physical=False,clock=lambda:now)
        partial = dict(single_edge='left',alignment=1)
        link._check_recovery(partial)
        with self.assertRaisesRegex(ValueError,'evidence lost'):
            link._check_recovery({})
        with self.assertRaisesRegex(ValueError,'edge changed'):
            link._check_recovery(dict(partial,single_edge='right'))
        now = .5
        for seq in (7,7):
            link._check_recovery(dict(three_cues=True,frame_sequence=seq))
        self.assertIsNotNone(link.recovery_start)
        link._check_recovery(dict(three_cues=True,frame_sequence=8))
        self.assertIsNone(link.recovery_start)
        link._check_recovery(partial)
        now = 1.5
        with self.assertRaisesRegex(ValueError,'not reacquired'):
            link._check_recovery(partial)

    def test_partial_alignment_hint_is_only_a_placement_cue(self):
        from .straight_trial import alignment_hint
        for delta, side in ((105,'RIGHT'),(-105,'LEFT')):
            a = lane(delta, state='PARTIAL')
            a.samples = [(160+delta,145),(160+.8*delta,115)]
            self.assertIn(side, alignment_hint(a, REF))
            a.conflict = True
            self.assertNotIn(side, alignment_hint(a, REF))
        self.assertNotIn('RIGHT', alignment_hint(lane(5, state='PARTIAL'), REF))

    def test_straight_tangent_separates_heading_from_translation(self):
        from .racing import alignment_turn
        for sign in (-1, 1):
            self.assertEqual(alignment_turn(REF,0,8*sign),sign)
            self.assertEqual(alignment_turn(REF,17.5*sign,-7.5*sign),0)
            self.assertEqual(alignment_turn(REF,0,2*sign),0)

    def test_alignment_cycles_only_after_start_and_on_fresh_frames(self):
        from .racing import AppRaceLink
        self.enterContext(patch('socket.socket',side_effect=AssertionError))
        for sign in (-1,1):
            for fault in ('none','lost','repeat','opposite','estop','midrun'):
                now = 0.
                path = Path(self.enterContext(TemporaryDirectory()))/'run'
                vision = RaceVision(Mock(),path,REF,clock=lambda:now)
                link = AppRaceLink(vision,seconds=12,align=True,physical=False,
                                   board_core=False,clock=lambda:now)
                link.open()
                packets = []
                def send(payload, destination):
                    packets.append(tuple(payload[9:11]))
                    return len(payload)
                link._socket.sendto = send
                controller = SafetyController(link,VehicleConfig(max_steering=1.,max_throttle=1.,expiry_s=.1),
                                              clock=lambda:now,trial_seconds=15)
                def evidence():
                    if now and fault=='lost':
                        return None,dict(gate='lane lost')
                    turn = sign
                    if now and fault=='opposite':
                        turn = -sign
                    if now>=.65 or (fault=='midrun' and now<.1):
                        turn = 0
                    return 1,dict(frame_sequence=1 if fault=='repeat' else int(now*25)+1,
                                  lane_age_ms=10,gate='straight',progress_age_ms=10,
                                  bend=False,corner=0,limited=False,correction_pct=5*turn,
                                  lateral_px=3*turn,heading_px=8*turn,alignment_visible=True,
                                  alignment=turn,diagonal=turn)
                with patch.object(RaceVision,'__call__',side_effect=evidence):
                    self.assertTrue(controller.arm(focused=True,keys=set()).armed)
                    controller.straight_tick(focused=True,keys=set())
                    self.assertTrue(all(p==(128,128) for p in packets))
                    packets.clear()
                    for i in range(151):
                        now=i*.005
                        if fault=='estop' and i==1:
                            controller.stop(emergency=True)
                        if not controller.armed:
                            break
                        controller.straight_tick(focused=True,keys=set(),start=i==0)
                    if fault in ('none','midrun'):
                        self.assertTrue(controller.armed,controller.latest)
                        setup = [i for i,(wheel,drive) in enumerate(packets) if wheel!=128 and drive==128]
                        self.assertGreaterEqual(len(setup),2 if fault=='none' else 1)
                        self.assertEqual(setup[0]==0,fault=='none')
                        for j in setup:
                            self.assertGreater(sign*(packets[j][0]-128),0)
                            self.assertGreater(packets[j+1][1],128)
                        self.assertEqual(packets[-1][0],128)
                    else:
                        self.assertFalse(controller.armed)
                        self.assertTrue(all(d==128 for _,d in packets))
                        self.assertEqual(packets[-1],(128,128))
                    controller.shutdown()

    def test_app_range_handoff(self):
        from .racing import AppRaceLink
        from .protocol import app_packet
        self.assertEqual(app_packet(255,151).hex(), 'ca47d5000800000066ff97800000e899')
        sock = self.enterContext(patch('vehicle_control.transport.socket.socket')).return_value
        sock.getsockname.return_value = ('172.16.11.2',23458)
        sock.getpeername.return_value = ('172.16.11.1',23458)
        for seconds, sign, fault in [(4,0,None),(12,-1,None),(60,1,None),
                                     (12,-1,'loss'),(12,1,'watchdog'),(12,-1,'emergency'),
                                     (12,-1,'stale'),(12,-1,'send')]:
            now = 0.
            packets = []
            def send(packet, address):
                self.assertEqual(address, ('172.16.11.1',23458))
                if fault=='send' and now>=1.5 and packet[10]!=128:
                    raise OSError('offline fault')
                packets.append((now,packet))
                return len(packet)
            sock.sendto.side_effect = send
            path = Path(self.enterContext(TemporaryDirectory()))/'run'
            vision = RaceVision(Mock(),path,REF,clock=lambda:now)
            link = AppRaceLink(vision,seconds=seconds,clock=lambda:now,physical=True,
                               clear_area=True, independent_cutoff=True)
            link.open()
            controller = SafetyController(link,VehicleConfig(max_steering=1.,max_throttle=1.,expiry_s=.1),
                                          clock=lambda:now,trial_seconds=15)
            def evidence():
                if fault=='loss' and now>=1.5:
                    return None, dict(gate='lane lost')
                direction = sign if .5<=now<2.5 else 0
                return 1,dict(frame_sequence=int(now*25),lane_age_ms=125 if fault=='stale' and now>=1.5 else 15,
                              gate='straight', progress_age_ms=20, bend=bool(direction), corner=direction,
                              limited=False, correction_pct=18*direction, brief=False,
                              lateral_px=5*direction, heading_px=18*direction)
            with patch.object(RaceVision,'__call__',side_effect=evidence):
                self.assertTrue(controller.arm(focused=True,keys=set()).armed)
                controller.straight_tick(focused=True,keys=set())
                for i in range(seconds*200+2):
                    now=i*.005
                    if fault=='emergency' and i==300:
                        controller.stop(emergency=True)
                    controller.check()
                    if not controller.armed:
                        break
                    if fault!='watchdog' or now<1.5:
                        controller.straight_tick(focused=True,keys=set(),start=i==0)
                self.assertFalse(controller.armed)
                controller.shutdown()
            self.assertEqual(packets[-1][1][9:11],bytes((128,128)))
            active = [p for _,p in packets if p[10]!=128]
            self.assertTrue(all(p[14]==p[9]^p[10]^128 and p[4]==8 for p in active))
            if fault:
                self.assertTrue(1.5<=now<1.65,(fault,now))
                continue
            self.assertEqual(len(active),seconds*20)
            if not sign:
                self.assertTrue(all(p[9]==128 for p in active))
                self.assertEqual([p[10] for p in active[8:]],[146]*24+[142]*24+[138]*24)
            else:
                self.assertTrue(all(p[9]==(0 if sign<0 else 255) for p in active[13:50]))
                self.assertEqual(active[50][9],128)
                if sign<0:
                    self.assertEqual(active[13].hex(),'ca47d500080000006600928000001299')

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
        self.assertEqual([p[10] for p in active if p[9]==144],[138]*3)
        self.assertTrue(all(p[14]==p[9]^p[10]^128 for p in active))
        self.assertEqual([p[9:11] for p in packets[-3:]],[bytes([128,128])]*3)
