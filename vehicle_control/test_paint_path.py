"""Current-frame road evidence and exact race inputs, without a vehicle."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import time
import unittest
from unittest.mock import Mock

import cv2
import numpy as np

from physical_camera.shadow import Road
from .paint_path import PaintPath
from .racing import AppRaceLink, RaceVision, Tracker


AXIS = Road(160.,160.,175.,100.)


def board(turn=0, offset=0):
    rows = {}
    for y in range(160,109,-5):
        mid = 160+offset+turn*(145-y)/30
        half = (175+2.5*(y-145))/2
        rows[y] = (mid-half,mid+half)
    marks = [(160+offset+turn*(145-y)/30,y) for y in (145,130,115)]
    return SimpleNamespace(status='VALID', direction='L' if turn<0 else 'R' if turn else 'S',
                           conflict=False, marks=marks, samples=marks, edge_rows=rows, boundaries=[])


class PaintTests(unittest.TestCase):
    def test_inside_border_and_dash_continue_only_confirmed_oblique_turn(self):
        from .paint_path import inner_arc
        for sign in (-1,1):
            def mirror(x):
                return x if sign<0 else 319-x
            a = board()
            a.direction = 'L' if sign<0 else 'R'
            a.status = 'PARTIAL'
            a.marks = [(mirror(176),162),(mirror(141),137)]
            for y,l,r in zip(range(130,161,5),[40,52,56,59,61,62,64],
                             [None,None,None,295,304,312,319]):
                pair = (l,r,y,False,r is None) if sign<0 else (
                    mirror(r) if r is not None else None,mirror(l),y,r is None,False)
                a.boundaries.append(pair)
            path = PaintPath(AXIS)
            path.last = (0.,mirror(176))
            path.confirmed = sign
            arc = path.update(a,.04)
            self.assertEqual(arc.corner,sign)
            self.assertGreater(sign*((arc.left+arc.right)/2-160),0)
            self.assertIsNone(inner_arc(a,0,AXIS,160))
            for change in (dict(conflict=True),dict(marks=a.marks[:1]),
                           dict(direction='S'),dict(boundaries=a.boundaries[1:]),
                           dict(marks=[(mirror(141),162),(mirror(176),137)])):
                self.assertIsNone(inner_arc(SimpleNamespace(**(vars(a)|change)),sign,AXIS,160))
            a.marks = [(mirror(177),168),(mirror(140),140),(mirror(117),126)]
            self.assertEqual(path.update(a,.08).corner,sign)


    def test_curvature_gain_only_on_aligned_developing_bend(self):
        for sign in (-1,1):
            e = dict(corner=sign, lateral_px=4*sign, heading_px=7*sign,
                     correction_pct=4.3*sign)
            levels = [AppRaceLink.corner_target(dict(e,severity=i/100)) for i in range(101)]
            self.assertEqual(levels,sorted(levels))
            self.assertEqual(set(levels),{.25,.375,.5,.625,.75})
            self.assertEqual(levels[35],.5)
            e['severity'] = .35
            for change in (dict(heading_px=12*sign),dict(lateral_px=-4*sign)):
                self.assertEqual(AppRaceLink.corner_target(dict(e,**change)),.375)
            self.assertEqual(AppRaceLink.corner_target(dict(e,preview_direction=sign)),.25)
            with self.assertRaises(ValueError):
                AppRaceLink.corner_target(dict(e,severity=float('nan')))

    def test_advancing_stripe_previews_both_directions_and_releases(self):
        for sign in (-1,1):
            tr = Tracker(AXIS,app_range=True,paint=True)
            a = board(5*sign,-9*sign)
            a.marks = [(160,149),(160,124),(160+6*sign,111)]
            a.samples = [*a.marks[:2],(160+20*sign,105)]
            a.conflict = True
            a.boundaries = [(l,r,y,False,False) for y,(l,r) in a.edge_rows.items()]
            def observe(t, advance):
                for y,x in ((115,50),(110,56)):
                    pair = next((l,r) for l,r,d,*_ in a.boundaries if y==d)
                    a.edge_rows[y] = sorted([*pair,160+sign*(x+advance)])
                return tr.update(a,t)
            for t in (0,.04,.08,.12):
                self.assertEqual(observe(t,0).approach,0)
            self.assertEqual(observe(.16,2).approach,0)
            p = observe(.20,3)
            self.assertEqual((p.approach,p.corner),(sign,sign))
            self.assertGreaterEqual(sign*p.proposal.correction_pct,4)
            self.assertEqual(AppRaceLink.corner_target(dict(
                preview_direction=p.approach,corner=p.corner,
                correction_pct=p.proposal.correction_pct)),.25)
            self.assertIsNone(tr.update(None,.24))
            self.assertEqual(observe(.28,4).approach,0)
            self.assertEqual(observe(.50,7).approach,0)

    def test_right_faded_edge_needs_current_pixels_and_expires(self):
        a = board(20)
        a.status = 'PARTIAL'
        a.marks = [(160,144),(182,124),(201,115)]
        a.edge_rows = {}
        rgb = np.full((180,320,3),155,dtype=np.uint8)
        for y in range(155,129,-5):
            x = 67-round(1.4*(y-145))
            a.edge_rows[y] = [244+.3*(y-145)]
            rgb[y,x-1:x+2] = 113
            rgb[y,:x-6] = (100,94,79)
        p = PaintPath(AXIS)
        self.assertIsNone(p.update(a,0,lambda:rgb))
        for t in (.04,.08):
            p.update(board(20),t)
        arc = p.update(a,.12,lambda:rgb)
        self.assertEqual(arc.corner,1)
        self.assertLess(arc.slope,0)
        self.assertIsNone(p.update(a,.25,lambda:rgb))
        for t in (.29,.33):
            p.update(board(20),t)
        rgb[145] = 155
        self.assertIsNone(p.update(a,.37,lambda:rgb))

    def test_displaced_arc_requires_current_pairs_and_independent_floor(self):
        path = PaintPath(AXIS)
        a = board(-22,30)
        a.status = 'PARTIAL'
        a.edge_rows = {}
        a.marks = [(200,160),(146,119)]
        rgb = np.full((180,320,3),155,dtype=np.uint8)
        for y in range(155,129,-5):
            x = 285+round(1.5*(y-145))
            a.edge_rows[y] = [100,x] if 135<=y<=150 else [100]
            rgb[y,x-1:x+2] = 70
            rgb[y,x+7:] = (100,94,79)
        self.assertIsNone(path.update(a,.01,lambda:rgb))
        def established():
            p = PaintPath(AXIS)
            p.last = (1.,190.)
            p.strong = 1.
            p.confirmed = p.candidate = -1
            return p
        path = established()
        self.assertEqual(path.update(a,1.04,lambda:rgb).corner,-1)
        self.assertIsNone(path.update(a,1.17,lambda:rgb))
        self.assertIsNone(established().update(a,1.04,lambda:rgb[:,:,::-1]))
        missing = rgb.copy()
        missing[150] = 155
        self.assertIsNone(established().update(a,1.04,lambda:missing))
        a.edge_rows[140] = [100]
        self.assertIsNone(established().update(a,1.04,lambda:rgb))

    def test_extended_trace_checks_fourth_mark_and_rejects_two_stripes(self):
        a = board(-20,20)
        a.status = 'PARTIAL'
        a.marks = [(192,171),(174,138),(151,121),(131,113)]
        a.edge_rows = {}
        rgb = np.full((180,320,3),155,dtype=np.uint8)
        for y in range(155,129,-5):
            x = 266+round(1.5*(y-145))
            a.edge_rows[y] = [94-.4*(y-145)]
            rgb[y,x-1:x+2] = 70
            rgb[y,x+7:] = (100,94,79)
        def estimate():
            p = PaintPath(AXIS)
            p.last = (1.,177.)
            p.strong = 1.
            p.confirmed = p.candidate = -1
            return p.update(a,1.04,lambda:rgb)
        self.assertEqual(estimate().corner,-1)
        a.marks[-1] = (155,113)
        self.assertIsNone(estimate())
        a.marks[-1] = (131,113)
        rgb[145,220:223] = 70
        rgb[145,229:242] = (100,94,79)
        self.assertIsNone(estimate())

    def test_split_stripe_needs_current_connected_evidence(self):
        for sign in (-1,1):
            a = board()
            a.direction = 'R' if sign>0 else 'L'
            a.marks = ()
            a.samples = [(160,145),(160,130),(160+18*sign,115)]
            a.boundaries = [(l,r,y,False,False) for y,(l,r) in a.edge_rows.items()]
            for y,d in zip((135,130,125,120,115),(5,10,17,28,47)):
                xs = a.edge_rows[y]
                edge = xs[int(sign>0)]+sign*d
                a.edge_rows[y] = sorted([*xs,edge] if y>120 else [xs[int(sign<0)],edge])
            tr = Tracker(AXIS,app_range=True,paint=True)
            self.assertEqual(tr.update(a,0).corner,0)
            p = tr.update(a,.04)
            self.assertEqual(p.corner,sign)
            self.assertGreaterEqual(sign*p.proposal.correction_pct,4)
            self.assertEqual(p.severity,0)
            del a.edge_rows[125]
            self.assertEqual(tr.update(a,.08).corner,0)

    def test_weak_dash_needs_a_full_frame_before_entry(self):
        for sign in (-1,1):
            a = board(sign*20)
            a.marks = [(160,145),(160+5*sign,125)]
            for y,d in ((125,5),(120,10),(115,14),(110,20)):
                xs = list(a.edge_rows[y])
                xs[int(sign>0)] += sign*d
                a.edge_rows[y] = xs
            tr = Tracker(AXIS,app_range=True,paint=True)
            for t in (0,.04):
                self.assertEqual(tr.update(a,t).corner,0)
            self.assertEqual(tr.update(board(sign*20),.08).corner,sign)

    def test_two_frames_to_confirm_one_to_release(self):
        for sign in (-1,1):
            tr = Tracker(AXIS,app_range=True,paint=True)
            a = board(18*sign)
            self.assertEqual(tr.update(a,0).corner,0)
            self.assertEqual(tr.update(a,.04).corner,sign)
            self.assertEqual(tr.update(board(),.08).corner,0)
            self.assertEqual(tr.update(a,.12).corner,0)
            self.assertEqual(tr.update(a,.45).corner,0)
            self.assertIsNone(tr.update(None,.49))
            self.assertEqual(tr.update(a,.53).corner,0)

    def test_no_blind_turn_or_distant_extension(self):
        tr = Tracker(AXIS,app_range=True,paint=True)
        a = board()
        a.samples = [(160,145),(160,130),(25,105)]
        a.direction = 'L'
        for t in (0,.04,.08):
            self.assertEqual(tr.update(a,t).corner,0)
        a.edge_rows = {}
        self.assertIsNone(tr.update(a,.12))
        a = board()
        a.marks = board(-18,50).marks
        self.assertIsNone(tr.update(a,.16))

    def test_contradictory_heading_cannot_renew_permission(self):
        tr = Tracker(AXIS,app_range=True,paint=True)
        a = board()
        tr.update(a,0)
        a.marks = board(24).marks
        a.edge_rows = board(-18).edge_rows
        for t in (.04,.12):
            p = tr.update(a,t)
            self.assertTrue(p.limited)
            self.assertEqual(p.corner,0)
        self.assertIsNone(tr.update(a,.17))

    def test_short_trace_cannot_start_or_extend_its_own_budget(self):
        tr = Tracker(AXIS,app_range=True,paint=True)
        a = board(-24)
        short = board(-24)
        short.edge_rows = {y:a.edge_rows[y] for y in (150,145,140,135)}
        self.assertIsNone(tr.update(short,0))
        tr.update(a,.04)
        self.assertEqual(tr.update(a,.08).corner,-1)
        for t in (.12,.18,.23):
            self.assertEqual(tr.update(short,t).corner,-1)
        self.assertIsNone(tr.update(short,.25))

    def test_exact_detector_grid_written_by_race_recorder(self):
        directory = Path(self.enterContext(TemporaryDirectory()))/'run'
        vision = RaceVision(Mock(),directory,AXIS)
        AppRaceLink(vision,seconds=12)
        self.assertTrue(vision.tracker.paint)
        vision.origin = time.perf_counter()
        image = np.random.default_rng(42).integers(0,256,(360,640,3),dtype=np.uint8)
        obs = vision.observer.process(dict(image=image,received=time.perf_counter(),
                                           attempt=1,sequence=7),0)
        vision.publish(obs)
        vision.pending.put(vision.latest)
        vision.done.set()
        vision._write()
        self.assertIsNone(vision.error)
        saved = directory/vision.record.events[0]['grid']
        rgb = cv2.imdecode(np.frombuffer(saved.read_bytes(),np.uint8),cv2.IMREAD_COLOR)[:,:,::-1]
        np.testing.assert_array_equal(rgb,cv2.resize(image[108:],(320,180),interpolation=cv2.INTER_AREA))
