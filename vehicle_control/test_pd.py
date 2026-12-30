"""Offline checks for physical race steering."""
import unittest
from types import SimpleNamespace

from .pd import RoadPD


class PDTests(unittest.TestCase):
    def setUp(self):
        self.pd = RoadPD(SimpleNamespace(width=175, far_width=100))
        self.history = []

    def tick(self, i, cap=0., **changes):
        e = dict(frame_sequence=i, limited=False, lane_age_ms=10, bend=False,
                 lateral_px=-12., heading_px=-2., correction_pct=-6., drift=True)
        e.update(changes)
        turn = self.pd.sample(e, i/20, self.history, cap)
        self.history.append(turn)
        self.pd.accepted(i/20, turn)
        return turn, e

    def test_drift_and_nonresponse(self):
        with self.assertRaisesRegex(ValueError, 'no corrective response'):
            for i in range(25):
                self.tick(i)
        self.assertEqual(self.history[:6], [0., -.25, -.25, -.25, 0., -.25])

    def test_gradual_heading_change_needs_two_fresh_closing_samples(self):
        for sign in (-1,1):
            for fault in ('none','worse','repeated','flat','outside','missing'):
                pd = RoadPD(self.pd.axis)
                pd.response = (0.45,sign,5*sign,2*sign,3.6*sign)
                evidence = dict(frame_sequence=10,correction_pct=5*sign,bend=False,
                                lateral_px=5*sign,heading_px=2.6*sign,three_cues=True)
                pd._response(evidence,.46)
                self.assertEqual(pd.failures,1)
                pd.response = (.9,sign,5*sign,5*sign,2.6*sign)
                pd.previous_pose = (19,sign*(16 if fault=='outside' else 11),sign*.9)
                evidence.update(frame_sequence=19 if fault=='repeated' else 20,
                                lateral_px=sign*dict(worse=12,outside=15).get(fault,10),
                                heading_px=sign*(2.6 if fault=='flat' else 1.1),
                                three_cues=fault!='missing')
                if fault=='none':
                    pd._response(evidence,.91)
                    self.assertEqual(pd.failures,0)
                else:
                    with self.assertRaisesRegex(ValueError,'no corrective response'):
                        pd._response(evidence,.91)

    def test_rate_and_handoff_compensation(self):
        self.tick(0, lateral_px=-6)
        _, a = self.tick(1)
        self.assertLess(a['pd_rate'], 0)
        turn, b = self.tick(2, frame_sequence=1, lane_age_ms=60)
        self.assertEqual(turn, 0.)
        self.assertEqual(a['pd_rate'], b['pd_rate'])
        self.assertGreater(b['pd_raw'], a['pd_raw'])
        self.assertLess(b['pd_pending'], 0.)

    def test_turn_with_crossing_midpoint(self):
        for i in range(16):
            self.tick(i, .75, lateral_px=i, heading_px=-18., bend=True, drift=False)
        self.assertEqual(self.history, [-.25, -.5]+[-.75]*14)
        with self.assertRaisesRegex(ValueError, 'reversal'):
            self.tick(16, .5, correction_pct=6., heading_px=14., bend=True)

    def test_inside_mild_bend_eases_without_reversing(self):
        for sign in (-1,1):
            self.setUp()
            for i,offset in enumerate((-12.,0.)):
                u,_ = self.tick(i,.25,correction_pct=sign*4.3,lateral_px=sign*offset,
                                heading_px=sign*15.,bend=True,drift=False)
                self.assertEqual(u,sign*(.125 if i==0 else .25))

    def test_sustained_inside_motion_unwinds_despite_high_curvature(self):
        for sign in (-1,1):
            self.setUp()
            for i in range(20):
                self.tick(i,.75,lateral_px=-sign*(2*i-6),heading_px=sign*15.,
                          correction_pct=sign*4.3,bend=True,drift=False)
            levels = [sign*u for u in self.history[2:]]
            self.assertEqual(levels,sorted(levels,reverse=True))
            self.assertEqual(set(levels),{.75,.625,.5,.375,.25,.125})
            for i in range(20,35):
                u,_ = self.tick(i,.75,lateral_px=-sign*32,heading_px=sign*24.,
                                correction_pct=sign*4.3,bend=True,drift=False)
                self.assertEqual(u,sign*.125)
            self.assertEqual(self.tick(35,.75,limited=True)[0],0.)

    def test_preview_reaches_quarter_lock_only_with_fresh_support(self):
        for sign in (-1,1):
            self.setUp()
            evidence = dict(preview_direction=sign, corner=sign, bend=True,
                            lateral_px=-11*sign, heading_px=5*sign,
                            correction_pct=4.3*sign, drift=False)
            self.assertEqual(self.tick(0,.25,**evidence)[0],sign*.25)
            self.assertEqual(self.tick(1,.25,limited=True,**evidence)[0],0.)
            with self.assertRaisesRegex(ValueError,'fresh'):
                self.tick(2,.25,lane_age_ms=100,**evidence)

    def test_invalid_evidence(self):
        self.tick(0)
        self.tick(1)
        self.assertEqual(self.tick(2, limited=True)[0], 0.)
        self.assertEqual(self.tick(3, near_only=True)[0], 0.)
        with self.assertRaisesRegex(ValueError, 'fresh'):
            self.tick(4, lane_age_ms=100)
        with self.assertRaisesRegex(ValueError, 'Invalid'):
            self.tick(5, lateral_px=float('nan'))
