"""Regression tests without reference media."""
import json
from pathlib import Path
import unittest

from physical_camera.continuation import ContinuationAnalyzer, geometry
from physical_camera.board import BoardAnalyzer
from .continuation_report import inspect, response
from .continuation import record
from .road_stress import road, stress, delays


class ContinuationTests(unittest.TestCase):
    def test_delayed_pts_and_missing_decisions(self):
        rows=[[t,dict(wheel=w)] for t,w in zip([0,.05,.13,.18,.24,.30],
                                                [None,20,50,80,80,80])]
        self.assertEqual(response(rows,1,1,1,0),130)
        self.assertEqual(response(rows,1,1,1,50),190)
        self.assertIsNone(response(rows,1,-1,1,0))

    def test_offset_is_not_a_turn(self):
        for offset in (-70,44):
            a=ContinuationAnalyzer().update(road(offset=offset)[0],0)
            self.assertEqual(a.direction,'S')
            self.assertGreater((a.wheel-50)*offset,0)
            self.assertFalse(a.confidence[-1])

    def test_conflicting_distant_hook(self):
        # A near-left approach followed by a compressed rightward hook.
        a=BoardAnalyzer().update(road()[0],0)
        a.marks=((120,150),(112,131),(113,120))
        _,turn,heading,bend,_,conflict=geometry(a,((125,114),(131,107)))
        self.assertTrue(conflict)
        self.assertLess(heading,0)
        self.assertGreater(bend,0)
        self.assertEqual(turn,'R')

    def test_no_steering_memory_after_gap(self):
        m=ContinuationAnalyzer()
        m.update(road(bend=-55)[0],0)
        loss=m.update(road('blank')[0],.04)
        self.assertIsNone(loss.wheel)
        self.assertIsNone(m.last)
        self.assertIsNotNone(m.board.previous)
        recovery=m.update(road(bend=55)[0],.08)
        self.assertAlmostEqual(recovery.wheel,ContinuationAnalyzer().update(road(bend=55)[0],0).wheel)

    def test_expire_position(self):
        model=ContinuationAnalyzer()
        model.update(road()[0],0)
        model.update(road('blank')[0],.25)
        self.assertIsNone(model.board.previous)

    def test_center_preservation(self):
        for case in ('adjacent','missing edge','short dashes','blur'):
            rgb=road(case,bend=55)[0]
            a=ContinuationAnalyzer().update(rgb,0)
            self.assertEqual(a.centers,BoardAnalyzer().update(rgb,0).centers)
            self.assertGreater(a.wheel,55)

    def test_separate_disagreement_and_loss(self):
        label=[12,100,140,'R']
        a=ContinuationAnalyzer().update(road(bend=-55)[0],0)
        self.assertTrue(inspect(record(a),label)['wrong'])
        missing=inspect(record(None),label)
        self.assertFalse(missing['wrong'])
        self.assertEqual(missing['errors'],[None,None])

    def test_temporal_response(self):
        trials=delays()
        self.assertEqual(len(trials),10)
        for model,ms,*times in trials:
            self.assertTrue(all(t is not None and t>=ms for t in times))
            if ms==0:
                self.assertLessEqual(max(times),80)

    def test_robustness(self):
        for width,case,hits,correct,bad,p95 in stress():
            with self.subTest(case=case,width=width):
                if case=='blank':
                    self.assertEqual((hits,bad),(0,0))
                if case in ('clean','thin','shadow','jpeg','adjacent','pitch','uneven'):
                    self.assertEqual((hits,correct,bad),(9,9,0))
                    self.assertLess(p95,5)

    def test_unique_samples(self):
        base=Path(__file__).parent
        old=json.loads((base/'board_labels.json').read_text())
        new=json.loads((base/'continuation_labels.json').read_text())
        for name,items in new.items():
            frames=[r[0] for r in old[name]['labels']+items]
            self.assertEqual(len(set(frames)),60)
            self.assertTrue(all(0<=i<old[name]['frames'] for i in frames))
