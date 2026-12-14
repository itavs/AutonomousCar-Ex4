"""Check denominators independently of the private reference clips."""
import json
from pathlib import Path
from types import SimpleNamespace
import unittest

from .board import summarize


def example(x=None, wheel=50):
    a = None if x is None else SimpleNamespace(centers=[(x,140,False),(x,130,False)], wheel=wheel)
    return SimpleNamespace(analysis=a, processing_ms=1, state='VALID' if a else 'INVALID')


class BoardMetricsTests(unittest.TestCase):
    def test_frozen_sample(self):
        manifest = json.loads(Path(__file__).with_name('board_labels.json').read_text())
        for name, item in manifest.items():
            self.assertEqual(item['split'], 'development' if name in '456' else 'validation')
            self.assertEqual([v[0] for v in item['labels']],
                             [round(i*(item['frames']-1)/20) for i in range(20)])
            for _,left,x,right,_,_ in item['labels']:
                if x is not None:
                    self.assertLess(-1 if left is None else left, x)
                    self.assertLess(x, 320 if right is None else right)

    def test_missing_unknown_and_opposite(self):
        samples = [[0,50,100,150,'L',''], [1,50,100,150,'S',''],
                   [2,None,90,130,'S',''], [3,None,None,None,'?','']]
        results = [example(120,75),example(),example(110),example(100)]
        s = summarize([(results,1,samples)])
        self.assertEqual((s['hit'],s['visible'],s['references'],s['pairs']), (2,3,2,1))
        self.assertEqual((s['err50'],s['within15'],s['wrong'],s['bad']), (20,0,1,2))
        self.assertEqual((s['loss'],s['false_line'],s['step95']), (1,1,0))

    def test_no_cross_clip_loss_or_invented_accuracy(self):
        s = summarize([([example()],1,[]), ([example()],1,[])])
        self.assertEqual((s['loss'],s['err95'],s['step95']), (1,None,None))
