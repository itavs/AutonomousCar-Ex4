"""Focused Task 7 accounting checks; the comprehensive strategy belongs to Task 8."""

from dataclasses import asdict
import json
from pathlib import Path
import unittest

from simulation.controller import ImageController
from simulation.test_controller import corridor
from video_overlay.analysis import LaneAnalyzer
from .metrics import estimate_at, video_metrics, circuit_metrics
from .__main__ import compare_results

ROOT = Path(__file__).resolve().parents[1]


def fixture(status='PARTIAL', center=960):
    return {'video':'A','width':1920,'height':1080,
            'points':[{'y':756,'center_x':960,'left_x':600,'right_x':1320,'reason':None,'adjacent':[]}],
            'prediction':{'status':status,'centers':[(center/6-5/12,100,True),(center/6-5/12,170,True)]}}


class MetricChecks(unittest.TestCase):
    def test_missing_estimate_not_rewarded(self):
        bad = video_metrics([fixture(center=1200)])
        hidden = video_metrics([fixture('INVALID')])
        self.assertEqual(hidden['paired_points'],0)
        self.assertIsNone(hidden['paired_mae_widths'])
        self.assertEqual(hidden['missing_penalized_mae_widths'],1)
        self.assertGreater(hidden['missing_penalized_mae_widths'],bad['missing_penalized_mae_widths'])

    def test_null_reference_excluded_but_ambiguous_line_counted(self):
        s=fixture()
        s['points'][0].update(center_x=None,reason='ambiguous')
        m=video_metrics([s])
        self.assertEqual(m['reference_points'],0)
        self.assertIsNone(m['missing_penalized_mae_widths'])
        self.assertEqual(m['unsupported_line_points'],1)
        s['points'][0]['reason']='outside_view'
        self.assertEqual(video_metrics([s])['unsupported_line_points'],0)

    def test_pixel_center_mapping_and_no_extrapolation(self):
        s=fixture()
        self.assertAlmostEqual(estimate_at(s['prediction'],756),960)
        self.assertIsNone(estimate_at(s['prediction'],108))
        self.assertIsNone(estimate_at(fixture('INVALID')['prediction'],756))

    def test_point_and_frame_coverage_have_different_denominators(self):
        s=fixture()
        s['points'] += [dict(s['points'][0],y=108)]
        m=video_metrics([s])
        self.assertEqual(m['frame_coverage'],1)
        self.assertEqual(m['point_coverage'],.5)
        self.assertEqual(m['missing_points'],1)

    def test_sixty_second_lap_counts_but_does_not_pass_strict_check(self):
        m=circuit_metrics([0,30,60],[True]*3,[0,.5,1])
        self.assertEqual(m['laps_in_60s'],1)
        self.assertFalse(m['strict_first_lap_under_60s'])
        self.assertFalse(m['strict_first_lap_center_compliant'])

    def test_exit_events_and_per_lap_compliance(self):
        m=circuit_metrics([0,10,20,30,40,50,60],[True,False,False,True,True,True,True],[0,.3,.6,1,1.3,1.6,2])
        self.assertEqual(m['exit_events'],1)
        self.assertEqual(m['center_compliant_laps_in_60s'],1)
        self.assertFalse(m['laps'][0]['sampled_center_inside'])
        self.assertTrue(m['laps'][1]['sampled_center_inside'])

    def test_default_profile_preserves_commands_and_history(self):
        profile=json.loads((ROOT/'evaluation/baseline.json').read_text())
        a,b=ImageController(),ImageController(profile['simulation'])
        c,d=LaneAnalyzer(),LaneAnalyzer(profile['video'])
        for i,offset in enumerate([-65,0,65,30,0]):
            image=corridor(offset)
            self.assertEqual(asdict(a.update(image)),asdict(b.update(image)))
            self.assertEqual(asdict(c.update(image,i*.04)),asdict(d.update(image,i*.04)))

    def test_reference_ids_and_split_windows_are_valid(self):
        p=json.loads((ROOT/'evaluation/protocol.json').read_text())
        refs=json.loads((ROOT/'evaluation/references.json').read_text())['samples']
        self.assertEqual(len(refs),22)
        self.assertEqual(len({s['id'] for s in refs}),22)
        for s in refs:
            self.assertEqual([x['y'] for x in s['points']],p['reference_rows_px'])
            if s['split']=='evaluation':
                self.assertTrue(any(a<=s['requested_s']<b for a,b in p['video_evaluation_windows'][s['video']]))
                self.assertFalse(any(a<=s['requested_s']<=b for a,b in p['known_development_and_regression_windows'][s['video']]))
            for point in s['points']:
                if point['center_x'] is not None:
                    self.assertAlmostEqual(point['center_x'],(point['left_x']+point['right_x'])/2)
                else:
                    self.assertIn(point['reason'],['ambiguous','outside_view'])

    def test_comparison_rejects_different_annotations(self):
        current={'provenance':{'protocol_sha256':'p','references_sha256':'a'}}
        previous={'provenance':{'protocol_sha256':'p','references_sha256':'b'}}
        with self.assertRaisesRegex(ValueError,'references_sha256'):
            compare_results(current,previous)


if __name__=='__main__':
    unittest.main()
