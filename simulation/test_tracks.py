"""Scene selection and honest comparison denominators; no player required."""

from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from .evaluate import center_observations, recorded_geometry
from .track import road_geometry
from .tracks import LEGACY_INFIELD_GEOMETRY, PROJECT_TRACKS, choose_track, track_configuration
from .track_comparison import compare, rank_results, run_metrics, uncalibrated_assessment, write_report


def sample(t, x, *, brake=0, hit='none'):
    return {'elapsed_s': t, 'decision': {'brake': brake, 'throttle': .06 if not brake else 0},
            'evaluation': {'pos': [x, 0, 0], 'native_laps': 99, 'hit': hit}}


def summary(track='warehouse', reason='time_limit'):
    return {'track': track, 'duration_s': 2.01, 'termination_reason': reason,
            'center_assessment': {}}


class TrackChecks(unittest.TestCase):
    def test_scene_configuration_preserves_default_and_does_not_mutate(self):
        config = {'environment': 'donkey-waveshare-v0', 'cam_config': {'fov': 90}}
        self.assertEqual(track_configuration(config), config)
        selected = track_configuration(config, 'warehouse')
        selected['cam_config']['fov'] = 1
        self.assertEqual(selected['environment'], 'donkey-warehouse-v0')
        self.assertEqual(config['cam_config']['fov'], 90)
        with self.assertRaises(ValueError):
            track_configuration(config, 'not-a-scene')

    def test_numbered_choice_and_bad_input(self):
        with redirect_stdout(io.StringIO()):
            self.assertEqual(choose_track(lambda _: ''), 'waveshare')
            self.assertEqual(choose_track(lambda _: '3'), 'offset-loop')
            self.assertEqual(choose_track(lambda _: '5'), 'short-loop')
            with self.assertRaises(ValueError):
                choose_track(lambda _: '0')

    def test_motion_requires_active_control_not_confidence_or_frame_count(self):
        moving = run_metrics(summary(), [sample(0, 0), sample(1, 1), sample(2, 2)], 2)
        stationary = run_metrics(summary(), [sample(0, 0), sample(1, 0), sample(2, 0)], 2)
        braking = run_metrics(summary(), [sample(0, 0, brake=1), sample(1, 1, brake=1)], 2)
        self.assertEqual(moving['moving_control_fraction_of_window'], 1)
        self.assertEqual(stationary['moving_control_fraction_of_window'], 0)
        self.assertEqual(braking['moving_control_fraction_of_window'], 0)
        self.assertEqual(stationary['commanded_but_stationary_s'], 2)
        # A process that stays alive while stationary must not outrank actual driving.
        moving['complete_no_reported_collision'] = False
        ranked = rank_results({'warehouse': [{'metrics': stationary}],
                               'mini-monaco': [{'metrics': moving}]}, 1)
        self.assertEqual(ranked[0]['track'], 'mini-monaco')
        self.assertEqual(ranked[-1]['completed_windows'], 0)

    def test_native_laps_do_not_become_painted_laps_or_lane_success(self):
        metric = run_metrics(summary(), [sample(0, 0), sample(1, 1)], 2)
        self.assertEqual(metric['native_lap_counter_max_unverified'], 99)
        self.assertIsNone(metric['geometric_lap_completion_times_s'])
        self.assertIsNone(metric['painted_center_outside_samples'])
        self.assertIsNone(metric['first_lap_under_60_with_sampled_center_inside'])

    def test_loss_and_collision_are_not_successful_full_windows(self):
        records = [sample(0, 0), sample(1, 1, hit='wall')]
        metric = run_metrics(summary(), records, 2)
        self.assertFalse(metric['complete_no_reported_collision'])
        metric = run_metrics(summary(reason='prolonged_visual_loss'), [sample(0, 0), sample(1, 1)], 2)
        self.assertFalse(metric['complete_no_reported_collision'])
        self.assertEqual(metric['moving_control_fraction_of_window'], .5)

    def test_errors_stay_in_denominators_and_exact_ties_share_rank(self):
        metric = run_metrics(summary(), [sample(0, 0), sample(1, 1), sample(2, 2)], 2)
        result = rank_results({'warehouse': [{'metrics': metric}, {'error': 'timeout'}],
                               'mini-monaco': [{'metrics': metric}, {'metrics': metric}],
                               'waveshare': [{'metrics': metric}, {'metrics': metric}]}, 2)
        self.assertEqual([r['rank'] for r in result], [1, 1, 3])
        self.assertEqual(result[-1]['failed_attempts'], 1)
        self.assertEqual(result[-1]['worst_moving_fraction'], 0)
        self.assertEqual(result[-1]['completed_windows'], 1)
        with self.assertRaises(ValueError):
            rank_results({'warehouse': []}, 2)

    def test_uncalibrated_plot_and_report_cannot_claim_oval_compliance(self):
        records = [sample(0, 0), sample(1, 1)]
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            assessment = uncalibrated_assessment(records, folder)
            self.assertIsNone(assessment['completed_center_circuits'])
            self.assertTrue((folder/'trajectory.png').is_file())
            s = summary(); s['center_assessment'] = assessment
            metric = run_metrics(s, records, 2)
            trials = {'warehouse': [{'metrics': metric}]}
            write_report(folder, {'ranking': rank_results(trials, 1), 'trials': trials,
                                  'seconds': 2, 'repeats': 1})
            report = (folder/'report.html').read_text(encoding='utf-8')
            self.assertIn('Laps and lane exits: UNKNOWN', report)
            self.assertIn('Experimental comparison', report)
            self.assertIsNone(json.loads((folder/'evaluation.json').read_text())['centers_outside_asphalt'])

    def test_each_project_layout_has_its_own_lap_and_boundary_geometry(self):
        self.assertEqual(len(PROJECT_TRACKS), 5)
        baseline, _ = road_geometry('waveshare')
        for track in PROJECT_TRACKS:
            with self.subTest(track=track):
                center, width = road_geometry(track)
                if track != 'waveshare':
                    self.assertGreater(np.max(np.abs(center-baseline)), 25)
                    self.assertNotIn('project_layout', track_configuration({}, 'waveshare'))
                    self.assertEqual(track_configuration({}, track)['project_layout'], track)
                positions = center[::-80]
                records = [sample(i, 0) for i in range(len(positions))]
                for record, (x, y) in zip(records, positions):
                    record['evaluation']['pos'] = [(512-x)*33/8192, 0, (y-512)*22/8192]
                _, distances, inside, progress = center_observations(records, track)
                self.assertLess(max(distances), 1e-8)
                self.assertTrue(inside.all())
                self.assertAlmostEqual(progress[-1], 1.)
                record = sample(len(records), 0)
                record['evaluation']['pos'] = [0, 0, (523-512)*22/8192]
                _, distance, inside, _ = center_observations(records+[record], track)
                self.assertGreater(distance[-1], width/2)
                self.assertFalse(inside[-1])

    def test_project_ranking_prefers_laps_in_lane_to_motion(self):
        motion = run_metrics(summary('waveshare'), [sample(0, 0), sample(1, 1), sample(2, 2)], 2)
        motion['sampled_center_compliant_laps'] = 0
        qualified = dict(motion, sampled_center_compliant_laps=1, moving_control_fraction_of_window=.8)
        ranking = rank_results({'waveshare': [{'metrics': motion}],
                                'short-loop': [{'metrics': qualified}]}, 1)
        self.assertEqual(ranking[0]['track'], 'short-loop')
        self.assertEqual(ranking[0]['compliant_laps_per_attempt'], [1])

    def test_saved_infield_runs_use_their_recorded_geometry(self):
        track = 'infield-bend'
        version_one = {'track': track, 'simulation_configuration': {'project_layout': track}}
        version_two = {'track': track, 'simulation_configuration': track_configuration({}, track)}
        self.assertEqual(recorded_geometry(version_one), LEGACY_INFIELD_GEOMETRY)
        self.assertEqual(recorded_geometry(version_two), track)
        self.assertEqual(recorded_geometry({}), 'waveshare')
        # The top of the earlier track lies well outside the new chicane.
        earlier, _ = road_geometry(recorded_geometry(version_one))
        x, y = earlier[400]
        row = sample(0, 0)
        row['evaluation']['pos'] = [(512-x)*33/8192, 0, (y-512)*22/8192]
        self.assertTrue(center_observations([row], recorded_geometry(version_one))[2][0])
        self.assertFalse(center_observations([row], recorded_geometry(version_two))[2][0])

    def test_minute_ranking_counts_finishes_at_60_and_ties_equal_counts(self):
        run = summary('waveshare')
        run['center_assessment'] = {'completed_center_circuits': [
            {'elapsed_s': elapsed, 'sampled_center_inside': inside, 'all_centers_inside_so_far': inside}
            for elapsed, inside in [(15, True), (30, False), (60, True), (60.001, True)]]}
        metric = run_metrics(run, [], 60)
        self.assertEqual(metric['sampled_center_compliant_laps'], 2)
        reduced = dict(metric, sampled_center_compliant_laps=1, moving_control_fraction_of_window=.99)
        equal = dict(metric, moving_control_fraction_of_window=.3)
        ranking = rank_results({'waveshare': [{'metrics': metric}], 'short-loop': [{'metrics': equal}],
                                'offset-loop': [{'metrics': reduced}], 'infield-bend': [{'error': 'no camera'}]},
                               1, laps_only=True)
        self.assertEqual([row['rank'] for row in ranking], [1, 1, 3, None])
        self.assertIsNone(metric['third_in_lane_finish_s'])

        # Skip the off-road second circuit and the finish just outside the window.
        run['center_assessment']['completed_center_circuits'].insert(2, {
            'elapsed_s': 45, 'sampled_center_inside': True, 'all_centers_inside_so_far': False})
        third = run_metrics(run, [], 60)
        self.assertEqual(third['third_in_lane_finish_s'], 60)
        times = {'waveshare': (3, 60), 'offset-loop': (3, 55.001), 'short-loop': (3, 55.004),
                 'infield-bend': (4, 59), 'sweeping-oval': (2, None)}
        trials = {track: [{'metrics': dict(third, sampled_center_compliant_laps=count, third_in_lane_finish_s=t)}]
                  for track, (count, t) in times.items()}
        ranking = rank_results(trials, 1, laps_only=True)
        self.assertEqual({r['track']: r['rank'] for r in ranking}, {
            'infield-bend': 1, 'short-loop': 2, 'offset-loop': 2, 'waveshare': 4, 'sweeping-oval': 5})
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            write_report(folder, {'ranking': ranking, 'trials': trials, 'laps_only': True, 'seconds': 60, 'repeats': 1})
            page = (folder/'report.html').read_text(encoding='utf-8')
            self.assertIn('<td>3</td><td>55.00 s</td>', page)
            self.assertIn('<td>2</td><td>—</td>', page)

    def test_stopped_comparison_does_not_start_next_run_or_publish_ranking(self):
        def stop_during_drive(args):
            args.output.mkdir()
            (args.output/'summary.json').write_text(json.dumps(summary(args.track, 'user_stopped')))
            (args.output/'decisions.jsonl').write_text('')
            args.stop_file.touch()

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            args = SimpleNamespace(seconds=60, repeats=1, tracks=list(PROJECT_TRACKS), output=root/'comparison',
                                   player=Path('unused'), visible=False, config=None, show=False,
                                   laps_only=True, stop_file=root/'STOP')
            with patch('simulation.autonomous.run', side_effect=stop_during_drive) as drive, redirect_stdout(io.StringIO()):
                compare(args)
            drive.assert_called_once()
            partial = json.loads((args.output/'partial-results.json').read_text())
            self.assertEqual(partial['trials']['waveshare'][0]['metrics']['termination_reason'], 'user_stopped')
            self.assertFalse((args.output/'results.json').exists())


if __name__ == '__main__':
    unittest.main()
