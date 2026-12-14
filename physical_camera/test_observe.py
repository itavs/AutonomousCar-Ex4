"""Observation regressions with generated RGB frames and a slow preview."""

import threading
import time
import unittest
from unittest.mock import patch

import numpy as np

from video_overlay.analysis import LaneAnalyzer
from video_overlay.test_overlay import fixture
from .observation import Calibration, Observer, AnalysisWorker
from .observe import draw_estimate, observe, YELLOW, CYAN, REFERENCE


def packet(image, sequence=1, attempt=1):
    return dict(sequence=sequence, attempt=attempt, image=image, received=time.perf_counter())


class ObservationTests(unittest.TestCase):
    def test_reuses_real_video_decision_and_recovers(self):
        model = Observer(Calibration())
        for offset in (-35, 35):
            frame = fixture(offset)
            result = model.process(packet(frame), 0)
            expected = LaneAnalyzer().update(frame, 0)
            self.assertEqual(result.analysis, expected)
            self.assertEqual(result.analysis.wheel < 50, offset < 0)
            for bad in (np.zeros_like(frame), np.zeros((1, 2)), None):
                invalid = model.process(packet(bad), .04)
                self.assertEqual(invalid.state, 'INVALID')
                self.assertIsNone(invalid.analysis)

    def test_ambiguous_corridors_do_not_produce_a_request(self):
        frame = np.full((180,320,3), [190,160,100], np.uint8)
        frame[:, 50:145] = frame[:, 175:270] = [27,31,39]
        item = Observer(Calibration()).process(packet(frame), 0)
        self.assertIsNone(item.analysis)

    def test_stale_disconnect_and_reconnect_clear_proposals(self):
        source = packet(fixture(-35))
        model = Observer(Calibration())
        item = model.process(source, 0.)
        self.assertIsNotNone(item.analysis)
        for phase, attempt, age in [('live',1,.3), ('reconnecting',1,.01), ('live',2,.01)]:
            gated = item.checked(dict(phase=phase, attempts=attempt), source['received']+age, .25)
            self.assertIsNone(gated.analysis)
        fresh = fixture(35)
        recovered = model.process(packet(fresh,2,2), .04)
        self.assertEqual(recovered.analysis, LaneAnalyzer().update(fresh,.04))

    def test_frame_expiring_during_analysis_is_suppressed(self):
        with patch('physical_camera.observation.time.perf_counter', side_effect=[1.,1.,1.4]):
            item = Observer(Calibration()).process(packet(fixture()), 0)
        self.assertEqual(item.state, 'STALE')
        self.assertIsNone(item.analysis)

    def test_vehicle_axis_projection_and_invalid_graphics(self):
        config = Calibration(center_x=.55)
        with self.assertRaises(ValueError):
            Calibration(max_age=float('nan'))
        item = Observer(config).process(packet(fixture()), 0)
        self.assertLess(item.analysis.wheel, 50)
        marked = np.zeros((360,640,3), np.uint8)
        draw_estimate(marked, item, config)
        for color in (REFERENCE, CYAN, YELLOW):
            self.assertTrue(np.any((marked == color).all(2)))
        invalid = Observer(config).process(packet(np.zeros_like(fixture())), 0)
        marked.fill(0)
        draw_estimate(marked, invalid, config)
        self.assertTrue((marked[-1,352] == REFERENCE).all())
        self.assertFalse(np.any((marked == YELLOW).all(2)))

    def test_blocked_gui_does_not_block_processing(self):
        blocked = threading.Event()
        advanced = threading.Event()
        frame = fixture()

        def stream():
            yield packet(frame), 0.
            if not blocked.wait(2):
                raise RuntimeError('Preview did not start')
            for i in range(2, 8):
                yield packet(frame, i), i*.04
            advanced.set()

        def delay(_):
            blocked.set()
            self.assertTrue(advanced.wait(2))
            return -1

        with patch('cv2.imshow'), patch('cv2.waitKey', side_effect=delay), \
                patch('cv2.getWindowProperty', return_value=1), patch('cv2.destroyAllWindows'):
            report = observe(None, stream(), Calibration(), None, False, threading.Event())
        self.assertEqual(report['analyzed'], 7)
        self.assertLess(report['submitted_to_preview'], 7)
        self.assertFalse(report['control_enabled'])

    def test_worker_failure_invalidates_previous_result(self):
        def broken():
            yield packet(fixture()), 0.
            raise ValueError('bad input')

        worker = AnalysisWorker(Calibration(), threading.Event())
        worker.run(broken())
        with self.assertRaises(RuntimeError):
            worker.snapshot()
