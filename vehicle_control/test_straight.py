"""Stage E.1 deterministic inputs, local video and socket doubles only."""

from contextlib import redirect_stderr
from dataclasses import replace
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import Mock, patch

from physical_camera.observation import Observer
from .control import SafetyController
from .model import VehicleCommand
from .straight_trial import CONFIG, main
from .straight_vision import CALIBRATION, StraightVision, SyntheticStraight
from .transport import CAR_ENDPOINT, StraightTransport


IDLE = bytes.fromhex('ca47d500080000006680808000008099')
PROFILE = [131, 131, 131, 138, 143, 146, 146, 146]


class StraightTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.image = SyntheticStraight(None).read()[1]
        cls.good = Observer(CALIBRATION).process(
            dict(sequence=1, attempt=1, received=time.perf_counter(), image=cls.image), 0)
        assert cls.good.state == 'VALID'

    def setUp(self):
        self.socket = self.enterContext(patch('vehicle_control.transport.socket.socket'))
        self.sock = self.socket.return_value
        self.sock.getsockname.return_value = ('172.16.11.2', 23458)
        self.sock.getpeername.return_value = CAR_ENDPOINT
        self.sock.sendto.return_value = 16
        self.tmp = Path(self.enterContext(TemporaryDirectory()))
        self.number = 0

    def setup_trial(self, arm=True):
        self.now = 0.
        self.number += 1
        self.sock.reset_mock()
        self.feed = Mock()
        self.feed.status.return_value = dict(phase='live', attempts=1, received=3)
        self.vision = StraightVision(self.feed, self.tmp/str(self.number), clock=lambda: self.now)
        self.link = StraightTransport(self.vision, physical=True, clear_area=True,
                                      independent_cutoff=True, clock=lambda: self.now)
        self.link.open()
        self.log = Mock(error=None)
        self.c = SafetyController(self.link, CONFIG, trial_seconds=15, logger=self.log, clock=lambda: self.now)
        self.addCleanup(self.c.shutdown)
        self.sock.sendto.assert_not_called()
        if arm:
            for ms in (0, 40, 80):
                self.frame(ms)
            self.assertTrue(self.c.arm(focused=True, keys=set()).armed)
            self.tick()
        return self.c

    def frame(self, ms, **changes):
        self.now = ms / 1000
        prior = self.vision.latest
        seq = prior[0].sequence + 1 if prior else 1
        obs = replace(self.good, sequence=seq, received=self.now)
        self.vision.publish(replace(obs, **changes))
        self.vision.saved = self.vision.displayed = (self.vision.latest[1], self.now)

    def tick(self, start=False, keys='', focused=True):
        return self.c.straight_tick(focused=focused, keys=set(keys), start=start)

    def packets(self):
        return [c.args[0] for c in self.sock.sendto.call_args_list]

    def test_arm_and_start_are_distinct_one_shot_with_full_reference_profile(self):
        c = self.setup_trial()
        for ms in range(120, 321, 40):
            self.frame(ms)
            self.tick()
        self.assertEqual(set(self.packets()), {IDLE})
        self.tick(start=True)
        for ms in range(325, 701, 5):
            self.now = ms / 1000
            if ms % 40 == 0:
                self.frame(ms)
            self.tick()
        self.assertFalse(c.armed)
        self.assertEqual(c.latest.reason, 'motor timeout')
        self.assertAlmostEqual(self.link.neutral_at-self.link.pulse_at, .380)
        active = [p for p in self.packets() if p != IDLE]
        self.assertEqual([p[10] for p in active], PROFILE)
        for p in active:
            self.assertEqual(p, IDLE[:10] + bytes([p[10],128,0,0,p[10],153]))
        self.assertEqual(self.packets()[-3:], [IDLE]*3)
        self.assertFalse(c.arm(focused=True, keys=set()).armed)
        self.tick(start=True)
        self.assertEqual(self.link.active_packets, 8)
        rows = [call.args[0] for call in self.log.write.call_args_list]
        self.assertEqual(rows[0]['profile'], 'E.1')
        motion = [r for r in rows[1:] if r['validated']['throttle']]
        self.assertEqual(len(motion), 8)
        self.assertTrue(all(r['gate']=='straight' and r['frame_sequence'] and
                            r['transmitted'] and r['confirmed'] is None for r in motion))

    def test_arming_requires_three_consecutive_confident_straight_frames(self):
        c = self.setup_trial(False)
        for ms in (0, 40):
            self.frame(ms)
            self.assertFalse(c.arm(focused=True, keys=set()).armed)
        self.frame(80)
        self.assertFalse(c.arm(focused=True, keys={'w'}).armed)
        self.assertFalse(c.arm(focused=False, keys=set()).armed)
        self.sock.sendto.assert_not_called()
        self.assertTrue(c.arm(focused=True, keys=set()).armed)
        self.assertFalse(self.tick(start=True).armed)  # no ready heartbeat yet
        self.assertEqual(set(self.packets()), {IDLE})

    def test_loss_turn_partial_or_uncertainty_latched_even_after_recovery(self):
        a = self.good.analysis
        for changes in [dict(state='INVALID', analysis=None), dict(state='PARTIAL'),
                        dict(analysis=replace(a, conflict=True)), dict(analysis=replace(a, direction='L')),
                        dict(analysis=replace(a, confidence=(True, True, True, False))), dict(sequence=7)]:
            c = self.setup_trial()
            self.tick(start=True)
            self.frame(90, **changes)
            for ms in (100,110,120):
                self.frame(ms)
            self.assertIsNotNone(self.vision()[0])
            c.check()
            self.assertFalse(c.armed)
            self.assertEqual(self.link.active_packets, 1)
            self.assertEqual(self.packets()[-3:], [IDLE]*3)
            c.shutdown()

    def test_watchdog_feed_preview_writer_and_input_failures(self):
        for cause in ('camera', 'reconnect', 'stale', 'preview', 'lag', 'disk', 'logger', 'watchdog'):
            c = self.setup_trial()
            self.tick(start=True)
            self.now = .095
            if cause == 'camera':
                self.feed.status.return_value['phase'] = 'stopped'
            elif cause == 'reconnect':
                self.feed.status.return_value['attempts'] = 2
            elif cause == 'stale':
                self.now = .29
            elif cause == 'preview':
                self.vision.displayed = (1,-1.)
            elif cause == 'lag':
                self.vision.saved = (1,-1.)
            elif cause == 'disk':
                self.vision.error = 'writer failure'
            elif cause == 'logger':
                self.log.error = OSError()
            else:
                self.now = .181
            c.check()
            self.assertFalse(c.armed)
            self.assertEqual(self.link.neutral_at, self.now)
            self.assertEqual(self.packets()[-3:], [IDLE]*3)
            c.shutdown()

    def test_emergency_stop_before_arm_and_after_start(self):
        c = self.setup_trial(False)
        c.stop(emergency=True)
        for ms in (0, 40, 80):
            self.frame(ms)
        self.assertFalse(c.arm(focused=True, keys=set()).armed)
        self.sock.sendto.assert_not_called()
        c.shutdown()
        c = self.setup_trial()
        self.tick(start=True)
        c.stop(emergency=True)
        self.assertTrue(c.emergency)
        self.assertFalse(c.armed)
        self.assertEqual(self.packets()[-3:], [IDLE]*3)

    def test_focus_key_double_start_and_late_slot_abort(self):
        for cause in ('focus', 'w', 'a', 's', 'd', 'double', 'late', 'shutdown'):
            c = self.setup_trial()
            self.tick(start=True)
            self.now = .16 if cause == 'late' else .091
            if cause == 'shutdown':
                c.shutdown()
            else:
                self.tick(start=cause=='double', keys=cause if len(cause)==1 else '', focused=cause!='focus')
            self.assertFalse(c.armed)
            self.assertEqual(self.link.active_packets, 1)
            self.assertEqual(self.packets()[-3:], [IDLE]*3)
            c.shutdown()

    def test_no_manual_or_generic_command_path(self):
        for direct in (True, False):
            c = self.setup_trial()
            if direct:
                c.apply(VehicleCommand(0,1), self.now)
            else:
                c.manual({'w'}, focused=True)
            self.assertFalse(c.armed)
            self.assertEqual(set(self.packets()), {IDLE})
            c.shutdown()

    def test_transport_requires_start_center_and_live_permission_at_handoff(self):
        for cause, demand in [('start', VehicleCommand(0, 3/18)), ('turn', VehicleCommand(.25, 3/18)),
                              ('reverse', VehicleCommand(0,-1)), ('lane', VehicleCommand(0, 3/18))]:
            c = self.setup_trial()
            if cause != 'start':
                self.link.started_session = c.armed_video
            if cause == 'lane':
                self.frame(90, state='INVALID', analysis=None)
            with self.assertRaises(ConnectionError):
                self.link.submit(demand, expires_at=.15)
            self.assertEqual(set(self.packets()), {IDLE})
            c.shutdown()

    def test_video_timestamp_and_kappa_evidence_round_trip(self):
        self.setup_trial(False)
        v = self.vision
        v.origin = 0.
        for ms in (0, 40, 99):
            self.frame(ms)
            v.pending.put_nowait(v.latest)
        v.done.set()
        v.writer.start()
        v.reader = Mock()
        self.now = .14
        path = v.finish(physical=False)
        self.assertTrue(path.is_file())
        report = json.loads((path.parent/'capture.json').read_text())
        self.assertEqual(report['mode'], 'straight_rehearsal')
        self.assertEqual(report['timing']['frames'], 3)
        self.assertEqual(report['timing']['max_pts_error_s'], 0)
        self.assertEqual([r['pts_us'] for r in report['frames']], [0,40000,99000])
        self.assertTrue(all(r['reason']=='straight' for r in report['frames']))

    @patch('vehicle_control.straight_trial.sys.platform', 'win32')
    def test_cli_rejects_incomplete_physical_opt_in_before_opening(self):
        flags = ['--physical-ground', '--clear-area', '--independent-cutoff']
        with patch('tkinter.Tk') as root, redirect_stderr(StringIO()):
            for mask in range(1,7):
                with self.assertRaises(SystemExit):
                    main([flag for bit,flag in enumerate(flags) if mask & (1 << bit)])
            root.assert_not_called()
            self.socket.assert_not_called()
