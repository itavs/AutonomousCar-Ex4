"""Straight trial deterministic inputs, local video and socket doubles only."""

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
from .straight_trial import CONFIG, StraightDashboard, main
from .straight_vision import (CALIBRATION, SlowVision, StraightVision, SyntheticRoll,
                              SyntheticStraight, TimedCamera)
from .transport import CAR_ENDPOINT, SlowStraightTransport, StraightTransport, TimedStraightTransport


IDLE = bytes.fromhex('ca47d500080000006680808000008099')
PROFILE = [131, 131, 131, 138, 143, 146, 146, 146]


class StraightTests(unittest.TestCase):
    def test_preview_failure_latches_and_preserves_cause(self):
        c = self.setup_trial()
        self.tick(start=True)
        self.assertTrue(c.armed)
        ui = Mock(control=c, link=self.link, one_start=True, manual=False,
                  calibration_ms=None, preview_block='anchor lacks live support')
        self.link.edge_align = True
        StraightDashboard.handle_input(ui, set(), True, camera_ok=False)
        self.assertEqual(c.latest.reason, 'anchor lacks live support')
        self.assertTrue(c.emergency)
        self.assertFalse(c.armed)
        self.assertEqual(self.packets()[-3:], [IDLE]*3)
        StraightDashboard.handle_input(ui, set(), True, camera_ok=True)
        self.assertFalse(c.armed)

    def test_race_timestamp_collision_keeps_both_logs(self):
        from datetime import datetime
        from .control import ControlLogger
        from .straight_trial import race_directory
        folder = Path(self.enterContext(TemporaryDirectory()))
        with patch('vehicle_control.straight_trial.datetime') as clock:
            clock.now.return_value = datetime(2026,12,26,14,35,48,802000)
            for suffix in ('','-2'):
                directory = race_directory(folder)
                self.assertEqual(directory.name,'2026-12-26_14-35-48-802'+suffix)
                logger = ControlLogger(CONFIG,directory,mode='RACE / DRY RUN',use_directory_stamp=True)
                logger.close()
                self.assertEqual(logger.path.name,f'race-{directory.name}.jsonl')
            self.assertEqual(len(list(folder.glob('*/*.jsonl'))),2)

    def test_one_start_requires_a_current_authorized_click(self):
        ui = object.__new__(StraightDashboard)
        ui.closed = False
        ui.one_start = True
        ui.previous_clear = ui.calibration_ms = None
        ui.control = Mock(armed=False,trial_end=None,closed=False,logger=None,keeping=True,race=True)
        ui.control.snapshot.return_value = (Mock(emergency=False),0)
        ui.control.clock.return_value = 2.
        ui.focus = Mock(blocker='')
        ui.focused = Mock(return_value=True)
        ui.read_keys = Mock(return_value=set())
        ui.link = Mock(connected=True,align=True)
        ui.start_button = Mock()
        ui.show_timer = Mock()
        ui.quiet_since = 0.
        ui.vision = Mock(return_value=(None,dict(gate='lane lost or unsupported')))
        ui.start_once()
        ui.control.arm.assert_not_called()
        ui.vision.return_value = (1,dict(alignment_visible=True,diagonal=1,alignment=1))
        ui.vision.aligned.return_value = True
        ui.control.straight_tick.assert_not_called()
        ui.control.snapshot.return_value[0].emergency = True
        ui.start_once()
        ui.control.arm.assert_not_called()
        ui.control.snapshot.return_value[0].emergency = False
        def arm(**kwargs):
            ui.control.armed = True
            ui.control.trial_end = 17.
        ui.control.arm.side_effect = arm
        ui.control.straight_tick.return_value = Mock(armed=True,reason='motor ready')
        ui.start_once()
        ui.start_once()
        ui.control.arm.assert_called_once()
        self.assertEqual([c.kwargs.get('start',False) for c in
                          ui.control.straight_tick.call_args_list],[False,True])

    def test_restart_requires_stopped_trial(self):
        ui = object.__new__(StraightDashboard)
        ui.closed = ui.restart_requested = False
        ui.control,ui.restart_button,ui.close = Mock(),Mock(),Mock()
        decision = Mock(armed=False,emergency=False)
        ui.control.snapshot.return_value = (decision,0)
        ui.control.trial_end = None
        ui.restart()
        decision.armed = True
        ui.control.trial_end = 15.
        ui.restart()
        ui.close.assert_not_called()
        decision.armed,decision.emergency = False,True
        ui.restart()
        ui.close.assert_called_once()
        self.assertTrue(ui.restart_requested)
        ui.control.arm.assert_not_called()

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

    def setup_trial(self, arm=True, *, slow=False, timed=False):
        self.now = 0.
        self.number += 1
        self.sock.reset_mock()
        options = dict(physical=True, clear_area=True, independent_cutoff=True, clock=lambda: self.now)
        if timed:
            self.link = TimedStraightTransport(**options)
        else:
            self.feed = Mock()
            self.feed.status.return_value = dict(phase='live', attempts=1, received=3)
            vision = SlowVision if slow else StraightVision
            transport = SlowStraightTransport if slow else StraightTransport
            self.vision = vision(self.feed, self.tmp/str(self.number), clock=lambda: self.now)
            self.link = transport(self.vision, **options)
        self.link.open()
        self.log = Mock(error=None)
        self.c = SafetyController(self.link, CONFIG, trial_seconds=15, logger=self.log, clock=lambda: self.now)
        self.addCleanup(self.c.shutdown)
        self.sock.sendto.assert_not_called()
        if arm:
            if not timed:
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

    def roll(self, duration_ms):
        source = SyntheticRoll(None)
        with patch('vehicle_control.straight_vision.time.sleep'):
            for ms in range(5, duration_ms + 1, 5):
                self.now = (80 + ms) / 1000
                if ms % 40 == 0:
                    self.frame(ms + 80, image=source.read()[1])
                self.tick()
                if not self.c.armed:
                    break

    def test_timer_only_no_frames_one_start_then_three_neutrals(self):
        c = self.setup_trial(timed=True)
        self.assertFalse(c.video_required)
        self.assertIsNone(c.video_session)
        header = self.log.write.call_args_list[0].args[0]
        self.assertEqual((header['profile'], header['camera_required'], header['detector']),
                         ('E.3', False, None))
        for ms in range(5, 6501, 5):
            self.now = ms / 1000
            c.check()
            if c.armed:
                self.tick(start=ms == 500)
        self.assertEqual(self.link.pulse_at, .5)
        self.assertAlmostEqual(self.link.neutral_at, 6.48)
        self.assertEqual(c.latest.reason, 'motor timeout')
        self.assertFalse(c.armed)
        self.assertTrue(all(p[9] == 128 and p[14] == p[10] for p in self.packets()))
        self.assertEqual([p[10] for p in self.packets() if p != IDLE], PROFILE + [138]*112)
        self.assertEqual(self.packets()[-3:], [IDLE]*3)
        self.assertFalse(c.arm(focused=True, keys=set()).armed)
        self.assertFalse(self.tick(start=True).armed)
        self.assertEqual(self.link.active_packets, 120)

    def test_timer_only_requires_start_and_rejects_manual_drive(self):
        c = self.setup_trial(timed=True)
        with self.assertRaises(PermissionError):
            self.link._packet(VehicleCommand(0, 3/18), .05)
        self.assertFalse(c.manual({'w'}, focused=True).armed)
        self.assertEqual(set(self.packets()), {IDLE})

    def test_passive_preview_loss_does_not_stop_timer_but_space_does(self):
        c = self.setup_trial(timed=True)
        ui = Mock(control=c, link=self.link)
        ui.previous_clear.get.return_value = ui.focused.return_value = True
        ui.emergency.side_effect = lambda: c.stop(emergency=True)
        self.tick(start=True)
        for ms in range(5, 2001, 5):
            self.now = ms/1000
            StraightDashboard.handle_input(ui, set(), True, camera_ok=ms < 300 or ms >= 1800)
        self.assertTrue(c.armed)
        self.assertEqual(self.link.active_packets, 41)
        StraightDashboard.handle_input(ui, {'space'}, True, camera_ok=False)
        self.assertTrue(c.emergency)
        self.assertFalse(c.armed)
        self.assertEqual(self.packets()[-3:], [IDLE]*3)

    def test_passive_recording_preserves_reconnect_gap_and_command_clock(self):
        feed = Mock()
        recorder = TimedCamera(feed, self.tmp/'passive')
        packets = iter([dict(sequence=1, attempt=1, received=2.5, image=self.image), None,
                        dict(sequence=2, attempt=2, received=3.75, image=self.image)])

        def read(previous, timeout):
            packet = next(packets)
            if packet and packet['sequence'] == 2:
                recorder.stop.set()
            return packet

        feed.next.side_effect = read
        feed.snapshot.return_value = (3.79, dict(received=2), 2.5)
        with patch('vehicle_control.straight_vision.Observer', side_effect=AssertionError):
            recorder.start(2.)
            recorder.worker.join(2)
            path = recorder.finish(physical=False)
        report = json.loads((path.parent/'capture.json').read_text())
        self.assertEqual(report['mode'], 'timed_rehearsal')
        self.assertEqual(report['timing']['frames'], 2)
        self.assertEqual([p['pts_us'] for p in report['frames']], [0, 1250000])
        self.assertEqual([p['received_s'] for p in report['frames']], [.5, 1.75])
        self.assertEqual([p['attempt'] for p in report['frames']], [1, 2])
        self.assertTrue(all('lane' not in p for p in report['frames']))

    def test_timer_only_interruptions_end_the_trial(self):
        for cause in ('space', 'focus', 'watchdog', 'second start', 'keys'):
            with self.subTest(cause=cause):
                c = self.setup_trial(timed=True)
                for ms in range(0, 1001, 5):
                    self.now = ms/1000
                    self.tick(start=ms == 0)
                self.assertTrue(c.armed)
                if cause == 'watchdog':
                    self.now = 1.11
                    c.check()
                else:
                    keys = {'space'} if cause == 'space' else {'d'} if cause == 'keys' else set()
                    self.tick(focused=cause != 'focus', keys=keys, start=cause == 'second start')
                self.assertFalse(c.armed)
                self.assertEqual(c.emergency, cause == 'space')
                self.assertEqual(self.packets()[-3:], [IDLE]*3)

    def test_slow_one_launch_then_138_for_remainder_and_three_neutrals(self):
        c = self.setup_trial(slow=True)
        self.assertEqual(set(self.packets()), {IDLE})
        self.tick(start=True)
        self.roll(6000)
        self.assertEqual(c.latest.reason, 'motor timeout')
        self.assertFalse(c.armed)
        elapsed = self.link.neutral_at - self.link.pulse_at
        self.assertAlmostEqual(self.link.duration_s, 5.98)
        self.assertGreaterEqual(elapsed, self.link.duration_s)
        self.assertLessEqual(elapsed, self.link.duration_s + .005)  # one polling interval
        self.assertEqual(self.link.active_packets, 120)
        active = [p for p in self.packets() if p != IDLE]
        self.assertEqual([p[10] for p in active], PROFILE + [138]*112)
        self.assertTrue(all(p[9] == 128 and p[14] == p[10] for p in active))
        self.assertEqual(self.packets()[-3:], [IDLE]*3)
        self.assertFalse(c.arm(focused=True, keys=set()).armed)
        self.assertFalse(self.tick(start=True).armed)
        self.assertEqual(self.link.active_packets, 120)
        header = self.log.write.call_args_list[0].args[0]
        self.assertEqual((header['profile'], header['limit_s']), ('E.2', 6.))

    def test_slow_stationary_lane_aborts_without_power_escalation(self):
        c = self.setup_trial(slow=True)
        self.tick(start=True)
        for ms in range(10, 751, 10):
            self.now = (80+ms)/1000
            if not ms % 40:
                self.frame(ms+80)
            c.check()
            if not c.armed:
                break
            self.tick()
        self.assertEqual(c.latest.reason, 'no forward motion detected')
        self.assertFalse(c.armed)
        self.assertAlmostEqual(self.link.neutral_at-self.link.pulse_at, .75)
        self.assertEqual([p[10] for p in self.packets() if p != IDLE], PROFILE + [138]*7)
        self.assertEqual(self.packets()[-3:], [IDLE]*3)

    def test_slow_loss_drift_focus_and_emergency_during_cruise(self):
        for cause in ('lane', 'drift', 'focus', 'emergency', 'watchdog', 'no progress'):
            with self.subTest(cause=cause):
                c = self.setup_trial(slow=True)
                self.tick(start=True)
                self.roll(1200)
                self.assertTrue(c.armed)
                count = self.link.active_packets
                if cause == 'lane':
                    self.frame(1290, state='INVALID', analysis=None)
                elif cause == 'drift':
                    a = self.good.analysis
                    self.frame(1290, analysis=replace(a, samples=((190, 145), *a.samples[1:])))
                elif cause == 'focus':
                    self.tick(focused=False)
                elif cause == 'emergency':
                    c.stop(emergency=True)
                elif cause == 'watchdog':
                    self.now += .101
                else:
                    self.vision.progress = (self.vision.latest[1], self.now - .501)
                c.check()
                self.assertFalse(c.armed)
                self.assertEqual(self.link.active_packets, count)
                self.assertEqual(self.packets()[-3:], [IDLE]*3)
                c.shutdown()

    def test_slow_transport_rejects_another_peak_after_launch(self):
        c = self.setup_trial(slow=True)
        self.tick(start=True)
        self.roll(350)
        self.now = .48
        self.assertEqual(self.link.active_packets, 8)
        with self.assertRaises(ConnectionError):
            self.link.submit(VehicleCommand(0, 1.), expires_at=.54)
        c.shutdown()
        self.assertEqual([p[10] for p in self.packets() if p != IDLE], PROFILE)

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
                for options in ([], ['--slow-6s'], ['--timer-only-6s'], ['--camera-6s']):
                    with self.assertRaises(SystemExit):
                        main(options + [flag for bit,flag in enumerate(flags) if mask & (1 << bit)])
            for pair in (['--slow-6s', '--timer-only-6s'], ['--slow-6s', '--camera-6s'],
                         ['--timer-only-6s', '--camera-6s']):
                with self.assertRaises(SystemExit):
                    main(pair)
            root.assert_not_called()
            self.socket.assert_not_called()
