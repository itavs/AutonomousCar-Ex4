"""Stage B desktop and deadline checks. All endpoints are doubles."""

from contextlib import redirect_stderr
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import tkinter as tk
import unittest
from unittest.mock import MagicMock, Mock, patch

from .control import ControlLogger, ManualController, MockTransport, SafetyController
from .dashboard import Dashboard, demand_text, held_keys
from .model import NEUTRAL, VehicleCommand, VehicleConfig
from .steering_test import PULSE_S, QUIET_S, TRIAL_S, SteeringDashboard, main
from .transport import LinkConfig, ReferenceTransport


class KeyboardTests(unittest.TestCase):
    def test_current_down_bit_and_extra_key_gate(self):
        self.assertEqual(held_keys(strict=True, get_state=lambda code: 1), set())
        for code in (16, 17, 18, 44, 91, 92, 161, 163, 165):
            keys = held_keys(strict=True, get_state=lambda c: 0x8000 if c in (83, code) else 0)
            self.assertEqual(keys, {'s', 'shortcut'})
        self.assertEqual(held_keys(strict=True, get_state=lambda c: 0x8000 if c == 88 else 0),
                         {'other'})

    @patch('vehicle_control.dashboard.tk')
    def test_disarmed_screenshot_values_and_fresh_enter(self, widgets):
        widgets.Label.side_effect = lambda *a, **kw: Mock()
        keys = {'a', 's'}
        self.assertEqual(ManualController.request(keys), VehicleCommand(-1, -1))
        control = SafetyController(MockTransport())
        ui = Dashboard(widgets.Tk(), control, read_keys=keys.copy)
        ui.update()
        ui.request.config.assert_called_with(text='Requested       ' + demand_text(NEUTRAL))
        keys.clear()
        ui.update()
        keys.add('enter')
        ui.update()
        self.assertTrue(control.armed)
        keys.update({'s', 'shortcut'})
        ui.update()
        self.assertFalse(control.armed)
        self.assertEqual(control.transport.last, NEUTRAL)
        keys.remove('shortcut')
        ui.update()
        keys.remove('s')
        ui.update()
        self.assertFalse(control.armed)
        ui.close()

    def test_cli_requires_both_exact_flags_before_opening(self):
        with patch('socket.socket') as factory, patch('tkinter.Tk') as root, redirect_stderr(StringIO()):
            for args in ([], ['--physical-steering'], ['--wheels-off-ground'],
                         ['--physical', '--wheels-off-ground'],
                         ['--physical-steering', '--wheels-off-ground', '--max-throttle', '1']):
                with self.assertRaises(SystemExit) as caught:
                    main(args)
                self.assertEqual(caught.exception.code, 2)
            factory.assert_not_called()
            root.assert_not_called()


class TrialTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        self.keys = set()
        self.active = True
        self.socket = self.enterContext(patch('vehicle_control.transport.socket.socket')).return_value
        self.socket.sendto.return_value = 16
        widgets = self.enterContext(patch('vehicle_control.dashboard.tk'))
        widgets.Label.side_effect = lambda *a, **kw: Mock()
        self.enterContext(patch('vehicle_control.steering_test.tk.Button'))
        self.root = MagicMock()
        self.link = ReferenceTransport(LinkConfig(physical=True), clock=lambda: self.now)
        self.link.open()
        self.control = SafetyController(self.link, clock=lambda: self.now, trial_seconds=TRIAL_S)
        self.addCleanup(self.control.shutdown)
        self.ui = SteeringDashboard(self.root, self.control, read_keys=lambda: self.keys.copy(),
                                    active=lambda root: self.active)

    def tick(self, *keys, dt=.05):
        self.now += dt
        self.keys = set(keys)
        self.ui.update()
        return self.control.latest

    def arm(self):
        self.tick()
        self.tick(dt=QUIET_S)
        self.ui.arm_once()
        self.assertTrue(self.control.armed)
        self.assertEqual(self.turns(), [128])

    def turns(self):
        packets = [call.args[0] for call in self.socket.sendto.call_args_list]
        self.assertTrue(all(packet[10] == 128 and 124 <= packet[9] <= 132 for packet in packets))
        return [packet[9] for packet in packets]

    def test_no_enter_arm_or_held_key_at_click(self):
        self.tick('enter')
        self.tick()
        self.ui.arm_once()
        for key in ('enter', 'd', 's', 'other', 'shortcut'):
            self.tick()
            self.tick(dt=QUIET_S)
            self.keys.add(key)
            self.ui.arm_once()
            self.assertFalse(self.control.armed)
        self.socket.sendto.assert_not_called()

    def test_one_pulse_per_press_and_neutral_on_release(self):
        self.arm()
        self.tick('left')
        self.tick('left')
        self.assertEqual(self.turns(), [128, 124])
        self.tick()
        self.tick('d')
        self.ui.key_event(Mock(keycode=68, type=tk.EventType.KeyRelease))
        self.assertEqual(self.turns(), [128, 124, 128, 132, 128])

    def test_held_key_centers_without_replay(self):
        self.arm()
        self.tick('a')
        self.tick('a', dt=PULSE_S + .01)
        for _ in range(10):
            self.tick('a')
        self.assertEqual(self.turns().count(124), 1)
        self.assertEqual(self.turns()[-1], 128)
        self.tick()
        self.tick('a')
        self.assertEqual(self.turns().count(124), 2)

    def test_reverse_while_steering_terminates_trial(self):
        self.arm()
        self.tick('a')
        decision = self.tick('s', 'a')
        self.assertEqual(decision.reason, 'propulsion blocked')
        self.assertFalse(decision.armed)
        self.assertEqual(self.turns(), [128, 124, 128])
        self.tick()
        self.tick(dt=QUIET_S)
        self.ui.arm_once()
        self.assertFalse(self.control.armed)

    def test_short_forward_tap_between_polls(self):
        self.arm()
        self.ui.key_event(Mock(keycode=87, type=tk.EventType.KeyPress))
        self.assertFalse(self.control.armed)
        self.assertEqual(self.turns(), [128, 128])

    def test_changing_direction_without_release_stops(self):
        self.arm()
        self.tick('d')
        self.assertFalse(self.tick('left').armed)
        self.assertEqual(self.turns(), [128, 132, 128])

    def test_snipping_chord_cancels_even_while_steering(self):
        self.arm()
        self.tick('a')
        self.tick('a', 'shortcut', 's')
        self.tick('a', 's')
        self.assertFalse(self.control.armed)
        self.assertEqual(self.turns(), [128, 124, 128])
        self.ui.request.config.assert_called_with(text='Requested       ' + demand_text(NEUTRAL))

    def test_print_screen_event_between_polls(self):
        self.arm()
        self.tick('right')
        self.ui.key_event(Mock(keycode=44, type=tk.EventType.KeyRelease))
        self.tick('right')
        self.assertFalse(self.control.armed)
        self.assertEqual(self.turns(), [128, 132, 128])

    def test_foreground_loss_precedes_tk_blur(self):
        self.arm()
        self.tick('d')
        self.active = False
        self.tick('d')
        self.active = True
        self.tick('d')
        self.assertFalse(self.control.armed)
        self.assertEqual(self.turns(), [128, 132, 128])

    def test_focus_event_and_reopen_cannot_restore_motion(self):
        self.arm()
        self.tick('left')
        self.ui.blur()
        self.assertEqual(self.turns()[-1], 128)
        self.link.close()
        self.link.open()
        self.tick('left')
        self.tick()
        self.tick(dt=QUIET_S)
        self.ui.arm_once()
        self.assertFalse(self.control.armed)
        self.assertEqual(self.turns(), [128, 124, 128])

    def test_space_overrides_shortcut_and_throttle(self):
        self.arm()
        self.tick('left')
        result = self.tick('space', 'shortcut', 'up')
        self.assertTrue(result.emergency)
        self.assertEqual(self.turns()[-1], 128)
        self.assertFalse(self.control.arm(focused=True, keys=set()).armed)

    def test_deadline_beats_fresh_gui_heartbeat(self):
        self.arm()
        end = self.control.trial_end
        for _ in range(149):
            self.tick(dt=.1)
        self.assertTrue(self.control.armed)
        self.assertEqual(self.control.deadline, end)
        self.now = end
        result = self.tick('d', dt=0)
        self.assertEqual(result.reason, 'trial ended')
        self.assertFalse(result.armed)
        self.assertEqual(set(self.turns()), {128})
        self.assertFalse(self.control.arm(focused=True, keys=set()).armed)

    def test_watchdog_enforces_trial_end_without_gui(self):
        self.arm()
        self.now = self.control.trial_end
        self.control.check()
        self.assertEqual(self.control.latest.reason, 'trial ended')
        self.assertFalse(self.control.armed)
        self.assertEqual(self.turns(), [128, 128])

    def test_watchdog_stops_a_frozen_turn(self):
        self.arm()
        self.tick('a')
        self.now += .26
        self.control.check()
        self.assertFalse(self.tick('a').armed)
        self.assertEqual(self.turns(), [128, 124, 128])

    def test_failed_send_never_reports_confirmation_or_rearms(self):
        self.arm()
        self.socket.sendto.side_effect = [OSError(), BlockingIOError()]
        result = self.tick('a')
        self.assertFalse(result.transmitted)
        self.assertIsNone(result.confirmed)
        self.assertFalse(result.armed)
        self.assertFalse(self.link.connected)
        self.assertFalse(self.tick('a').armed)
        self.assertEqual(self.turns(), [128, 124, 128])

    def test_bounded_trial_log_and_exit(self):
        with TemporaryDirectory() as tmp:
            log = ControlLogger(VehicleConfig(), Path(tmp), mode=self.link.mode)
            try:
                trial = SafetyController(self.link, logger=log, trial_seconds=TRIAL_S)
                trial.arm(focused=True, keys=set())
                trial.shutdown()
            finally:
                log.close()
            _, limits, *events = map(json.loads, log.path.read_text(encoding='utf-8').splitlines())
            self.assertEqual(limits['trial_seconds'], 15)
            self.assertEqual(limits['max_throttle'], 0)
            self.assertEqual(limits['max_steering'], .0625)
            self.assertIsNone(events[-1]['confirmed'])
            self.assertTrue(events[-1]['transmitted'])
