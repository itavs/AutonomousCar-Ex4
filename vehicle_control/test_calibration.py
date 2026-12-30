"""Bound stationary trials. All sockets are doubles, including the CLI checks."""

from contextlib import redirect_stderr
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from .control import ControlLogger, SafetyController
from .diagnose import read_trial
from .model import VehicleCommand, VehicleConfig
from .protocol import APP_PROFILE, encode, validate
from .steering_test import main
from .transport import VERIFIED_STEERING, LinkConfig, ReferenceTransport


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.factory = self.enterContext(patch('vehicle_control.transport.socket.socket'))
        self.socket = self.factory.return_value
        self.socket.getsockname.return_value = ('172.16.11.2', 23458)
        self.socket.getpeername.return_value = ('172.16.11.1', 23458)
        self.socket.sendto.return_value = 16
        self.now = 0.

    def trial(self, limit, logger=None):
        config = LinkConfig(physical=True, packet_profile=APP_PROFILE, source_port=23458,
                            calibration=True, steering_limit=limit)
        link = ReferenceTransport(config, clock=lambda: self.now)
        link.open()
        controller = SafetyController(link, VehicleConfig(max_steering=limit), logger=logger,
                                      clock=lambda: self.now, trial_seconds=15, refresh=True)
        self.addCleanup(controller.shutdown)
        return controller

    def test_verified_steering_profile_is_offline_by_default(self):
        self.assertEqual(VERIFIED_STEERING, LinkConfig(packet_profile='official-app', source_port=23458,
                                                       calibration=True, steering_limit=.25))
        link = ReferenceTransport(VERIFIED_STEERING, clock=lambda: self.now)
        link.open()
        self.addCleanup(link.close)
        link.arm()
        for value, packet in [(-.25, 'ca47d500080000006670808000007099'),
                              (0., 'ca47d500080000006680808000008099'),
                              (.25, 'ca47d500080000006690808000009099')]:
            self.assertFalse(link.submit(VehicleCommand(value, 0), expires_at=.1))
            self.assertEqual(link.last_packet, bytes.fromhex(packet))
        self.factory.assert_not_called()

    def test_all_levels_are_bounded_and_logged(self):
        for level, left, right in ((.25, 112, 144), (.375, 104, 152), (.5, 96, 160), (.6, 90, 166), (1., 0, 255)):
            with self.subTest(level=level), TemporaryDirectory() as tmp:
                self.now = 0.
                self.socket.reset_mock()
                logger = ControlLogger(VehicleConfig(max_steering=level), Path(tmp), mode='UDP / STEERING')
                try:
                    trial = self.trial(level, logger)
                    self.socket.bind.assert_called_once_with(('0.0.0.0', 23458))
                    self.socket.sendto.assert_not_called()
                    trial.arm(focused=True, keys=set())
                    for ms in range(0, 500, 50):
                        self.now = ms / 1000
                        trial.manual({'a'}, focused=True)
                    self.now = .48
                    trial.check()
                    self.now = .55
                    trial.manual({'a'}, focused=True)
                    trial.manual(set(), focused=True)
                    trial.manual({'d'}, focused=True)
                    trial.manual(set(), focused=True)
                    trial.manual({'d'}, focused=True)
                    self.assertTrue(trial.stop(emergency=True).emergency)
                    self.assertFalse(trial.arm(focused=True, keys=set()).armed)
                    trial.shutdown()
                finally:
                    logger.close()
                events = read_trial(logger.path)
                data = [bytes.fromhex(event.packet_hex) for event in events]
                self.assertEqual(data, [c.args[0] for c in self.socket.sendto.call_args_list])
                self.assertEqual([p[9] for p in data], [128] + [left]*10 + [128]*3 +
                                 [right, 128, right, 128])
                self.assertTrue(all(p[4]==8 and p[10]==128 and p[14]==p[9] for p in data))

    def test_no_throttle_or_out_of_bounds_wire(self):
        for limit in (.25, .375, .5, .6):
            for offset, drive in ((int(64*limit)+1, 128), (0, 129), (0, 127)):
                packet = bytearray(encode(VehicleCommand(), steering_only=True, packet_profile=APP_PROFILE))
                packet[9], packet[10] = 128 + offset, drive
                packet[14] = packet[9] ^ packet[10] ^ 128
                with self.assertRaises(ValueError):
                    validate(bytes(packet), steering_only=True, steering_limit=limit, packet_profile=APP_PROFILE)
                with self.assertRaises(ValueError):
                    encode(VehicleCommand(offset/64, (drive-128)/10), steering_only=True,
                           steering_limit=limit, packet_profile=APP_PROFILE)
        trial = self.trial(.6)
        trial.arm(focused=True, keys=set())
        self.assertFalse(trial.manual({'w'}, focused=True).armed)
        self.assertTrue(all(c.args[0][9:11] == bytes([128,128]) for c in self.socket.sendto.call_args_list))

    def test_focus_and_stall_disarm(self):
        for fault in ('watchdog', 'focus'):
            self.now = 0.
            trial = self.trial(.6)
            trial.arm(focused=True, keys=set())
            trial.manual({'d'}, focused=True)
            if fault == 'focus':
                trial.manual({'d'}, focused=False)
            else:
                self.now = .26
                trial.check()
            self.assertFalse(trial.armed)
            self.assertEqual(self.socket.sendto.call_args.args[0][9], 128)
            trial.shutdown()

    def test_reject_missing_or_mixed_opt_in(self):
        for options in (dict(steering_limit=.6), dict(steering_limit=.6, calibration=True),
                        dict(steering_limit=.375, source_port=23458, calibration=True, packet_profile='naomital')):
            with self.assertRaises(ValueError):
                LinkConfig(**options)
        with redirect_stderr(StringIO()), patch('tkinter.Tk') as root:
            for args in ([], ['--physical-steering'], ['--focus-check','--refresh'],
                         ['--focus-check','--calibrate','25'], ['--wheels-off-ground']):
                with self.assertRaises(SystemExit):
                    main(['--calibrate','60'] + args)
            root.assert_not_called()
        self.factory.assert_not_called()

    @patch('vehicle_control.steering_test.sys.platform', 'win32')
    def test_dry_cli_uses_fixed_settings_without_socket(self):
        with patch('tkinter.Tk'), patch('builtins.print'), \
                patch('vehicle_control.steering_test.FocusCheckDashboard') as ui:
            ui.return_value.error = None
            for level in ('25', '37.5', '50', '60', '100'):
                main(['--focus-check', '--calibrate', level])
                trial = ui.call_args.args[1]
                self.assertEqual(trial.steering_limit, float(level)/100)
                self.assertEqual(trial.transport.packet_profile, APP_PROFILE)
                self.assertTrue(trial.transport.calibration)
                self.assertEqual(trial.transport.source_port, 23458)
                self.assertFalse(trial.transport.physical)
                self.assertFalse(trial.armed)
        self.factory.assert_not_called()
