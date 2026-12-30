"""Memory-only checks for the keyboard option in the race recorder."""
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch

from physical_camera.shadow import Road
from .control import SafetyController
from .model import VehicleConfig
from .race_manual import ManualDrive
from .racing import RaceVision, AppRaceLink


class ManualCameraTests(unittest.TestCase):
    def test_missing_lane_allows_keys_but_camera_disconnect_stops(self):
        import numpy as np
        from physical_camera.observation import Observation

        self.enterContext(patch('socket.socket', side_effect=AssertionError))
        now = 0.
        clock = lambda: now
        feed = Mock()
        feed.status.return_value = dict(phase='live', attempts=1)
        vision = RaceVision(feed, Path(self.enterContext(TemporaryDirectory()))/'run',
                            Road(160,160,175,100), clock=clock)
        link = AppRaceLink(vision, physical=False, seconds=12, align=True, edge_align=True, clock=clock)
        link.manual_drive = ManualDrive()
        vision.manual = True
        link.open()
        self.addCleanup(link.close)
        control = SafetyController(link, VehicleConfig(max_steering=1., max_throttle=1., expiry_s=.1),
                                   trial_seconds=15, clock=clock)
        image = np.zeros((360,640,3), np.uint8)
        for i in range(1, 19):
            now = i*.055
            vision.publish(Observation(i,1,now,image,None,0.,'INVALID'))
            frame, epoch, _ = vision.latest
            vision.saved = vision.displayed = (epoch, now)
            self.assertTrue(frame.problem)
            if i == 10:
                self.assertTrue(control.arm(focused=True,keys=set()).armed)
                control.keyboard_tick(focused=True,keys=set(),start=True)
            if i > 10:
                control.keyboard_tick(focused=True,keys={'w','a'})
                self.assertTrue(control.armed)
        self.assertEqual(tuple(link.last_packet[9:11]), (0,146))
        feed.status.return_value = dict(phase='lost', attempts=1)
        control.check()
        self.assertFalse(control.armed)
        self.assertEqual(tuple(link.last_packet[9:11]), (128,128))
        feed.status.return_value = dict(phase='live', attempts=1)
        vision.manual = False
        self.assertIsNone(vision()[0])


class KeyboardRaceTests(unittest.TestCase):
    def setUp(self):
        self.enterContext(patch('socket.socket',side_effect=AssertionError))
        self.now = 0.
        clock = lambda: self.now
        vision = RaceVision(Mock(),Path(self.enterContext(TemporaryDirectory()))/'run',
                            Road(160,160,175,100),clock=clock)
        self.camera = self.enterContext(patch.object(RaceVision,'__call__'))
        self.camera.return_value = 1,dict(lane_age_ms=10,progress_age_ms=20,gate='straight')
        self.link = AppRaceLink(vision,physical=False,seconds=12,align=True,edge_align=True,clock=clock)
        self.link.manual_drive = ManualDrive()
        self.link.open()
        self.addCleanup(self.link.close)
        self.link.correction = Mock(side_effect=AssertionError('autonomous steering'))
        self.c = SafetyController(self.link,VehicleConfig(max_steering=1.,max_throttle=1.,expiry_s=.1),
                                  trial_seconds=15,clock=clock)
        self.assertTrue(self.c.arm(focused=True,keys=set()).armed)
        self.assertTrue(self.c.keyboard_tick(focused=True,keys=set(),start=True).armed)

    def tick(self,ms,keys='',focus=True):
        self.now = ms/1000
        self.c.keyboard_tick(focused=focus,keys=set(keys))
        return tuple(self.link.last_packet[9:11])

    def test_manual_preview_uses_keyboard_schedule(self):
        from types import SimpleNamespace
        import numpy as np
        from .straight_trial import StraightDashboard

        ui = object.__new__(StraightDashboard)
        ui.control, ui.link, ui.vision = self.c, self.link, self.link.lane
        ui.manual, ui.monitor, ui.calibration_ms = True, None, None
        ui.screen, ui.camera, ui.sequence = Mock(), Mock(), 0
        self.camera.return_value = 1, dict(lane_age_ms=10, gate='straight', limited=False, bend=False)
        self.enterContext(patch('PIL.ImageTk.PhotoImage', return_value=object()))
        self.enterContext(patch('physical_camera.calibrate.draw_geometry'))
        self.enterContext(patch('vehicle_control.straight_trial.draw_alignment'))
        image = np.zeros((252,448,3), np.uint8)
        for i in range(1, 8):
            self.tick(50*i+1, 'w')
            self.now += .005
            obs = SimpleNamespace(sequence=i, received=self.now, image=image, analysis=None, road=None, state='INVALID')
            ui.vision.latest = (obs, 1, 5)
            self.assertEqual(ui.poll_delay_ms(), 5)
            self.assertTrue(ui.preview())
            self.assertEqual(ui.vision.displayed, (1, self.now))
            self.now += .04
            obs.sequence += 1
            ui.preview()
            self.assertEqual(ui.sequence, i)

    def test_release_repress_and_q(self):
        self.assertEqual(self.tick(50,'wa'),(0,131))
        self.assertEqual(self.tick(60,'w'),(128,131))
        self.assertEqual(self.tick(110,'wd'),(255,131))
        self.assertEqual(self.tick(115,'d'),(255,128))
        self.assertEqual(self.tick(125),(128,128))
        for i,drive in enumerate([131,131,131,138,143,146,146]):
            self.assertEqual(self.tick(180+55*i,'w'),(128,drive))
        self.assertEqual(self.tick(520,'wq'),(128,128))
        self.assertTrue(self.c.emergency)
        self.assertEqual(self.tick(530,'w'),(128,128))
        self.assertFalse(self.c.armed)

    def check_combined_press(self, key, steer):
        for i in range(1, 21):
            self.assertEqual(self.tick(55*i,key),(steer,128))
        ramp = [131,131,131,138,143,146]
        for i in range(40):
            self.assertEqual(self.tick(1155+55*i,key+'w'),(steer,ramp[min(i,5)]))
        self.assertEqual(self.tick(3305,'w'),(128,146))
        self.assertEqual(self.tick(3310,''),(128,128))

    def test_left_then_forward(self):
        self.check_combined_press('a',0)

    def test_right_then_forward(self):
        self.check_combined_press('d',255)

    def test_release_forward_keeps_held_direction(self):
        for i in range(1,21):
            self.tick(55*i,'aw')
        self.assertEqual(self.tick(1105,'a'),(0,128))
        self.assertEqual(self.tick(1110,''),(128,128))

    def test_held_turn_requires_fresh_input(self):
        for i in range(1,21):
            self.tick(55*i,'wd')
        self.now = 1.21
        self.c.check()
        self.assertFalse(self.c.armed)
        self.assertEqual(tuple(self.link.last_packet[9:11]),(128,128))

    def test_manual_outlasts_race_timer_until_operator_stop(self):
        for i in range(1, 1301):
            self.tick(i*55, 'w' if i < 400 or i > 1100 else '')
            self.c.check()
            self.assertTrue(self.c.armed)
            self.assertLessEqual(self.c.deadline, self.now + .1)
        self.assertEqual(self.tick(71555,'w'),(128,146))
        self.assertEqual(self.tick(71560,'wq'),(128,128))
        self.assertTrue(self.c.emergency)
        self.assertFalse(self.c.arm(focused=True,keys=set()).armed)

    def test_manual_turn_ignores_optical_flow_but_requires_fresh_video(self):
        for i in range(1,81):
            age = 503 if i <= 40 else None
            self.camera.return_value = 1,dict(lane_age_ms=64, progress_age_ms=age, gate='camera ready')
            packet = self.tick(i*55, 'w' if i < 8 else 'wa')
            self.c.check()
            self.assertTrue(self.c.armed)
            self.assertEqual(self.link.evidence['progress_age_ms'],age)
            if i >= 8:
                self.assertEqual(packet,(0,146))
        self.camera.return_value = None,dict(gate='camera lost or stale')
        self.c.check()
        self.assertFalse(self.c.armed)
        self.assertEqual(tuple(self.link.last_packet[9:11]),(128,128))

    def test_camera_loss(self):
        self.tick(55,'w')
        self.camera.return_value = None,dict(gate='camera lost or stale')
        self.c.check()
        self.assertFalse(self.c.armed)
        self.assertEqual(tuple(self.link.last_packet[9:11]),(128,128))

    def test_conflicting_keys(self):
        self.assertEqual(self.tick(55,'wad'),(128,128))
        self.assertFalse(self.c.armed)

    def test_focus_loss(self):
        self.tick(55,'wa')
        self.assertEqual(self.tick(70,'wa',False),(128,128))
        self.assertFalse(self.c.armed)

    def test_sync_recording_with_local_packet_times(self):
        import csv
        import json
        import numpy as np
        from contextlib import redirect_stdout
        from io import StringIO
        from .control import ControlLogger
        from .race_record import export

        vision = self.link.lane
        vision.origin = self.c.start
        folder = vision.record.directory
        logger = ControlLogger(self.c.config,folder,mode=self.link.mode)
        self.c.logger = logger
        try:
            for i,keys in enumerate(('wa','w','wd','d','','w','q'),1):
                self.tick(i*55,keys)
                vision.record.add(dict(image=np.zeros((360,640,3),np.uint8),
                                       received=self.now,attempt=1,sequence=i))
                vision.record.events[-1].update(received_s=self.now,road=None,
                                               lane='VALID',boundaries=[])
        finally:
            logger.close()
        vision.record.finish(dict(received=i),self.now+.05)
        with redirect_stdout(StringIO()):
            export(folder,logger.path,self.link,False)
        stats = json.loads((folder/'race.json').read_text())
        self.assertEqual(stats['driver'],'keyboard')
        self.assertIsNone(stats['duration_limit'])
        self.assertFalse(stats['competitive'])
        self.assertEqual(stats['timing']['frames'],7)
        with (folder/'commands.csv').open() as stream:
            values = [(r['wheel'],r['speed']) for r in csv.DictReader(stream)]
        self.assertEqual(values,[('0','131'),('128','131'),('255','131'),('255','128'),
                                 ('128','128'),('128','131'),('128','128')])

    def test_watchdog(self):
        self.tick(55,'wd')
        self.now = .16
        self.c.check()
        self.assertFalse(self.c.armed)
        self.assertEqual(tuple(self.link.last_packet[9:11]),(128,128))
