"""Stage D. One supervised manual activation with all wheels off the ground."""

import argparse
from contextlib import ExitStack
import sys
import time
import tkinter as tk

from physical_camera.feed import CameraConfig, CameraFeed

from .control import ControlLogger, SafetyController, Watchdog
from .dashboard import AMBER, CONTROLS, GREEN, RED, TEXT
from .model import VehicleConfig
from .motor_test import MotorDashboard
from .steering_test import TRIAL_S
from .transport import IntegratedTransport, MOTOR_INPUT_TTL_S, VERIFIED_STEERING


CONFIG = VehicleConfig(max_throttle=1., max_steering=VERIFIED_STEERING.steering_limit,
                       expiry_s=MOTOR_INPUT_TTL_S)
FRAME_LIMIT_S = .20


class VideoGate:
    """Watchdog reads camera state and the last drawn frame without touching Tk."""

    def __init__(self, feed, clock=time.perf_counter):
        self.feed = feed
        self.clock = clock
        self.displayed = None

    def __call__(self):
        frame = self.displayed
        if frame is None:
            return None
        attempt, received = frame
        status = self.feed.status()
        if (status['phase'] == 'live' and attempt == status['attempts']
                and 0 <= self.clock() - received <= FRAME_LIMIT_S):
            return attempt
        return None


class ManualDashboard(MotorDashboard):
    """Reuse quiet arming, native focus checks, emergency stop and deadline polling."""

    def __init__(self, root, controller, *, synthetic=False, **kwargs):
        if not controller.integrated or (controller.transport.physical and synthetic):
            raise ValueError('Stage D requires matching manual transport and video.')
        self.gate = controller.video_session
        self.synthetic = synthetic
        super().__init__(root, controller, feed=self.gate.feed, **kwargs)

    def instructions(self, label):
        source = 'SYNTHETIC' if self.synthetic else 'LIVE FPV'
        self.panel_title.config(text=f'STAGE D    /    {source}    /    MANUAL ONLY')
        self.connection.pack_forget()
        if self.link.physical:
            local, remote = self.link.local_endpoint, self.link.remote_endpoint
            label(self.root, f'UDP   {local[0]}:{local[1]} → {remote[0]}:{remote[1]}   /   official-app',
                  11, TEXT)
            label(self.root, 'WHEELS OFF GROUND ONLY    /    Observer at independent power cutoff',
                  11, RED, True)
        else:
            label(self.root, 'Memory only    /    No vehicle commands', 11, GREEN, True)
        self.axes = label(self.root, '', 11, TEXT, True, True)
        self.previous_clear = tk.BooleanVar(master=self.root, value=False)
        confirm = ('All four wheels clear. Observer ready to cut power independently.'
                   if self.link.physical else 'Simulate wheels clear and observer ready.')
        tk.Checkbutton(self.root, text=confirm, variable=self.previous_clear, takefocus=False,
                       command=self.confirmation_changed, font=('Segoe UI', 11, 'bold')).pack(fill='x')
        self.arm_button = tk.Button(self.root, state='disabled', command=self.arm_once,
                                    takefocus=False, font=('Segoe UI', 12, 'bold'))
        self.arm_button.pack(fill='x', pady=5)
        label(self.root, 'Wait for motor ready. W forward    A / D steer ±25%    One shared 400 ms limit', 11)
        label(self.root, 'Release any drive key to end    Space emergency stop    Esc exit    Cut power if unsure',
              11, AMBER, True)

    def preview_image(self, pixels):
        # Downsample the verified camera format before the Tk/Pillow copy.
        if pixels.shape[:2] == (720, 1280):
            import cv2
            pixels = cv2.resize(pixels, (448, 252), interpolation=cv2.INTER_LINEAR)
        return super().preview_image(pixels)

    def preview(self):
        ok = super().preview()
        self.gate.displayed = (self.frame_attempt, self.received) if ok else None
        return ok

    def arm_blocker(self, keys, now):
        blocker = super().arm_blocker(keys, now)
        if not blocker and self.control.current_video() is None:
            return 'Waiting for fresh camera preview'
        return blocker

    def key_event(self, event):
        self.quiet_since = None
        key = CONTROLS.get(event.keycode)
        if key == 'space':
            self.emergency()
        elif self.control.snapshot()[0].armed:
            if not self.ready or key not in ('w', 'a', 'd'):
                self.control.stop('unexpected or premature key')
            elif event.type == tk.EventType.KeyRelease:
                self.control.stop('drive key released')
            elif key in ('a', 'd') and self.pulse_key not in (None, key):
                self.control.stop('steering conflict')
            elif key in ('a', 'd'):
                self.pulse_key = key

    def handle_input(self, keys, focused, camera_ok):
        if not camera_ok:
            self.quiet_since = None
            if self.control.snapshot()[0].armed:
                self.control.stop('camera unavailable')
        super().handle_input(keys, focused, camera_ok)
        packet = self.link.last_packet
        values = f'Steer {packet[9]}   Throttle {packet[10]}' if packet else 'No packet yet'
        timing = ''
        if self.link.neutral_at is not None:
            ms = (self.link.neutral_at - self.link.pulse_at) * 1000
            timing = f'   /   Neutral {ms:.1f} ms' + (' LATE' if ms > 400 else '')
        self.axes.config(text=f'Local   {values}   /   Active {self.link.active_packets}   '
                              f'Drive {self.link.drive_packets}{timing}')

    def poll_delay_ms(self):
        return min(5 if self.control.armed else 15, super().poll_delay_ms())


class DryManualDashboard(ManualDashboard):
    physical_trial = False


class TestPattern:
    """Moving bar for a network-free rehearsal through the normal feed."""

    def __init__(self, config):
        self.x = 0

    def isOpened(self):
        return True

    def read(self):
        import numpy as np
        time.sleep(.04)
        frame = np.zeros((720, 1280, 3), dtype=np.uint8)
        frame[:, self.x:self.x+24] = (84, 228, 189)
        self.x = (self.x + 15) % 1256
        return True, frame

    def release(self):
        pass


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--camera', action='store_true', help='Live camera, memory-only commands')
    mode.add_argument('--physical-manual', action='store_true', help='Live camera and supervised UDP trial')
    parser.add_argument('--wheels-off-ground', action='store_true')
    parser.add_argument('--independent-cutoff', action='store_true')
    args = parser.parse_args(argv)
    if sys.platform != 'win32':
        parser.error('Windows foreground and keyboard checks required.')
    physical = args.physical_manual
    if not (physical == args.wheels_off_ground == args.independent_cutoff):
        parser.error('Physical trial requires --physical-manual --wheels-off-ground --independent-cutoff.')
    synthetic = not (physical or args.camera)
    link = IntegratedTransport(physical=physical, wheels_off_ground=args.wheels_off_ground,
                               independent_cutoff=args.independent_cutoff, clock=time.perf_counter)
    camera = CameraConfig(stale_s=FRAME_LIMIT_S)
    feed = CameraFeed(camera, opener=TestPattern) if synthetic else CameraFeed(camera)
    with ExitStack() as stack:
        root = tk.Tk()
        stack.callback(root.destroy)
        try:
            link.open()
        except ConnectionError as exc:
            parser.exit(1, f'{exc}\n')
        stack.callback(link.close)
        log = ControlLogger(CONFIG, mode=link.mode) if physical else None
        if log:
            stack.callback(log.close)
            print(f'Physical bench trial. Local handoff log: {log.path}', flush=True)
        else:
            print('Memory only. Vehicle command output disabled.', flush=True)
        controller = SafetyController(link, CONFIG, logger=log, trial_seconds=TRIAL_S,
                                      clock=time.perf_counter, video_session=VideoGate(feed))
        stack.enter_context(feed)
        stack.enter_context(Watchdog(controller))
        dashboard = ManualDashboard if physical else DryManualDashboard
        window = dashboard(root, controller, synthetic=synthetic)
        root.mainloop()
        if window.error:
            raise window.error


if __name__ == '__main__':
    main()
