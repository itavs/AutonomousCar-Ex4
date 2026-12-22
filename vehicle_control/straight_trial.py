"""Supervised straight trials. Offline by default. E.3 offers a passive camera."""

import argparse
from contextlib import ExitStack
from pathlib import Path
import sys
import time
import tkinter as tk
from uuid import uuid4

from .control import ControlLogger, SafetyController, Watchdog
from .dashboard import AMBER, GREEN, RED
from .model import VehicleConfig
from .motor_test import MotorDashboard
from .steering_test import TRIAL_S
from .transport import (MOTOR_INPUT_TTL_S, KeepingTransport, SlowStraightTransport, StraightTransport,
                        TimedStraightTransport)


CONFIG = VehicleConfig(max_throttle=1., expiry_s=MOTOR_INPUT_TTL_S)


class StraightDashboard(MotorDashboard):
    def __init__(self, root, controller, vision, *, monitor=None, **kwargs):
        if not controller.straight or controller.lane_required != (vision is not None):
            raise ValueError('Mismatched straight trial and camera mode.')
        if controller.lane_required and controller.transport.lane is not vision:
            raise ValueError('Preview and permission must share the same camera.')
        if monitor is not None and vision is not None:
            raise ValueError('Passive video is only available with timer control.')
        self.vision = vision
        self.monitor = monitor
        camera = vision if vision is not None else monitor
        super().__init__(root, controller, feed=camera.feed if camera is not None else None, **kwargs)

    def instructions(self, label):
        self.connection.pack_forget()
        source = 'LIVE GROUND' if self.link.physical else 'SYNTHETIC / NO UDP'
        if self.vision is None:
            source = 'GROUND' if self.link.physical else 'NO UDP'
            self.panel_title.config(text=f'E.3   /   {source}   /   TIMER ONLY', fg=AMBER)
            video = 'Camera off' if self.monitor is None else 'FPV only, video loss will not stop motion'
            label(self.root, f'{video}   /   No lane checks or steering corrections', 11, AMBER, True)
        else:
            self.panel_title.config(text=f'{self.link.profile}   /   {source}   /   KAPPA')
        self.emergency_button = tk.Button(self.root, text='STOP NOW    /    Space    /    Esc exits',
                                          command=self.emergency, bg='#b51b2d', fg='white',
                                          font=('Segoe UI', 13, 'bold'), takefocus=False)
        self.emergency_button.bind('<ButtonPress-1>', lambda event: self.emergency())
        self.emergency_button.pack(fill='x')
        limit = (f'{self.link.limit_s} s race' if self.control.race else
                 '6 s limit: C.3 launch then 138' if self.link.limit_s == 6
                 else 'One C.3 pulse, 400 ms limit')
        steering = 'AUTO STEER +/-25%' if self.control.keeping else 'Steering fixed at 128'
        label(self.root, f'{steering}   /   {limit}   /   No obstacle detection', 11, RED, True)
        self.previous_clear = tk.BooleanVar(master=self.root, value=False)
        confirm = ('Area clear, level and unobstructed. Observer ready with independent cutoff.'
                   if self.link.physical else 'Simulate clear test area and independent power cutoff.')
        tk.Checkbutton(self.root, text=confirm, variable=self.previous_clear,
                       command=self.confirmation_changed, takefocus=False,
                       font=('Segoe UI', 11, 'bold')).pack(fill='x')
        bar = tk.Frame(self.root)
        bar.pack(fill='x', pady=5)
        self.arm_button = tk.Button(bar, command=self.arm_once, takefocus=False, state='disabled')
        self.arm_button.pack(side='left', fill='x', expand=True)
        self.start_button = tk.Button(bar, text='START ONCE', command=self.start_once,
                                      takefocus=False, state='disabled', font=('Segoe UI', 12, 'bold'))
        self.start_button.pack(side='right')
        if self.control.race:
            self.start_button.config(text='START AUTONOMOUS')
            self.emergency_button.config(text='EMERGENCY STOP    /    Space    /    Esc exits')
            tk.Button(bar, text='STOP', command=lambda: self.control.stop('operator stop'),
                      takefocus=False, font=('Segoe UI',12,'bold')).pack(side='right')
            self.score = label(self.root, 'Waiting for Start  /  Place finish 0 and checkpoint 1', 11, GREEN)
        self.axes = label(self.root, '', 11, AMBER, True, True)

    def preview_image(self, pixels):
        import cv2
        return super().preview_image(cv2.resize(pixels, (448, 252)))

    def preview(self):
        if self.monitor is not None:
            if self.feed.failure is not None:
                self.screen.delete('all')
                self.camera.config(text='Camera failed. Timer independent.', fg=RED)
                return False
            available = super().preview()
            if self.monitor.error:
                self.camera.config(text=self.monitor.error, fg=RED)
            return available

        import cv2
        from PIL import Image, ImageTk
        from physical_camera.observe import draw_estimate
        from .straight_vision import CALIBRATION

        latest = self.vision.latest
        if latest:
            obs, epoch, _ = latest
            # Defer Tk image copies near a refresh deadline, never defer the lane gate.
            due = (self.control.keeping and self.control.pulse_end is not None
                   and self.control.motor_window.next_at - self.control.clock() < .012)
            if not due and obs.sequence != self.sequence and obs.image is not None:
                pixels = cv2.resize(obs.image, (448, 252))
                view = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
                if self.control.keeping:
                    from physical_camera.calibrate import draw_geometry
                    draw_geometry(view, obs.analysis, self.vision.reference, obs.road)
                else:
                    draw_estimate(view, obs, CALIBRATION)
                rgb = cv2.cvtColor(view, cv2.COLOR_BGR2RGB)
                self.image = ImageTk.PhotoImage(Image.fromarray(rgb))
                self.screen.delete('all')
                self.screen.create_image(224, 126, image=self.image)
                self.vision.displayed = (epoch, obs.received)
                self.sequence = obs.sequence
        session, evidence = self.vision()
        if (self.control.keeping and session and self.link.pulse_at is None
                and not self.vision.aligned(evidence)):
            session = None
            evidence['gate'] = 'align before Start'
        if evidence['gate'] == 'camera lost or stale' or self.vision.error:
            self.screen.delete('all')
            self.screen.create_text(224, 126, text='Preview unavailable', fill=RED, font=('Segoe UI', 14))
            self.vision.displayed = None
        gate = evidence['gate']
        if self.control.race and session:
            gate = 'limited' if evidence['limited'] else 'bend' if evidence['bend'] else 'straight'
        self.camera.config(text=f"Kappa: {gate}   /   Frame {self.sequence}"
                           f"   /   {evidence.get('lane_age_ms', 0):.0f} ms",
                           fg=GREEN if session else RED)
        return session is not None

    def arm_blocker(self, keys, now):
        blocker = super().arm_blocker(keys, now)
        if not blocker and self.vision is not None:
            session, evidence = self.vision()
            if session is None:
                return 'Wait for a fresh, confident straight'
            if self.control.keeping and not self.vision.aligned(evidence):
                return 'Center the vehicle and align it with both borders'
        return blocker

    def show_timer(self, keys, now):
        super().show_timer(keys, now)
        decision = self.control.snapshot()[0]
        if not self.blocker:
            self.arm_button.config(text='ARM   /   neutral only')
        elif self.vision is None and decision.armed and self.control.pulse_end is not None:
            left = max(0, self.control.pulse_end - now)
            self.arm_button.config(text=f'TIMER ONLY   /   {left:.2f} s to neutral')
        ready = (decision.armed and decision.reason == 'motor ready' and not keys
                 and self.previous_clear.get() and self.control.trial_end - now >
                 (0 if self.control.race else self.link.duration_s))
        self.start_button.config(state='normal' if ready else 'disabled')

    def start_once(self):
        if not self.previous_clear.get() or not self.focused():
            self.control.stop('start blocked')
            return
        self.control.straight_tick(focused=self.focused(), keys=self.read_keys(), start=True)
        self.start_button.config(state='disabled')

    def key_event(self, event):
        self.quiet_since = None
        if event.keycode == 32:
            self.emergency()
        elif self.control.snapshot()[0].armed:
            self.control.stop('keyboard input')

    def handle_input(self, keys, focused, camera_ok):
        now = self.control.clock()
        blocked = self.control.lane_required and not camera_ok
        if not focused or keys or blocked:
            self.quiet_since = None
        elif self.quiet_since is None:
            self.quiet_since = now
        if 'space' in keys:
            self.emergency()
        elif self.control.snapshot()[0].armed:
            if not self.previous_clear.get():
                self.control.stop('clearance withdrawn')
            elif blocked:
                self.control.stop('lane or video lost')
            else:
                self.control.straight_tick(focused=focused and self.focused(), keys=keys)
        self.show_timer(keys, now)
        if self.control.race:
            stats = self.vision.counter.stats()
            avg = stats['average_s']
            tag = self.vision.latest[0].marker if self.vision.latest else None
            self.score.config(text=f"REC   /   Provisional laps {stats['provisional_laps']}   /   "
                              + (f"Mean {avg:.2f} s" if avg else "Mean --")
                              + f"   /   Marker {tag if tag is not None else '--'}   /   Next {self.vision.counter.need}")
        p = self.link.last_packet
        values = f'Steer {p[9]}    Throttle {p[10]}' if p else 'No packet yet'
        timing = ''
        if self.link.neutral_at is not None:
            ms = (self.link.neutral_at-self.link.pulse_at)*1000
            timing = f'    Neutral {ms:.1f} ms' + (' LATE' if ms > self.link.limit_s * 1000 else '')
        else:
            end = self.control.pulse_end
            if end is not None and self.control.armed:
                timing = f'    {max(0, end - now):.2f} s left'
        self.axes.config(text=f'Local   {values}    Active {self.link.active_packets}{timing}')

    def poll_delay_ms(self):
        return min(5 if self.control.armed else 15, super().poll_delay_ms())


class DryStraightDashboard(StraightDashboard):
    physical_trial = False


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    profiles = parser.add_mutually_exclusive_group()
    profiles.add_argument('--race', type=Path, metavar='AXIS', help='Continuous 60 second race')
    parser.add_argument('--short', action='store_true', help='Limit race to 6 seconds for supervised checks')
    profiles.add_argument('--keep-6s', type=Path, metavar='AXIS', help='E.5 calibrated lane keeping')
    profiles.add_argument('--slow-6s', action='store_true',
                          help='E.2: up to six seconds with Kappa and motion checks')
    profiles.add_argument('--timer-only-6s', action='store_true',
                          help='E.3: one six-second window without video, lane or motion checks')
    profiles.add_argument('--camera-6s', action='store_true',
                          help='E.3: six-second timer with FPV and recording, no lane or motion checks')
    parser.add_argument('--physical-ground', action='store_true', help='Enable one real ground trial')
    parser.add_argument('--clear-area', action='store_true')
    parser.add_argument('--independent-cutoff', action='store_true')
    args = parser.parse_args(argv)
    if args.short and not args.race:
        parser.error('--short requires --race')
    if sys.platform != 'win32':
        parser.error('Windows foreground and keyboard checks required.')
    physical = args.physical_ground
    if not (physical == args.clear_area == args.independent_cutoff):
        parser.error('Ground test requires --physical-ground --clear-area --independent-cutoff.')
    directory = Path('runs/races' if args.race else 'runs/straight') / uuid4().hex
    options = dict(physical=physical, clear_area=args.clear_area,
                   independent_cutoff=args.independent_cutoff)
    monitor = None
    controller_config = CONFIG
    if args.keep_6s or args.race:
        import cv2
        cv2.setNumThreads(1)
        from .keeping import LaneVision, validated_axis
        try:
            reference = validated_axis(args.keep_6s or args.race)
        except (OSError, TypeError, ValueError, AttributeError, KeyError) as exc:
            parser.error(f'Invalid E.4 calibration: {exc}')
        controller_config = VehicleConfig(max_throttle=1., max_steering=.25, expiry_s=MOTOR_INPUT_TTL_S)
    if args.timer_only_6s or args.camera_6s:
        vision = None
        link = TimedStraightTransport(**options)
    if not args.timer_only_6s:
        from physical_camera.feed import CameraConfig, CameraFeed
        from .straight_vision import (AGE_S, SlowVision, StraightVision, SyntheticRoll,
                                      SyntheticStraight, TimedCamera)

        config = CameraConfig(stale_s=AGE_S)
        source = SyntheticRoll if args.slow_6s or args.camera_6s or args.keep_6s or args.race else SyntheticStraight
        if args.race and not physical:
            from .racing import Rehearsal
            rehearsal = Rehearsal(config)
            source = lambda _: rehearsal
        feed = CameraFeed(config) if physical else CameraFeed(config, opener=source)
        if args.race:
            from .racing import RaceLink, RaceVision, prepare_markers
            prepare_markers()
            vision = RaceVision(feed, directory, reference)
            if not physical:
                rehearsal.counter = vision.counter
            link = RaceLink(vision, seconds=6 if args.short else 60, **options)
        elif args.keep_6s:
            vision = LaneVision(feed, directory, reference)
            link = KeepingTransport(vision, **options)
        elif args.camera_6s:
            monitor = TimedCamera(feed, directory)
        else:
            vision = (SlowVision if args.slow_6s else StraightVision)(feed, directory)
            transport = SlowStraightTransport if args.slow_6s else StraightTransport
            link = transport(vision, **options)
    with ExitStack() as stack:
        if args.race:
            import ctypes
            timer = ctypes.WinDLL('winmm')
            if timer.timeBeginPeriod(1) == 0:
                stack.callback(timer.timeEndPeriod,1)
        root = tk.Tk()
        stack.callback(root.destroy)
        try:
            link.open()
        except ConnectionError as exc:
            parser.exit(1, f'{exc}\n')
        stack.callback(link.close)
        log = ControlLogger(controller_config, directory, mode=link.mode)
        stack.callback(log.close)
        controller = SafetyController(link, controller_config, logger=log, trial_seconds=TRIAL_S,
                                      clock=time.perf_counter)
        camera = vision if vision is not None else monitor
        if camera is not None:
            print(f'{link.mode}. Private evidence: {directory}. Esc closes and verifies video.', flush=True)
            stack.enter_context(camera.feed)
            camera.start(controller.start)
            stack.callback(camera.finish, physical=physical)
        else:
            print(f'{link.mode}. E.3 timer only. Camera off. Private log: {log.path}', flush=True)
        stack.enter_context(Watchdog(controller))
        window = (StraightDashboard if physical else DryStraightDashboard)(
            root, controller, vision, monitor=monitor)
        root.mainloop()
        if window.error:
            raise window.error
    if args.race:
        from .race_record import export
        export(directory, log.path, link, physical)
    if vision is not None:
        print(f'Video timing verified. Review {directory} and the observer notes.')


if __name__ == '__main__':
    main()
