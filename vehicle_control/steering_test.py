"""Supervised Stage B only. Never launch with wheels touching the ground."""

import argparse
import ctypes
from ctypes import wintypes
from dataclasses import dataclass, replace
import math
import sys
import time
import tkinter as tk

from .control import ControlLogger, SafetyController, Watchdog
from .dashboard import AMBER, CONTROLS, Dashboard, GREEN, RED, SHORTCUTS, TEXT, held_keys
from .model import VehicleConfig
from .protocol import (APP_PROFILE, CALIBRATION_LEVELS, DEFAULT_PROFILE, PACKET_PROFILES,
                       STEERING_LEVELS, STEERING_STEP)
from .refresh import PERIOD_S
from .transport import CAR_ENDPOINT, VERIFIED_STEERING, LinkConfig, ReferenceTransport


TRIAL_S = 15
QUIET_S = .5
PULSE_S = .15
STEER = {'a', 'd', 'left', 'right'}
DRIVE = {'w', 's', 'up', 'down'}


@dataclass(frozen=True)
class WindowFocus:
    foreground: int
    foreground_root: int
    steering: int
    tk_hwnd: int
    tk_inside: bool

    @property
    def blocker(self):
        if not self.steering:
            return 'Steering HWND unavailable'
        if not self.foreground:
            return 'No foreground window'
        if not self.foreground_root:
            return 'Foreground root unavailable'
        if self.foreground_root != self.steering:
            return 'Another window is foreground'
        if not self.tk_inside:
            return 'Click inside to restore Tk focus'
        return ''


def window_focus(root, user=None):
    """Compare native top levels, then require Tk focus in this specific window."""
    if user is None:
        user = ctypes.windll.user32
        user.GetAncestor.argtypes = (wintypes.HWND, wintypes.UINT)
        user.GetAncestor.restype = user.GetForegroundWindow.restype = wintypes.HWND
    inner = root.winfo_id()
    steering = user.GetAncestor(inner, 2) or 0  # GA_ROOT follows parents, never owners
    try:
        widget = root.focus_displayof()
        inside = widget is not None and widget.winfo_toplevel() == root
    except (tk.TclError, KeyError):
        inside = False
    foreground = user.GetForegroundWindow() or 0
    top = user.GetAncestor(foreground, 2) if foreground else 0
    return WindowFocus(foreground, top or 0, steering, inner, inside)


class SteeringDashboard(Dashboard):
    physical_trial = True
    motor_trial = False

    def __init__(self, root, controller, *, read_keys=None, active=window_focus, feed=None):
        if (controller.motor != self.motor_trial or controller.trial_seconds != TRIAL_S
                or not self.motor_trial and not controller.transport.steering_only):
            raise ValueError('Mismatched trial dashboard and transport.')
        self.active = active
        self.refresh = controller.refresh
        self.key_labels = []
        self.blocker = 'Waiting for focus check'
        self.quiet_since = None
        self.pulse_key = None
        self.wait_for_up = False
        self.center_at = None
        super().__init__(root, controller, feed=feed, read_keys=read_keys or self.sample_keys)
        root.bind('<FocusIn>', self.focus_in)
        root.bind('<ButtonPress-1>', self.restore_tk_focus)

    def sample_keys(self):
        self.key_labels.clear()
        return held_keys(strict=True, labels=self.key_labels)

    def instructions(self, label):
        stage = 'STAGE B.4' if self.refresh else 'STAGE B'
        if self.link.source_port is not None:
            stage = 'STAGE B.6' if self.link.calibration else 'STAGE B.5'
            if self.link.physical:
                local, remote = self.link.local_endpoint, self.link.remote_endpoint
                text = f'UDP    Local {local[0]}:{local[1]}    ->    Remote {remote[0]}:{remote[1]}'
            else:
                text = 'Memory only    /    No UDP endpoints bound'
            label(self.root, text, 11, TEXT, True, True)
        self.panel_title.config(text=f'{stage}   /   {self.link.packet_profile}   /   LIVE INPUT')
        if self.link.calibration:
            label(self.root, f'Stationary calibration    /    {self.control.steering_limit:.1%} only'
                  '    /    No automatic increase', 11, AMBER, True)
        self.camera.config(text='Windows foreground and Tk focus must agree')
        if self.link.physical:
            label(self.root, stage + '    /    Secure all four wheels off the ground. Keep power cutoff ready.',
                  12, RED, True)
            label(self.root, 'Unverified protocol. Even neutral may cause motion. No acknowledgement from the car.',
                  11, AMBER)
        else:
            self.connection.pack_forget()
            label(self.root, stage + '    /    OFFLINE FOCUS CHECK    /    Memory only, no UDP', 12, GREEN, True)
        self.arm_button = tk.Button(self.root, text='Release every key to arm', state='disabled',
                                    command=self.arm_once, takefocus=False, font=('Segoe UI', 12, 'bold'))
        self.arm_button.pack(fill='x', pady=6)
        label(self.root, ('A or D only    /    20 Hz target, 500 ms maximum    /    Release to center and reset'
                          if self.refresh else
                          'Tap A or D separately. Release to center. W / S and Up / Down end the test.'), 11)
        label(self.root, 'Space  Emergency stop      Esc  Stop and exit      Cut power on unexpected motion.',
              11, AMBER, True)

    def focused(self):
        self.focus = self.active(self.root)
        if self.focus.blocker:
            self.key_labels.clear()
            self.quiet_since = None
        return not self.focus.blocker

    def restore_tk_focus(self, event):
        if self.control.trial_end is None:
            state = self.active(self.root)
            if state.steering and state.steering == state.foreground_root and not state.tk_inside:
                self.quiet_since = None
                self.root.focus_set()

    def focus_in(self, event):
        self.quiet_since = None

    def blur(self, event=None):
        self.quiet_since = None
        self.key_labels.clear()
        # Preserve the pre-arm event log without overwriting a terminal stop reason.
        if self.control.trial_end is None or self.control.snapshot()[0].armed:
            super().blur(event)
        self.arm_button.config(state='disabled')

    def key_event(self, event):
        self.quiet_since = None
        if event.keycode in SHORTCUTS:
            self.shortcut()
        elif self.control.snapshot()[0].armed:
            key = CONTROLS.get(event.keycode)
            if key in DRIVE:
                self.control.stop('propulsion blocked')
            elif self.refresh and key in STEER and (key not in {'a', 'd'} or
                    (event.type == tk.EventType.KeyPress and self.pulse_key not in (None, key))):
                self.control.stop('unexpected or conflicting keys')
            elif key not in STEER and key not in {'escape', 'space'}:
                self.control.stop('unexpected key')
            elif (event.type == tk.EventType.KeyRelease and key == self.pulse_key
                  and (self.refresh or self.center_at is not None)):
                self.control.manual(set(), focused=self.focused())
                self.center_at = None
                # A key event alone cannot start the next activation.
                self.wait_for_up = True

    def arm_once(self):
        # A stale enabled button must never substitute for a fresh sample.
        if self.control.trial_end is not None:
            return
        keys = self.read_keys() if self.focused() else set()
        if keys:
            self.quiet_since = None
        if 'space' in keys:
            self.emergency()
        elif not self.arm_blocker(keys, self.control.clock()) and self.focused():
            self.quiet_since = None
            self.control.arm(focused=True, keys=keys)
        self.show_timer(keys, self.control.clock())

    def handle_input(self, keys, focused, camera_ok):
        now = self.control.clock()
        decision, _ = self.control.snapshot()
        if keys or not focused:
            self.quiet_since = None
        elif self.quiet_since is None:
            self.quiet_since = now
        if 'space' in keys:
            if not decision.emergency:
                self.emergency()
        elif decision.armed:
            if not focused or not self.focused():
                self.blur()
            elif 'shortcut' in keys:
                self.shortcut()
            elif keys & DRIVE:
                self.control.stop('propulsion blocked')
            elif keys - ({'a', 'd'} if self.refresh else STEER) or len(keys) > 1:
                self.control.stop('unexpected or conflicting keys')
            elif self.refresh:
                if not keys:
                    self.wait_for_up = False
                    self.pulse_key = None
                elif self.pulse_key and self.pulse_key not in keys:
                    self.control.stop('release before changing direction')
                    self.show_timer(keys, now)
                    return
                elif not self.wait_for_up:
                    self.pulse_key = next(iter(keys))
                self.control.manual(set() if self.wait_for_up else keys, focused=True)
            else:
                self.steer(keys, now)
        self.show_timer(keys, now)

    def poll_delay_ms(self):
        if self.refresh and self.refresh.end is not None and self.control.armed:
            remaining = self.refresh.next_at - self.control.clock()
            return max(1, math.ceil(1000 * min(PERIOD_S, remaining)))
        return super().poll_delay_ms()

    def steer(self, keys, now):
        # A held key must never replay an old deflection after Wi-Fi recovery.
        if not keys:
            self.pulse_key = self.center_at = None
            self.control.manual(set(), focused=True)
        elif self.pulse_key is None:
            self.pulse_key = next(iter(keys))
            self.center_at = now + PULSE_S
            self.control.manual(keys, focused=True)
        elif self.pulse_key not in keys:
            self.control.stop('release before changing direction')
        elif self.center_at is None or now >= self.center_at:
            self.center_at = None
            self.control.manual(set(), focused=True)

    def arm_blocker(self, keys, now):
        if self.control.closed:
            return 'Controller closed'
        if self.control.trial_end is not None:
            return 'Already armed' if self.control.snapshot()[0].armed else 'Trial ended - restart required'
        if not self.link.connected:
            return 'Local endpoint closed'
        if self.control.logger and self.control.logger.error:
            return 'Control log failed'
        if self.focus.blocker:
            return self.focus.blocker
        if keys:
            return 'Release all keys'
        elapsed = 0 if self.quiet_since is None else now - self.quiet_since
        if elapsed < QUIET_S:
            return f'Keep keys released for {QUIET_S - elapsed:.2f} s'
        return ''

    def event_text(self, decision):
        if self.control.trial_end is None:
            return self.blocker or 'Ready for explicit arm click'
        return decision.reason

    def show_timer(self, keys, now):
        decision, _ = self.control.snapshot()
        self.blocker = self.arm_blocker(keys, now)
        self.pressed = ', '.join(self.key_labels or sorted(keys)) or 'none'
        if self.focus.blocker:
            self.pressed = 'not sampled'
        if decision.armed:
            remaining = max(0, self.control.trial_end - now)
            text = f'{self.link.mode} armed    /    {remaining:.1f} s remaining'
        elif self.control.trial_end is not None:
            text = ('Trial ended    /    Check actual wheels and cut power    /    Esc to exit'
                    if self.link.physical else 'Offline trial ended    /    Esc to exit')
        elif self.blocker:
            text = self.blocker
        else:
            text = ('All wheels clear — click to arm once for 15 s' if self.link.physical
                    else 'Click to arm offline for 15 s')
            if self.refresh:
                text += f'    /    {self.control.steering_limit:.2%} steering'
        self.arm_button.config(text=text, state='disabled' if self.blocker else 'normal')

    def meters(self, demand):
        state = self.focus
        if self.refresh or self.motor_trial:
            packet = self.link.last_packet
            encoded = (f'[4] {packet[4]:02X}   Steer {packet[9]} (0x{packet[9]:02X})   Throttle {packet[10]}'
                       if packet else 'No packet yet')
            self.camera.config(text=f'Last local    /    {encoded}')
        self.screen.delete('all')
        fields = [
            ('Foreground HWND', f'{state.foreground:#x}'),
            ('Foreground root', f'{state.foreground_root:#x}'),
            ('Trial HWND', f'{state.steering:#x}'),
            ('Tk HWND', f'{state.tk_hwnd:#x}'),
            ('Focus eligible', ('NO' if state.blocker else 'YES') +
             ('   (Tk inside)' if state.tk_inside else '   (Tk outside)')),
            ('Arming eligible', 'NO' if self.blocker else 'YES'),
            ('Pressed keys', self.pressed),
        ]
        for index, (name, value) in enumerate(fields):
            self.screen.create_text(12, 10 + 31 * index, anchor='nw', width=424, fill=TEXT,
                                    font=('Consolas', 10), text=f'{name:<17}{value}')


class FocusCheckDashboard(SteeringDashboard):
    physical_trial = False


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--focus-check', action='store_true', help='Offline focus diagnostics only')
    parser.add_argument('--refresh', action='store_true', help='Bounded A/D refresh')
    parser.add_argument('--calibrate', choices=CALIBRATION_LEVELS, action='append',
                        help='Stage B.6 fixed percent, official-app, bound UDP, bounded refresh')
    parser.add_argument('--source-port', choices=[CAR_ENDPOINT[1]], type=int, action='append',
                        help='Stage B.5 only. Bind the official UDP source port before arming')
    parser.add_argument('--packet-profile', choices=PACKET_PROFILES, action='append',
                        help='Fixed refresh packet format (default naomital)')
    parser.add_argument('--steering-percent', choices=STEERING_LEVELS, action='append',
                        help='Fixed level for one refresh trial (default 6.25)')
    parser.add_argument('--physical-steering', action='store_true',
                        help='Allow physical steering packets only after a separate arm click')
    parser.add_argument('--wheels-off-ground', action='store_true',
                        help='Confirm supervision, secured vehicle and all wheels clear')
    args = parser.parse_args(argv)
    if args.calibrate and (len(args.calibrate) != 1 or args.refresh or args.packet_profile
                           or args.steering_percent or args.source_port):
        parser.error('Select one --calibrate level without other profile options.')
    if args.packet_profile and (not args.refresh or len(args.packet_profile) != 1):
        parser.error('Select one packet profile with --refresh only.')
    packet_profile = args.packet_profile[0] if args.packet_profile else DEFAULT_PROFILE
    if args.steering_percent and (not args.refresh or len(args.steering_percent) != 1):
        parser.error('Select one steering level with --refresh only.')
    level = STEERING_LEVELS[args.steering_percent[0]] if args.steering_percent else STEERING_STEP
    if args.source_port and (len(args.source_port) != 1 or not args.refresh
                             or packet_profile != APP_PROFILE or level != .125):
        parser.error('Stage B.5 requires --refresh --packet-profile official-app --steering-percent 12.5 '
                     'and exactly one --source-port 23458.')
    source_port = args.source_port[0] if args.source_port else None
    if args.calibrate:
        args.refresh = True
        level = CALIBRATION_LEVELS[args.calibrate[0]]
    if args.focus_check:
        if args.physical_steering or args.wheels_off_ground:
            parser.error('The offline focus check cannot use physical flags.')
    elif not (args.physical_steering and args.wheels_off_ground):
        parser.error('Use --focus-check alone or both physical confirmations.')
    if sys.platform != 'win32':
        parser.error('This trial requires Windows keyboard and foreground checks.')
    if args.physical_steering:
        print('WARNING: Unverified physical steering. Secure all wheels clear. Keep power cutoff ready.',
              flush=True)
    else:
        print('Offline focus check. No network output.', flush=True)
    config = VehicleConfig(max_steering=level)
    clock = time.perf_counter if args.refresh else time.monotonic
    if args.calibrate:
        profile = replace(VERIFIED_STEERING, physical=args.physical_steering, steering_limit=level)
    else:
        profile = LinkConfig(physical=args.physical_steering, steering_limit=level,
                             packet_profile=packet_profile, source_port=source_port)
    link = ReferenceTransport(profile, clock=clock)
    root = tk.Tk()
    try:
        try:
            link.open()
        except ConnectionError as exc:
            parser.exit(1, f'{exc}\n')
        if link.local_endpoint:
            print(f'UDP local {link.local_endpoint} -> remote {link.remote_endpoint}', flush=True)
        log = ControlLogger(config, mode=link.mode) if link.physical else None
        try:
            if log:
                print(f'Local log: {log.path}', flush=True)
            controller = SafetyController(link, config, logger=log, trial_seconds=TRIAL_S,
                                          clock=clock, refresh=args.refresh)
            with Watchdog(controller):
                dashboard = SteeringDashboard if link.physical else FocusCheckDashboard
                window = dashboard(root, controller)
                root.mainloop()
                if window.error:
                    raise window.error
        finally:
            if log:
                log.close()
    finally:
        link.close()
        root.destroy()


if __name__ == '__main__':
    main()
