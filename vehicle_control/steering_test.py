"""Supervised Stage B only. Never launch with wheels touching the ground."""

import argparse
import ctypes
from ctypes import wintypes
import sys
import tkinter as tk

from .control import ControlLogger, SafetyController, Watchdog
from .dashboard import AMBER, CONTROLS, Dashboard, RED, SHORTCUTS, held_keys
from .model import VehicleConfig
from .protocol import STEERING_STEP
from .transport import LinkConfig, ReferenceTransport


TRIAL_S = 15
QUIET_S = .5
PULSE_S = .15
STEER = {'a', 'd', 'left', 'right'}
DRIVE = {'w', 's', 'up', 'down'}


def foreground(root):
    """Tk focus can briefly outlive foreground ownership during Windows shortcuts."""
    user = ctypes.windll.user32
    user.GetAncestor.argtypes = (wintypes.HWND, wintypes.UINT)
    user.GetAncestor.restype = user.GetForegroundWindow.restype = wintypes.HWND
    window = user.GetAncestor(root.winfo_id(), 2)  # GA_ROOT
    return bool(window) and window == user.GetForegroundWindow()


class SteeringDashboard(Dashboard):
    physical_trial = True

    def __init__(self, root, controller, *, read_keys=None, active=foreground):
        if not controller.transport.steering_only or controller.trial_seconds != TRIAL_S:
            raise ValueError('Stage B requires the bounded steering profile.')
        self.active = active
        self.quiet_since = None
        self.pulse_key = None
        self.center_at = None
        super().__init__(root, controller, read_keys=read_keys or (lambda: held_keys(strict=True)))

    def instructions(self, label):
        label(self.root, 'STAGE B    /    Secure all four wheels off the ground. Keep power cutoff ready.',
              12, RED, True)
        label(self.root, 'Unverified protocol. Even neutral may cause motion. No acknowledgement from the car.',
              11, AMBER)
        self.arm_button = tk.Button(self.root, text='Release every key to arm', state='disabled',
                                    command=self.arm_once, takefocus=False, font=('Segoe UI', 12, 'bold'))
        self.arm_button.pack(fill='x', pady=6)
        label(self.root, 'Tap A or D separately. Release to center. W / S and Up / Down end the test.',
              11)
        label(self.root, 'Space  Emergency stop      Esc  Stop and exit      Cut power on unexpected motion.',
              11, AMBER, True)

    def focused(self):
        return super().focused() and self.active(self.root)

    def blur(self, event=None):
        self.quiet_since = None
        super().blur(event)

    def key_event(self, event):
        self.quiet_since = None
        if event.keycode in SHORTCUTS:
            self.shortcut()
        elif self.control.snapshot()[0].armed:
            key = CONTROLS.get(event.keycode)
            if key in DRIVE:
                self.control.stop('propulsion blocked')
            elif key not in STEER and key not in {'escape', 'space'}:
                self.control.stop('unexpected key')
            elif (event.type == tk.EventType.KeyRelease and key == self.pulse_key
                  and self.center_at is not None):
                self.control.manual(set(), focused=self.focused())
                self.center_at = None

    def arm_once(self):
        # A mouse click is the only arm event. Re-sample rather than trusting the button state.
        if self.control.trial_end is not None:
            return
        ready = self.quiet_since is not None and self.control.clock() - self.quiet_since >= QUIET_S
        self.quiet_since = None
        if not ready or not self.focused():
            return
        keys = self.read_keys()
        self.control.arm(focused=self.focused(), keys=keys)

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
            elif keys - STEER or len(keys) > 1:
                self.control.stop('unexpected or conflicting keys')
            else:
                self.steer(keys, now)
        self.show_timer(now)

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

    def show_timer(self, now):
        decision, _ = self.control.snapshot()
        enabled = False
        if decision.armed:
            remaining = max(0, self.control.trial_end - now)
            text = f'Physical steering armed    /    {remaining:.1f} s remaining'
        elif self.control.trial_end is not None:
            text = 'Trial ended    /    Check actual wheels and cut power    /    Esc to exit'
        else:
            enabled = self.quiet_since is not None and now - self.quiet_since >= QUIET_S
            text = ('All wheels clear — click to arm once for 15 s' if enabled
                    else 'Focus this window and release all keys')
        self.arm_button.config(text=text, state='normal' if enabled else 'disabled')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--physical-steering', required=True, action='store_true',
                        help='Allow physical steering packets only after a separate arm click')
    parser.add_argument('--wheels-off-ground', required=True, action='store_true',
                        help='Confirm supervision, secured vehicle and all wheels clear')
    parser.parse_args(argv)
    if sys.platform != 'win32':
        parser.error('This trial requires Windows keyboard and foreground checks.')
    print('WARNING: Unverified physical steering. Secure all wheels clear. Keep power cutoff ready.',
          flush=True)
    config = VehicleConfig(max_steering=STEERING_STEP)
    link = ReferenceTransport(LinkConfig(steering_only=True, physical=True))
    root = tk.Tk()
    try:
        link.open()
        log = ControlLogger(config, mode=link.mode)
        try:
            print(f'Local log: {log.path}', flush=True)
            controller = SafetyController(link, config, logger=log, trial_seconds=TRIAL_S)
            with Watchdog(controller):
                window = SteeringDashboard(root, controller)
                root.mainloop()
                if window.error:
                    raise window.error
        finally:
            log.close()
    finally:
        link.close()
        root.destroy()


if __name__ == '__main__':
    main()
