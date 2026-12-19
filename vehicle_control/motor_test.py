"""Stage C. A single supervised stationary pulse. Defaults to memory only."""

import argparse
import sys
import time
import tkinter as tk

from .control import ControlLogger, SafetyController, Watchdog
from .dashboard import AMBER, CONTROLS, GREEN, RED, TEXT
from .model import VehicleConfig
from .steering_test import SteeringDashboard, TRIAL_S
from .transport import MOTOR_PULSE_S, MotorConfig, MotorTransport


class MotorDashboard(SteeringDashboard):
    """Share the Stage B foreground, quiet-key, click and shutdown gates."""

    motor_trial = True
    ready = False

    def instructions(self, label):
        self.panel_title.config(text='STAGE C   /   STATIONARY MOTOR   /   ONE PULSE')
        if self.link.physical:
            local, remote = self.link.local_endpoint, self.link.remote_endpoint
            label(self.root, f'UDP   {local[0]}:{local[1]} -> {remote[0]}:{remote[1]}   /   official-app', 11, TEXT)
            label(self.root, 'All four wheels clear. Observer at the power cutoff. Direction and stop unverified.',
                  11, RED, True)
        else:
            self.connection.pack_forget()
            label(self.root, 'Memory only    /    No UDP', 12, GREEN, True)
        label(self.root, f'Steering 128    /    Throttle 128 → {128+self.link.step} → 128'
              f'    /    Neutral target {MOTOR_PULSE_S*1000:.0f} ms or sooner on release', 11, AMBER, True)
        self.arm_button = tk.Button(self.root, text='Release every key to arm', state='disabled',
                                    command=self.arm_once, takefocus=False, font=('Segoe UI', 12, 'bold'))
        self.arm_button.pack(fill='x', pady=6)
        label(self.root, 'Wait for motor ready. Tap W once. Any other input ends the trial.', 11)
        label(self.root, 'Space  Emergency stop      Esc  Stop and exit      Cut power if in doubt.', 11, AMBER, True)

    def arm_blocker(self, keys, now):
        if self.control.snapshot()[0].emergency:
            return 'Emergency stop latched - restart required'
        return super().arm_blocker(keys, now)

    def meters(self, demand):
        super().meters(demand)
        message = 'No pulse accepted'
        if self.link.pulse_at is not None:
            duration = 'neutral not accepted yet'
            if self.link.neutral_at is not None:
                duration = f'neutral after {(self.link.neutral_at-self.link.pulse_at)*1000:.1f} ms'
            message = f'Local throttle {128+self.link.step}    /    {duration}'
        self.screen.create_text(12, 231, anchor='nw', text=message, fill=AMBER, font=('Consolas', 10))

    def key_event(self, event):
        self.quiet_since = None
        if not self.control.snapshot()[0].armed:
            return
        key = CONTROLS.get(event.keycode)
        if key == 'space':
            self.emergency()
        elif key != 'w' or not self.ready:
            self.control.stop('unexpected or premature key')
        elif event.type == tk.EventType.KeyRelease:
            self.control.stop('motor released')

    def handle_input(self, keys, focused, camera_ok):
        now = self.control.clock()
        if keys or not focused:
            self.quiet_since = None
        elif self.quiet_since is None:
            self.quiet_since = now
        if 'space' in keys:
            self.emergency()
        elif self.control.snapshot()[0].armed:
            if not focused or not self.focused():
                self.blur()
            elif keys and not self.ready:
                self.control.stop('key before ready')
            else:
                decision = self.control.manual(keys, focused=True)
                self.ready = decision.armed
        self.show_timer(keys, now)


class DryMotorDashboard(MotorDashboard):
    physical_trial = False


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--physical-motor', action='store_true', help='Enable supervised motor test after arming')
    parser.add_argument('--wheels-off-ground', action='store_true', help='Confirm all wheels clear and supervised')
    parser.add_argument('--step', choices=['1', '2'], action='append', help='Single positive throttle byte offset')
    args = parser.parse_args(argv)
    if args.physical_motor != args.wheels_off_ground:
        parser.error('Physical mode requires both --physical-motor and --wheels-off-ground.')
    if args.step and len(args.step) != 1:
        parser.error('Select exactly one step.')
    if sys.platform != 'win32':
        parser.error('Windows keyboard and foreground checks required.')
    step = int(args.step[0]) if args.step else 1
    clock = time.perf_counter
    link = MotorTransport(MotorConfig(step, args.physical_motor), clock=clock)
    config = VehicleConfig(max_throttle=step/10)
    if link.physical:
        print('Physical test. All wheels clear. Keep independent power cutoff ready.', flush=True)
    else:
        print('Stage C dry run. No network output.', flush=True)
    root = tk.Tk()
    try:
        try:
            link.open()
        except ConnectionError as exc:
            parser.exit(1, f'{exc}\n')
        log = ControlLogger(config, mode=link.mode) if link.physical else None
        try:
            if log:
                print(f'Local motor log: {log.path}', flush=True)
            control = SafetyController(link, config, logger=log, clock=clock, trial_seconds=TRIAL_S)
            with Watchdog(control):
                dashboard = MotorDashboard if link.physical else DryMotorDashboard
                window = dashboard(root, control)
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
