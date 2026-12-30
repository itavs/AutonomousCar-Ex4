"""Supervised straight trials. Offline by default. E.3 offers a passive camera."""

import argparse
from contextlib import ExitStack
from datetime import datetime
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
                        STEERING_PULSE_MS, TimedStraightTransport)


CONFIG = VehicleConfig(max_throttle=1., expiry_s=MOTOR_INPUT_TTL_S)


def draw_alignment(view, analysis, ref, target=None):
    """Show actual edge segments, not interpolated or extrapolated border pixels."""
    import cv2
    from physical_camera.shadow import PROFILE
    x0,y0,w,h = PROFILE.region(view)
    def xy(x,y):
        return (round(x0+(x+.5)*w/320-.5),round(y0+(y+.5)*h/180-.5))
    if analysis:
        for side,color in enumerate(((80,80,255),(255,140,45))):
            last = None
            for row in analysis.boundaries:
                x,y = row[side],row[2]
                if x is None or row[3+side]:
                    last = None
                    continue
                if last and abs(y-last[1])<=6:
                    cv2.line(view,xy(*last),xy(x,y),color,2,cv2.LINE_AA)
                last = (x,y)
    if target is not None:
        # Horizontal image error, not a trajectory or a wheel angle.
        cv2.arrowedLine(view,xy(ref.near,145),xy(target,145),(0,155,255),2,cv2.LINE_AA,tipLength=.14)
    for y in (155,160,165,170):
        cv2.circle(view,xy(ref.x(y),y),2,(0,255,255),-1)
    cv2.drawMarker(view,xy(ref.near,145),(0,255,255),cv2.MARKER_CROSS,14,2)


def alignment_hint(analysis, reference):
    """Display-only fallback for unsupported observations."""
    if analysis and analysis.status == 'VALID':
        from .racing import three_cues
        if three_cues(analysis):
            return 'Borders seen / straight geometry unconfirmed'
    generic = 'Need both borders / center car manually'
    if (not analysis or analysis.status != 'PARTIAL' or analysis.conflict
            or len(analysis.samples) < 2):
        return generic
    errors = [x-reference.x(y) for x,y in analysis.samples]
    margin = .22*reference.width
    side = 'RIGHT' if min(errors)>margin else 'LEFT' if max(errors)<-margin else None
    if side:
        if len(getattr(analysis,'marks',()))>=2:
            return f'Dashes {side} of axis / too far / reposition manually'
        return f'Partial road estimate {side} of axis / center car manually'
    return generic


def contact_hint(analysis,ref,gate):
    from .racing import two_cue_path
    fit = two_cue_path(analysis,ref,bottom=True)
    if not fit:
        return gate
    distance = fit.proposal.lateral_px/ref.width
    side = 'RIGHT' if distance>0 else 'LEFT'
    return f'BLOCKED / center {abs(distance):.0%} {side} / reposition manually'


class StraightDashboard(MotorDashboard):
    manual = False

    def __init__(self, root, controller, vision, *, monitor=None, **kwargs):
        if not controller.straight or controller.lane_required != (vision is not None):
            raise ValueError('Mismatched straight trial and camera mode.')
        if controller.lane_required and controller.transport.lane is not vision:
            raise ValueError('Preview and permission must share the same camera.')
        if monitor is not None and vision is not None:
            raise ValueError('Passive video is only available with timer control.')
        self.restart_requested = False
        self.restart_button = None
        self.manual = False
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
            core = 'ANCHOR' if getattr(self.vision, 'anchor', None) else 'KAPPA'
            if getattr(self.vision,'direct',False):
                core = 'MOBILCAR' if getattr(self.link,'mobilcar',False) else 'ANCHOR DIRECT'
            self.panel_title.config(text=f'{self.link.profile}   /   {source}   /   {core}')
        self.emergency_button = tk.Button(self.root, text='STOP NOW    /    Space    /    Esc exits',
                                          command=self.emergency, bg='#b51b2d', fg='white',
                                          font=('Segoe UI', 13, 'bold'), takefocus=False)
        self.emergency_button.bind('<ButtonPress-1>', lambda event: self.emergency())
        self.emergency_button.pack(fill='x')
        limit = (f'{self.link.limit_s} s race' if self.control.race else
                 '6 s limit: C.3 launch then 138' if self.link.limit_s == 6
                 else 'One C.3 pulse, 400 ms limit')
        steering = 'AUTO STEER +/-25%' if self.control.keeping else 'Steering fixed at 128'
        if getattr(self.link, 'speed_check', False):
            steering = 'Centered / cruise 146, 142, 138'
        elif self.link.profile == 'APP RANGE':
            steering = 'AUTO / app range 0-255'
        self.calibration_ms = getattr(self.link, 'pulse_ms', None)
        if self.calibration_ms:
            steering = f'LEFT 25% for {self.calibration_ms} ms at 1 s'
            limit = f'{self.link.limit_s} s drive limit'
            if self.link.profile == 'LEFT ARC':
                steering = f'After 1 s: LEFT {self.link.steering_limit*100:g}% 450 ms / center 50 ms x{self.link.cycles}'
            elif self.link.profile == 'MEASURE LEFT':
                steering = 'Cruise 146 / 1 s straight then 6 x (LEFT 80 for 450 ms + center 50 ms)'
        self.safety_label = label(self.root, f'{steering}   /   {limit}   /   No obstacle detection', 11, RED, True)
        self.one_start = bool(self.control.race and getattr(self.link,'edge_align',False))
        self.previous_clear = None
        confirm = ('Area clear, level and unobstructed. Observer ready with independent cutoff.'
                   if self.link.physical else 'Simulate clear test area and independent power cutoff.')
        if self.one_start:
            label(self.root, 'START confirms a clear, level track and observer at independent cutoff. Space stops immediately.', 10, AMBER, True)
        else:
            self.previous_clear = tk.BooleanVar(master=self.root, value=False)
            tk.Checkbutton(self.root, text=confirm, variable=self.previous_clear,
                           command=self.confirmation_changed, takefocus=False,
                           font=('Segoe UI', 11, 'bold')).pack(fill='x')
        bar = tk.Frame(self.root)
        bar.pack(fill='x', pady=5)
        self.arm_button = tk.Button(bar, command=self.arm_once, takefocus=False, state='disabled')
        self.idle_colors = {k:self.arm_button.cget(k) for k in ('bg','fg','activebackground','activeforeground')}
        self.arm_button.pack(side='left', fill='x', expand=True)
        if self.one_start:
            self.auto_labels = [(w,w.cget('text')) for w in
                                (self.mode_title,self.panel_title,self.limit_label,self.safety_label)]
            self.ramp_label.config(text='Throttle 128-146   /   Expiry 100 ms')
            self.manual_var = tk.BooleanVar(master=self.root,value=False)
            self.manual_box = tk.Checkbutton(bar,text='Manual',variable=self.manual_var,
                                             command=self.select_driver,takefocus=False)
            self.manual_box.pack(side='left')
        self.start_button = tk.Button(bar, text='START ONCE', command=self.start_once,
                                      takefocus=False, state='disabled', font=('Segoe UI', 12, 'bold'))
        self.start_button.pack(side='right')
        if self.control.race:
            self.start_button.config(text='START AUTONOMOUS')
            if self.one_start:
                self.start_button.pack_forget()
                self.arm_button.config(command=self.start_once,font=('Segoe UI',11,'bold'))
            self.emergency_button.config(text='EMERGENCY STOP    /    Space    /    Esc exits')
            tk.Button(bar, text='STOP', command=lambda: self.control.stop('operator stop'),
                      takefocus=False, font=('Segoe UI',12,'bold')).pack(side='right')
            if not self.calibration_ms:
                self.restart_button = tk.Button(bar, text='RESTART', command=self.restart,
                                                state='disabled', takefocus=False, font=('Segoe UI',11,'bold'))
                self.restart_button.pack(side='right')
            self.score = label(self.root, 'Waiting for Start  /  Place finish 0 and checkpoint 1', 11, GREEN)
            if self.calibration_ms:
                self.start_button.config(text='START ONE TEST')
                self.score.config(text='REC   /   No lane stop or correction. STOP at exit or drift.', fg=RED)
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
            due = False
            if self.control.keeping and self.control.pulse_end is not None:
                # Keyboard dispatch advances its own clock. The autonomous
                # motor window stays at zero throughout a manual run.
                window = self.link.manual_drive if self.manual else self.control.motor_window
                due = window.next_at - self.control.clock() < .012
            if not due and obs.sequence != self.sequence and obs.image is not None:
                pixels = cv2.resize(obs.image, (448, 252))
                view = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
                if self.control.keeping:
                    from physical_camera.calibrate import draw_geometry
                    draw_geometry(view, obs.analysis, self.vision.reference, obs.road)
                    if getattr(self.link, 'align', False):
                        target = (obs.road.near if getattr(obs,'edge_correction',False)
                                  and obs.confirmed_diagonal and not obs.problem else None)
                        draw_alignment(view, obs.analysis, self.vision.reference, target)
                else:
                    draw_estimate(view, obs, CALIBRATION)
                rgb = cv2.cvtColor(view, cv2.COLOR_BGR2RGB)
                self.image = ImageTk.PhotoImage(Image.fromarray(rgb))
                self.screen.delete('all')
                self.screen.create_image(224, 126, image=self.image)
                self.vision.displayed = (epoch, obs.received)
                self.sequence = obs.sequence
        session, evidence = self.vision()
        if (not self.manual and self.control.keeping and not self.calibration_ms and session and self.link.pulse_at is None
                and not self.vision.aligned(evidence)):
            session = None
            direction = evidence.get('alignment')
            evidence['gate'] = ('align manually before Start' if not direction else
                                'manual alignment: turn RIGHT' if direction > 0 else
                                'manual alignment: turn LEFT')
        if evidence['gate'] == 'camera lost or stale' or self.vision.error:
            self.screen.delete('all')
            self.screen.create_text(224, 126, text='Preview unavailable', fill=RED, font=('Segoe UI', 14))
            self.vision.displayed = None
        gate = evidence['gate']
        if (getattr(self.link, 'align', False) and self.link.pulse_at is None
                and not session and gate == 'lane lost or unsupported' and latest
                and latest[0].sequence == self.sequence == evidence.get('frame_sequence')):
            gate = alignment_hint(latest[0].analysis, self.vision.reference)
        if (getattr(self.link,'edge_align',False) and not session and latest
                and gate in ('axis outside lane','excessive deviation')
                and latest[0].sequence == self.sequence == evidence.get('frame_sequence')):
            gate = contact_hint(latest[0].analysis,self.vision.reference,gate)
        if (self.manual or self.calibration_ms) and session:
            gate = f"camera ready / lane {latest[0].state} (display only)"
        elif self.control.race and session:
            gate = 'limited' if evidence['limited'] else 'bend' if evidence['bend'] else 'straight'
            if evidence.get('corner'):
                gate = 'corner left' if evidence['corner'] < 0 else 'corner right'
            elif evidence.get('preview_direction'):
                gate = 'approach left' if evidence['preview_direction'] < 0 else 'approach right'
        if not self.manual and session and evidence.get("alignment"):
            side = "RIGHT" if evidence["alignment"] > 0 else "LEFT"
            gate = f"car {('left' if side == 'RIGHT' else 'right')} / steer {side}"
            if self.link.pulse_at is None:
                gate += " after Start"
        if session and evidence.get('edge_correction'):
            gate = 'EDGE / ' + gate
        if session and evidence.get('single_edge'):
            gate = f"Dash + {evidence['single_edge']} edge / {gate}"
        if session and 'image_heading_deg' in evidence and not evidence.get('bend'):
            gate += f" / image {evidence['image_heading_deg']:+.1f} deg"
        self.preview_block = None if session is not None else evidence['gate']
        if self.control.race:
            decision = self.control.snapshot()[0]
            if decision.emergency or decision.reason == 'no forward motion detected':
                self.camera.config(text=f"STOP: {decision.reason} / Check vehicle before Restart", fg=RED)
                return False
        name = 'Mobilcar' if getattr(self.link,'mobilcar',False) else 'Kappa'
        self.camera.config(text=f"{name}: {gate}   /   Frame {self.sequence}"
                           f"   /   {evidence.get('lane_age_ms', 0):.0f} ms",
                           fg=GREEN if session else RED)
        return session is not None

    def arm_blocker(self, keys, now):
        blocker = super().arm_blocker(keys, now)
        # Camera rejection resets the quiet timer too. Show the actual
        # blocker while preserving the full quiet period on recovery.
        if (not blocker or blocker.startswith('Keep keys released')) and self.vision is not None:
            session, evidence = self.vision()
            if self.calibration_ms:
                return blocker if session else evidence['gate']
            if session is None:
                if self.manual:
                    return evidence['gate']
                if getattr(self.link, 'align', False) and evidence['gate'] == 'lane lost or unsupported':
                    return 'Waiting for a straight with confirmed boundaries'
                return 'Wait for a fresh, confident straight'
            if self.manual:
                return blocker
            if getattr(self.link, 'align', False) and (
                    not evidence.get('alignment_visible') or evidence.get('diagonal') != evidence.get('alignment')):
                return 'Wait for confirmed straight orientation'
            if self.control.keeping and not self.vision.aligned(evidence):
                if self.control.race and evidence.get('bend'):
                    return 'Start on a straight before the bend'
                return 'Center the vehicle and align it with both borders'
        return blocker

    def select_driver(self):
        from .race_manual import ManualDrive
        with self.control.lock:
            if self.control.armed or self.control.trial_end is not None or self.control.emergency:
                self.manual_var.set(self.manual)
                return
            self.manual = self.manual_var.get()
            self.link.manual_drive = ManualDrive() if self.manual else None
            self.vision.manual = self.manual
        self.quiet_since = None
        self.arm_button.config(state='disabled')
        if self.manual:
            self.mode_title.config(text=f'{self.link.mode}    /    MANUAL RECORDING')
            self.panel_title.config(text='W forward / A left / D right / Q STOP')
            self.limit_label.config(text='Limits           100.00%     100.0%')
            self.safety_label.config(text='MANUAL    /    Full steering    /    Until stopped    /    No obstacle detection    /    Q or Space stops')
        else:
            for widget,title in self.auto_labels:
                widget.config(text=title)

    def show_timer(self, keys, now):
        super().show_timer(keys, now)
        decision = self.control.snapshot()[0]
        if self.restart_button is not None:
            self.restart_button.config(state='normal' if self.can_restart(decision) else 'disabled')
        if not self.blocker and not decision.armed and not decision.emergency:
            self.arm_button.config(text=('START MANUAL' if self.manual else 'START AUTONOMOUS') if self.one_start else 'ARM   /   READY', bg='#126c38', fg='white',
                                   activebackground='#09552a', activeforeground='white')
        else:
            self.arm_button.config(state='disabled', **self.idle_colors)
        if self.can_restart(decision):
            self.arm_button.config(text='Stopped / check vehicle before Restart')
        elif self.manual and decision.armed:
            self.arm_button.config(text='MANUAL ACTIVE   /   Q or Space to stop')
        elif self.vision is None and decision.armed and self.control.pulse_end is not None:
            left = max(0, self.control.pulse_end - now)
            self.arm_button.config(text=f'TIMER ONLY   /   {left:.2f} s to neutral')
        if self.one_start:
            if decision.armed or decision.emergency or self.control.trial_end is not None:
                self.manual_box.config(state='disabled')
            return
        ready = (decision.armed and decision.reason == 'motor ready' and not keys
                 and self.previous_clear.get() and self.control.trial_end - now >
                 (0 if self.control.race else self.link.duration_s))
        self.start_button.config(state='normal' if ready else 'disabled')

    def can_restart(self, decision):
        return (self.restart_button is not None and not self.closed and not decision.armed
                and (decision.emergency or self.control.trial_end is not None))

    def restart(self):
        if not self.can_restart(self.control.snapshot()[0]):
            return
        self.restart_button.config(state='disabled')
        self.restart_requested = True
        self.close()

    def blur(self, event=None):
        super().blur(event)
        self.arm_button.config(**self.idle_colors)

    def start_once(self):
        if self.one_start:
            if self.closed or self.control.trial_end is not None or self.control.armed:
                return
            # The click is consumed synchronously. Never save a pending start.
            self.arm_once()
            if not self.control.armed:
                return
            if self.manual:
                self.control.keyboard_tick(focused=self.focused(),keys=self.read_keys(),start=True)
                return
            ready = self.control.straight_tick(focused=self.focused(),keys=self.read_keys())
            if not ready.armed or ready.reason != 'motor ready':
                if self.control.armed:
                    self.control.stop('neutral setup failed')
                return
        elif not self.previous_clear.get() or not self.focused():
            self.control.stop('start blocked')
            return
        self.control.straight_tick(focused=self.focused(), keys=self.read_keys(), start=True)
        self.start_button.config(state='disabled')

    def key_event(self, event):
        self.quiet_since = None
        if event.keycode in (32,81):
            self.emergency()
        elif self.control.snapshot()[0].armed:
            if self.manual and event.keycode in (87,65,68):
                if event.type == tk.EventType.KeyRelease:
                    keys = set(self.read_keys())
                    keys.discard({87:'w',65:'a',68:'d'}[event.keycode])
                    self.control.keyboard_tick(focused=self.focused(),keys=keys)
                return
            self.control.stop('keyboard input')

    def handle_input(self, keys, focused, camera_ok):
        now = self.control.clock()
        blocked = self.control.lane_required and not camera_ok
        if not focused or keys or blocked:
            self.quiet_since = None
        elif self.quiet_since is None:
            self.quiet_since = now
        if 'space' in keys or 'q' in keys:
            self.emergency()
        elif self.control.snapshot()[0].armed:
            if not self.one_start and not self.previous_clear.get():
                self.control.stop('clearance withdrawn')
            elif blocked:
                self.control.stop('camera or recording unavailable' if self.manual or self.calibration_ms
                                  else getattr(self,'preview_block',None) or 'lane or video lost',
                                  emergency=getattr(self.link,'edge_align',False))
            elif self.manual is True:
                self.control.keyboard_tick(focused=focused and self.focused(), keys=keys)
            else:
                self.control.straight_tick(focused=focused and self.focused(), keys=keys)
        self.show_timer(keys, now)
        if self.link.profile == 'MEASURE LEFT' and not self.control.armed and self.link.pulse_at is None:
            self.score.config(text=f'SYNC  {now-self.control.start:.3f} s    /    NO LANE STOP    /    Record overhead')
        elif self.link.profile == 'MEASURE LEFT' and self.control.armed:
            self.score.config(text='REC   /   No lane stop or correction. STOP at drift.')
        if self.manual is True:
            hint = 'Hold A or D to steer / W forward / Release to center'
            self.score.config(text=f'REC MANUAL   /   {hint}   /   Q STOP')
        elif self.control.race and not self.calibration_ms:
            stats = self.vision.counter.stats()
            avg = stats['average_s']
            tag = self.vision.latest[0].marker if self.vision.latest else None
            self.score.config(text=f"REC   /   Provisional laps {stats['provisional_laps']}   /   "
                              + (f"Mean {avg:.2f} s" if avg else "Mean --")
                              + f"   /   Marker {tag if tag is not None else '--'}   /   Next {self.vision.counter.need}")
        p = self.link.last_packet
        values = f'Steer {p[9]}    Throttle {p[10]}' if p else 'No packet yet'
        timing = ''
        if self.manual is True and self.vision.counter.start is not None:
            timing = f'    {now-self.vision.counter.start:.1f} s elapsed' if self.control.armed else '    Stopped'
        elif self.link.neutral_at is not None:
            ms = (self.link.neutral_at-self.link.pulse_at)*1000
            timing = f'    Neutral {ms:.1f} ms' + (' LATE' if ms > self.link.limit_s * 1000 else '')
        else:
            end = self.control.pulse_end
            if end is not None and self.control.armed:
                timing = f'    {max(0, end - now):.2f} s left'
        self.axes.config(text=f'Local   {values}    Active {self.link.active_packets}{timing}')

    def poll_delay_ms(self):
        if self.manual and self.control.armed:
            # Never poll against the idle autonomous deadline.
            remaining = self.link.manual_drive.next_at - self.control.clock()
            return max(1, min(5, round(1000 * remaining)))
        return min(5 if self.control.armed else 15, super().poll_delay_ms())


class DryStraightDashboard(StraightDashboard):
    physical_trial = False


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    profiles = parser.add_mutually_exclusive_group()
    profiles.add_argument('--race', type=Path, metavar='AXIS', help='Continuous 60 second race')
    profiles.add_argument('--measure-left', type=Path, metavar='AXIS',
                          help='4 s open-loop measurement, app bytes 80/146, no lane stop')
    profiles.add_argument('--left-arc', type=Path, metavar='AXIS',
                          help='One open-loop left arc, no lane stop')
    profiles.add_argument('--steer-test', type=Path, metavar='AXIS', help='One 2 s left steering calibration')
    durations = parser.add_mutually_exclusive_group()
    for seconds in (12, 20):
        durations.add_argument(f'--arc-{seconds}s', dest='arc_seconds', action='store_const',
                               const=seconds, default=6, help=f'37.5%% left arc for up to {seconds} seconds')
    parser.add_argument('--arc-percent', choices=('25', '37.5'), action='append',
                        help='Left arc only, default 25')
    parser.add_argument('--pulse-ms', type=int, choices=STEERING_PULSE_MS, help='Left 25%% at 1 s')
    parser.add_argument('--edge-align', action='store_true', help='Short alignment from inside measured borders')
    parser.add_argument('--align', action='store_true', help='Steer before advancing on confirmed straight-road diagonal errors')
    parser.add_argument('--app-range', action='store_true', help='Race with observed app range (12 s with --short)')
    parser.add_argument('--core', choices=('anchor','anchor-direct','mobilcar','legacy'), default='legacy',
                        help='Select the app-range driving core')
    parser.add_argument('--speed-check', action='store_true', help='Centered four-second app cruise check')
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
    if args.core == 'mobilcar' and (not args.app_range or args.speed_check or args.align or args.edge_align):
        parser.error('Mobilcar requires --race --app-range without alignment or speed checks')
    if args.core.startswith('anchor') and (not args.app_range or args.speed_check):
        parser.error('Anchor requires --race --app-range without --speed-check')
    if args.edge_align and not (args.align and args.short):
        parser.error('--edge-align requires --align --short')
    if args.align and (not args.app_range or args.speed_check):
        parser.error('--align requires --race --app-range without --speed-check')
    if args.app_range and not args.race:
        parser.error('--app-range requires --race')
    if args.speed_check and (not args.app_range or args.short):
        parser.error('--speed-check requires --race and --app-range without --short')
    if args.short and not args.race:
        parser.error('--short requires --race')
    if sys.platform != 'win32':
        parser.error('Windows foreground and keyboard checks required.')
    physical = args.physical_ground
    if not (physical == args.clear_area == args.independent_cutoff):
        parser.error('Ground test requires --physical-ground --clear-area --independent-cutoff.')
    if bool(args.steer_test) != bool(args.pulse_ms):
        parser.error('--steer-test and --pulse-ms must be used together')
    if args.arc_percent and (not args.left_arc or len(args.arc_percent) != 1):
        parser.error('Use --arc-percent once with --left-arc only.')
    steering_limit = 1. if args.app_range else .375 if args.arc_percent == ['37.5'] else .25
    if args.arc_seconds != 6 and (not args.left_arc or steering_limit != .375):
        parser.error('Extended duration requires --left-arc and --arc-percent 37.5')
    if args.measure_left:
        steering_limit = .375
    while run_trial(args, parser, steering_limit):
        print('Restarting disarmed with a new recording. Confirm conditions again.', flush=True)


def race_directory(folder):
    stamp = datetime.now().strftime('%Y-%m-%d_%H-%M-%S-%f')[:-3]
    path = folder / stamp
    index = 1
    while path.exists():
        index += 1
        path = folder / f'{stamp}-{index}'
    return path


def run_trial(args, parser, steering_limit):
    physical = args.physical_ground
    calibration = args.left_arc or args.steer_test or args.measure_left
    race_axis = args.race or calibration
    folder = 'runs/steering-calibration' if calibration else 'runs/races' if args.race else 'runs/straight'
    directory = race_directory(Path(folder)) if args.race else Path(folder) / uuid4().hex
    options = dict(physical=physical, clear_area=args.clear_area,
                   independent_cutoff=args.independent_cutoff)
    monitor = None
    controller_config = CONFIG
    if args.keep_6s or race_axis:
        import cv2
        cv2.setNumThreads(1)
        from .keeping import LaneVision, validated_axis
        try:
            reference = validated_axis(args.keep_6s or race_axis)
        except (OSError, TypeError, ValueError, AttributeError, KeyError) as exc:
            parser.error(f'Invalid E.4 calibration: {exc}')
        controller_config = VehicleConfig(max_throttle=1., max_steering=steering_limit, expiry_s=MOTOR_INPUT_TTL_S)
    if args.timer_only_6s or args.camera_6s:
        vision = None
        link = TimedStraightTransport(**options)
    if not args.timer_only_6s:
        from physical_camera.feed import CameraConfig, CameraFeed
        from .straight_vision import (AGE_S, SlowVision, StraightVision, SyntheticRoll,
                                      SyntheticStraight, TimedCamera)

        config = CameraConfig(stale_s=AGE_S)
        source = SyntheticRoll if args.slow_6s or args.camera_6s or args.keep_6s or race_axis else SyntheticStraight
        if race_axis and not physical:
            from .racing import Rehearsal
            rehearsal = Rehearsal(config)
            source = lambda _: rehearsal
        feed = CameraFeed(config) if physical else CameraFeed(config, opener=source)
        if race_axis:
            from .racing import AppRaceLink, ArcVision, CalibrationVision, LeftArc, RaceLink, RaceVision, SteeringCalibration, prepare_markers
            if args.race:
                prepare_markers()
            from .racing import MeasuredArc
            vision_type = ArcVision if args.left_arc or args.measure_left else CalibrationVision if calibration else RaceVision
            vision = vision_type(feed, directory, reference)
            if not physical:
                rehearsal.counter = vision.counter
            link = (MeasuredArc(vision, **options) if args.measure_left
                    else LeftArc(vision, steering_limit=steering_limit, seconds=args.arc_seconds, **options) if args.left_arc
                    else SteeringCalibration(vision, pulse_ms=args.pulse_ms, **options) if args.steer_test
                    else AppRaceLink(vision, anchor=args.core.startswith('anchor'),
                                     direct=args.core=='anchor-direct', mobilcar=args.core=='mobilcar', align=args.align,
                                     edge_align=args.edge_align, seconds=4 if args.speed_check else 12 if args.short else 60,
                                     **options) if args.app_range
                    else RaceLink(vision, seconds=6 if args.short else 60, **options))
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
        if race_axis:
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
        log = ControlLogger(controller_config, directory, mode=link.mode, use_directory_stamp=bool(args.race))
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
    if race_axis:
        from .race_record import export
        export(directory, log.path, link, physical)
    if vision is not None:
        print(f'Video timing verified. Review {directory} and the observer notes.')
    return window.restart_requested


if __name__ == '__main__':
    main()
