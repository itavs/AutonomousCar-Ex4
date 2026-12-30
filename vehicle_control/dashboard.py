"""Shared Windows control dashboard. Physical trials have a separate input gate."""

import ctypes
import time
import tkinter as tk

from .model import NEUTRAL

BG = '#101722'
PANEL = '#1b2738'
TEXT = '#eef4fc'
MUTED = '#a9bed6'
GREEN = '#54e4bd'
AMBER = '#ffcb72'
RED = '#ff8383'


CONTROLS = {87: 'w', 83: 's', 65: 'a', 68: 'd', 81: 'q', 37: 'left', 38: 'up',
            39: 'right', 40: 'down', 32: 'space', 13: 'enter', 27: 'escape'}
# Shift, Ctrl, Alt, Print Screen, Windows and the left/right modifier variants.
SHORTCUTS = {16, 17, 18, 44, 91, 92, *range(160, 166)}


def held_keys(*, strict=False, get_state=None, labels=None):
    """Use current down bits only. Never store raw keyboard state between polls."""
    down = get_state or ctypes.windll.user32.GetAsyncKeyState
    codes = range(8, 255) if strict else CONTROLS.keys() | SHORTCUTS
    pressed = {code for code in codes if down(code) & 0x8000}
    keys = {CONTROLS.get(c, 'shortcut' if c in SHORTCUTS else 'other') for c in pressed}
    if labels is not None:
        names = {16: 'Shift', 17: 'Ctrl', 18: 'Alt', 44: 'PrintScreen', 91: 'LWin', 92: 'RWin',
                 160: 'LShift', 161: 'RShift', 162: 'LCtrl', 163: 'RCtrl', 164: 'LAlt', 165: 'RAlt'}
        # Suppress duplicate aggregate modifier names. Unrelated keys stay numeric.
        for code in (16, 17, 18):
            side = 160 + 2 * (code - 16)
            if pressed & {side, side + 1}:
                pressed.discard(code)
        labels.extend(names.get(c, CONTROLS.get(c, f'VK_0x{c:02X}')) for c in sorted(pressed))
    return keys


def demand_text(command):
    if command is None:
        return '       —         —'
    return f'{command.steering:+8.2%}  {command.throttle:+8.1%}'


class Dashboard:
    physical_trial = False

    def __init__(self, root, controller, feed=None, read_keys=held_keys):
        self.root = root
        self.control = controller
        self.link = controller.transport
        if self.link.physical != self.physical_trial:
            raise ValueError('Dashboard and transport mode mismatch.')
        self.feed = feed
        self.read_keys = read_keys
        self.enter_released = False
        self.sequence = 0
        self.received = None
        self.frame_attempt = None
        self.attempt = None
        self.image = None
        self.closed = False
        output = 'Physical output ENABLED' if self.link.physical else 'Physical output disabled'
        root.title(f'Ex4   /   {self.link.mode}   /   {output}')
        root.configure(bg=BG, padx=22, pady=18)
        root.resizable(False, False)
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.bind('<Escape>', self.close)
        root.bind('<space>', self.emergency)
        root.bind('<FocusOut>', self.blur)
        root.bind('<KeyPress>', self.key_event)
        root.bind('<KeyRelease>', self.key_event)
        root.report_callback_exception = self.failure
        self.error = None

        def label(parent, text, size=11, color=TEXT, bold=False, mono=False):
            font = ('Consolas' if mono else 'Segoe UI', size, 'bold' if bold else 'normal')
            widget = tk.Label(parent, text=text, bg=parent['bg'], fg=color, font=font,
                              anchor='w', justify='left', padx=0, pady=2)
            widget.pack(fill='x')
            return widget

        title = 'AUTONOMOUS RACE' if getattr(controller, 'race', False) else 'MANUAL INPUT'
        self.mode_title = label(root, self.link.mode + '    /    ' + title, 18, RED if self.link.physical else GREEN, True)
        label(root, output + '    •    No vehicle feedback    •    Calibration unverified',
              11, RED if self.link.physical else MUTED)
        main = tk.Frame(root, bg=BG)
        main.pack(pady=14, fill='x')
        left = tk.Frame(main, bg=PANEL, padx=16, pady=12)
        left.pack(side='left', fill='both')
        right = tk.Frame(main, bg=PANEL, padx=16, pady=12)
        right.pack(side='left', fill='both', expand=True, padx=(14, 0))
        self.panel_title = label(left, 'CAMERA   /   OBSERVATION ONLY' if feed else
                                 'INPUT   /   HOLD TO REQUEST', 10, MUTED, True)
        self.screen = tk.Canvas(left, width=448, height=252, bg=BG, highlightthickness=0)
        self.screen.pack(pady=8)
        self.camera = label(left, 'Camera off    /    FPS —    /    Age —', 10, MUTED)
        self.state = label(right, 'DISARMED', 16, AMBER, True)
        self.event = label(right, 'startup', 11)
        self.stop_label = label(right, 'Emergency stop clear', 11)
        label(right, '                STEERING  THROTTLE', 11, MUTED, mono=True)
        self.request = label(right, '', 11, mono=True)
        self.validated = label(right, '', 11, GREEN, mono=True)
        cfg = controller.config
        limits = f'{controller.steering_limit:8.2%}  {controller.throttle_limit:8.1%}'
        self.limit_label = label(right, 'Limits          ' + limits, 11, MUTED, mono=True)
        ramp = 'Propulsion locked' if self.link.steering_only else f'Ramp {cfg.acceleration:.0%}/s'
        if controller.motor:
            ramp = 'C.3 throttle 128–146' if controller.integrated else 'Steering locked at 128'
        self.ramp_label = label(right, f'{ramp}    •    Expiry {1000*cfg.expiry_s:.0f} ms', 10, MUTED)
        self.status = label(right, '', 11)
        self.diagnostic = label(right, '', 10, MUTED)
        self.diagnostic.config(width=42)
        self.connection = tk.Button(right, command=self.toggle, takefocus=False,
                                    font=('Segoe UI', 10), relief='flat', bg='#c7d7eb', fg=BG)
        if not self.link.physical:
            self.connection.pack(fill='x', pady=(10, 0))
        self.wire = label(root, '', 11, GREEN, mono=True)
        self.instructions(label)
        self.update_job = root.after(0, self.update)

    def instructions(self, label):
        drive = 'W / S  Propulsion blocked' if self.link.steering_only else 'W / S  Forward / reverse'
        label(self.root, f'Enter  Arm with keys released      {drive}      A / D  Steer      Arrow keys also work', 11)
        label(self.root, 'Space  Emergency stop      Esc  Stop and exit      Switch windows to test focus loss', 11, AMBER, True)

    def key_event(self, event):
        if event.keycode in SHORTCUTS:
            self.shortcut()

    def shortcut(self):
        self.enter_released = False
        if self.control.snapshot()[0].armed:
            self.control.stop('shortcut blocked')

    def failure(self, kind, error, traceback):
        self.error = error
        self.close()

    def close(self, event=None):
        if not self.closed:
            self.closed = True
            self.control.shutdown()
            if self.update_job is not None:
                self.root.after_cancel(self.update_job)
                self.update_job = None
            self.root.quit()

    def blur(self, event=None):
        self.enter_released = False
        self.control.stop('focus lost')

    def emergency(self, event=None):
        self.control.stop(emergency=True)
        self.enter_released = False

    def toggle(self):
        self.control.toggle_link()
        self.enter_released = False

    def preview_image(self, pixels):
        from PIL import Image

        image = Image.fromarray(pixels)
        image.thumbnail((448, 252))
        return image

    def preview(self):
        from PIL import ImageTk

        packet = self.feed.next(self.sequence, timeout=0)
        if packet:
            self.sequence = packet['sequence']
            self.received = packet['received']
            self.frame_attempt = packet.get('attempt')
            image = self.preview_image(packet['image'])
            self.image = ImageTk.PhotoImage(image)
            self.screen.delete('all')
            self.screen.create_image(224, 126, image=self.image)
        status = self.feed.status()
        age = time.perf_counter() - self.received if self.received is not None else None
        text = '—' if age is None else f'{age*1000:.0f} ms'
        ok = status['phase'] == 'live' and age is not None and age <= self.feed.config.stale_s
        self.camera.config(text=f"{status['phase']}    /    {status['measured_fps']:.1f} FPS    /    Age {text}",
                           fg=GREEN if ok else AMBER)
        if not ok:
            self.screen.delete('all')
            self.screen.create_text(224, 126, text='Waiting for fresh video', fill=MUTED, font=('Segoe UI', 14))
        changed = self.attempt != status['attempts']
        self.attempt = status['attempts']
        return ok and not changed

    def meters(self, demand):
        c = self.screen
        c.delete('all')
        for y, value, names in [(82, demand.steering, ('Left', 'Right')),
                                (182, demand.throttle, ('Reverse', 'Forward'))]:
            c.create_text(28, y-32, text=names[0], anchor='w', fill=MUTED, font=('Segoe UI', 11))
            c.create_text(420, y-32, text=names[1], anchor='e', fill=MUTED, font=('Segoe UI', 11))
            c.create_text(224, y-32, text=f'{value:+.2%}', fill=TEXT, font=('Consolas', 15))
            c.create_rectangle(28, y-8, 420, y+8, fill=PANEL, width=0)
            c.create_rectangle(224, y-8, 224+196*value, y+8, fill=GREEN, width=0)
            c.create_line(224, y-15, 224, y+15, fill=TEXT, width=2)
        c.create_text(224, 230, text='Validated software demand', fill=MUTED, font=('Segoe UI', 10))

    def handle_input(self, keys, focused, camera_ok):
        arm = self.enter_released and 'enter' in keys
        self.enter_released = focused and not keys
        keys.discard('enter')
        before, _ = self.control.snapshot()
        if 'space' in keys:
            if not before.emergency:
                self.emergency()
        elif 'shortcut' in keys:
            self.shortcut()
        elif before.armed and (not focused or not camera_ok):
            self.control.stop('focus lost' if not focused else 'camera unavailable')
        elif arm and camera_ok and not before.armed:
            self.control.arm(focused=focused, keys=keys)
        elif before.armed:
            self.control.manual(keys, focused=focused)

    def focused(self):
        return self.root.focus_displayof() is not None

    def event_text(self, decision):
        return decision.reason

    def poll_delay_ms(self):
        return 40 if self.link.mode == 'MOCK' else 50

    def update(self):
        self.update_job = None
        if self.closed:
            return
        camera_ok = self.feed is None or self.preview()
        focused = self.focused()
        keys = set(self.read_keys()) if focused else set()
        if 'escape' in keys:
            self.close()
            return
        self.handle_input(keys, focused, camera_ok)
        decision, hz = self.control.snapshot()
        requested = decision.requested if decision.armed else NEUTRAL
        self.state.config(text='ARMED' if decision.armed else 'DISARMED',
                          fg=GREEN if decision.armed else AMBER)
        self.event.config(text=self.event_text(decision))
        self.stop_label.config(text='EMERGENCY STOP LATCHED' if decision.emergency else 'Emergency stop clear',
                               fg=RED if decision.emergency else MUTED)
        self.request.config(text='Requested       ' + demand_text(requested))
        self.validated.config(text='Validated       ' + demand_text(decision.validated))
        self.status.config(text=f"Local endpoint {'open' if decision.connected else 'closed'}    /    {hz} decisions/s")
        error = getattr(self.link, 'last_error', None)
        count = f'{self.link.accepted} accepted'
        self.diagnostic.config(text=f'{decision.handoff}    /    {count}' + (f'    /    {error}' if error else ''))
        packet = getattr(self.link, 'last_packet', None)
        tx = 'UDP accepted by OS' if decision.transmitted else 'No network send'
        if self.link.physical and 'failed' in decision.handoff:
            tx = 'Fallback accepted by OS' if decision.transmitted else 'UDP failed'
        self.wire.config(text=tx + ('    Last local packet   ' + packet.hex(' ') if packet else ''))
        name = 'mock' if self.link.mode == 'MOCK' else 'preview'
        self.connection.config(text=('Disconnect ' if decision.connected else 'Reconnect ') + name)
        if not self.feed:
            self.meters(decision.validated)
        self.update_job = self.root.after(self.poll_delay_ms(), self.update)
