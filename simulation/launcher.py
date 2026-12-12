"""Choose a simulation track before starting the DonkeySim player."""

import argparse
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import tkinter as tk
from tkinter import ttk
import uuid

from .tracks import PROJECT_TRACKS, format_finish


ROOT = Path(__file__).resolve().parents[1]


class TrackPicker:
    def __init__(self, root, seconds):
        self.root = root
        self.seconds = seconds
        self.process = None
        self.last_report = None
        self.close_after_run = False
        root.title('Ex4 - Simulation tracks')
        root.minsize(630, 250)
        panel = ttk.Frame(root, padding=22)
        panel.pack(fill='both', expand=True)
        ttk.Label(panel, text='Choose a simulation track', font=('Segoe UI', 17, 'bold')).pack(anchor='w')
        self.picker = ttk.Combobox(panel, state='readonly', font=('Segoe UI', 12),
                                   values=[track['name'] for track in PROJECT_TRACKS.values()])
        self.picker.pack(fill='x', pady=13)
        self.picker.bind('<<ComboboxSelected>>', self.selection_changed)

        buttons = ttk.Frame(panel)
        buttons.pack(anchor='w', pady=(0, 12))
        self.start_button = ttk.Button(buttons, text='Start selected track', command=self.start, state='disabled')
        self.stop_button = ttk.Button(buttons, text='Stop run', command=self.stop, state='disabled')
        self.report_button = ttk.Button(buttons, text='Open report / Replay', command=self.open_report, state='disabled')
        self.compare_button = ttk.Button(buttons, text='Compare all 5 tracks', command=self.start_comparison)
        for button in (self.start_button, self.compare_button, self.stop_button, self.report_button):
            button.pack(side='left', padx=(0, 8), ipady=4)

        self.status = tk.StringVar(value='Choose a track, then click Start.')
        ttk.Label(panel, textvariable=self.status, wraplength=575).pack(anchor='w')
        ttk.Label(panel, text='Exit in DonkeySim ends the current run and returns here.',
                  wraplength=575).pack(anchor='w', pady=(8, 0))
        self.ranking_panel = ttk.LabelFrame(panel, text='Laps in 60 seconds', padding=10)
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.picker.focus_set()

    def selection_changed(self, _event=None):
        eligible = self.process is None and self.picker.current() >= 0
        self.start_button.configure(state='normal' if eligible else 'disabled')

    def start(self):
        index = self.picker.current()
        if self.process is not None or index < 0:
            return
        track = list(PROJECT_TRACKS)[index]
        options = ['--track', track, '--seconds', str(self.seconds), '--show', '--no-open-report']
        self.start_process('simulation.autonomous', options,
                           f'Starting {PROJECT_TRACKS[track]["name"]}. Watch the DonkeySim window for the live run.')

    def start_comparison(self):
        if self.process is not None:
            return
        options = ['--tracks', *PROJECT_TRACKS, '--seconds', '60', '--repeats', '1', '--laps-only']
        self.start_process('simulation.track_comparison', options, self.comparison_progress(0))

    def start_process(self, module, options, status):
        self.comparing = module == 'simulation.track_comparison'
        kind = 'track-picker-comparison' if self.comparing else 'track-picker'
        self.session = ROOT/'runs'/f'{kind}-{uuid.uuid4().hex[:10]}'
        self.output = self.session/'run'
        self.stop_file = self.session/'STOP'
        command = [sys.executable, '-B', '-m', module, '--output', str(self.output),
                   '--stop-file', str(self.stop_file), *options]
        try:
            self.session.mkdir(parents=True)
            with (self.session/'console.log').open('w', encoding='utf-8') as log:
                startup = None
                if sys.platform == 'win32':
                    startup = subprocess.STARTUPINFO(dwFlags=subprocess.STARTF_USESHOWWINDOW, wShowWindow=0)
                self.process = subprocess.Popen(command, cwd=ROOT, stdin=subprocess.DEVNULL,
                                                stdout=log, stderr=subprocess.STDOUT, startupinfo=startup)
        except OSError as exc:
            self.status.set(f'Could not start DonkeySim. {exc}')
            return
        self.picker.configure(state='disabled')
        self.selection_changed()
        self.compare_button.configure(state='disabled')
        self.stop_button.configure(state='normal')
        self.report_button.configure(state='disabled')
        self.status.set(status)
        self.root.after(200, self.poll)

    @staticmethod
    def comparison_progress(completed):
        tracks = list(PROJECT_TRACKS.values())
        if completed >= len(tracks):
            return 'Saving the comparison results.'
        return f'Comparing {completed+1}/{len(tracks)}: {tracks[completed]["name"]}. Each track runs for up to 60 seconds.'

    def poll(self):
        if self.process.poll() is None:
            if self.comparing and not self.stop_file.exists():
                try:
                    partial = json.loads((self.output/'partial-results.json').read_text(encoding='utf-8'))
                    self.status.set(self.comparison_progress(sum(map(len, partial['trials'].values()))))
                except (OSError, ValueError):
                    pass  # The first trial can still be running, or a write can be in progress.
            self.root.after(200, self.poll)
            return
        self.process = None
        if self.close_after_run:
            self.root.destroy()
            return
        self.picker.configure(state='readonly')
        self.picker.set('')
        self.selection_changed()
        self.compare_button.configure(state='normal')
        self.stop_button.configure(state='disabled')
        self.last_report = self.output/'report.html'
        self.report_button.configure(state='normal' if self.last_report.is_file() else 'disabled')
        if self.comparing:
            self.show_comparison()
        else:
            self.show_run_result()
        self.root.lift()
        self.picker.focus_set()

    def show_run_result(self):
        try:
            summary = json.loads((self.output/'summary.json').read_text(encoding='utf-8'))
            laps = summary.get('center_assessment', {}).get('completed_center_circuits', [])
            qualified = sum(lap['sampled_center_inside'] for lap in laps)
            reason = {'time_limit': 'Time limit reached', 'user_stopped': 'Run stopped',
                      'fresh_frame_timeout': 'Camera feed ended', 'camera_disconnected': 'Player disconnected',
                      'simulator_terminated': 'DonkeySim ended the session',
                      'prolonged_visual_loss': 'The controller lost the lane'}.get(summary['termination_reason'], 'Run ended')
            self.status.set(f'{reason}. {len(laps)} laps, {qualified} with sampled center in lane. Choose another track or open Replay.')
        except (OSError, ValueError, KeyError):
            self.status.set(f'Run ended before writing a summary. See {self.session.relative_to(ROOT)}/console.log.')

    def show_comparison(self):
        try:
            result = json.loads((self.output/'results.json').read_text(encoding='utf-8'))
        except (OSError, ValueError):
            if self.stop_file.exists():
                self.status.set('Comparison stopped. Results from completed attempts remain in its run folder.')
            else:
                self.status.set(f'Comparison ended before producing a ranking. See {self.session.relative_to(ROOT)}/console.log.')
            return
        for widget in self.ranking_panel.winfo_children():
            widget.destroy()
        self.ranking_panel.pack(fill='x', pady=(12, 0))
        for column, title in enumerate(('Rank', 'Track', 'In-lane laps', 'Time to 3rd in-lane lap', 'Replay')):
            ttk.Label(self.ranking_panel, text=title, font=('Segoe UI', 10, 'bold')).grid(row=0, column=column, sticky='w', padx=8)
        self.ranking_panel.columnconfigure(1, weight=1)
        for index, row in enumerate(result['ranking'], 1):
            trial = result['trials'][row['track']][0]
            count = trial.get('metrics', {}).get('sampled_center_compliant_laps')
            values = (row['rank'] if row['rank'] is not None else '—', row['name'],
                      count if count is not None else 'Unavailable', format_finish(row.get('third_in_lane_finish_s')))
            for column, value in enumerate(values):
                ttk.Label(self.ranking_panel, text=value).grid(row=index, column=column, sticky='w', padx=8, pady=3)
            replay = self.output/trial['output']/'report.html'
            if replay.is_file():
                ttk.Button(self.ranking_panel, text='Open Replay', command=lambda path=replay: self.open_report(path)).grid(
                    row=index, column=4, padx=8, pady=3)
        if any(row['rank'] is None for row in result['ranking']):
            self.status.set('Comparison finished with unavailable results. Open the report for details.')
        else:
            self.status.set('Comparison complete. For equal lap counts, the earlier third in-lane finish ranks higher.')

    def stop(self):
        if self.process is not None:
            self.stop_file.touch()
            self.stop_button.configure(state='disabled')
            self.status.set('Stopping the current run.')

    def open_report(self, path=None):
        report = path if path is not None else self.last_report
        if report is not None and report.is_file():
            from .smoke import open_report
            open_report(report)

    def close(self):
        if self.process is None:
            self.root.destroy()
        else:
            self.close_after_run = True
            self.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=60.)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be finite and positive.')
    with tempfile.TemporaryDirectory(prefix='ex4-tk-') as temporary:
        try:
            root = tk.Tk()
        except tk.TclError as exc:
            # Some WindowsApps Python runtimes can read their Tcl assets from
            # Python but Tcl cannot initialize directly from the package path.
            source = Path(sys.base_prefix)/'tcl'
            if sys.platform != 'win32' or 'init.tcl' not in str(exc) or not source.is_dir():
                raise
            for variable, folder in [('TCL_LIBRARY', f'tcl{tk.TclVersion}'), ('TK_LIBRARY', f'tk{tk.TkVersion}')]:
                target = Path(temporary)/folder
                shutil.copytree(source/folder, target)
                os.environ[variable] = str(target)
            root = tk.Tk()
        TrackPicker(root, args.seconds)
        root.mainloop()


if __name__ == '__main__':
    main()
