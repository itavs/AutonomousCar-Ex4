"""Local browser MJPEG preview of frames being analyzed now, not a saved movie."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import os
import subprocess
import threading
import time


def open_browser(url):
    if os.name == 'nt':
        import winreg
        for name in ['chrome.exe', 'msedge.exe']:
            for hive in [winreg.HKEY_CURRENT_USER, winreg.HKEY_LOCAL_MACHINE]:
                try:
                    with winreg.OpenKey(hive, rf'Software\Microsoft\Windows\CurrentVersion\App Paths\{name}') as key:
                        executable = winreg.QueryValue(key, None)
                    subprocess.Popen([executable, '--new-window', url], stdin=subprocess.DEVNULL,
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    return
                except OSError:
                    continue
    raise RuntimeError('Chrome or Edge not found. Export without --show and open overlay.mp4 in a video player.')


class Preview:
    def __init__(self, playback=False):
        self.condition = threading.Condition()
        self.connected = threading.Event()
        self.pending = None
        self.delivered = -1
        self.delivery_time = None
        self.closed = False
        owner = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                if self.path == '/':
                    body = b'''<!doctype html><meta charset="utf-8"><title>Ex4 live FPV analysis</title>
<style>body{background:#141922;color:white;font:18px system-ui;margin:20px}img{width:960px;max-width:96vw}</style>
<h2>Live recorded-FPV processing</h2><p>Decoded, analyzed and annotated now, paced by source presentation timestamps.
No physical actuation. Final metrics and saved video path appear in the terminal.</p><img src="/stream">'''
                    if playback:
                        body = body.replace(b'Ex4 live FPV analysis',b'Ex4 saved overlay playback')
                        body = body.replace(b'Live recorded-FPV processing',b'Saved overlay playback')
                        body = body.replace(b'Decoded, analyzed and annotated now, paced by source presentation timestamps.',
                                            b'Playing an already processed file at its saved presentation timestamps. This is not a live-analysis measurement.')
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return
                if self.path != '/stream':
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                owner.connected.set()
                previous = -1
                try:
                    while True:
                        with owner.condition:
                            owner.condition.wait_for(lambda: owner.closed or
                                                     (owner.pending and owner.pending[0] > previous))
                            if owner.closed:
                                break
                            index, content = owner.pending
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+
                                         str(len(content)).encode()+b'\r\n\r\n'+content+b'\r\n')
                        self.wfile.flush()
                        previous = index
                        with owner.condition:
                            owner.delivered, owner.delivery_time = index, time.perf_counter()
                            owner.condition.notify_all()
                    self.wfile.write(b'--frame--\r\n')
                except OSError:
                    with owner.condition:
                        owner.closed = True
                        owner.condition.notify_all()

        self.server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        self.server.daemon_threads = True
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.url = f'http://127.0.0.1:{self.server.server_port}/'
        print(f'{"Saved playback" if playback else "Live preview"}: {self.url}', flush=True)
        open_browser(self.url)
        if not self.connected.wait(30):
            self.close()
            raise RuntimeError('Browser did not connect to the preview within 30 seconds.')

    def present(self, canvas, sample, started):
        begin = time.perf_counter()
        view = canvas
        if view.width > 960 or view.height > 540:
            view = canvas.copy()
            view.thumbnail((960, 540))
        buffer = io.BytesIO()
        view.save(buffer, format='JPEG', quality=85)
        preparation = time.perf_counter()-begin
        target = started+sample.seconds
        time.sleep(max(0, target-time.perf_counter()))
        send_start = time.perf_counter()
        with self.condition:
            self.pending = sample.index, buffer.getvalue()
            self.condition.notify_all()
            if not self.condition.wait_for(lambda: self.closed or self.delivered == sample.index, timeout=3):
                raise RuntimeError('Live preview delivery timed out.')
            if self.closed:
                raise RuntimeError('Live preview disconnected before completion.')
            delivery = self.delivery_time
        return {'lag_s': max(0, delivery-target), 'jpeg_s': preparation,
                'delivery_s': delivery-send_start}

    def close(self):
        with self.condition:
            self.closed = True
            self.condition.notify_all()
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)
