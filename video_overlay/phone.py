"""Read-only LAN phone view; one producer analyzes recorded video, viewers never do."""

import argparse
from collections import Counter
from contextlib import closing
from dataclasses import asdict
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import ipaddress
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import threading
import time
from urllib.parse import urlsplit
import uuid

from .analysis import LaneAnalyzer
from .io import read_video
from .render import overlay

ROOT = Path(__file__).resolve().parents[1]
PAGE = Path(__file__).with_name('phone.html')
PRIVATE = [ipaddress.ip_network(n) for n in ['10.0.0.0/8','172.16.0.0/12','192.168.0.0/16']]


def local_addresses():
    """Read local adapters only; no external discovery service or outbound probe."""
    if os.name == 'nt':
        command = """[Console]::OutputEncoding=[System.Text.UTF8Encoding]::new();
Get-NetIPConfiguration | ForEach-Object {
  $item=$_; foreach ($address in $item.IPv4Address) {
    [pscustomobject]@{address=$address.IPAddress;adapter=$item.InterfaceAlias;
      gateway=[bool]$item.IPv4DefaultGateway;description=$item.InterfaceDescription}
  }
} | ConvertTo-Json -Compress"""
        result = subprocess.run(['powershell.exe','-NoProfile','-Command',command],
                                capture_output=True,encoding='utf-8',check=True,timeout=20,
                                creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
        rows = json.loads(result.stdout or '[]')
        rows = rows if isinstance(rows,list) else [rows]
    else:
        rows = [{'address':r[4][0],'adapter':'local','gateway':False,'description':''}
                for r in socket.getaddrinfo(socket.gethostname(),None,socket.AF_INET)]
    for row in rows:
        row['adapter'] = re.sub('[\u200e\u200f\u202a-\u202e\u2066-\u2069]','',row['adapter'])
    unique = {r['address']:r for r in rows if any(ipaddress.ip_address(r['address']) in n for n in PRIVATE)}
    return sorted(unique.values(),key=lambda r:(not r['gateway'],
                  not bool(re.search(r'wi.?fi|wireless|wlan',r['adapter']+' '+r.get('description',''),re.I)),r['address']))


class PhoneDemo:
    def __init__(self,source,output,profile):
        self.source,self.output,self.profile = Path(source),Path(output),profile
        self.output.mkdir(parents=True,exist_ok=False)
        (self.output/'frames').mkdir()
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.frames = []
        self.phase,self.error = 'starting',None
        self.worker = None

    def state(self):
        with self.lock:
            return {'mode':'recorded_analysis','phase':self.phase,'error':self.error,
                    'count':len(self.frames),'latest':self.frames[-1].copy() if self.frames else None}

    def timeline(self):
        with self.lock:
            return [f.copy() for f in self.frames]

    def start(self):
        if self.worker is not None:
            raise RuntimeError('The analysis producer can only start once.')
        self.worker = threading.Thread(target=self.produce,name='recorded-analysis',daemon=True)
        self.worker.start()

    def produce(self):
        analyzer = LaneAnalyzer(self.profile.get('video'))
        counts = Counter()
        start,first,last = time.perf_counter(),None,None
        analysis_calls = 0
        try:
            with self.lock:
                self.phase = 'analyzing'
            with closing(read_video(self.source)) as samples, \
                 (self.output/'decisions.jsonl').open('w',encoding='utf-8') as log:
                for sample in samples:
                    if self.stop.is_set():
                        break
                    if first is None:
                        first = sample.pts*sample.time_base
                    timestamp = float(sample.pts*sample.time_base-first)
                    small = sample.frame.to_ndarray(format='rgb24',width=320,height=180,threads=1)
                    result = analyzer.update(small,timestamp)  # Exactly one analysis per source frame.
                    analysis_calls += 1
                    canvas = overlay(sample.frame.to_ndarray(format='rgb24',width=960,height=540,threads=1),
                                     result,sample.index,timestamp)
                    content = io.BytesIO(); canvas.save(content,format='JPEG',quality=85)
                    temporary = self.output/'frames'/f'{sample.index}.pending'
                    temporary.write_bytes(content.getvalue())
                    temporary.replace(self.output/'frames'/f'{sample.index}.jpg')
                    record = {'index':sample.index,'time_s':timestamp,
                              'duration_s':float(sample.duration*sample.time_base),
                              'status':result.status,'wheel':None if result.wheel is None else f'{result.wheel:.1f}',
                              'speed':f'{result.speed:.1f}'}
                    log.write(json.dumps({'frame':sample.index,'time_s':timestamp,'analysis':asdict(result)})+'\n')
                    log.flush()
                    if self.stop.wait(max(0,start+timestamp-time.perf_counter())):
                        break
                    with self.lock:
                        self.frames.append(record)  # Publish only after immutable JPEG is ready.
                    counts[result.status] += 1
                    last = record
                    if (sample.index+1)%200 == 0:
                        print(f'Analyzed {sample.index+1} frames; viewers do not control analysis.',flush=True)
            if last and not self.stop.is_set():
                self.stop.wait(max(0,start+last['time_s']+last['duration_s']-time.perf_counter()))
            with self.lock:
                self.phase = 'stopped' if self.stop.is_set() else 'complete'
        except Exception as exc:
            with self.lock:
                self.phase,self.error = 'failed',str(exc)
            print(f'Analysis failed: {exc}',flush=True)
        finally:
            summary = self.state()
            summary.update(source=self.source.name,profile=self.profile,status_counts=dict(counts),
                           analysis_calls=analysis_calls,producer_wall_s=time.perf_counter()-start,
                           timing_scope='Source-paced analysis and cache production, not phone display latency or a new real-time benchmark.')
            (self.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')
            print(f'Analysis {summary["phase"]}: {summary["count"]} frames. Server remains available for replay.',flush=True)

    def close(self):
        self.stop.set()
        if self.worker:
            self.worker.join(timeout=5)


def make_server(demo,host,port):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):
            pass

        def send_body(self,content,kind):
            self.send_response(200)
            self.send_header('Content-Type',kind)
            self.send_header('Content-Length',str(len(content)))
            self.send_header('Cache-Control','no-store')
            self.send_header('X-Content-Type-Options','nosniff')
            self.send_header('Referrer-Policy','no-referrer')
            self.send_header('Content-Security-Policy',"default-src 'self'; img-src 'self'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'")
            self.end_headers()
            self.wfile.write(content)

        def do_GET(self):
            path = urlsplit(self.path).path
            try:
                if path == '/':
                    self.send_body(PAGE.read_bytes(),'text/html; charset=utf-8')
                elif path == '/state':
                    self.send_body(json.dumps(demo.state()).encode(),'application/json')
                elif path == '/timeline':
                    self.send_body(json.dumps(demo.timeline()).encode(),'application/json')
                elif (match:=re.fullmatch(r'/frame/([0-9]+)\.jpg',path)):
                    index = int(match[1])
                    if index >= demo.state()['count']:
                        self.send_error(404,'Frame not available'); return
                    self.send_body((demo.output/'frames'/f'{index}.jpg').read_bytes(),'image/jpeg')
                else:
                    self.send_error(404,'Only phone-view resources are served.')
            except (BrokenPipeError,ConnectionResetError):
                pass  # Viewer disconnect/refresh never stops or resets the producer.

        def do_POST(self):
            self.send_error(405,'Read-only viewer; start a new analysis on the computer.')

    server = ThreadingHTTPServer((host,port),Handler)
    server.daemon_threads = True
    return server


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path,nargs='?')
    parser.add_argument('--host',help='Choose a local private IPv4 from --list-addresses.')
    parser.add_argument('--port',type=int,default=8765)
    parser.add_argument('--list-addresses',action='store_true')
    parser.add_argument('--config',type=Path,default=ROOT/'evaluation/baseline.json')
    parser.add_argument('--output',type=Path)
    args = parser.parse_args()
    try:
        addresses = local_addresses()
        for row in addresses:
            print(f'LAN candidate: {row["address"]} | {row["adapter"]} | default gateway: {row["gateway"]}',flush=True)
        if not addresses:
            print('No private LAN IPv4 found. Connect the computer to Wi-Fi and try again.',flush=True)
        if args.list_addresses:
            return
        if args.source is None or not args.source.is_file():
            raise ValueError('Supply an existing local recorded FPV video.')
        host = args.host or (addresses[0]['address'] if addresses else None)
        if host not in {r['address'] for r in addresses}:
            raise ValueError('Choose a listed local private IPv4 using --host. Public/all-interface binding is not supported.')
        if not 1 <= args.port <= 65535:
            raise ValueError('Port must be between 1 and 65535.')
        output = args.output or ROOT/'runs'/('phone-'+datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8])
        demo = PhoneDemo(args.source,output,json.loads(args.config.read_text(encoding='utf-8')))
        server = make_server(demo,host,args.port)
        print(f'OPEN ON PHONE (same Wi-Fi): http://{host}:{server.server_port}/',flush=True)
        print('Recorded video analyzed once on this computer. Read-only viewing; no physical actuation.',flush=True)
        print('Late join: automatic replay. Refresh/replay never changes decisions. Stop on computer with Ctrl+C.',flush=True)
        print(f'Local cache: {demo.output.resolve()}',flush=True)
        demo.start()
        try:
            server.serve_forever(poll_interval=.2)
        except KeyboardInterrupt:
            print('Stopping owned phone-view server.',flush=True)
        finally:
            demo.close()
            server.server_close()
    except Exception as exc:
        parser.exit(1,f'Phone demo failed: {exc}\nNo firewall/network settings were changed.\n')


if __name__ == '__main__':
    main()
