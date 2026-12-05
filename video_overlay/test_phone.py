"""LAN-view contract checks: no real phone/player/private video needed."""

from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request,urlopen

from run_recording.test_recording import make_source
from .phone import PhoneDemo,make_server,local_addresses


class PhoneChecks(unittest.TestCase):
    def setUp(self):
        self.directory=tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root=Path(self.directory.name)
        make_source(self.root/'input.mp4')
        self.demo=PhoneDemo(self.root/'input.mp4',self.root/'demo',{})
        self.server=make_server(self.demo,'127.0.0.1',0)
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True)
        self.thread.start()
        self.url=f'http://127.0.0.1:{self.server.server_port}'
        self.addCleanup(self.cleanup_server)

    def cleanup_server(self):
        self.demo.close();self.server.shutdown();self.server.server_close();self.thread.join(timeout=2)

    def get(self,path):
        with urlopen(self.url+path,timeout=2) as response:return response.read()

    def complete(self):
        with redirect_stdout(io.StringIO()):
            self.demo.start();self.demo.worker.join(timeout=5)
        self.assertFalse(self.demo.worker.is_alive())
        self.assertEqual(self.demo.state()['phase'],'complete')

    def test_late_join_refresh_and_replay_do_not_reanalyze(self):
        self.complete()
        before=(self.demo.output/'decisions.jsonl').read_bytes()
        for _ in range(3):
            self.assertIn(b'Recorded FPV analysis',self.get('/'))
            self.assertEqual(json.loads(self.get('/state'))['count'],5)
            frames=json.loads(self.get('/timeline'))
            for frame in frames:self.assertTrue(self.get(f'/frame/{frame["index"]}.jpg').startswith(b'\xff\xd8'))
        self.assertEqual(before,(self.demo.output/'decisions.jsonl').read_bytes())
        self.assertEqual(json.loads((self.demo.output/'summary.json').read_text())['analysis_calls'],5)
        with self.assertRaisesRegex(RuntimeError,'only start once'):self.demo.start()

    def test_join_during_production_and_invalid_match_cached_frame(self):
        gate=threading.Event()
        reached=threading.Event()
        from .analysis import LaneAnalyzer
        original=LaneAnalyzer.update
        calls=[]
        def controlled(analyzer,image,timestamp):
            result=original(analyzer,image,timestamp)
            calls.append(timestamp)
            if len(calls)==3:
                reached.set();gate.wait(timeout=3)
            return result
        with patch('video_overlay.phone.LaneAnalyzer.update',controlled),redirect_stdout(io.StringIO()):
            self.demo.start()
            try:
                self.assertTrue(reached.wait(2))
                self.assertEqual(json.loads(self.get('/state'))['count'],2)
                self.get('/');self.get('/');self.get('/frame/1.jpg')
                self.assertEqual(json.loads(self.get('/state'))['latest']['index'],1)
            finally:gate.set()
            self.demo.worker.join(timeout=3)
        self.assertEqual(len(calls),5)
        rows=[json.loads(s) for s in (self.demo.output/'decisions.jsonl').read_text().splitlines()]
        for frame,row in zip(self.demo.timeline(),rows):
            raw=row['analysis']
            self.assertEqual(frame['status'],raw['status'])
            self.assertEqual(frame['wheel'],None if raw['wheel'] is None else f"{raw['wheel']:.1f}")
            self.assertEqual(frame['speed'],f"{raw['speed']:.1f}")

    def test_only_display_resources_are_exposed(self):
        self.complete()
        for path in ['/input.mp4','/summary.json','/../manifest.json','/frame/-1.jpg','/frame/999.jpg','/decisions.jsonl']:
            with self.subTest(path=path),self.assertRaises(HTTPError) as error:self.get(path)
            self.assertEqual(error.exception.code,404)
        with self.assertRaises(HTTPError) as error:
            urlopen(Request(self.url+'/restart',data=b'go'),timeout=2)
        self.assertEqual(error.exception.code,405)

    def test_producer_finishes_without_a_viewer(self):
        self.complete()
        self.assertEqual(len(self.demo.timeline()),5)
        self.assertEqual(self.demo.state()['latest']['index'],4)
        self.assertEqual(self.demo.timeline()[3]['status'],'INVALID')
        self.assertEqual((self.demo.timeline()[3]['wheel'],self.demo.timeline()[3]['speed']),(None,'0.0'))

    def test_no_arbitrary_duplicate_output_and_readable_mobile_contract(self):
        with self.assertRaises(FileExistsError):PhoneDemo(self.root/'input.mp4',self.root/'demo',{})
        page=self.get('/').decode()
        for expected in ['name="viewport"','Wheel request','Speed request','Replay analyzed video','canvas.getContext']:
            self.assertIn(expected,page)

    def test_windows_address_choice_prefers_gateway_and_filters_unusable(self):
        rows=[{'address':'192.168.56.1','adapter':'Virtual','gateway':False,'description':''},
              {'address':'10.2.3.4','adapter':'Wi-Fi','gateway':True,'description':''},
              {'address':'169.254.1.2','adapter':'Other','gateway':False,'description':''},
              {'address':'8.8.8.8','adapter':'Public','gateway':True,'description':''}]
        from types import SimpleNamespace
        with patch('video_overlay.phone.os.name','nt'),patch('video_overlay.phone.subprocess.run',return_value=SimpleNamespace(stdout=json.dumps(rows))):
            addresses=local_addresses()
        self.assertEqual([r['address'] for r in addresses],['10.2.3.4','192.168.56.1'])


if __name__=='__main__':unittest.main(verbosity=2)
