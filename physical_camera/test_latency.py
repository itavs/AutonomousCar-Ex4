"""Offline receiver and benchmark checks. No network or user footage."""

from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch

import av
import numpy as np

from .__main__ import main, run
from .benchmark import Benchmark
from .feed import CameraConfig, CameraFeed, open_camera
from .test_camera import Source


def synthetic_hevc():
    data = io.BytesIO()
    with av.open(data, 'w', format='mp4') as movie:
        stream = movie.add_stream('libx265', rate=25)
        stream.width, stream.height = 320, 180
        stream.pix_fmt = 'yuv420p'
        stream.options = {'x265-params': 'log-level=error:pools=1:bframes=0'}
        for value in (50, 100, 150):
            rgb = np.full((180, 320, 3), [value, 0, 0], dtype=np.uint8)
            for packet in stream.encode(av.VideoFrame.from_ndarray(rgb, format='rgb24')):
                movie.mux(packet)
        for packet in stream.encode():
            movie.mux(packet)
    data.seek(0)
    return av.open(data)


class LatencyTests(unittest.TestCase):
    def test_default_receiver_and_cli_modes(self):
        self.assertEqual((CameraConfig().mode, CameraConfig().transport), ('low-latency', 'tcp'))
        for options, mode, transport in [
            ([], 'low-latency', 'tcp'),
            (['--record'], 'low-latency', 'tcp'),
            (['--benchmark'], 'low-latency', 'tcp'),
            (['--transport', 'udp'], 'low-latency', 'udp'),
            (['--record', '--mode', 'baseline'], 'baseline', None),
        ]:
            with self.subTest(options=options), patch('sys.argv', ['physical_camera', *options]), \
                    patch('physical_camera.__main__.run') as start, redirect_stdout(io.StringIO()):
                main()
                config, _, output, _, _, benchmark = start.call_args.args
                self.assertEqual((config.mode, config.transport), (mode, transport))
                self.assertEqual(output is not None, '--record' in options)
                self.assertEqual(benchmark is not None, '--benchmark' in options)

    def test_transport_and_hevc_decode(self):
        with self.assertRaises(ValueError):
            CameraConfig(mode='baseline', transport='udp')
        for transport in ('tcp', 'udp'):
            config = CameraConfig(mode='low-latency', transport=transport, open_ms=1200, read_ms=650)
            with patch('av.open', return_value=synthetic_hevc()) as connect:
                camera = open_camera(config)
                try:
                    options = connect.call_args.kwargs
                    self.assertEqual(options['timeout'], (1.2, .65))
                    self.assertEqual(options['container_options']['rtsp_transport'], transport)
                    self.assertEqual('max_delay' in options['container_options'], transport == 'udp')
                    self.assertEqual(camera.codec, 'hevc')
                    for value in (50, 100, 150):
                        ok, pixels = camera.read()
                        self.assertTrue(ok)
                        self.assertAlmostEqual(int(pixels[0,0,0]), value, delta=6)
                    self.assertFalse(camera.read()[0])
                finally:
                    camera.release()

    def test_low_latency_recovery_counts_only_successful_reconnections(self):
        config = CameraConfig(mode='low-latency', retry_s=.01)
        first, second = Source(1), Source(1)
        with patch('physical_camera.feed.LowDelayCapture',
                   side_effect=[OSError(), first, av.error.InvalidDataError(1, 'bad packet'), second]):
            with CameraFeed(config) as feed:
                try:
                    self.assertTrue(first.waiting.wait(2))
                    first.disconnect.set()
                    self.assertTrue(second.waiting.wait(2))
                    status = feed.status()
                    self.assertEqual(status['attempts'], 4)
                    self.assertEqual(status['reconnects'], 1)
                    self.assertEqual(status['transport'], 'tcp')
                    self.assertTrue(first.released.is_set())
                finally:
                    first.disconnect.set()
                    second.disconnect.set()
        self.assertTrue(second.released.is_set())

    def test_metrics_and_no_private_url(self):
        config = CameraConfig(url='rtsp://private.invalid/test', mode='baseline')
        status = dict(transport='backend default', codec=None, phase='STALE', attempts=2,
                      reconnects=1, received=5, stalls=1, max_gap_s=1.1, age_s=1.25)
        with tempfile.TemporaryDirectory() as folder, redirect_stdout(io.StringIO()):
            stats = Benchmark(Path(folder)/'report.json')
            stats.delivery = [1., 2., 3., 4.]
            stats.render = [8., 10., 12., 14.]
            report = stats.save(config, status, 10., 12., 10.25, np.zeros((180,320,3)),
                                'time_limit', 2, False)
            self.assertEqual(report['received_fps'], 2.5)
            self.assertEqual(report['consumed_fps'], 2.)
            self.assertEqual(report['startup_ms'], 250.)
            self.assertEqual(report['skipped'], 1)
            self.assertEqual(report['stalls'], 2)
            self.assertEqual(report['longest_gap_ms'], 1250.)
            self.assertEqual(report['delivery_age_ms']['median'], 2.5)
            self.assertAlmostEqual(report['preview_return_age_ms']['p95'], 13.7)
            self.assertNotIn('private.invalid', stats.path.read_text())

    def test_no_frames_writes_failure_report(self):
        with tempfile.TemporaryDirectory() as folder, redirect_stdout(io.StringIO()):
            stats = Benchmark(Path(folder)/'report.json')
            with patch('physical_camera.feed.LowDelayCapture', side_effect=OSError()):
                with self.assertRaisesRegex(ValueError, 'No frames'):
                    run(CameraConfig(mode='low-latency'), .1, None, True, threading.Event(), stats)
            report = json.loads(stats.path.read_text())
            self.assertEqual(report['termination'], 'no_frames')
            self.assertIsNone(report['startup_ms'])
            self.assertIsNone(report['delivery_age_ms'])
            self.assertIsNone(report['preview_return_age_ms'])
