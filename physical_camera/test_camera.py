"""Offline tests. No vehicle, player, network or desktop required."""

from contextlib import redirect_stdout
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import time
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from .__main__ import run
from .feed import CameraConfig, CameraFeed, open_camera
from .recording import CameraRecording
from video_overlay.io import read_video


class Source:
    def __init__(self, count, opened=True):
        self.opened = opened
        self.remaining = count
        self.waiting = threading.Event()
        self.disconnect = threading.Event()
        self.released = threading.Event()

    def isOpened(self):
        return self.opened

    def read(self):
        if self.remaining:
            self.remaining -= 1
            return True, np.full((180, 320, 3), [self.remaining, 1, 2], np.uint8)
        self.waiting.set()
        self.disconnect.wait(3)
        return False, None

    def release(self):
        self.released.set()


class CameraTests(unittest.TestCase):
    def test_verified_backend_and_custom_timeouts(self):
        config = CameraConfig('rtsp://example.invalid/live', 123, 456, mode='baseline')
        with patch.object(cv2, 'VideoCapture') as capture:
            open_camera(config)
            capture.assert_called_once_with(config.url, cv2.CAP_FFMPEG, [
                cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 123, cv2.CAP_PROP_READ_TIMEOUT_MSEC, 456])
        for options in [dict(url='file:///input'), dict(read_ms=0), dict(stale_s=float('nan'))]:
            with self.assertRaises(ValueError):
                CameraConfig(**options)

    def test_latest_rgb_only_and_shutdown(self):
        source = Source(10)
        with CameraFeed(CameraConfig(mode='baseline'), lambda _: source) as feed:
            try:
                self.assertTrue(source.waiting.wait(2))
                packet = feed.next(0)
                self.assertEqual(packet['sequence'], 10)
                self.assertEqual(packet['image'][0, 0].tolist(), [2, 1, 0])
                self.assertIsNone(feed.next(10, 0))
                self.assertGreater(feed.status()['measured_fps'], 0)
            finally:
                source.disconnect.set()
        self.assertTrue(source.released.is_set())
        self.assertFalse(feed.worker.is_alive())

    def test_open_failure_stale_read_and_reconnect(self):
        closed, first, second = Source(0, False), Source(1), Source(1)
        sources = iter([closed, first, second])
        with CameraFeed(CameraConfig(stale_s=.1, retry_s=.01), lambda _: next(sources)) as feed:
            try:
                self.assertTrue(first.waiting.wait(2))
                self.assertTrue(closed.released.is_set())
                time.sleep(.12)
                self.assertEqual(feed.status()['phase'], 'STALE')
                self.assertIsNone(feed.next(0, 0))
                first.disconnect.set()
                packet = feed.next(1, 2)
                self.assertEqual((packet['sequence'], packet['attempt']), (2, 3))
                self.assertTrue(first.released.is_set())
                self.assertEqual(feed.status()['phase'], 'live')
            finally:
                first.disconnect.set()
                second.disconnect.set()
        self.assertTrue(second.released.is_set())

    def test_stop_interrupts_backoff_and_empty_session_fails(self):
        with patch.object(cv2, 'VideoCapture', return_value=Source(0, False)), redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(ValueError, 'No frames'):
                run(CameraConfig(mode='baseline', retry_s=60), .08, None, True, threading.Event())

    def test_preview_and_recording_share_one_reader_across_disconnect(self):
        first, second = Source(1), Source(1)
        shown = []

        def display(image, text, clip):
            if image is None or len(clip.events) == len(shown):
                return False
            shown.append(text)
            first.disconnect.set()
            if len(shown) == 2:
                second.disconnect.set()
                return True
            return False

        with TemporaryDirectory() as temp, redirect_stdout(io.StringIO()):
            folder = Path(temp)/'clip'
            with patch.object(cv2, 'VideoCapture', side_effect=[first, second]) as opener, \
                    patch('physical_camera.__main__.preview', side_effect=display), \
                    patch.object(cv2, 'destroyAllWindows'):
                run(CameraConfig(mode='baseline', retry_s=.03), 3, folder, False, threading.Event())
            self.assertEqual(opener.call_count, 2)
            self.assertIn('320x180', shown[0])
            self.assertIn('received 2', shown[1])
            self.assertTrue(second.released.is_set())
            meta = json.loads((folder/'capture.json').read_text())
            self.assertEqual([f['attempt'] for f in meta['frames']], [1, 2])
            self.assertEqual(meta['timing']['frames'], 2)

    def test_clean_variable_rate_clip_and_offline_analysis(self):
        from run_recording.core import create
        with TemporaryDirectory() as temp:
            folder = Path(temp)
            clip = CameraRecording(folder/'clip')
            image = np.zeros((720, 1280, 3), np.uint8)
            for seq, received in [(1, 10.), (3, 10.06673), (4, 11.23456)]:
                clip.add(dict(image=image, received=received, sequence=seq, attempt=1 if seq<4 else 2))
            path = clip.finish({'received':4}, 11.27)
            samples = list(read_video(path))
            self.assertEqual([s.seconds for s in samples], [0., .06673, 1.23456])
            self.assertEqual(samples[-1].duration, 35440)
            self.assertEqual(samples[0].frame.width, 1280)
            self.assertLess(samples[0].frame.to_ndarray(format='rgb24').max(), 5)
            meta = json.loads((path.parent/'capture.json').read_text())
            self.assertEqual(meta['skipped'], 1)
            self.assertEqual(meta['frames'][-1]['attempt'], 2)
            create(path, folder/'analysis')
            self.assertEqual(len((folder/'analysis/commands.csv').read_text().splitlines()), 4)

    def test_failed_verification_never_publishes_movie(self):
        with TemporaryDirectory() as temp:
            clip = CameraRecording(Path(temp)/'clip')
            clip.add(dict(image=np.zeros((180,320,3), np.uint8), sequence=1, received=0, attempt=1))
            with patch('physical_camera.recording.verify', side_effect=ValueError('timing')):
                with self.assertRaisesRegex(ValueError, 'timing'):
                    clip.finish({'received':1}, .03)
            self.assertFalse(clip.target.exists())
            self.assertTrue(clip.partial.exists())
