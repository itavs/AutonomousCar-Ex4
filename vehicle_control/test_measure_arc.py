"""Offline trajectory and packet fixtures, no vehicle or private media."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from .measure_arc import measure, review, schedule
from .protocol import IPHONE_THROTTLE, app_packet


class MeasurementTests(unittest.TestCase):
    def test_handoff_times_and_corrupt_runs(self):
        folder = Path(self.enterContext(TemporaryDirectory()))
        (folder/'race.json').write_text(json.dumps(dict(
            profile='MEASURE LEFT',mode='physical_live',log='events.jsonl')))
        rows = []
        for i in range(81):
            turn = 80 if 20<=i<80 and i%10<9 else 128
            drive = IPHONE_THROTTLE[i] if i<8 else 146 if i<80 else 128
            rows.append(dict(tx_s=7+i*.05,packet_hex=app_packet(turn,drive).hex(),transmitted=True))
        def read(data):
            (folder/'events.jsonl').write_text('\n'.join(map(json.dumps,data)))
            return schedule(folder)
        self.assertEqual(read(rows)[20],8.)
        for bad in (rows[:-1],rows[:20]+rows[21:],
                    rows[:20]+[dict(rows[20],packet_hex=app_packet(104,146).hex())]+rows[21:]):
            with self.assertRaises(ValueError):
                read(bad)

    def test_timed_overhead_review(self):
        class Frame:
            width,height = 1200,660
            def __init__(self,t):
                self.time = t
            def to_ndarray(self,format):
                return np.zeros((660,1200,3),np.uint8)
        from unittest.mock import Mock
        video = Mock()
        video.streams.video = [Mock()]
        video.decode.return_value = (Frame(i/100) for i in range(510))
        scale = [(0,0),(400,0)]
        straight = [(300+t*200,500) for t in np.linspace(-.6,-.06,5)]
        arc = [(300+320*np.sin(t*.5),180+320*np.cos(t*.5))
               for t in np.linspace(.5,2.9,16)]
        keys = [13,*scale,*straight,*([32]*14),13,*arc]
        with patch('vehicle_control.measure_arc.choose',side_effect=keys), patch('builtins.input',return_value='5'):
            result = review(video,6+np.arange(81)*.05)
        self.assertAlmostEqual(result['effective_radius_m'],.8)
        self.assertAlmostEqual(result['straight_m_s'],.5,delta=.015)
        self.assertAlmostEqual(result['arc_m_s'],.4,delta=.005)
        self.assertEqual(result['apparent_yaw_delay_ms'],100)

    def test_reject_unmeasurable_or_wrong_turn(self):
        line = [(t,t*200,0) for t in np.linspace(0,2,12)]
        right = [(t,200*np.sin(t),-200*np.cos(t)) for t in np.linspace(0,2,12)]
        for arc in (line,right):
            with self.assertRaises(ValueError):
                measure([(0,0),(400,0)],line,arc)
