"""E.5 offline shadow replay. Use recorded PC arrivals and a virtual 5 ms heartbeat."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

from physical_camera.continuation import ContinuationAnalyzer
from physical_camera.observation import Observation
from physical_camera.shadow import PROFILE
from vehicle_control.control import SafetyController
from vehicle_control.keeping import LaneVision, validated_axis
from vehicle_control.model import VehicleConfig
from vehicle_control.transport import KeepingTransport, MOTOR_INPUT_TTL_S
from video_overlay.io import read_video
from .straight_review import commands

import cv2


class RecordedFeed:
    def status(self):
        return dict(phase='live', attempts=self.attempt)


def replay(source, axis):
    ref = validated_axis(axis)
    log, = source.glob('timed-*.jsonl')
    start = commands([json.loads(line) for line in log.read_text().splitlines()])[0]
    meta = json.loads((source/'capture.json').read_text())
    if meta['mode'] != 'timed_ground':
        raise ValueError('Expected E.3 ground recording')
    feed = RecordedFeed()
    with TemporaryDirectory() as tmp:
        now = 0.
        vision = LaneVision(feed, Path(tmp)/'offline', ref, clock=lambda: now)
        link = KeepingTransport(vision, clock=lambda: now)
        link.open()
        config = VehicleConfig(max_throttle=1., max_steering=.25, expiry_s=MOTOR_INPUT_TTL_S)
        c = SafetyController(link, config, clock=lambda: now, trial_seconds=15)
        tick = -50
        previous = None
        analyzed = 0
        bursts = []
        for sample, r in zip(read_video(source/'camera.mp4'), meta['frames'], strict=True):
            t = r['received_s']
            if abs(sample.seconds-r['pts_us']/1e6) > 1e-6 or abs(t-meta['frames'][0]['received_s']-sample.seconds)>1e-6:
                raise ValueError('Frame timestamps inconsistent')
            while start+tick/1000 < t and tick <= 6000:
                now = start+tick/1000
                if tick == -50 and not c.arm(focused=True, keys=set()).armed:
                    raise ValueError(f'Arm blocked: {link.evidence}')
                if c.armed:
                    c.check()
                    if c.armed:
                        count = link.active_packets
                        c.straight_tick(focused=True, keys=set(), start=tick == 0)
                        if link.active_packets > count and link.last_packet[9] != 128:
                            bursts.append((tick,link.last_packet[9]))
                tick += 5
            now = t
            if previous is None or t-previous > PROFILE.max_age or feed.attempt != r['attempt']:
                analyzer = ContinuationAnalyzer(kappa=True)
            previous = t
            feed.attempt = r['attempt']
            image = sample.frame.to_ndarray(format='rgb24', threads=1)
            x,y,w,h = PROFILE.region(image)
            trace = analyzer.update(cv2.resize(image[y:y+h,x:x+w], (320,180), interpolation=cv2.INTER_AREA), t)
            obs = Observation(r['sequence'], feed.attempt, t, image,
                              trace if trace.wheel is not None else None, 0., trace.status)
            vision.publish(obs)
            # Ideal preview and recorder acknowledgments in this offline timing model.
            vision.displayed = vision.saved = (vision.latest[1], t)
            analyzed += 1
        if not link.active_packets or link.neutral_at is None or c.armed:
            raise ValueError('Incomplete shadow run')
        result = dict(frames=analyzed, active=link.active_packets, turns_ms_byte=bursts,
                      end=c.latest.reason, seconds=round(link.neutral_at-link.pulse_at, 4),
                      physical=link.physical)
        c.shutdown()
        return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('axis', type=Path)
    args = parser.parse_args()
    print(json.dumps(replay(args.source, args.axis)))
