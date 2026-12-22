"""Private, timestamp-verified exports after the actuator is disarmed."""
from bisect import bisect_right
import csv
import json
from types import SimpleNamespace

import av
import cv2

from physical_camera.calibrate import draw_geometry
from physical_camera.shadow import Road
from video_overlay.io import read_video, stamp, verify, VideoWriter


def export(directory, log, link, physical):
    data = json.loads((directory/'capture.json').read_text())
    events = [json.loads(line) for line in log.read_text().splitlines()]
    field = 'tx_s' if physical else 'memory_s'
    sent = [e for e in events if field in e and e.get('transmitted') == physical]
    times = [e[field] for e in sent]
    if times != sorted(times):
        raise ValueError('Command timestamps out of order')
    stats = link.lane.counter.stats()
    stop = next((e for e in events if 'since_pulse_ms' in e and not e['armed']), None)
    stats.update(mode='physical_live' if physical else 'memory', log=log.name,
                 stop=stop['reason'] if stop else 'no confirmed local neutral handoff',
                 active_s=stop['since_pulse_ms']/1000 if stop else None,
                 active_commands=link.active_packets, duration_limit=link.limit_s,
                 start_s=link.lane.counter.start-link.lane.origin if link.lane.counter.start is not None else None,
                 hardware_confirmed=False, score_requires_review=True)
    partial = directory/'overlay.partial.mp4'
    csv_path = directory/'commands.partial.csv'
    writer = None
    expected = []
    try:
        with csv_path.open('x', newline='', encoding='utf-8') as f:
            rows = csv.writer(f)
            rows.writerow(['time','frame','wheel','speed'])
            for sample, info in zip(read_video(directory/'camera.mp4'), data['frames'], strict=True):
                if abs(sample.seconds-info['pts_us']/1e6)>1e-6:
                    raise ValueError('Recording metadata out of sync')
                index = bisect_right(times, info['received_s'])-1
                wheel = speed = ''
                label = 'No recent handoff'
                if index >= 0 and info['received_s']-times[index] <= .10:
                    packet = bytes.fromhex(sent[index]['packet_hex'])
                    wheel,speed = packet[9:11]
                    label = f'Wheel {wheel}    Speed {speed}'
                rows.writerow([f'{sample.seconds:.6f}',sample.index,wheel,speed])
                view = sample.frame.to_ndarray(format='bgr24',threads=1)
                road = Road(**info['road']) if info['road'] else None
                edges = SimpleNamespace(boundaries=[(*pair,False,False) for pair in info['boundaries']])
                draw_geometry(view,edges,link.lane.reference,road)
                text = f"{stats['mode']}    {sample.seconds:.3f}s    {info['lane']}    {label}"
                cv2.rectangle(view,(0,0),(view.shape[1],54),(25,25,25),-1)
                cv2.putText(view,text,(16,36),0,.85,(255,245,185),2,cv2.LINE_AA)
                if writer is None:
                    writer = VideoWriter(partial,sample)
                writer.write(av.VideoFrame.from_ndarray(view,format='bgr24'),sample)
                expected.append(stamp(sample))
    finally:
        if writer is not None:
            writer.close()
    stats['timing'] = verify(partial,expected)
    with csv_path.open(encoding='utf-8') as f:
        for row,sample in zip(csv.DictReader(f),read_video(partial),strict=True):
            if int(row['frame']) != sample.index or abs(float(row['time'])-sample.seconds)>1e-6:
                raise ValueError('CSV alignment failed')
    partial.rename(directory/'overlay.mp4')
    csv_path.rename(directory/'commands.csv')
    (directory/'race.json').write_text(json.dumps(stats,indent=2),encoding='utf-8')
    print(json.dumps(stats,indent=2))
