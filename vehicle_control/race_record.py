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


def pulse_stats(sent, field, target, left_byte=112, cruise=138):
    packets = [(e[field], bytes.fromhex(e['packet_hex'])) for e in sent]
    turns = [i for i, (_, p) in enumerate(packets) if p[9] != 128]
    stats = dict(direction='left', target_ms=target, steering_packets=len(turns),
                 handoff_ms=None, centered_under_power=False)
    if turns:
        first, last = turns[0], turns[-1]
        if turns != list(range(first, last+1)) or any(
                packets[i][1][9:11] != bytes((left_byte, cruise)) for i in turns):
            raise ValueError('Unexpected steering calibration packets')
        if last+1 < len(packets):
            end, packet = packets[last+1]
            stats.update(handoff_ms=1000*(end-packets[first][0]),
                         centered_under_power=packet[9:11] == bytes((128, cruise)))
    return stats


def arc_stats(sent, field, steering_limit=.25, seconds=6, *, measurement=False):
    """Check each powered slot including interrupted arcs and the final center."""
    left_byte = 80 if measurement else {.25: 112, .375: 104}[steering_limit]
    cruise = 146 if measurement else 138
    groups = []
    index = 0
    stopped = False
    for i, event in enumerate(sent):
        turn, drive = bytes.fromhex(event['packet_hex'])[9:11]
        if drive == 128:
            if turn != 128:
                raise ValueError('Uncentered neutral')
            stopped |= index > 0
            continue
        left = index >= 20 and index % 10 != 9
        if stopped or index >= seconds * 20 or turn != (left_byte if left else 128) or (index >= 8 and drive != cruise):
            raise ValueError(f'Unexpected left arc packet at slot {index}')
        if left and index % 10 == 0:
            groups.append(pulse_stats(sent[i:i+10], field, 450, left_byte, cruise))
        index += 1
    return dict(direction='left', steering_percent=100*steering_limit, target_cycles=(seconds-1)*2, pulses=groups)


def stop_summary(events, active_packets):
    stop = next((e for e in events if 'since_pulse_ms' in e and not e['armed']), None)
    if stop:
        return stop['reason'], stop['since_pulse_ms']/1000
    if active_packets:
        return 'no confirmed local neutral handoff', None
    # No pulse means there is no pulse clock. Keep the disarming event
    # rather than replacing it with a later window shutdown.
    armed = False
    for event in events:
        if event.get('armed'):
            armed = True
        elif armed and event.get('armed') is False:
            return 'before drive: '+event['reason'], None
    return ('armed without drive' if armed else 'not armed'), None


def export(directory, log, link, physical):
    data = json.loads((directory/'capture.json').read_text())
    events = [json.loads(line) for line in log.read_text().splitlines()]
    field = 'tx_s' if physical else 'memory_s'
    sent = [e for e in events if field in e and e.get('transmitted') == physical]
    times = [e[field] for e in sent]
    if times != sorted(times):
        raise ValueError('Command timestamps out of order')
    stats = {}
    reason, active_s = stop_summary(events, link.active_packets)
    stats.update(mode='physical_live' if physical else 'memory', log=log.name,
                 stop=reason, active_s=active_s,
                 active_commands=link.active_packets, duration_limit=link.limit_s,
                 start_s=link.lane.counter.start-link.lane.origin if link.lane.counter.start is not None else None,
                 hardware_confirmed=False)
    manual = getattr(link,'manual_drive',None) is not None
    if manual:
        stats.update(driver='keyboard',competitive=False,duration_limit=None)
    elif link.profile in ('LEFT ARC','MEASURE LEFT'):
        stats['profile'] = link.profile
        stats['calibration'] = arc_stats(sent, field, link.steering_limit, link.limit_s,
                                         measurement=link.profile=='MEASURE LEFT')
    elif hasattr(link, 'pulse_ms'):
        stats['calibration'] = pulse_stats(sent, field, link.pulse_ms)
    else:
        stats.update(link.lane.counter.stats(), score_requires_review=True)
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
                    if manual:
                        keys = '+'.join(sent[index].get('keys',())).upper()
                        label = f"{keys or 'IDLE'}    {label}"
                if manual:
                    label = 'MANUAL   '+label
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
