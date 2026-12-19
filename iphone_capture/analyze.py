"""Offline, two-way TShark inventory and candidate encoder comparison."""

import argparse
from collections import Counter, defaultdict
import csv
from decimal import Decimal
import json
import os
from pathlib import Path
import shutil
from statistics import median
import subprocess

from vehicle_control.model import VehicleCommand
from vehicle_control.protocol import PACKET_PROFILES, STEERING_LEVELS, encode
from vehicle_control.refresh import PERIOD_S
from vehicle_control.transport import LinkConfig
from . import CAR, ROOT, RUNS, check_private


def tshark():
    default = Path(os.environ.get('ProgramFiles', 'C:/Program Files')) / 'Wireshark' / 'tshark.exe'
    executable = str(default) if default.is_file() else shutil.which('tshark')
    if not executable:
        raise RuntimeError('TShark not found. Add its directory to PATH.')
    return executable


# Reference bytes only. The capture and flow inventory have no port/format constraint.
EXPECTED = {encode(VehicleCommand(sign * limit, 0), steering_only=True, steering_limit=limit):
            ('center' if not sign else f'{sign * limit:+.2%}')
            for limit in STEERING_LEVELS.values() for sign in (-1, 0, 1)}
CENTER = encode(VehicleCommand(), steering_only=True)
REFERENCE_PORT = LinkConfig().port
FIELDS = ('frame.number', 'frame.time_epoch', 'ip.src', 'ip.dst', 'ip.proto', 'ip.len',
          'udp.srcport', 'udp.dstport', 'tcp.srcport', 'tcp.dstport', 'tcp.flags',
          'udp.payload', 'tcp.payload')


def matching_profile(payload):
    """Re-encode only the observed steering input. Never borrow header, drive or checksum."""
    if len(payload) != 16 or abs(payload[9] - 128) > 64:
        return None
    demand = VehicleCommand((payload[9] - 128) / 64, 0)
    for profile in PACKET_PROFILES:
        # Full reference range for offline comparison only. No transport is created.
        if encode(demand, steering_only=False, packet_profile=profile) == payload:
            return profile
    return None


def compare(payload):
    """Hypothesis only. Report discrepancies rather than forcing a classification."""
    if len(payload) != len(CENTER):
        return {}
    diff = [i for i in range(16) if i not in (9, 10, 14) and payload[i] != CENTER[i]]
    return dict(packet_profile=matching_profile(payload), match=EXPECTED.get(payload, 'unmatched'),
                steering=payload[9], throttle=payload[10],
                checksum=payload[14], xor_ok=payload[14] == payload[9] ^ payload[10] ^ payload[11],
                fixed_mismatches=' '.join(map(str, diff)))


def rows(path):
    args = [tshark(), '-n', '-r', str(path), '-Y', f'ip.addr == {CAR}',
            '-T', 'fields', '-E', 'occurrence=f']
    for field in FIELDS:
        args.extend(['-e', field])
    with subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                          text=True, encoding='utf-8') as proc:
        try:
            for line in proc.stdout:
                yield line.rstrip('\r\n').split('\t')
        finally:
            proc.stdout.close()
        if proc.wait():
            raise RuntimeError('TShark failed. Check the capture and TShark installation.')


def rate(stamps):
    if len(stamps) < 2:
        return {}
    gaps = [b - a for a, b in zip(stamps, stamps[1:])]
    duration = stamps[-1] - stamps[0]
    return dict(hz=round(len(gaps) * 1e6 / duration, 3) if duration > 0 and min(gaps) >= 0 else None,
                median_gap_ms=median(gaps) / 1000, max_gap_ms=max(gaps) / 1000,
                backward_timestamps=sum(g < 0 for g in gaps))


def variant(payload, analysis):
    """One changed fixed byte, with every other byte checked at the observed turn."""
    offsets = analysis['fixed_mismatches'].split()
    turn = analysis['steering'] - 128
    if len(offsets) != 1 or abs(turn) > 64 or analysis['throttle'] != 128:
        return None
    # Compare against the full reference envelope offline, keeping propulsion neutral.
    reference = encode(VehicleCommand(turn / 64, 0), steering_only=False)
    index = int(offsets[0])
    if payload[:index] != reference[:index] or payload[index+1:] != reference[index+1:]:
        return None
    return f'byte[{index}] observed 0x{payload[index]:02X}, expected 0x{reference[index]:02X}'


def record_variant(stats, key, row, stamp):
    data = stats.setdefault('variants', {}).setdefault(
        key, dict(times=[], first_frame=row['frame'], steering=Counter(), segments=[]))
    data['times'].append(stamp)
    turn = row['steering']
    data['steering'][turn] += 1
    segments = data['segments']
    side = 'center' if turn == 128 else 'above' if turn > 128 else 'below'
    if not segments or segments[-1]['side'] != side:
        if segments:
            segments[-1]['to_next_ms'] = round(row['relative_ms'] - segments[-1]['start_ms'], 3)
        segments.append(dict(side=side, start_ms=row['relative_ms'], packets=0))
    segments[-1]['packets'] += 1


def inventory(packets, stream):
    columns = ['frame', 'relative_ms', 'flow', 'ip_bytes', 'tcp_flags', 'payload_bytes',
               'match', 'steering', 'throttle', 'checksum', 'xor_ok', 'fixed_mismatches', 'variant',
               'packet_profile']
    out = csv.DictWriter(stream, fieldnames=columns)
    out.writeheader()
    flows = defaultdict(lambda: dict(times=[], exact=[], layout=[], sizes=Counter(), matches=Counter(),
                                     steering=Counter(), throttle=Counter(), xor_ok=Counter()))
    initial = []
    start = first_match = first_candidate = first_profile_match = None
    before = Counter()
    for frame, timestamp, src, dst, protocol, size, us, ud, ts, td, flags, udp, tcp in packets:
        if CAR not in (src, dst):
            continue
        stamp = int(Decimal(timestamp) * 1_000_000)
        if start is None:
            start = stamp
        outgoing = dst == CAR
        kind = {'6': 'TCP', '17': 'UDP'}.get(protocol, 'IP-' + protocol)
        # An ICMP error may quote transport fields belonging to a different packet.
        local, remote = (us, ud) if protocol == '17' else (ts, td) if protocol == '6' else ('', '')
        local, remote = local or '?', remote or '?'
        if not outgoing:
            local, remote = remote, local
        flow = f'{kind} {"out" if outgoing else "in"} phone:{local} car:{remote}'
        # Transport payloads are segments/datagrams, never presumed to be complete commands.
        raw = udp if protocol == '17' else tcp if protocol == '6' else ''
        payload = bytes.fromhex(raw.replace(':', ''))
        analysis = compare(payload)
        row = dict(frame=int(frame), relative_ms=(stamp - start) / 1000, flow=flow,
                   ip_bytes=int(size), tcp_flags=flags,
                   payload_bytes=len(payload) if local != '?' else None, **analysis)
        if analysis:
            row['variant'] = variant(payload, analysis)
        out.writerow(row)
        if len(initial) < 20:
            initial.append(row)
        stats = flows[flow]
        stats['project_destination'] = outgoing and kind == 'UDP' and remote == str(REFERENCE_PORT)
        stats['times'].append(stamp)
        stats['sizes'][int(size)] += 1
        if analysis:
            stats['matches'][analysis['match']] += 1
            if analysis['packet_profile']:
                stats.setdefault('profile_matches', Counter())[analysis['packet_profile']] += 1
                if outgoing and first_profile_match is None:
                    first_profile_match = row
            if row['variant']:
                record_variant(stats, row['variant'], row, stamp)
            if not analysis['fixed_mismatches']:
                stats['layout'].append(stamp)
                for field in ('steering', 'throttle', 'xor_ok'):
                    stats[field][analysis[field]] += 1
                if outgoing and first_candidate is None:
                    first_candidate = row
            if payload in EXPECTED:
                stats['exact'].append(stamp)
                if outgoing and first_match is None:
                    first_match = row
        if first_candidate is None:
            before[flow] += 1
    if not flows:
        raise ValueError('No IPv4 packets involving the car.')
    for stats in flows.values():
        for data in stats.get('variants', {}).values():
            stamps = data.pop('times')
            data.update(packets=len(stamps), timing=rate(stamps))
        times, exact = stats.pop('times'), stats.pop('exact')
        layout = stats.pop('layout')
        stats.update(packets=len(times), first_ms=(times[0] - start) / 1000,
                     layout_packets=len(layout), layout_timing=rate(layout),
                     all_packets=rate(times), exact_packets=len(exact), exact_timing=rate(exact),
                     common_ip_lengths=stats.pop('sizes').most_common(8))
    return dict(target=CAR, reference_udp_port=REFERENCE_PORT, reference_refresh_hz=1/PERIOD_S,
                first_packets=initial, first_outgoing_profile_match=first_profile_match,
                before_first_outgoing_layout=before,
                first_outgoing_layout=first_candidate,
                first_layout_is_center=first_candidate['match'] == 'center' if first_candidate else None,
                first_outgoing_encoder_match=first_match, flows=flows)


def report(path):
    path = check_private(path)
    if path.suffix.lower() != '.pcapng' or not path.is_file():
        raise ValueError('Select an existing .pcapng under runs/.')
    timeline = path.with_suffix('.timeline.csv')
    summary = path.with_suffix('.summary.json')
    with timeline.open('w', encoding='utf-8', newline='') as output:
        result = inventory(rows(path), output)
    summary.write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print('Local files:', path.relative_to(ROOT), timeline.name, summary.name)
    print('Project reference: UDP', result['reference_udp_port'], 'refresh Hz:',
          result['reference_refresh_hz'], 'first outgoing layout centered:',
          result['first_layout_is_center'])
    for name, stats in result['flows'].items():
        print(name, 'packets:', stats['packets'], 'full byte matches at observed steering:',
              dict(stats.get('profile_matches', {})), 'flow Hz:', stats['all_packets'].get('hz', 'n/a'))
        if stats['layout_packets']:
            print('  Layout Hz:', stats['layout_timing'].get('hz', 'n/a'),
                  'steering:', stats['steering'].most_common(12),
                  'throttle:', stats['throttle'].most_common(12), 'XOR:', dict(stats['xor_ok']))
        for key, data in stats.get('variants', {}).items():
            print('  Candidate only:', key, 'packets:', data['packets'], 'Hz:',
                  data['timing'].get('hz'), 'steering:', data['steering'].most_common(6))
    if result['first_outgoing_profile_match'] is None:
        print('No exact outgoing match. Inspect the timeline before drawing protocol conclusions.')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', nargs='?', type=Path)
    args = parser.parse_args()
    try:
        if args.capture:
            path = args.capture
        else:
            path = max(RUNS.glob('*/car.pcapng'), key=lambda p: p.stat().st_mtime_ns, default=None)
            if path is None:
                parser.error('No completed capture. Supply a .pcapng under runs/.')
        report(path)
    except (RuntimeError, ValueError, OSError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
