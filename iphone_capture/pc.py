"""Passive Windows capture and offline comparison. No vehicle client or replay."""

import argparse
from collections import Counter
from dataclasses import dataclass
from decimal import Decimal
from itertools import groupby, pairwise, zip_longest
import json
from pathlib import Path
import subprocess
import time
from uuid import UUID, uuid4

from vehicle_control.diagnose import load_trial
from vehicle_control.protocol import APP_PROFILE
from vehicle_control.transport import CAR_ENDPOINT, check_endpoints
from . import CAR, ROOT, RUNS, check_private
from .analyze import matching_profile, rate, rows, tshark


CONTROL = ROOT / 'runs' / 'control'
# Include the two observed startup channels, excluding the inbound video stream.
FILTER = ('ip and dst host 172.16.11.1 and '
          '(udp dst port 23458 or udp dst port 23459 or tcp dst port 23456)')
ADAPTER = """
$ErrorActionPreference = 'Stop'
$ips = Get-NetIPAddress -AddressFamily IPv4 | Where-Object { $_.IPAddress -like '172.16.11.*' -and $_.AddressState -eq 'Preferred' }
foreach ($ip in $ips) {
    $adapter = Get-NetAdapter -InterfaceIndex $ip.InterfaceIndex
    if ($adapter.Status -eq 'Up') { Write-Output "$($ip.IPAddress) $($adapter.InterfaceGuid)" }
}
"""


def adapter():
    result = subprocess.run(['powershell.exe', '-NoProfile', '-NonInteractive', '-Command', ADAPTER],
                            capture_output=True, check=True)
    lines = result.stdout.decode('ascii').splitlines()
    if len(lines) != 1:
        raise ValueError('Connect the PC to the vehicle Wi-Fi. Expected one vehicle-network adapter.')
    ip, guid = lines[0].split()
    check_endpoints((ip, CAR_ENDPOINT[1]), CAR_ENDPOINT)
    name = r'\Device\NPF_{' + str(UUID(guid)).upper() + '}'
    available = subprocess.check_output([tshark(), '-D']).decode('utf-8', 'replace')
    if name.lower() not in available.lower():
        raise ValueError('Vehicle adapter unavailable in TShark. Check Npcap permissions.')
    return ip, name


@dataclass(frozen=True)
class Packet:
    us: int
    source: tuple
    data: bytes


def inspect(source):
    packets, startup = [], []
    for row in source:
        _, timestamp, src, dst, proto, _, us, ud, _, td, _, udp, tcp = row
        if dst != CAR:
            continue
        stamp = int(Decimal(timestamp) * 1_000_000)
        if proto == '17' and ud == '23458':
            packets.append(Packet(stamp, (src, int(us)), bytes.fromhex(udp.replace(':', ''))))
        elif (proto == '17' and ud == '23459') or (proto == '6' and td == '23456'):
            data = bytes.fromhex((udp if proto == '17' else tcp).replace(':', ''))
            if data:
                startup.append((stamp, 'UDP 23459' if proto == '17' else 'TCP 23456', len(data)))
    if not packets:
        raise ValueError('No outgoing control packets found. Check the selected adapter and capture time.')
    initial = [dict(channel=channel, bytes=size, before_control_ms=(packets[0].us - t)/1000)
               for t, channel, size in startup if t < packets[0].us]
    return packets, initial


def metrics(packets):
    stamps = [p.us for p in packets]
    gap_at = max(range(1, len(stamps)), key=lambda i: stamps[i] - stamps[i-1], default=None)
    turns = [p.data[9] if len(p.data) == 16 else None for p in packets]
    bursts, gaps = [], []
    index = 0
    for side, group in groupby(turns, lambda t: 'unknown' if t is None else
                               'center' if t == 128 else 'above' if t > 128 else 'below'):
        values = list(group)
        first = index
        index += len(values)
        if side in ('center', 'unknown'):
            continue
        gaps.extend(b - a for a, b in pairwise(stamps[first:index]))
        duration = None
        if index < len(stamps) and turns[index] == 128:
            duration = (stamps[index] - stamps[first]) / 1000
        bursts.append(dict(side=side, count=len(values), start_ms=(stamps[first]-stamps[0])/1000,
                           through_neutral_ms=duration, low=min(values), high=max(values)))
    return dict(count=len(packets), timing=rate(stamps), turns=Counter(map(str, turns)),
                longest_gap_after_packet=gap_at,
                active_hz=round(1e6*len(gaps)/sum(gaps), 3) if gaps and min(gaps)>0 else None,
                source_ports=sorted({p.source[1] for p in packets}), bursts=bursts,
                neutral_throttle=sum(len(p.data)==16 and p.data[10]==128 for p in packets),
                valid_xor=sum(len(p.data)==16 and p.data[14]==p.data[9]^p.data[10]^p.data[11]
                              for p in packets),
                app_format=sum(matching_profile(p.data)==APP_PROFILE for p in packets))


def compare(phone, logged, captured=None):
    """Separate exact set membership from format equality at different turns."""
    reference = {p.data for p in phone}
    observed = logged if captured is None else captured
    counts = Counter(p.data in reference for p in observed)
    exact_turns = sum(p.data in reference and len(p.data) == 16 and p.data[9] != 128
                      for p in observed)
    result = dict(iphone=metrics(phone), log=metrics(logged),
                  comparison_source='log only' if captured is None else 'PC capture',
                  exact_phone_payloads=counts[True], exact_phone_turns=exact_turns,
                  absent_from_phone=counts[False])
    if captured is not None:
        mismatch = next((i for i, (a, b) in enumerate(zip_longest(logged, captured), 1)
                         if not a or not b or a.data != b.data or a.source != b.source), None)
        result.update(pc=metrics(captured), first_log_mismatch=mismatch)
        if mismatch is None:
            result['max_relative_timing_difference_ms'] = max(
                abs((a.us-logged[0].us) - (b.us-captured[0].us)) for a, b in zip(logged, captured)) / 1000
    return result


def issues(result):
    reference = result['iphone']
    if reference['app_format'] != reference['count'] or reference['source_ports'] != [23458]:
        yield 'Check iPhone reference profile and source port.'
    if result.get('first_log_mismatch') is not None:
        yield (f"First observable PC/log sequence or source mismatch at packet {result['first_log_mismatch']}. "
               "Identical payloads can hide an earlier omission. Check packet counts and gaps.")
    for name in ('log', 'pc'):
        if name not in result:
            continue
        item = result[name]
        if item['app_format'] != item['count'] or item['source_ports'] != [23458]:
            yield f'{name}: unexpected packet format or source port.'
        if not item['bursts']:
            yield f'{name}: no steering activation to assess.'
        if item['timing'].get('backward_timestamps'):
            yield f'{name}: timestamps out of order.'
        for index, burst in enumerate(item['bursts'], 1):
            duration = burst['through_neutral_ms']
            if duration is None or duration > 500:
                yield f'{name}: activation {index} missing neutral within 500 ms.'


def capture():
    ip, interface = adapter()
    directory = check_private(CONTROL / ('pc-' + uuid4().hex[:10]))
    directory.mkdir(parents=True)
    partial = directory / 'partial.pcapng'
    before = set(CONTROL.glob('udp-*.jsonl'))
    print('Listening on', ip, 'for 60 seconds. Output:', directory.relative_to(ROOT), flush=True)
    cmd = [tshark(), '-n', '-p', '-i', interface, '-f', FILTER,
           '-a', 'duration:60', '-F', 'pcapng', '-w', str(partial)]
    with subprocess.Popen(cmd) as proc:
        try:
            while proc.poll() is None and not partial.exists():
                time.sleep(.05)
            if proc.poll() is None:
                print('READY - run one supervised trial in the other terminal.', flush=True)
            if proc.wait():
                raise RuntimeError('TShark capture failed. Inspect the adapter and Npcap permissions.')
        except BaseException:
            if proc.poll() is None:
                proc.terminate()
            raise
    path = partial.rename(directory / 'pc.pcapng')
    logs = set(CONTROL.glob('udp-*.jsonl')) - before
    if len(logs) != 1:
        raise ValueError('Expected one new trial. Use --pc and --log after the trial ends.')
    return path, logs.pop()


def latest(paths):
    path = max(paths, key=lambda p: p.stat().st_mtime_ns, default=None)
    if not path:
        raise ValueError('Missing reference capture or UDP trial log.')
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--capture', action='store_true', help='Listen for one supervised trial')
    modes.add_argument('--pc', type=Path, help='Analyze a saved PC capture')
    parser.add_argument('--log', type=Path)
    parser.add_argument('--phone', type=Path)
    args = parser.parse_args()
    if args.capture and args.log or args.pc and not args.log:
        parser.error('Provide --log only for offline use and always with --pc.')
    try:
        phone_path = check_private(args.phone or latest(RUNS.glob('*/car.pcapng')))
        phone, startup = inspect(rows(phone_path))
        if args.capture:
            args.pc, args.log = capture()
        log = check_private(args.log or latest(CONTROL.glob('udp-*.jsonl')))
        header, events = load_trial(log)
        if header['profile'] not in ('B.5', 'B.6') or not events or events[-1].reason in (
                'armed', 'manual', 'release', 'hold limit', 'release required'):
            raise ValueError('Expected one completed bound trial. Retry offline after the trial ends.')
        logged = [Packet(round(e.time*1e6), tuple(header['local_endpoint']), bytes.fromhex(e.packet_hex))
                  for e in events]
        pc, pc_startup = inspect(rows(check_private(args.pc))) if args.pc else (None, None)
        result = compare(phone, logged, pc)
        result.update(iphone_startup=startup, pc_startup=pc_startup, log_file=log.name,
                      phone_run=phone_path.parent.name)
        result['issues'] = list(issues(result))
        target = args.pc or log
        output = check_private(target.with_suffix('.comparison.json'))
        output.write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
        print('Local comparison:', output.relative_to(ROOT))
        for key in ('iphone', 'log', 'pc'):
            if key in result:
                item = result[key]
                print(key, item['count'], 'packets, app format:', item['app_format'],
                      'active Hz:', item['active_hz'], 'source ports:', item['source_ports'])
                if item['longest_gap_after_packet'] is not None:
                    print('Longest gap:', item['timing']['max_gap_ms'], 'ms after packet',
                          item['longest_gap_after_packet'])
        print(result['comparison_source'], 'exact iPhone payloads:', result['exact_phone_payloads'],
              'including turns:', result['exact_phone_turns'])
        if result['issues']:
            parser.error(' '.join(result['issues']))
        if pc:
            print('PC/log order, bytes and endpoints match. Vehicle delivery is unconfirmed.')
        else:
            print('Log only. No PC transmission capture checked.')
    except (OSError, ValueError, RuntimeError, KeyError, subprocess.SubprocessError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
