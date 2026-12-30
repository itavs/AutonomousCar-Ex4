"""Offline Stage B evidence. Read decisions and compare bytes without opening a socket."""

import argparse
from collections import Counter
from dataclasses import dataclass
from itertools import groupby, pairwise
import json
from pathlib import Path
from statistics import median

from .model import VehicleCommand, number
from .protocol import (APP_PROFILE, CALIBRATION_LEVELS, DEFAULT_PROFILE, PACKET_PROFILES, STEERING_LEVELS,
                       STEERING_STEP, encode, validate)
from .refresh import LIMIT_S
from .transport import check_endpoints


# Golden outputs of naomital/my-car-control e1d820c, build_packet(turn, 128).
# Independent of the project encoder, including the checksum and fixed bytes.
VECTORS = {
    'left': bytes.fromhex('ca47d50000000000667c808000007c99'),
    'center': bytes.fromhex('ca47d500000000006680808000008099'),
    'right': bytes.fromhex('ca47d500000000006684808000008499'),
}
VECTORS_BY_LEVEL = {
    .0625: VECTORS,
    .125: dict(left=bytes.fromhex('ca47d500000000006678808000007899'),
               center=VECTORS['center'], right=bytes.fromhex('ca47d500000000006688808000008899')),
    .25: dict(left=bytes.fromhex('ca47d500000000006670808000007099'),
              center=VECTORS['center'], right=bytes.fromhex('ca47d500000000006690808000009099')),
}
for limit, left, right in ((.375, 104, 152), (.5, 96, 160), (.6, 90, 166), (1., 0, 255)):
    VECTORS_BY_LEVEL[limit] = {
        name: bytes.fromhex(f'ca47d5000000000066{turn:02x}80800000{turn:02x}99')
        for name, turn in [('left', left), ('center', 128), ('right', right)]
    }


def compare(direction, payload, level=STEERING_STEP, packet_profile=DEFAULT_PROFILE):
    expected = VECTORS_BY_LEVEL[level][direction]
    if packet_profile == APP_PROFILE:
        expected = expected[:4] + b'\x08' + expected[5:]
    if len(payload) != len(expected):
        raise ValueError(f'Expected 16 bytes, got {len(payload)}')
    differences = [f'[{i}] {actual:02x} expected {target:02x}'
                   for i, (actual, target) in enumerate(zip(payload, expected)) if actual != target]
    if differences:
        raise ValueError(f'{direction} mismatch at ' + ', '.join(differences))
    validate(payload, steering_only=True, steering_limit=level, packet_profile=packet_profile)


@dataclass(frozen=True)
class Handoff:
    time: float
    direction: str
    reason: str
    packet_hex: str | None = None
    packet_profile: str = DEFAULT_PROFILE


def read_trial(path):
    return load_trial(path)[1]


def load_trial(path):
    rows = [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]
    if len(rows) < 3 or rows[0]['mode'] != 'UDP / STEERING' or rows[1]['max_throttle'] != 0:
        raise ValueError('Expected a Stage B steering log with decisions')
    accepted = []
    profile = rows[1].get('profile')
    refresh = profile in ('B.2', 'B.3', 'B.4', 'B.5', 'B.6')
    selectable = profile in ('B.4', 'B.5', 'B.6')
    wire = rows[1].get('packet_profile', None if selectable else DEFAULT_PROFILE)
    if wire not in PACKET_PROFILES or (not selectable and wire != DEFAULT_PROFILE):
        raise ValueError('Missing or invalid packet profile')
    level = rows[1].get('max_steering', STEERING_STEP)
    if profile in ('B.5', 'B.6'):
        allowed = CALIBRATION_LEVELS.values() if profile == 'B.6' else (.125,)
        if wire != APP_PROFILE or level not in allowed:
            raise ValueError('Unexpected calibration or packet profile')
        check_endpoints(rows[1]['local_endpoint'], rows[1]['remote_endpoint'])
    if profile in ('B.3', 'B.4', 'B.5', 'B.6'):
        if ((profile != 'B.6' and level not in STEERING_LEVELS.values())
                or rows[0]['config']['max_steering'] != level):
            raise ValueError(f'Inconsistent Stage {profile} calibration level')
    elif profile not in (None, 'B.2') or level != STEERING_STEP:
        raise ValueError('Unsupported trial profile or steering limit')
    directions = {-level: 'left', 0: 'center', level: 'right'}
    last = 0
    for line, row in enumerate(rows[2:], 3):
        time = row['time_s']
        if not number(time) or time < last:
            raise ValueError(f'Line {line}: invalid or decreasing time')
        last = time
        demand = VehicleCommand(**row['validated'])
        if demand.throttle or demand.steering not in directions:
            raise ValueError(f'Line {line}: outside Stage B keyboard profile')
        direction = directions[demand.steering]
        if direction != 'center' and row['armed'] is not True:
            raise ValueError(f'Line {line}: disarmed steering')
        if row['handoff'] == 'idle' and row['transmitted'] is False and direction == 'center':
            continue
        if row['handoff'] != 'accepted' or row['transmitted'] is not True or row['failed_demand'] is not None:
            raise ValueError(f'Line {line}: {row["handoff"]}, inspect failure or fallback separately')
        if refresh:
            payload = bytes.fromhex(row['packet_hex'])
            stamp = row['tx_s']
            interval = row['interval_ms']
            if not number(stamp) or not 0 <= stamp <= time:
                raise ValueError(f'Line {line}: invalid transmission timestamp')
            if accepted:
                delta = 1000 * (stamp - accepted[-1].time)
                if delta < 0 or not number(interval) or abs(delta - interval) > 1e-5:
                    raise ValueError(f'Line {line}: inconsistent transmission interval')
            elif interval is not None:
                raise ValueError(f'Line {line}: first transmission must have no interval')
        else:
            stamp = time
            payload = encode(demand, steering_only=True)
        compare(direction, payload, level, wire)
        accepted.append(Handoff(stamp, direction, row['reason'], payload.hex(' ') if refresh else None, wire))
    return rows[1], accepted


def describe(events):
    if not events:
        return ['No accepted transmissions']
    start = events[0].time
    span = events[-1].time - start
    counts = Counter(e.direction for e in events)
    lines = [f'{len(events)} local accepts over {span:.3f} s, '
             f'left={counts["left"]} center={counts["center"]} right={counts["right"]}, '
             f'last={events[-1].reason}']
    if events[-1].reason in ('armed', 'manual'):
        lines.append('Partial trial: no terminal handoff observed')
    if span:
        gaps = [(b.time - a.time) * 1000 for a, b in pairwise(events)]
        lines.append(f'{len(gaps)/span:.2f} Hz overall, median gap {median(gaps):.1f} ms, '
                     f'max gap {max(gaps):.1f} ms')
    index = 0
    for direction, group in groupby(events, key=lambda e: e.direction):
        batch = list(group)
        index += len(batch)
        if direction == 'center':
            continue
        first = batch[0].time
        duration = 'unknown (no following neutral)'
        if index < len(events) and events[index].direction == 'center':
            elapsed = events[index].time - first
            duration = f'{1000 * elapsed:.1f} ms'
            if batch[0].packet_hex and elapsed > LIMIT_S:
                duration += ' WARNING: over hold limit'
        if batch[0].packet_hex:
            turn = bytes.fromhex(batch[0].packet_hex)[9]
            duration += f', steer={turn} (0x{turn:02X}, {abs(turn - 128)/(128 if turn == 0 else 127 if turn == 255 else 64):.2%})'
        if batch[0].packet_hex and len(batch) > 1:
            spacing = 1000 * (batch[-1].time - first) / (len(batch) - 1)
            duration += f', mean refresh interval {spacing:.2f} ms'
        lines.append(f'  +{first-start:.3f} s {direction} x{len(batch)} to neutral: {duration}')
    return lines


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--log', type=Path, help='Inspect one recorded Stage B JSONL file')
    mode.add_argument('--all', action='store_true', help='Include earlier local trials')
    parser.add_argument('--packets', action='store_true', help='List recorded refresh handoffs')
    levels = STEERING_LEVELS | CALIBRATION_LEVELS
    parser.add_argument('--steering-percent', choices=levels, help='Level for --compare only')
    parser.add_argument('--packet-profile', choices=PACKET_PROFILES, help='Profile for --compare only')
    mode.add_argument('--compare', nargs=2, metavar=('DIRECTION', 'HEX'),
                      help='Check a UDP payload against left, center or right')
    args = parser.parse_args(argv)
    try:
        if args.compare:
            direction, payload = args.compare
            if direction not in VECTORS:
                parser.error('Expected left, center or right')
            wire = args.packet_profile or DEFAULT_PROFILE
            compare(direction, bytes.fromhex(payload), levels[args.steering_percent or '6.25'], wire)
            print(f'{direction}: all 16 bytes match the reference ({wire})')
            return
        if args.steering_percent or args.packet_profile:
            parser.error('Log analysis reads the recorded level and packet profile automatically.')
        paths = [args.log] if args.log else sorted(
            Path('runs/control').glob('udp-*.jsonl'), key=lambda p: p.stat().st_mtime_ns)
        if not paths:
            parser.error('No Stage B log under runs/control/')
        print('Local OS handoffs only. No vehicle feedback.')
        for path in paths if args.all else paths[-1:]:
            print(path.name)
            header, events = load_trial(path)
            if header.get('profile') in ('B.5', 'B.6'):
                local, remote = header['local_endpoint'], header['remote_endpoint']
                print(f'{header["profile"]} UDP local {local[0]}:{local[1]} -> remote {remote[0]}:{remote[1]}')
            if events and events[0].packet_hex:
                print(f'{events[0].packet_profile}: logged payloads and sendto return times verified')
                if args.packets:
                    for previous, event in zip([None] + events, events):
                        gap = '-' if previous is None else f'{1000*(event.time-previous.time):.3f}'
                        print(f'{event.time:10.6f} s  {gap:>8} ms  {event.packet_hex}')
            elif events:
                print('Legacy log: reconstructed bytes and decision timestamps only')
            print(*describe(events), sep='\n')
    except (ValueError, TypeError, OSError, KeyError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
