"""Stationary iPhone observations. Read-only packet analysis, never a sender."""

import argparse
from collections import Counter
from itertools import groupby
import json
from pathlib import Path

from vehicle_control.model import NEUTRAL, VehicleCommand
from vehicle_control.protocol import MOTOR_STEPS, encode_motor
from vehicle_control.transport import CAR_ENDPOINT, MOTOR_PULSE_S
from . import ROOT, RUNS, check_private
from .analyze import inventory, rate, rows
from .pc import inspect, latest


IDLE = encode_motor(NEUTRAL, 1)
PROJECT = {encode_motor(VehicleCommand(0, step / 10), step): step for step in MOTOR_STEPS}
OUTCOMES = ('forward', 'reverse', 'none', 'unclear')


def is_neutral_frame(frame):
    """After car_frame filtering, check the outgoing IPv4 UDP payload before prompting."""
    ip = frame[14:]
    offset = (ip[0] & 15) * 4
    return (ip[9] == 17 and not int.from_bytes(ip[6:8], 'big') & 0x3fff
            and int.from_bytes(ip[offset+2:offset+4], 'big') == CAR_ENDPOINT[1]
            and ip[offset+8:] == IDLE)


def throttle(data):
    # Interpret the measured app layout even outside the PC's permitted motor range.
    if (len(data) != 16 or data[:9] != IDLE[:9] or data[11:14] != IDLE[11:14]
            or data[15] != IDLE[15] or data[14] != data[9] ^ data[10] ^ data[11]):
        return None
    return data[10]


def summarize(packets, attempts=None, outcome=None):
    """Associate the observed final gesture only when the operator stopped at rotation."""
    if not packets:
        raise ValueError('No control traffic.')
    stamps = [p.us for p in packets]
    values = [throttle(p.data) for p in packets]
    issues = []
    if None in values:
        issues.append('Unknown layout or invalid checksum. Review timeline.')
    if any(v is not None and p.data[9] != 128 for p, v in zip(packets, values)):
        issues.append('Steering changed. Motor input was not isolated.')
    if len({p.source for p in packets}) != 1:
        issues.append('Multiple control sources.')
    if any(b <= a for a, b in zip(stamps, stamps[1:])):
        issues.append('Repeated or decreasing capture timestamps.')
    if values[0] != 128 or values[-1] != 128:
        issues.append('Missing initial or final neutral.')
    bursts = []
    i = 0
    for active, group in groupby(values, lambda v: v is not None and v != 128):
        sequence = list(group)
        start = i
        i += len(sequence)
        if not active:
            continue
        end = i
        while end < len(values) and values[end] == 128:
            end += 1
        offsets = [v - 128 for v in sequence]
        sign = 'above' if min(offsets) > 0 else 'below' if max(offsets) < 0 else 'mixed'
        if sign == 'mixed':
            issues.append('Throttle crossed center without neutral.')
        bursts.append(dict(start_ms=(stamps[start]-stamps[0])/1000,
                           packets=len(sequence), levels=[(v, len(list(g))) for v, g in groupby(sequence)],
                           relative_to_128=sign, timing=rate(stamps[start:i]),
                           to_neutral_ms=(stamps[i]-stamps[start])/1000 if end > i else None,
                           neutral_packets_after=end-i,
                           exact_pc_packets=sum(p.data in PROJECT for p in packets[start:i])))
    if not bursts:
        issues.append('No non-neutral throttle observed.')
    if attempts is not None and attempts != len(bursts):
        issues.append('Observed gesture count differs from the capture.')
    if len({b['relative_to_128'] for b in bursts}) > 1:
        issues.append('Forward-only gestures produced inconsistent signs.')
    candidate = None
    if not issues and outcome == 'forward' and attempts == len(bursts):
        levels = [b['levels'] for b in bursts]
        if all(len(level) == 1 for level in levels):
            codes = [level[0][0] for level in levels]
            if all(abs(a-128) < abs(b-128) for a, b in zip(codes, codes[1:])):
                candidate = codes[-1]
        if candidate is None:
            issues.append('Variable or non-increasing input. Onset byte unresolved.')
    return dict(packets=len(packets), timing=rate(stamps), throttle_counts=Counter(map(str, values)),
                source_ports=sorted({p.source[1] for p in packets}),
                pc_single_packet_target_ms=MOTOR_PULSE_S*1000, pc_neutral_attempts=3,
                attempts=attempts, observed_final_rotation=outcome,
                first_tested_forward_rotation_byte=candidate, issues=issues, bursts=bursts)


def analyze(path, attempts=None, outcome=None):
    path = check_private(path)
    if path.name != 'propulsion.pcapng' or not path.is_file():
        raise ValueError('Select a completed propulsion.pcapng under runs/.')
    with path.with_suffix('.timeline.csv').open('w', encoding='utf-8', newline='') as timeline:
        inventory(rows(path), timeline)
    packets, startup = inspect(rows(path))
    result = summarize(packets, attempts, outcome)
    result['startup'] = startup
    output = path.with_suffix('.observed.json' if outcome else '.analysis.json')
    output.write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print('Private report:', output.relative_to(ROOT))
    print('Control Hz:', result['timing'].get('hz'), 'PC: one pulse then three neutral attempts.')
    for number, burst in enumerate(result['bursts'], 1):
        print(number, 'byte/count:', burst['levels'], 'Hz:', burst['timing'].get('hz'),
              'ms to neutral:', burst['to_neutral_ms'], 'neutral packets:', burst['neutral_packets_after'],
              'exact PC matches:', burst['exact_pc_packets'], '/', burst['packets'])
    for issue in result['issues']:
        print('Review:', issue)
    print('First tested byte with observed forward rotation:',
          result['first_tested_forward_rotation_byte'] or 'unresolved')
    return result


def finish(path):
    print('Capture ended. Release controls and power off the vehicle before entering observations.')
    print('Saved:', path.relative_to(ROOT))
    try:
        answer = input('Number of forward taps and final wheel motion (forward/reverse/none/unclear), '
                       'e.g. "2 forward". Enter to skip: ').lower().split()
    except EOFError:
        answer = []
    if len(answer) == 2 and answer[0].isascii() and answer[0].isdigit() and answer[1] in OUTCOMES:
        analyze(path, int(answer[0]), answer[1])
    else:
        print('No observation linked.')
        analyze(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', nargs='?', type=Path)
    parser.add_argument('--attempts', type=int)
    parser.add_argument('--outcome', choices=OUTCOMES)
    args = parser.parse_args()
    if (args.attempts is None) != (args.outcome is None) or (args.attempts is not None and args.attempts < 0):
        parser.error('Supply a nonnegative --attempts count and --outcome together.')
    try:
        analyze(args.capture or latest(RUNS.glob('*/propulsion.pcapng')), args.attempts, args.outcome)
    except (OSError, RuntimeError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
