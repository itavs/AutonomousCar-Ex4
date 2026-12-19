"""Offline comparison with the owner's third iPhone tap. Never replay a capture."""

import argparse
import json
from pathlib import Path

from vehicle_control.control import SafetyController
from vehicle_control.model import VehicleConfig
from vehicle_control.protocol import IPHONE_THROTTLE, MOTOR_STEPS
from vehicle_control.transport import MotorConfig, MotorTransport
from . import RUNS, check_private
from .analyze import rate, rows
from .pc import inspect, latest
from .propulsion import IDLE, PROJECT, throttle


def reference(capture):
    packets, _ = inspect(rows(check_private(capture)))
    values = [throttle(p.data) for p in packets]
    starts = [i for i in range(1, len(values)) if values[i-1] == 128 and values[i] != 128]
    if len(starts) != 4:
        raise ValueError('Select the verified four-tap iPhone capture.')
    i = starts[2]
    burst = packets[i:i+9]
    if (values[i:i+9] != [131,131,131,138,143,146,146,146,128]
            or any(p.data[9] != 128 or p.source != burst[0].source for p in burst)):
        raise ValueError('Third tap differs from the verified reference.')
    return [(p.us, p.data) for p in burst]


def dry_run(step):
    """Synthetic held W samples on a virtual clock, with the real memory transport."""
    now = 0.
    config = MotorConfig.iphone() if step is None else MotorConfig(step=step, periodic=True)
    link = MotorTransport(config, clock=lambda: now)
    link.open()
    controller = SafetyController(link, VehicleConfig(max_throttle=link.max_demand),
                                  trial_seconds=15, clock=lambda: now)
    events = []
    try:
        controller.arm(focused=True, keys=set())
        for ms in range(0, 411, 5):
            now = ms/1000
            previous = link.accepted
            controller.manual({'w'}, focused=True)
            if previous != link.accepted:
                events.append((ms*1000, link.last_packet))
            if not controller.armed:
                break
    finally:
        controller.shutdown()
    return events


def read_log(path):
    header, config, *events = map(json.loads, check_private(path).read_text(encoding='utf-8').splitlines())
    sequence = config['profile'] == 'C.3' and config.get('throttle_bytes') == list(IPHONE_THROTTLE)
    fixed = config['profile'] == 'C.2' and config['step'] in MOTOR_STEPS
    if header['mode'] != 'MOTOR / UDP' or not (sequence or fixed) or config['max_steering'] != 0:
        raise ValueError('Expected a C.2 or C.3 motor log.')
    samples = []
    for event in events:
        if event['failed_demand'] is not None or event['handoff'] not in ('accepted', 'idle'):
            raise ValueError('Failed handoff. Inspect the log before another trial.')
        if not event['transmitted']:
            if event['handoff'] != 'idle':
                raise ValueError('Missing handoff evidence.')
            continue
        data = bytes.fromhex(event['packet_hex'])
        if data != IDLE:
            if sequence:
                valid = (len(samples) < 8 and throttle(data) == IPHONE_THROTTLE[len(samples)]
                         and data[9] == 128)
            else:
                valid = PROJECT.get(data) == config['step']
            if not event['armed'] or not valid:
                raise ValueError('Unexpected throttle, steering or packet format.')
        if data != IDLE or samples:
            samples.append((round(event['tx_s']*1e6), data))
    if not 4 <= len(samples) <= 11 or any(data == IDLE for _, data in samples[:-3]):
        raise ValueError('Expected one activation with 1-8 active packets.')
    if ([data for _, data in samples[-3:]] != [IDLE]*3 or events[-1]['armed']
            or any(b[0] < a[0] for a, b in zip(samples, samples[1:]))):
        raise ValueError('Check neutral return, disarming and timestamps.')
    return samples[:-2]


def describe(name, events):
    stamps = [t for t, _ in events]
    if not events or events[-1][1] != IDLE:
        raise ValueError('Missing neutral.')
    elapsed = (stamps[-1]-stamps[0])/1000
    print(name, 'throttle:', [data[10] for _, data in events],
          'active Hz:', rate(stamps[:-1]).get('hz'), 'ms to neutral:', elapsed)
    return elapsed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--step', type=int, choices=MOTOR_STEPS, help='Virtual time, no network')
    mode.add_argument('--iphone-sequence', action='store_true', help='C.3 virtual clock, no network')
    mode.add_argument('--log', type=Path, help='Completed local C.2 or C.3 log')
    args = parser.parse_args()
    try:
        phone = reference(args.capture or latest(RUNS.glob('*/propulsion.pcapng')))
        local = read_log(args.log) if args.log else dry_run(args.step)
        describe('iPhone tap 3', phone)
        elapsed = describe('OS handoffs' if args.log else 'Virtual clock', local)
        matches = sum(a[1] == b[1] for a, b in zip(phone[:-1], local[:-1]))
        print('Identical active payloads by position:', matches, 'of', len(phone)-1)
        exact = [p for _, p in phone] == [p for _, p in local]
        print('All nine payloads including first neutral match:', exact)
        if args.iphone_sequence and not exact:
            parser.error('C.3 sequence differs from the capture.')
        if elapsed > 400:
            parser.error('Late neutral. Stop and inspect.')
    except (OSError, ValueError, KeyError, RuntimeError, TypeError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
