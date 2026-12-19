"""Read a previously trusted iPhone via USB. No Wi-Fi or vehicle client."""

import argparse
import asyncio
from datetime import datetime, timezone
from ipaddress import IPv4Address
import logging
import time
from uuid import uuid4

from . import CAR, RUNS, check_private


ADDRESS = IPv4Address(CAR).packed


def car_frame(frame):
    """Keep only IPv4 to/from the car. Strip MAC addresses, VLANs and padding."""
    offset = 14
    kind = frame[12:14]
    while kind in (b'\x81\x00', b'\x88\xa8'):
        kind = frame[offset+2:offset+4]
        offset += 4
    if kind != b'\x08\x00':
        return None
    ip = frame[offset:]
    if len(ip) < 20 or ip[0] >> 4 != 4 or ADDRESS not in (ip[12:16], ip[16:20]):
        return None
    size = int.from_bytes(ip[2:4], 'big')
    if not 20 <= (ip[0] & 15) * 4 <= size <= len(ip):
        raise ValueError('Incomplete car IPv4 packet. Check the partial capture.')
    return bytes(12) + b'\x08\x00' + ip[:size]


async def write_capture(stream, packets, seconds, *, propulsion=False):
    # Omit device identifiers and process metadata from pcapng comments.
    from pcapng import blocks, FileWriter

    section = blocks.SectionHeader()
    section.new_member(blocks.InterfaceDescription, link_type=1, snaplen=65549)
    writer = FileWriter(stream, section)
    count = fallback = 0
    if propulsion:
        from .propulsion import is_neutral_frame
    neutral_seen = False
    print(f'READY - open WL Tech FPV Car now. Capturing {CAR} for {seconds} s.', flush=True)
    deadline = time.monotonic() + seconds
    timer = asyncio.timeout(seconds)
    try:
        async with timer:
            async for packet in packets:
                if time.monotonic() >= deadline:
                    break
                frame = car_frame(packet.data)
                if frame is None or (propulsion and frame[30:34] != ADDRESS):
                    continue
                stamp = packet.seconds * 1_000_000 + packet.microseconds
                if not packet.seconds:
                    stamp = time.time_ns() // 1000
                    fallback += 1
                record = section.new_member(blocks.EnhancedPacket)
                record.packet_data = frame
                record.timestamp_high, record.timestamp_low = divmod(stamp, 1 << 32)
                writer.write_block(record)
                count += 1
                if count == 1:
                    print('First vehicle packet saved.', flush=True)
                if propulsion and not neutral_seen and is_neutral_frame(frame):
                    neutral_seen = True
                    print('NEUTRAL SEEN - forward only. Release at first rotation. Stop if uncertain.', flush=True)
            else:
                raise RuntimeError('USB capture stream ended early. Check phone and cable.')
    except TimeoutError:
        if not timer.expired():
            raise
    if not count:
        raise RuntimeError('No matching IPv4 packets. Check the iPhone Wi-Fi and app.')
    print(f'{count} car packets saved. Host timestamp fallbacks: {fallback}.')
    if propulsion and fallback:
        raise RuntimeError('Mixed capture clocks. Keep the partial file for review only.')
    return count


async def connect():
    from pymobiledevice3 import lockdown, usbmux

    devices = [device for device in await usbmux.list_devices() if device.is_usb]
    if len(devices) != 1:
        raise RuntimeError('Connect exactly one unlocked iPhone by USB and trust this PC.')
    return await lockdown.create_using_usbmux(
        serial=devices[0].serial, connection_type='USB', autopair=False)


async def run(args):
    from pymobiledevice3.services.pcapd import PcapdService
    from .analyze import tshark

    tshark()
    async with await asyncio.wait_for(connect(), 12) as client:
        if not client.paired or not client.session_id or not client.product_type.startswith('iPhone'):
            raise RuntimeError('Unlock the iPhone and trust this PC in Apple Devices.')
        print('USB iPhone paired. Lockdown session OK. TShark found.', flush=True)
        if args.check:
            return None
        folder = check_private(RUNS / (datetime.now(timezone.utc).strftime('%Y%m%d-%H%M%S-') + uuid4().hex[:6]))
        folder.mkdir(parents=True)
        partial = folder / 'partial.pcapng'
        print(f'Local directory: {folder.relative_to(RUNS.parents[1])}', flush=True)
        async with PcapdService(client) as service:
            with partial.open('xb') as stream:
                await write_capture(stream, service.watch(), args.seconds, propulsion=args.propulsion)
        complete = folder / ('propulsion.pcapng' if args.propulsion else 'car.pcapng')
        partial.rename(complete)
        return complete


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true', help='Check pairing only, no packet capture')
    mode.add_argument('--propulsion', action='store_true', help='Passive outgoing-only motor observation')
    parser.add_argument('--seconds', default=45, type=int)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 120:
        parser.error('Choose 1 to 120 seconds.')
    logging.disable(logging.CRITICAL)
    try:
        if args.propulsion:
            print('Secure all wheels clear. Observer at cutoff. Wait for NEUTRAL SEEN. '
                  'Stop controls before the timer ends. Capture cannot stop the vehicle.', flush=True)
        path = asyncio.run(run(args))
        if path:
            if args.propulsion:
                from .propulsion import finish
                finish(path)
                return
            from .analyze import report
            report(path)
    except KeyboardInterrupt:
        parser.exit(130, 'Interrupted. Any partial.pcapng is incomplete.\n')
    except (RuntimeError, ValueError) as exc:
        parser.exit(1, f'{exc}\n')
    except Exception as exc:
        parser.exit(1, f'{type(exc).__name__}: check Apple Devices, USB trust, available disk space and TShark.\n')


if __name__ == '__main__':
    main()
