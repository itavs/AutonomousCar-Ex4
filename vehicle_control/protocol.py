"""Candidate wire format from the observations cited in docs/CONTROL_ADAPTER.md."""

from struct import Struct

from .model import VehicleCommand


# Fixed fields and three variable octets, big endian in display order.
_LAYOUT = Struct('!3s5xBBBB2xBB')
_SIGNATURE = bytes((202, 71, 213))
_CENTER = 128
STEERING_STEP = 4 / 64


def encode(demand: VehicleCommand, *, steering_only: bool) -> bytes:
    """Map signed software requests to the reference keyboard envelope."""
    if type(demand) is not VehicleCommand or type(steering_only) is not bool:
        raise ValueError('A vehicle command and explicit profile are required.')
    if steering_only and (demand.throttle != 0 or abs(demand.steering) > STEERING_STEP):
        raise ValueError('Steering check permits one step and no propulsion.')
    turn = _CENTER + round(64 * demand.steering)
    drive = _CENTER if steering_only else _CENTER + round(10 * demand.throttle)
    return _LAYOUT.pack(_SIGNATURE, 102, turn, drive, _CENTER,
                        turn ^ drive ^ _CENTER, 153)


def validate(packet: bytes, *, steering_only: bool) -> None:
    """Check fixed fields, profile bounds and parity at the handoff boundary."""
    if type(packet) is not bytes or len(packet) != 16 or type(steering_only) is not bool:
        raise ValueError('Invalid datagram or profile.')
    if (packet[:3] != _SIGNATURE or any(packet[3:8]) or packet[8] != 102
            or packet[11:14] != b'\x80\0\0' or packet[15] != 153):
        raise ValueError('Unexpected fixed fields.')
    if packet[14] != packet[9] ^ packet[10] ^ packet[11]:
        raise ValueError('Invalid command checksum.')
    steering_span, drive_span = (4, 0) if steering_only else (64, 10)
    if abs(packet[9] - _CENTER) > steering_span or abs(packet[10] - _CENTER) > drive_span:
        raise ValueError('Datagram exceeds profile limits.')
