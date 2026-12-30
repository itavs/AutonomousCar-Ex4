"""Candidate wire format from the observations cited in docs/CONTROL_ADAPTER.md."""

from struct import Struct

from .model import VehicleCommand


# Fixed fields and three variable octets, big endian in display order.
_LAYOUT = Struct('!3sxB3xBBBB2xBB')
_SIGNATURE = bytes((202, 71, 213))
_CENTER = 128
STEERING_STEP = 4 / 64
STEERING_LEVELS = {'6.25': STEERING_STEP, '12.5': 8 / 64, '25': 16 / 64}
CALIBRATION_LEVELS = {'25': .25, '37.5': .375, '50': .5, '60': .6, '100': 1.0}
MOTOR_STEPS = range(1, 11)
IPHONE_THROTTLE = (131, 131, 131, 138, 143, 146, 146, 146, 128)
# One launch only, then a lower fixed request for the remainder of 120 slots.
SLOW_THROTTLE = IPHONE_THROTTLE[:-1] + (138,) * 112 + (128,)
DEFAULT_PROFILE = 'naomital'
APP_PROFILE = 'official-app'
PACKET_PROFILES = (DEFAULT_PROFILE, APP_PROFILE)


def profile_byte(packet_profile):
    if packet_profile not in PACKET_PROFILES:
        raise ValueError('Unknown steering packet profile.')
    return 0x08 if packet_profile == APP_PROFILE else 0


def steering_span(limit, packet_profile=DEFAULT_PROFILE):
    allowed = set(STEERING_LEVELS.values())
    if packet_profile == APP_PROFILE:
        allowed.update(CALIBRATION_LEVELS.values())
    if type(limit) is not float or limit not in allowed:
        raise ValueError('Unsupported steering level.')
    return 128 if limit == 1. else int(64 * limit)


def app_steering(value):
    if not -1 <= value <= 1:
        raise ValueError('Out of range steering.')
    return 128 + round(value * (128 if value < 0 else 127))


def app_packet(turn, drive):
    # Offline reference encoder. Live drive limits are enforced separately.
    if type(turn) is not int or type(drive) is not int or not 0 <= turn <= 255 or not 128 <= drive <= 151:
        raise ValueError('Outside forward app envelope.')
    return _LAYOUT.pack(_SIGNATURE, 8, 102, turn, drive, 128, turn ^ drive ^ 128, 153)


def encode(demand: VehicleCommand, *, steering_only: bool, steering_limit=STEERING_STEP,
           packet_profile=DEFAULT_PROFILE) -> bytes:
    """Map signed software requests to the reference keyboard envelope."""
    if type(demand) is not VehicleCommand or type(steering_only) is not bool:
        raise ValueError('A vehicle command and explicit profile are required.')
    if packet_profile == APP_PROFILE and demand.throttle != 0:
        raise ValueError('The official-app profile permits neutral throttle only.')
    if steering_only:
        steering_span(steering_limit, packet_profile)
        if demand.throttle != 0 or abs(demand.steering) > steering_limit:
            raise ValueError('Steering check exceeds selected limit or requests propulsion.')
        if steering_limit == 1.:
            return app_packet(app_steering(demand.steering), 128)
    turn = _CENTER + round(64 * demand.steering)
    drive = _CENTER if steering_only else _CENTER + round(10 * demand.throttle)
    return _LAYOUT.pack(_SIGNATURE, profile_byte(packet_profile), 102, turn, drive, _CENTER,
                        turn ^ drive ^ _CENTER, 153)


def encode_motor(demand: VehicleCommand, step: int) -> bytes:
    """Stage C only. Positive offsets are a hypothesis from the reference mapping."""
    if (type(demand) is not VehicleCommand or type(step) is not int or step not in MOTOR_STEPS
            or demand.steering != 0 or demand.throttle not in (0, step / 10)):
        raise ValueError('Invalid stationary motor request.')
    drive = _CENTER + round(10 * demand.throttle)
    return _LAYOUT.pack(_SIGNATURE, profile_byte(APP_PROFILE), 102, _CENTER, drive, _CENTER,
                        _CENTER ^ drive ^ _CENTER, 153)


def encode_sequence(demand: VehicleCommand, index: int, *, slow=False) -> bytes:
    """Permit early neutral or exactly the next centered sample of a fixed profile."""
    sequence = SLOW_THROTTLE if slow is True else IPHONE_THROTTLE
    if (type(demand) is not VehicleCommand or demand.steering or type(index) is not int
            or not 0 <= index < len(sequence)):
        raise ValueError('Invalid sequence request.')
    drive = _CENTER + round(18 * demand.throttle)
    if demand.throttle and (drive != sequence[index] or not 128 < drive <= 146
                            or demand.throttle != (drive - _CENTER) / 18):
        raise ValueError('Throttle does not match the verified sequence.')
    return _LAYOUT.pack(_SIGNATURE, profile_byte(APP_PROFILE), 102, _CENTER, drive, _CENTER,
                        _CENTER ^ drive ^ _CENTER, 153)


def encode_combined(demand: VehicleCommand, drive_index: int, *, slow=False) -> bytes:
    """Overlay a B.6 turn on the selected bounded sequence."""
    if type(demand) is not VehicleCommand or demand.steering not in (-.25, 0, .25):
        raise ValueError('Unsupported manual turn.')
    payload = bytearray(encode_sequence(VehicleCommand(0, demand.throttle), drive_index, slow=slow))
    payload[9] = _CENTER + round(64 * demand.steering)
    payload[14] = payload[9] ^ payload[10] ^ payload[11]
    return bytes(payload)


def validate(packet: bytes, *, steering_only: bool, steering_limit=STEERING_STEP,
             packet_profile=DEFAULT_PROFILE) -> None:
    """Check fixed fields, profile bounds and parity at the handoff boundary."""
    if type(packet) is not bytes or len(packet) != 16 or type(steering_only) is not bool:
        raise ValueError('Invalid datagram or profile.')
    if (packet[:3] != _SIGNATURE or packet[3] or packet[4] != profile_byte(packet_profile)
            or any(packet[5:8]) or packet[8] != 102
            or packet[11:14] != b'\x80\0\0' or packet[15] != 153):
        raise ValueError('Unexpected fixed fields.')
    if packet[14] != packet[9] ^ packet[10] ^ packet[11]:
        raise ValueError('Invalid command checksum.')
    if packet_profile == APP_PROFILE and packet[10] != _CENTER:
        raise ValueError('Invalid official-app throttle byte.')
    turn_span, drive_span = (steering_span(steering_limit, packet_profile), 0) if steering_only else (64, 10)
    if abs(packet[9] - _CENTER) > turn_span or abs(packet[10] - _CENTER) > drive_span:
        raise ValueError('Datagram exceeds profile limits.')
