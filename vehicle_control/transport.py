"""Explicit, nonblocking datagram handoff. No socket opens on import or construction."""

from dataclasses import dataclass
from ipaddress import IPv4Address, IPv4Network
import socket
import time

from .model import NEUTRAL, VehicleCommand, number
from .refresh import PERIOD_S
from .protocol import (APP_PROFILE, CALIBRATION_LEVELS, DEFAULT_PROFILE, PACKET_PROFILES, STEERING_STEP,
                       IPHONE_THROTTLE, SLOW_THROTTLE, encode, encode_combined, encode_motor, encode_sequence,
                       steering_span, validate, app_steering)


CAR_ENDPOINT = ('172.16.11.1', 23458)
CAR_NETWORK = IPv4Network('172.16.11.0/24')


def check_endpoints(local, remote):
    """Reject wildcard, unrelated routes and silent port substitution."""
    if (len(local) != 2 or local[1] != CAR_ENDPOINT[1] or tuple(remote) != CAR_ENDPOINT
            or IPv4Address(local[0]) not in CAR_NETWORK
            or local[0] in (CAR_ENDPOINT[0], '172.16.11.0', '172.16.11.255')):
        raise ValueError('Unexpected UDP endpoints. Check the direct vehicle Wi-Fi route.')


@dataclass(frozen=True)
class LinkConfig:
    host: str = CAR_ENDPOINT[0]
    port: int = CAR_ENDPOINT[1]
    steering_only: bool = True
    physical: bool = False
    steering_limit: float = STEERING_STEP
    packet_profile: str = DEFAULT_PROFILE
    source_port: int | None = None
    calibration: bool = False

    def __post_init__(self):
        if type(self.host) is not str or not any(
            IPv4Address(self.host) in IPv4Network(net)
            for net in ('172.16.0.0/12', '192.168.0.0/16', '10.0.0.0/8')
        ):
            raise ValueError('Expected a private IPv4 address.')
        if type(self.port) is not int or not 1 <= self.port <= 65535:
            raise ValueError('Invalid UDP port.')
        if type(self.physical) is not bool or type(self.steering_only) is not bool:
            raise ValueError('Profile switches must be boolean.')
        if self.physical and not self.steering_only:
            raise ValueError('Physical propulsion is disabled.')
        if type(self.calibration) is not bool:
            raise ValueError('Select a fixed calibration mode.')
        steering_span(self.steering_limit, self.packet_profile if self.calibration else DEFAULT_PROFILE)
        if self.calibration and (self.source_port is None or self.steering_limit not in CALIBRATION_LEVELS.values()):
            raise ValueError('Calibration requires a fixed source port and a supported calibration level.')
        if self.packet_profile not in PACKET_PROFILES or (
                self.packet_profile != DEFAULT_PROFILE and not self.steering_only):
            raise ValueError('Invalid profile for this transport.')
        if not self.steering_only and self.steering_limit != STEERING_STEP:
            raise ValueError('Calibration requires steering-only mode.')
        if self.source_port is not None and (
                type(self.source_port) is not int or self.source_port != CAR_ENDPOINT[1]
                or (self.host, self.port) != CAR_ENDPOINT or self.packet_profile != APP_PROFILE
                or (not self.calibration and self.steering_limit != .125)):
            raise ValueError('Bound steering trials require official-app and the fixed vehicle endpoints.')


# B.6 passed on the supported car at this single level. Network output stays opt-in.
VERIFIED_STEERING = LinkConfig(packet_profile=APP_PROFILE, source_port=23458,
                               calibration=True, steering_limit=.25)


class MemorySocket:
    """Offline sink. It has no network backend or delivery queue."""

    def sendto(self, payload, destination):
        return len(payload)

    def close(self):
        pass


class ReferenceTransport:
    """The safety controller owns the session. UDP readiness is local only."""

    config_type = LinkConfig

    def __init__(self, config=LinkConfig(), *, clock=time.monotonic):
        if type(config) is not self.config_type:
            raise ValueError('Configuration does not match the selected transport.')
        self._config = config
        self.clock = clock
        self._socket = None
        self._enabled = False
        self._stop_only = False
        self.session = 0
        self.accepted = 0
        self.failures = 0
        self.last_error = None
        self.last_packet = None
        self.last_accepted_at = None
        self.local_endpoint = self.remote_endpoint = None

    @property
    def physical(self):
        return self._config.physical

    @property
    def steering_only(self):
        return self._config.steering_only

    @property
    def steering_limit(self):
        return self._config.steering_limit

    @property
    def packet_profile(self):
        return self._config.packet_profile

    @property
    def source_port(self):
        return self._config.source_port

    @property
    def calibration(self):
        return self._config.calibration

    @property
    def mode(self):
        output = 'UDP' if self.physical else 'DRY RUN'
        return output + (' / STEERING' if self.steering_only else ' / MANUAL')

    @property
    def connected(self):
        return self._socket is not None

    def open(self):
        if self.connected:
            raise RuntimeError('Close the current session first.')
        self._enabled = False
        self._stop_only = False
        self.last_packet = None
        self.last_accepted_at = None
        self.local_endpoint = self.remote_endpoint = None
        try:
            if self.physical:
                self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self._socket.setblocking(False)
                if self.source_port is not None:
                    if hasattr(socket, 'SO_EXCLUSIVEADDRUSE'):
                        self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
                    self._socket.bind(('0.0.0.0', self.source_port))
                    # UDP connect selects the local route. It is not a handshake.
                    self._socket.connect(CAR_ENDPOINT)
                    local, remote = self._socket.getsockname(), self._socket.getpeername()
                    check_endpoints(local, remote)
                    self.local_endpoint, self.remote_endpoint = local, remote
            else:
                self._socket = MemorySocket()
            self.session += 1
        except Exception as exc:
            self._fault(exc)
            if self.source_port is not None:
                raise ConnectionError(f'Cannot verify UDP port {self.source_port}. Check for a port '
                                      f'conflict and connect to the vehicle Wi-Fi. {exc}') from exc
            raise ConnectionError('UDP setup failed.') from exc

    def arm(self):
        if not self.connected or self._stop_only:
            raise ConnectionError('No local endpoint.')
        self._enabled = True

    def disarm(self):
        self._enabled = False
        if self._stop_only:
            self._release()

    def _release(self):
        endpoint, self._socket = self._socket, None
        self._enabled = self._stop_only = False
        if endpoint is not None:
            try:
                endpoint.close()
            except Exception as exc:
                self.failures += 1
                self.last_error = type(exc).__name__

    def _fault(self, exc):
        self.failures += 1
        self.last_error = type(exc).__name__
        self._release()

    def _packet(self, demand, expires_at):
        payload = encode(demand, steering_only=self.steering_only, steering_limit=self.steering_limit,
                         packet_profile=self.packet_profile)
        validate(payload, steering_only=self.steering_only, steering_limit=self.steering_limit,
                 packet_profile=self.packet_profile)
        expected = (app_steering(demand.steering) if self.steering_limit == 1.
                    else 128 + round(64 * demand.steering))
        if self.steering_only and payload[9] != expected:
            raise ValueError('Encoded steering does not match the validated request.')
        return payload

    def submit(self, demand: VehicleCommand, *, expires_at=None):
        """Return True only on OS acceptance. An idle session sends nothing."""
        if not self.connected:
            raise ConnectionError('No local endpoint.')
        try:
            payload = self._packet(demand, expires_at)
            if demand == NEUTRAL and payload[9:11] != b'\x80\x80':
                raise ValueError('Neutral request encoded as movement.')
            if not self._enabled:
                if demand == NEUTRAL:
                    return False
                raise PermissionError('Session requires explicit arming.')
            if demand != NEUTRAL and self._stop_only:
                raise PermissionError('Faulted session.')
            if demand != NEUTRAL and (not number(expires_at) or self.clock() >= expires_at):
                raise TimeoutError('Missing or expired movement deadline.')
            size = self._socket.sendto(payload, (self._config.host, self._config.port))
            if size != len(payload):
                raise OSError('Incomplete UDP handoff.')
        except Exception as exc:
            if self._enabled and demand != NEUTRAL and not self._stop_only:
                # Allow only the controller's immediate neutral fallback before closing.
                self._stop_only = True
                self.failures += 1
                self.last_error = type(exc).__name__
            else:
                self._fault(exc)
            raise ConnectionError('Datagram rejected or local write failed.') from exc
        self.last_packet = payload
        self.last_accepted_at = self.clock()
        self.accepted += 1
        if self._stop_only:
            self._release()
        return self.physical

    def close(self):
        try:
            if self._enabled:
                self.submit(NEUTRAL)
        finally:
            self._release()


MOTOR_LIMIT_S = .130
MOTOR_GUARD_S = .005
MOTOR_PULSE_S = MOTOR_LIMIT_S - MOTOR_GUARD_S
MOTOR_REFRESH_LIMIT_S = .400
MOTOR_REFRESH_GUARD_S = .020
MOTOR_INPUT_TTL_S = 2 * PERIOD_S


@dataclass(frozen=True)
class MotorConfig:
    """Stage C has no selectable destination, mixed axes or reverse profile."""

    step: int | None = 1
    physical: bool = False
    periodic: bool = False
    iphone_sequence: bool = False
    independent_cutoff: bool = False
    host, port = CAR_ENDPOINT
    packet_profile = VERIFIED_STEERING.packet_profile
    source_port = VERIFIED_STEERING.source_port
    steering_only = calibration = False
    steering_limit = 0.

    @classmethod
    def iphone(cls, *, physical=False, independent_cutoff=False):
        return cls(step=None, physical=physical, periodic=True, iphone_sequence=True,
                   independent_cutoff=independent_cutoff)

    def __post_init__(self):
        if any(type(flag) is not bool for flag in (self.physical, self.periodic, self.iphone_sequence,
                                                   self.independent_cutoff)):
            raise ValueError('Motor interlocks require explicit boolean values.')
        if self.iphone_sequence:
            if self.step is not None or not self.periodic or self.independent_cutoff != self.physical:
                raise ValueError('Fixed sequence only. Physical use requires independent cutoff.')
        elif self.independent_cutoff or type(self.step) is not int or not 1 <= self.step <= 10:
            raise ValueError('Select one stationary motor step from 1 through 10.')


class MotorTransport(ReferenceTransport):
    """One activation per instance. Center, disarm or session change ends it."""

    config_type = MotorConfig
    sequence = IPHONE_THROTTLE

    def __init__(self, config=MotorConfig(), *, clock=time.monotonic):
        super().__init__(config, clock=clock)
        self.active_packets = 0
        self.last_drive = None
        self._spent = False
        self._activation_session = None
        self.pulse_at = self.neutral_at = None

    @property
    def periodic(self):
        return self._config.periodic

    @property
    def iphone_sequence(self):
        return self._config.iphone_sequence

    @property
    def max_demand(self):
        return 1.0 if self.iphone_sequence else self.step / 10

    @property
    def limit_s(self):
        return MOTOR_REFRESH_LIMIT_S if self.periodic else MOTOR_LIMIT_S

    @property
    def duration_s(self):
        return self.limit_s - MOTOR_REFRESH_GUARD_S if self.periodic else MOTOR_PULSE_S

    @property
    def step(self):
        return self._config.step

    @property
    def mode(self):
        return 'MOTOR / UDP' if self.physical else 'MOTOR / DRY RUN'

    def disarm(self):
        if self.pulse_at is not None:
            self._spent = True
        self._activation_session = None
        super().disarm()

    def submit(self, demand, *, expires_at=None):
        before = self.accepted
        try:
            sent = super().submit(demand, expires_at=expires_at)
        except ConnectionError:
            self._spent = True
            raise
        if self._enabled and demand != NEUTRAL:
            if self.pulse_at is None:
                self.pulse_at = self.last_accepted_at
                self._activation_session = self.session
            self.active_packets += 1
            self.last_drive = self.last_packet[10]
        elif self.accepted != before and self.pulse_at is not None and self.neutral_at is None:
            self._spent = True
            self.neutral_at = self.last_accepted_at
        return sent

    def _check_window(self, expires_at):
        now = self.clock()
        ttl = MOTOR_INPUT_TTL_S if self.periodic else MOTOR_PULSE_S
        if self._spent or not number(expires_at) or expires_at > now + ttl:
            raise PermissionError('Motor command outside its time limit.')
        if self.pulse_at is not None:
            if (not self.periodic or self._activation_session != self.session
                    or self.neutral_at is not None or self.active_packets >= len(self.sequence) - 1
                    or expires_at > self.pulse_at + self.duration_s
                    or now < self.last_accepted_at + PERIOD_S / 2
                    or now >= self.last_accepted_at + MOTOR_INPUT_TTL_S):
                raise PermissionError('Motor activation spent, stale or outside refresh limits.')
            target = self.pulse_at + self.active_packets * PERIOD_S
            if self.iphone_sequence and abs(now - target) >= PERIOD_S / 2:
                raise PermissionError('Sequence timing outside slot.')

    def _drive_byte(self, demand, index):
        if self.iphone_sequence:
            if index >= len(self.sequence) - 1:
                raise PermissionError('Sequence exhausted.')
            drive = self.sequence[index]
            if not 128 < drive <= 146 or demand.throttle != (drive - 128) / 18:
                raise ValueError('Unexpected sequence demand.')
            return drive
        if demand.throttle != self.step / 10:
            raise ValueError('Unexpected fixed motor step.')
        return 128 + self.step

    def _packet(self, demand, expires_at):
        if type(demand) is not VehicleCommand or demand.steering:
            raise ValueError('Only centered motor commands are permitted.')
        drive = 128
        if demand != NEUTRAL:
            self._check_window(expires_at)
            drive = self._drive_byte(demand, self.active_packets)
        payload = (encode_sequence(demand, self.active_packets, slow=self.sequence is SLOW_THROTTLE)
                   if self.iphone_sequence
                   else encode_motor(demand, self.step))
        # Independent full-frame allowlist, including center, throttle and XOR.
        # With bytes 9 and 11 both at 128, the XOR must equal the throttle byte.
        expected = bytes.fromhex('ca47d500080000006680') + bytes((drive, 128, 0, 0, drive, 153))
        if type(payload) is not bytes or payload != expected:
            raise ValueError('Unexpected motor datagram.')
        return payload


class TimedStraightTransport(MotorTransport):
    """E.3 uses one timed sequence, authorized only for the started link session."""

    profile = 'E.3'
    sequence = SLOW_THROTTLE
    limit_s = 6.

    def __init__(self, *, physical=False, clear_area=False, independent_cutoff=False,
                 clock=time.perf_counter):
        if clear_area is not physical:
            raise ValueError('Physical timed trials require a clear area.')
        super().__init__(MotorConfig.iphone(physical=physical, independent_cutoff=independent_cutoff),
                         clock=clock)
        self.started_session = None

    @property
    def mode(self):
        return 'TIMED / UDP' if self.physical else 'TIMED / DRY RUN'

    def _packet(self, demand, expires_at):
        if demand != NEUTRAL and (self.started_session is None or self.started_session != self.session):
            raise PermissionError('Start required in this session.')
        return super()._packet(demand, expires_at)


class StraightTransport(MotorTransport):
    """E.1 never accepts a turn, a direct motor input or an unguarded sequence."""

    profile = 'E.1'

    def __init__(self, lane, *, physical=False, clear_area=False, independent_cutoff=False,
                 clock=time.perf_counter):
        if clear_area is not physical or not callable(lane):
            raise ValueError('Ground trials require a clear area and a live lane gate.')
        super().__init__(MotorConfig.iphone(physical=physical, independent_cutoff=independent_cutoff),
                         clock=clock)
        self.lane = lane
        self.started_session = None
        self.evidence = {}

    @property
    def mode(self):
        return 'STRAIGHT / UDP' if self.physical else 'STRAIGHT / DRY RUN'

    def check_lane(self):
        session, self.evidence = self.lane()
        return session

    def _packet(self, demand, expires_at):
        payload = super()._packet(demand, expires_at)
        if demand != NEUTRAL and (self.started_session is None or self.check_lane() != self.started_session):
            raise PermissionError('Missing Start or lost Kappa permission.')
        return payload


class SlowStraightTransport(StraightTransport):
    """E.2 never escalates on a stall. All E.1 interlocks remain in force."""

    profile = 'E.2'
    sequence = SLOW_THROTTLE
    limit_s = 6.
    grace_s = .75
    progress_timeout_s = .5

    def check_lane(self):
        session = super().check_lane()
        if session is None or self.pulse_at is None:
            return session
        now = self.clock()
        if now - self.pulse_at >= self.grace_s:
            age = self.evidence.get('progress_age_ms')
            if not number(age) or not 0 <= age < self.progress_timeout_s * 1000:
                self.evidence = dict(self.evidence, gate='no forward motion detected')
                return None
        return session


STEERING_PULSE_MS = (50, 100, 150, 500)


class KeepingTransport(SlowStraightTransport):
    """E.5 combines a single E.3 window with approved, frame-bound corrections."""
    profile = 'E.5'
    race = False
    steering_codes = {-.25: 112, 0.: 128, .25: 144}
    max_turn_slots = 3
    steering_limit = .25

    def __init__(self, lane, **kwargs):
        from .keeping import LaneVision, Pulses
        if not isinstance(lane, LaneVision):
            raise ValueError('Calibrated lane input required.')
        super().__init__(lane, **kwargs)
        self.pulses = Pulses()
        self.authorized = None
        self.history = []

    def check_lane(self):
        session = super().check_lane()
        if session and self.pulse_at is None and not self.lane.aligned(self.evidence):
            self.evidence['gate'] = 'align vehicle before Start'
            return None
        return session

    def correction(self):
        turn = self.pulses.sample(self.evidence)
        self.authorized = (self.active_packets, turn, self.evidence)
        return turn

    def _check_steering(self, steering):
        if steering and self.evidence['correction_pct']*steering <= .5:
            raise PermissionError('Steering no longer supported.')

    def _packet(self, demand, expires_at):
        if type(demand) is not VehicleCommand or demand.steering not in self.steering_codes:
            raise ValueError('Unexpected E.5 steering.')
        drive = 128
        if demand != NEUTRAL:
            auth, self.authorized = self.authorized, None
            if not auth or auth[:2] != (self.active_packets, demand.steering):
                raise PermissionError('Missing steering decision.')
            if self.started_session is None or self.check_lane() != self.started_session:
                raise PermissionError('Lost lane permission.')
            self._check_steering(demand.steering)
            self.evidence = auth[2]
            self._check_window(expires_at)
            drive = self._drive_byte(demand, self.active_packets)
            limit = self.max_turn_slots
            if demand.steering and (
                    (all(self.history[-limit:]) and len(self.history) >= limit
                     and not getattr(self, "corner_supported", False))
                    or any(x*demand.steering < 0 for x in self.history[-7:])):
                raise PermissionError('Pulse or reversal limit.')
            self.history.append(demand.steering)
        payload = self.combined(demand)
        turn = self.steering_codes[demand.steering]
        expected = bytes.fromhex('ca47d5000800000066') + bytes(
            (turn, drive, 128, 0, 0, turn ^ drive ^ 128, 153))
        if type(payload) is not bytes or payload != expected:
            raise ValueError('Unexpected E.5 datagram.')
        return payload

    def combined(self, demand):
        return encode_combined(demand, self.active_packets, slow=True)


class IntegratedTransport(MotorTransport):
    """One shared B.6/C.3 window. Steering-only slots never advance the drive sequence."""

    steering_limit = VERIFIED_STEERING.steering_limit

    def __init__(self, *, physical=False, wheels_off_ground=False, independent_cutoff=False,
                 clock=time.monotonic):
        if wheels_off_ground is not physical:
            raise ValueError('Physical manual trials require all wheels off the ground.')
        super().__init__(MotorConfig.iphone(physical=physical, independent_cutoff=independent_cutoff),
                         clock=clock)
        self.drive_packets = 0
        self.turn = 0.

    @property
    def mode(self):
        return 'MANUAL / UDP' if self.physical else 'MANUAL / DRY RUN'

    def submit(self, demand, *, expires_at=None):
        sent = super().submit(demand, expires_at=expires_at)
        if demand != NEUTRAL:
            self.turn = demand.steering
            self.drive_packets += int(bool(demand.throttle))
        return sent

    def _packet(self, demand, expires_at):
        if type(demand) is not VehicleCommand or demand.steering not in (-.25, 0, .25):
            raise ValueError('Only verified B.6 steering is permitted.')
        drive = 128
        if demand != NEUTRAL:
            self._check_window(expires_at)
            if (self.turn and self.turn != demand.steering) or (self.drive_packets and not demand.throttle):
                raise PermissionError('Release must end the entire activation.')
            if demand.throttle:
                drive = self._drive_byte(demand, self.drive_packets)
        payload = encode_combined(demand, self.drive_packets)
        turn = {-.25: 112, 0: 128, .25: 144}[demand.steering]
        expected = bytes.fromhex('ca47d5000800000066') + bytes(
            (turn, drive, 128, 0, 0, turn ^ drive ^ 128, 153))
        if type(payload) is not bytes or payload != expected:
            raise ValueError('Unexpected combined datagram.')
        return payload
