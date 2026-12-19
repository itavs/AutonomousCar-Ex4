"""Explicit, nonblocking datagram handoff. No socket opens on import or construction."""

from dataclasses import dataclass
from ipaddress import IPv4Address, IPv4Network
import socket
import time

from .model import NEUTRAL, VehicleCommand, number
from .protocol import (APP_PROFILE, CALIBRATION_LEVELS, DEFAULT_PROFILE, PACKET_PROFILES, STEERING_STEP,
                       encode, encode_motor, steering_span, validate)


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
        if self.steering_only and payload[9] != 128 + round(64 * demand.steering):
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


MOTOR_PULSE_S = .130


@dataclass(frozen=True)
class MotorConfig:
    """Stage C has no selectable destination, mixed axes or reverse profile."""

    step: int = 1
    physical: bool = False
    host, port = CAR_ENDPOINT
    packet_profile = VERIFIED_STEERING.packet_profile
    source_port = VERIFIED_STEERING.source_port
    steering_only = calibration = False
    steering_limit = 0.

    def __post_init__(self):
        if type(self.physical) is not bool or type(self.step) is not int or self.step not in (1, 2):
            raise ValueError('Select a single stationary motor step of 1 or 2.')


class MotorTransport(ReferenceTransport):
    """One candidate forward datagram per instance, even across reopen or failure."""

    config_type = MotorConfig

    def __init__(self, config=MotorConfig(), *, clock=time.monotonic):
        super().__init__(config, clock=clock)
        self._spent = False
        self.pulse_at = self.neutral_at = None

    @property
    def step(self):
        return self._config.step

    @property
    def mode(self):
        return 'MOTOR / UDP' if self.physical else 'MOTOR / DRY RUN'

    def submit(self, demand, *, expires_at=None):
        sent = super().submit(demand, expires_at=expires_at)
        if self._enabled and demand != NEUTRAL:
            self.pulse_at = self.last_accepted_at
        elif self._enabled and self.pulse_at is not None and self.neutral_at is None:
            self.neutral_at = self.last_accepted_at
        return sent

    def _packet(self, demand, expires_at):
        if type(demand) is not VehicleCommand or demand.steering or demand.throttle not in (0, self.step / 10):
            raise ValueError('Only centered neutral or the selected forward step is permitted.')
        if demand != NEUTRAL:
            if self._spent or not number(expires_at) or expires_at > self.clock() + MOTOR_PULSE_S:
                raise PermissionError('Motor pulse already spent or outside its time limit.')
            self._spent = True
        payload = encode_motor(demand, self.step)
        # Independent full-frame allowlist, including center, throttle and XOR.
        expected = (
            bytes.fromhex('ca47d500080000006680808000008099'),
            bytes.fromhex('ca47d500080000006680818000008199'),
            bytes.fromhex('ca47d500080000006680828000008299'),
        )
        if type(payload) is not bytes or payload != expected[self.step if demand != NEUTRAL else 0]:
            raise ValueError('Unexpected motor datagram.')
        return payload
