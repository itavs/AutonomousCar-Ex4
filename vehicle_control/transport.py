"""Explicit, nonblocking datagram handoff. No socket opens on import or construction."""

from dataclasses import dataclass
from ipaddress import IPv4Address, IPv4Network
import socket
import time

from .model import NEUTRAL, VehicleCommand, number
from .protocol import encode, validate


@dataclass(frozen=True)
class LinkConfig:
    host: str = '172.16.11.1'
    port: int = 23458
    steering_only: bool = True
    physical: bool = False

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


class MemorySocket:
    """Offline sink. It has no network backend or delivery queue."""

    def sendto(self, payload, destination):
        return len(payload)

    def close(self):
        pass


class ReferenceTransport:
    """The safety controller owns the session. UDP readiness is local only."""

    def __init__(self, config=LinkConfig(), *, clock=time.monotonic):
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

    @property
    def physical(self):
        return self._config.physical

    @property
    def steering_only(self):
        return self._config.steering_only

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
        try:
            if self.physical:
                self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self._socket.setblocking(False)
            else:
                self._socket = MemorySocket()
            self.session += 1
        except Exception as exc:
            self._fault(exc)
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

    def submit(self, demand: VehicleCommand, *, expires_at=None):
        """Return True only on OS acceptance. An idle session sends nothing."""
        if not self.connected:
            raise ConnectionError('No local endpoint.')
        try:
            payload = encode(demand, steering_only=self.steering_only)
            validate(payload, steering_only=self.steering_only)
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
