"""Manual request generation, bounded mock dispatch and independent expiry."""

from collections import deque
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
from queue import SimpleQueue
from threading import Event, Lock, Thread
import time
from typing import Protocol
from uuid import uuid4

from .model import NEUTRAL, VehicleCommand, VehicleConfig, number


class VehicleTransport(Protocol):
    """Non-blocking local handoff. Acceptance alone proves no physical action."""

    @property
    def connected(self) -> bool: ...

    def submit(self, demand: VehicleCommand) -> None:
        """Raise OSError on failure."""
        ...


class MockTransport:
    def __init__(self):
        self.connected = True
        self.last = None
        self.accepted = 0

    def submit(self, demand):
        if not self.connected:
            raise ConnectionError('Mock link offline.')
        self.last = demand
        self.accepted += 1


class ManualController:
    """Hold keys for demand. Releasing either axis zeroes it immediately."""

    @staticmethod
    def request(keys):
        forward, reverse = bool(keys & {'w', 'up'}), bool(keys & {'s', 'down'})
        left, right = bool(keys & {'a', 'left'}), bool(keys & {'d', 'right'})
        if (forward and reverse) or (left and right):
            raise ValueError('conflicting keys')
        return VehicleCommand(right - left, forward - reverse)


class ControlLogger:
    def __init__(self, config, directory=Path('runs/control')):
        directory.mkdir(parents=True, exist_ok=True)
        self.path = directory / f'mock-{uuid4().hex}.jsonl'
        self.file = self.path.open('x', encoding='utf-8', buffering=1)
        self.rows = SimpleQueue()
        self.error = None
        self.writer = Thread(target=self._run, name='mock-log', daemon=True)
        self.writer.start()
        self.write(dict(mode='MOCK', config=asdict(config)))

    def write(self, row):
        self.rows.put(row)

    def _run(self):
        try:
            with self.file:
                while (row := self.rows.get()) is not None:
                    self.file.write(json.dumps(row, allow_nan=False) + '\n')
        except (OSError, ValueError) as exc:
            self.error = exc

    def close(self):
        self.rows.put(None)
        self.writer.join()
        if self.error:
            raise OSError('Mock log incomplete.') from self.error


@dataclass(frozen=True)
class Decision:
    time_s: float
    reason: str
    armed: bool
    emergency: bool
    connected: bool
    requested: VehicleCommand | None
    validated: VehicleCommand
    handoff: str
    failed_demand: VehicleCommand | None = None
    transmitted: bool = False
    confirmed: bool | None = None


class SafetyController:
    """All state transitions and mock writes are serialized, including expiry."""

    def __init__(self, transport: VehicleTransport, config=VehicleConfig(), *,
                 logger=None, clock=time.monotonic):
        self.transport = transport
        self.config = config
        self.logger = logger
        self.clock = clock
        self.lock = Lock()
        self.start = clock()
        self.last_tick = self.start
        self.deadline = self.start
        self.closed = self.armed = self.emergency = False
        self.times = deque(maxlen=1024)
        self.latest = None
        self._stop('startup')

    def _publish(self, reason, requested, validated):
        handoff = 'accepted'
        failed = None
        try:
            self.transport.submit(validated)
        except OSError:
            self.armed = False
            failed = validated
            handoff = 'failed'
            if validated != NEUTRAL:
                validated = NEUTRAL
                reason = 'handoff failed'
                try:
                    self.transport.submit(NEUTRAL)
                    handoff = 'failed, neutral accepted'
                except OSError:
                    handoff = 'failed, neutral failed'
            elif reason in ('armed', 'manual'):
                reason = 'handoff failed'
        now = self.clock()
        self.times.append(now)
        self.latest = Decision(now - self.start, reason, self.armed, self.emergency,
                               self.transport.connected, requested, validated, handoff, failed)
        if self.logger:
            self.logger.write(asdict(self.latest))
        return self.latest

    def _stop(self, reason, requested=None):
        self.armed = False
        return self._publish(reason, requested, NEUTRAL)

    def stop(self, reason='focus lost', *, emergency=False):
        with self.lock:
            if self.closed:
                return self.latest
            self.emergency |= emergency
            return self._stop('emergency stop' if emergency else reason)

    def arm(self, *, focused, keys):
        with self.lock:
            if self.closed:
                return self.latest
            if 'space' in keys:
                self.emergency = True
                return self._stop('emergency stop')
            if not focused or keys or not self.transport.connected or (self.logger and self.logger.error):
                return self._stop('arm blocked')
            self.last_tick = self.clock()
            self.deadline = self.last_tick + self.config.expiry_s
            self.emergency = False
            self.armed = True
            return self._publish('armed', NEUTRAL, NEUTRAL)

    def manual(self, keys, *, focused):
        issued = self.clock()
        if 'space' in keys:
            return self.stop(emergency=True)
        if not focused:
            return self.stop()
        try:
            request = ManualController.request(keys)
        except ValueError:
            return self.stop('conflicting keys')
        return self.apply(request, issued)

    def apply(self, request, issued):
        with self.lock:
            if self.closed:
                return self.latest
            now = self.clock()
            if not isinstance(request, VehicleCommand) or not number(issued) or issued > now:
                return self._stop('invalid input')
            if not self.transport.connected:
                return self._stop('link lost', request)
            if self.logger and self.logger.error:
                return self._stop('log failed', request)
            if not self.armed:
                return self._stop('disarmed', request)
            if now >= self.deadline or now - issued >= self.config.expiry_s:
                return self._stop('expired', request)
            if issued < self.last_tick:
                return self._stop('out of order', request)
            previous = self.latest.validated.throttle
            step = self.config.acceleration * (issued - self.last_tick)
            # Never accelerate straight through a change of direction.
            magnitude = min(abs(request.throttle), self.config.max_throttle, abs(previous) + step)
            throttle = (0. if previous * request.throttle < 0
                        else math.copysign(magnitude, request.throttle))
            limit = self.config.max_steering
            steering = min(limit, max(-limit, request.steering))
            self.last_tick = issued
            self.deadline = issued + self.config.expiry_s
            return self._publish('manual', request, VehicleCommand(steering, throttle))

    def check(self):
        with self.lock:
            if self.closed:
                return
            if self.armed and self.logger and self.logger.error:
                self._stop('log failed')
            elif self.transport.connected != self.latest.connected:
                self._stop('link restored' if self.transport.connected else 'link lost')
            elif self.armed and self.clock() >= self.deadline:
                self._stop('watchdog expired')

    def snapshot(self):
        with self.lock:
            now = self.clock()
            while self.times and self.times[0] <= now - 1:
                self.times.popleft()
            return self.latest, len(self.times)

    def shutdown(self):
        with self.lock:
            if not self.closed:
                self.closed = True
                self._stop('shutdown')


class Watchdog:
    def __init__(self, controller):
        self.controller = controller
        self.done = Event()
        self.thread = Thread(target=self._run, name='mock-watchdog', daemon=True)

    def _run(self):
        while not self.done.wait(self.controller.config.expiry_s / 5):
            self.controller.check()

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *args):
        self.done.set()
        self.thread.join()
        self.controller.shutdown()
