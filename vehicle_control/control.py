"""Manual request generation, bounded dispatch and independent expiry."""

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
from .protocol import APP_PROFILE, DEFAULT_PROFILE, STEERING_STEP
from .refresh import GUARD_S, LIMIT_S, PERIOD_S, RefreshWindow
from .transport import (MOTOR_INPUT_TTL_S, IntegratedTransport, KeepingTransport, MotorTransport,
                        StraightTransport, TimedStraightTransport)


class VehicleTransport(Protocol):
    """Non-blocking local handoff. Acceptance alone proves no physical action."""

    mode: str
    physical: bool
    steering_only: bool
    accepted: int
    session: int

    @property
    def connected(self) -> bool: ...

    def open(self) -> None: ...
    def arm(self) -> None: ...
    def disarm(self) -> None: ...
    def close(self) -> None: ...

    def submit(self, demand: VehicleCommand, *, expires_at=None) -> bool:
        """True only for OS network handoff. Raise OSError on failure."""
        ...


class MockTransport:
    mode = 'MOCK'
    physical = steering_only = False

    def __init__(self):
        self.connected = True
        self.session = 1
        self.last = None
        self.accepted = 0

    def open(self):
        self.connected = True
        self.session += 1

    def close(self):
        self.connected = False

    def arm(self):
        pass

    def disarm(self):
        pass

    def submit(self, demand, *, expires_at=None):
        if not self.connected:
            raise ConnectionError('Mock link offline.')
        self.last = demand
        self.accepted += 1
        return False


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
    def __init__(self, config, directory=Path('runs/control'), *, mode='MOCK', use_directory_stamp=False):
        directory.mkdir(parents=True, exist_ok=True)
        stamp = directory.name if use_directory_stamp else uuid4().hex
        self.path = directory / f'{mode.split()[0].lower()}-{stamp}.jsonl'
        self.file = self.path.open('x', encoding='utf-8', buffering=1)
        self.rows = SimpleQueue()
        self.error = None
        self.writer = Thread(target=self._run, name='control-log', daemon=True)
        self.writer.start()
        self.write(dict(mode=mode, config=asdict(config)))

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
            raise OSError('Control log incomplete.') from self.error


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
    """All state transitions and writes are serialized, including expiry."""

    def __init__(self, transport: VehicleTransport, config=VehicleConfig(), *,
                 logger=None, clock=time.monotonic, trial_seconds=None, refresh=False, video_session=None):
        if trial_seconds is not None and (not number(trial_seconds) or not 0 < trial_seconds <= 15):
            raise ValueError('A single trial must last at most 15 seconds.')
        self.trial_seconds = trial_seconds
        self.motor = isinstance(transport, MotorTransport)
        self.integrated = isinstance(transport, IntegratedTransport)
        self.keeping = isinstance(transport, KeepingTransport)
        self.race = self.keeping and transport.race
        if self.keeping and config.max_steering != transport.steering_limit:
            raise ValueError('Steering limit must match the selected profile.')
        self.lane_required = isinstance(transport, StraightTransport)
        self.straight = self.lane_required or isinstance(transport, TimedStraightTransport)
        self.video_session = transport.check_lane if self.lane_required else video_session
        self.video_required = self.integrated or self.lane_required
        if self.straight and config.expiry_s > MOTOR_INPUT_TTL_S:
            raise ValueError('Straight trials require short input expiry.')
        self.armed_video = None
        self.held = NEUTRAL
        self.drive_index = 0
        if self.video_required and (not callable(self.video_session) or config.expiry_s > MOTOR_INPUT_TTL_S):
            raise ValueError('Camera trials require a video gate and short input expiry.')
        if self.integrated and config.max_steering != transport.steering_limit:
            raise ValueError('Stage D requires a camera gate, verified steering and short input expiry.')
        self.motor_window = (RefreshWindow(duration_s=transport.duration_s)
                             if self.motor and transport.periodic else None)
        self.pulse_end = None
        self.turn_end = None
        self.sequence_index = 0
        if self.motor and (trial_seconds != 15 or refresh or config.max_throttle != transport.max_demand):
            raise ValueError('Stage C requires matching motor limits and a 15 s trial.')
        if refresh and (not transport.steering_only or trial_seconds != 15):
            raise ValueError('Refresh requires a 15 s steering-only trial.')
        level = getattr(transport, 'steering_limit', STEERING_STEP)
        if not self.motor and getattr(transport, 'packet_profile', DEFAULT_PROFILE) == APP_PROFILE and not refresh:
            raise ValueError('The official-app profile requires bounded refresh.')
        if not self.motor and level != STEERING_STEP and (not refresh or config.max_steering != level):
            raise ValueError('Calibration requires matching controller and refresh transport limits.')
        self.refresh = RefreshWindow() if refresh else None
        self.previous_tx = None
        self.trial_end = None
        self.transport = transport
        self.session = transport.session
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
        if logger and trial_seconds is not None:
            limits = dict(trial_seconds=trial_seconds, max_throttle=self.throttle_limit,
                          max_steering=self.steering_limit, feedback_available=False)
            if self.motor:
                limits.update(profile='C.2' if self.motor_window else 'C',
                              packet_profile=transport.packet_profile, step=transport.step,
                              pulse_s=transport.duration_s, guard_s=transport.limit_s-transport.duration_s,
                              limit_s=transport.limit_s,
                              local_endpoint=transport.local_endpoint,
                              remote_endpoint=transport.remote_endpoint)
                if self.motor_window:
                    limits.update(period_s=PERIOD_S, input_ttl_s=MOTOR_INPUT_TTL_S)
                if transport.iphone_sequence:
                    limits.update(profile='C.3', throttle_bytes=transport.sequence, throttle_span=18)
                if self.integrated:
                    limits.update(profile='D', steering_bytes=(112, 128, 144), camera_required=True)
                elif self.straight:
                    limits.update(profile=transport.profile, steering_bytes=(128,),
                                  camera_required=self.lane_required, physical=transport.physical,
                                  detector='kappa' if self.lane_required else None)
                    if self.keeping:
                        limits.update(steering_bytes=(112, 128, 144), reference=asdict(transport.lane.reference))
                    if self.race:
                        if getattr(transport, 'mobilcar', False):
                            limits['detector'] = 'mobilcar'
                        limits.pop('throttle_bytes')
                        limits.update(launch=transport.sequence[:8], cruise=[135,137,138])
                        if hasattr(transport, 'align'):
                            limits['alignment_enabled'] = transport.align
                            limits['edge_alignment'] = transport.edge_align
                        if hasattr(transport, 'cruise'):
                            limits.update(cruise=transport.cruise, steering_bytes=sorted(transport.steering_codes.values()))
                        if hasattr(transport, 'pulse_ms'):
                            limits.update(cruise=getattr(transport,'cruise',[138]), steering_bytes=(transport.steering_codes[-transport.steering_limit], 128),
                                          pulse_ms=transport.pulse_ms, start_slot=transport.start_slot)
            if self.refresh:
                limits.update(profile='B.4', packet_profile=transport.packet_profile,
                              period_s=PERIOD_S, hold_limit_s=LIMIT_S, guard_s=GUARD_S)
                if transport.physical and transport.source_port is not None:
                    limits.update(profile='B.6' if transport.calibration else 'B.5',
                                  local_endpoint=transport.local_endpoint,
                                  remote_endpoint=transport.remote_endpoint)
            logger.write(limits)
        self._stop('startup')

    @property
    def steering_limit(self):
        if self.integrated or self.keeping:
            return self.transport.steering_limit
        if self.motor:
            return 0.
        limit = self.config.max_steering
        if not self.transport.steering_only:
            return limit
        return min(limit, self.transport.steering_limit if self.refresh else STEERING_STEP)

    @property
    def throttle_limit(self):
        return 0. if self.transport.steering_only else self.config.max_throttle

    def _publish(self, reason, requested, validated, *, arming=False, repeat_neutral=False):
        handoff = 'accepted'
        failed = None
        transmitted = False
        prior = self.transport.accepted
        try:
            if arming:
                self.transport.arm()
            expiry = self.deadline
            if self.refresh and self.refresh.end is not None:
                expiry = min(expiry, self.refresh.end)
            transmitted = self.transport.submit(validated, expires_at=expiry)
            if self.transport.accepted == prior:
                handoff = 'idle'
        except Exception:
            if getattr(self.transport, 'edge_align', False) is True:
                self.emergency = True
            self.armed = False
            failed = validated
            handoff = 'failed'
            if validated != NEUTRAL:
                validated = NEUTRAL
                reason = 'handoff failed'
                try:
                    transmitted = self.transport.submit(NEUTRAL)
                    handoff = 'failed, neutral accepted'
                except Exception:
                    handoff = 'failed, neutral failed'
            elif reason in ('armed', 'manual'):
                reason = 'handoff failed'
        if not self.armed and (not repeat_neutral or failed is not None):
            self.transport.disarm()
        now = self.clock()
        self.times.append(now)
        self.latest = Decision(now - self.start, reason, self.armed, self.emergency,
                               self.transport.connected, requested, validated, handoff, failed,
                               transmitted=transmitted is True)
        if self.logger:
            row = asdict(self.latest)
            if self.race and getattr(self.transport,'manual_drive',None) is not None:
                row.update(driver='keyboard',keys=sorted(self.transport.manual_drive.keys) if self.armed else [])
            rehearsal = self.straight and not self.transport.physical
            if self.lane_required and validated != NEUTRAL:
                row.update(self.transport.evidence)
            elif self.lane_required:
                row['last_lane_check'] = self.transport.evidence
            if (self.refresh or self.motor) and (self.latest.transmitted or
                                                 (rehearsal and self.transport.accepted != prior)):
                # In-memory handoffs have a distinct clock field and transmitted=False.
                stamp = self.transport.last_accepted_at
                interval = None if self.previous_tx is None else (stamp - self.previous_tx) * 1000
                row.update(packet_hex=self.transport.last_packet.hex(' '), interval_ms=interval)
                row['memory_s' if rehearsal else 'tx_s'] = stamp - self.start
                if self.motor and self.transport.pulse_at is not None:
                    row['since_pulse_ms'] = (stamp - self.transport.pulse_at) * 1000
                    row['active_packets'] = self.transport.active_packets
                    if self.integrated:
                        row['drive_packets'] = self.transport.drive_packets
                        row['camera_attempt'] = self.armed_video
                self.previous_tx = stamp
            self.logger.write(row)
        return self.latest

    def _stop(self, reason, requested=None):
        self.armed = False
        if self.motor and self.pulse_end is not None:
            self.pulse_end = None
            # Three immediate neutral attempts, individually logged. Never retry motion.
            for _ in range(2):
                result = self._publish(reason, requested, NEUTRAL, repeat_neutral=True)
                if result.handoff != 'accepted':
                    return result
        return self._publish(reason, requested, NEUTRAL)

    def stop(self, reason=None, *, emergency=False):
        with self.lock:
            if self.closed:
                return self.latest
            self.emergency |= emergency
            return self._stop(reason or ('emergency stop' if emergency else 'focus lost'))

    def current_video(self):
        """Only fresh displayed frames from the armed camera connection qualify."""
        try:
            attempt = self.video_session()
            return attempt if type(attempt) is int and attempt > 0 else None
        except Exception:
            return None

    def arm(self, *, focused, keys):
        with self.lock:
            if self.closed:
                return self.latest
            if 'space' in keys:
                self.emergency = True
                return self._stop('emergency stop')
            if self.motor and self.emergency:
                return self.latest
            if self.trial_end is not None:
                return self._stop('restart required') if self.armed else self.latest
            if not focused or keys or not self.transport.connected or (self.logger and self.logger.error):
                return self._stop('arm blocked')
            if self.video_required:
                self.armed_video = self.current_video()
                if self.armed_video is None:
                    return self._stop('camera unavailable')
            self.last_tick = self.clock()
            if self.trial_seconds is not None:
                self.trial_end = self.last_tick + self.trial_seconds
            self.session = self.transport.session
            self.deadline = self._deadline(self.last_tick)
            self.emergency = False
            self.armed = True
            return self._publish('armed', NEUTRAL, NEUTRAL, arming=True)

    def _deadline(self, issued):
        expiry = issued + self.config.expiry_s
        return expiry if self.trial_end is None else min(expiry, self.trial_end)

    def manual(self, keys, *, focused):
        issued = self.clock()
        if 'space' in keys:
            return self.stop(emergency=True)
        if not focused:
            return self.stop()
        if self.straight:
            return self.stop('keyboard drive disabled')
        if self.integrated:
            if keys - {'w', 'a', 'd'} or {'a', 'd'} <= keys:
                return self.stop('unexpected or conflicting keys')
            turn = self.steering_limit * (int('d' in keys) - int('a' in keys))
            return self._apply(VehicleCommand(turn, int('w' in keys)), issued)
        if self.motor:
            if keys and keys != {'w'}:
                return self.stop('only W permitted')
            request = VehicleCommand(0, self.throttle_limit) if keys else NEUTRAL
            return self._apply(request, issued)
        try:
            request = ManualController.request(keys)
        except ValueError:
            return self.stop('conflicting keys')
        return self.apply(request, issued)

    def apply(self, request, issued):
        if self.motor:
            return self.stop('manual input required')
        return self._apply(request, issued)

    def straight_tick(self, *, focused, keys, start=False):
        """Straight trial heartbeat. Only a separate Start click may consume the single arm."""
        if not self.straight:
            raise RuntimeError('Straight trial transport required.')
        if not focused or keys:
            return self.stop('focus lost' if not focused else 'keyboard input', emergency='space' in keys)
        return self._apply(NEUTRAL, self.clock(), start=start)

    def keyboard_tick(self, *, focused, keys, start=False):
        if not self.race or getattr(self.transport,'manual_drive',None) is None:
            raise RuntimeError('Select Manual before Start')
        if keys & {'q','space'}:
            return self.stop('emergency stop',emergency=True)
        if not focused or (start and keys):
            return self.stop('focus lost' if not focused else 'release keys before Start')
        return self._apply(NEUTRAL,self.clock(),start=start,keyboard=frozenset(keys))

    def _apply(self, request, issued, *, start=False, keyboard=None):
        with self.lock:
            if self.closed:
                return self.latest
            now = self.clock()
            if not isinstance(request, VehicleCommand) or not number(issued) or issued > now:
                return self._stop('invalid input')
            if not self.transport.connected:
                return self._stop('link lost', request)
            if self.armed and self.transport.session != self.session:
                return self._stop('session changed', request)
            if self.logger and self.logger.error:
                return self._stop('log failed', request)
            if not self.armed:
                return self._stop('disarmed', request)
            if self.video_required and self.current_video() != self.armed_video:
                return self._stop(self._video_stop_reason())
            if self.trial_end is not None and now >= self.trial_end:
                return self._stop('trial ended')
            if self.pulse_end is not None and now >= self.pulse_end:
                return self._stop('motor timeout')
            if now >= self.deadline or now - issued >= self.config.expiry_s:
                return self._stop('expired', request)
            if issued < self.last_tick:
                return self._stop('out of order', request)
            manual = getattr(self.transport,'manual_drive',None) if self.race else None
            if manual is not None:
                if keyboard is None:
                    return self._stop('manual mode requires keyboard input')
                if start:
                    if self.transport.started_session is not None or self.latest.reason!='armed':
                        return self._stop('invalid manual Start')
                    self.transport.started_session = self.armed_video
                    # Keep the one-start latch. Each keyboard sample still expires
                    # independently through _deadline and the watchdog.
                    self.trial_end = float('inf')
                    self.transport.lane.counter.start = issued
                if self.transport.started_session != self.armed_video:
                    return self._stop('manual Start required')
                try:
                    sample = manual.sample(keyboard,now)
                except ValueError as exc:
                    return self._stop(str(exc))
                if sample is None:
                    return self.latest
                self.last_tick = issued
                self.deadline = self._deadline(issued)
                if sample[1]!=NEUTRAL:
                    self.pulse_end = self.trial_end
                return self._publish('manual',*sample)
            if self.straight:
                if start:
                    if (start is not True or self.transport.started_session is not None
                            or self.latest.reason != 'motor ready'):
                        return self._stop('invalid Start')
                    self.transport.started_session = self.armed_video if self.lane_required else self.session
                    if self.race:
                        self.trial_end = issued + self.transport.limit_s
                        self.transport.lane.counter.start = issued
                if self.transport.started_session is not None:
                    request = VehicleCommand(0, 1.)
            if self.motor:
                return self._motor_sample(request, issued, now)
            if self.transport.steering_only and request.throttle:
                return self._stop('propulsion blocked', request)
            previous = self.latest.validated.throttle
            step = self.config.acceleration * (issued - self.last_tick)
            # Never accelerate straight through a change of direction.
            magnitude = min(abs(request.throttle), self.throttle_limit, abs(previous) + step)
            throttle = (0. if previous * request.throttle < 0
                        else math.copysign(magnitude, request.throttle))
            limit = self.steering_limit
            steering = min(limit, max(-limit, request.steering))
            reason = 'manual'
            if self.refresh:
                if steering and self.refresh.direction not in (0, steering):
                    return self._stop('release before changing direction')
                reason = self.refresh.sample(steering, issued, now)
                if reason is None:
                    return self.latest
                if self.refresh.end is None:
                    steering = 0
            self.last_tick = issued
            self.deadline = self._deadline(issued)
            return self._publish(reason, request, VehicleCommand(steering, throttle))

    def _motor_sample(self, request, issued, now):
        """Only current keys may refresh a single, non-extendable window."""
        if abs(request.steering) not in (0, self.steering_limit) or request.throttle not in (0, self.throttle_limit):
            return self._stop('invalid motor request', request)
        if self.integrated:
            if ((self.held.throttle and not request.throttle)
                    or (self.held.steering and self.held.steering != request.steering)):
                return self._stop('key released or direction changed')
            self.held = request
        if ((self.integrated or self.straight) and request == NEUTRAL and self.latest.reason == 'motor ready'
                and issued - self.last_tick < PERIOD_S):
            return self.latest
        if request == NEUTRAL:
            if self.pulse_end is not None:
                return self._stop('motor released')
            self.last_tick = issued
            self.deadline = self._deadline(issued)
            return self._publish('motor ready', NEUTRAL, NEUTRAL)
        first = self.pulse_end is None
        if first:
            end = issued + self.transport.duration_s
            if end > self.trial_end or now >= end:
                return self._stop('insufficient pulse time')
            self.pulse_end = end
        elif not self.motor_window:
            return self.latest
        # The first alignment packet has zero propulsion. If the next
        # camera image is still being processed, poll again within this
        # same slot. Never advance the schedule or extend the deadline.
        if (self.race and self.sequence_index == 1 and self.motor_window
                and getattr(self.transport, 'setup_slot', None) == 0
                and getattr(self.transport.lane, 'anchor', None) is not None
                and self.transport.setup_frame is not None
                and self.transport.evidence.get('frame_sequence') == self.transport.setup_frame
                and self.motor_window.next_at <= now < self.motor_window.next_at + PERIOD_S/2):
            return self.latest
        self.last_tick = issued
        self.deadline = min(self._deadline(issued), self.pulse_end)
        if self.motor_window:
            self.deadline = min(self.deadline, issued + MOTOR_INPUT_TTL_S)
            motor_deadline = self.deadline
            if self.turn_end is not None:
                self.deadline = min(self.deadline, self.turn_end)
            if now >= self.deadline:
                return self._stop('expired')
            if self.transport.iphone_sequence:
                target = self.pulse_end - self.transport.duration_s + self.sequence_index * PERIOD_S
                if now >= target + PERIOD_S / 2 or now - issued >= PERIOD_S / 2:
                    return self._stop('sequence slot missed')
            # Center a full race turn a little early, leaving the next
            # propulsion refresh on its original grid. Never queue a turn.
            if (self.turn_end is not None and now >= self.turn_end - .015
                    and now < self.motor_window.next_at):
                self.motor_window.next_at += PERIOD_S
            elif self.motor_window.sample(1, issued, now) is None:
                return self.latest
        validated = request
        if self.transport.iphone_sequence:
            if (self.sequence_index >= len(self.transport.sequence) - 1
                    or self.sequence_index != self.transport.active_packets):
                return self._stop('sequence mismatch')
            if self.integrated and self.drive_index != self.transport.drive_packets:
                return self._stop('drive sequence mismatch')
            drive = 128
            if request.throttle:
                drive = self.transport.sequence[self.drive_index]
                self.drive_index += 1
            if self.keeping:
                try:
                    request = VehicleCommand(self.transport.correction(), request.throttle)
                    if self.race:
                        drive = self.transport.sequence[self.sequence_index]
                        if self.transport.autonomous_turns:
                            if not request.steering:
                                self.turn_end = None
                                self.deadline = motor_deadline
                            elif self.turn_end is None or getattr(self.transport, 'renew_turn', False):
                                self.turn_end = issued + LIMIT_S
                            elif now >= self.turn_end - .015:
                                return self._stop('steering deadline')
                except ValueError as exc:
                    if getattr(self.transport, 'edge_align', False) is True:
                        self.emergency = True
                    return self._stop(str(exc))
            validated = VehicleCommand(request.steering, (drive - 128) / 18)
            self.sequence_index += 1
        return self._publish('motor pulse' if first else 'motor refresh', request, validated)

    def _video_stop_reason(self):
        if getattr(self.transport, 'edge_align', False) is True:
            self.emergency = True
        if self.keeping:
            gate = self.transport.evidence.get('gate')
            return 'lane continuity lost' if gate == 'straight' else gate or 'E.5 lane lost'
        if not self.lane_required:
            return 'camera lost or changed'
        if self.transport.evidence.get('gate') == 'no forward motion detected':
            return 'no forward motion detected'
        return 'lane or video lost'

    def check(self):
        with self.lock:
            if self.closed:
                return
            if self.armed and self.logger and self.logger.error:
                self._stop('log failed')
            elif self.transport.connected != self.latest.connected:
                self._stop('link restored' if self.transport.connected else 'link lost')
            elif self.armed and self.transport.session != self.session:
                self._stop('session changed')
            elif self.armed and self.trial_end is not None and self.clock() >= self.trial_end:
                self._stop('trial ended')
            elif self.armed and self.pulse_end is not None and self.clock() >= self.pulse_end:
                self._stop('motor timeout')
            elif self.armed and self.video_required and self.current_video() != self.armed_video:
                self._stop(self._video_stop_reason())
            elif self.armed and self.clock() >= self.deadline:
                self._stop('watchdog expired')
            elif self.armed and self.refresh and self.refresh.expire(self.clock()):
                # Center even if Tk stalls. Do not renew the input watchdog here.
                self._publish('hold limit', NEUTRAL, NEUTRAL)

    def check_interval(self):
        interval = self.config.expiry_s / 5
        if self.motor:
            if not self.armed:
                return interval
            return max(0., min(.005, self.deadline - self.clock()))
        if self.refresh and self.armed:
            end = self.refresh.end
            due = self.deadline if end is None else min(self.deadline, end)
            return max(0, min(interval, due - self.clock()))
        return interval

    def snapshot(self):
        with self.lock:
            now = self.clock()
            while self.times and self.times[0] <= now - 1:
                self.times.popleft()
            return self.latest, len(self.times)

    def toggle_link(self):
        """Local test disconnect. No automatic recovery or movement."""
        with self.lock:
            if self.closed or self.transport.physical:
                return
            if self.transport.connected:
                self._stop('disconnect')
                self.transport.close()
                self._stop('link lost')
            else:
                self.transport.open()
                self._stop('link restored')

    def shutdown(self):
        with self.lock:
            if not self.closed:
                self.closed = True
                try:
                    self._stop('shutdown')
                finally:
                    self.transport.close()


class Watchdog:
    def __init__(self, controller):
        self.controller = controller
        self.done = Event()
        self.thread = Thread(target=self._run, name='control-watchdog', daemon=True)

    def _run(self):
        while not self.done.is_set():
            delay = self.controller.check_interval()
            if self.controller.motor and self.controller.armed and delay <= .005:
                # Event.wait(5 ms) often overshot by a scheduler tick on the test PC.
                if delay > 0:
                    time.sleep(delay)
            elif self.done.wait(delay):
                return
            self.controller.check()

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *args):
        self.done.set()
        if self.controller.motor:
            # Request neutral before joining a possibly sleeping monitor.
            self.controller.shutdown()
        self.thread.join()
        if not self.controller.motor:
            self.controller.shutdown()
