"""Bounded refresh grid. Only the safety controller advances it, under its lock."""

from dataclasses import dataclass


PERIOD_S = .050
LIMIT_S = .500
# Reserve time for a late Windows wake-up. Ten slots at 0...450 ms still fit.
GUARD_S = .020


@dataclass
class RefreshWindow:
    direction: float = 0
    end: float | None = None
    next_at: float = 0
    duration_s: float = LIMIT_S - GUARD_S

    def expire(self, now):
        if self.end is None or now < self.end:
            return False
        self.end = None  # Retain direction until a release has been sampled.
        return True

    def sample(self, direction, issued, now):
        """Return a dispatch reason or None for a skipped poll. Never queue motion."""
        if not direction:
            released = self.direction != 0
            self.direction = 0
            self.end = None
            return 'release' if released else 'manual'
        if not self.direction:
            self.direction = direction
            self.end = issued + self.duration_s
            self.next_at = issued
        if self.expire(now):
            return 'hold limit'
        if self.end is None:
            return 'release required'
        # Compare slot times at ns precision. Repeated float additions can put
        # the 150 ms slot just after an on-time 150 ms sample.
        if round((self.next_at - now) * 1e9) > 0 or self.next_at == self.end:
            return None
        # Use the original grid. Skip missed slots and avoid near-simultaneous sends.
        while self.next_at < now + PERIOD_S / 2:
            self.next_at += PERIOD_S
        if round((self.end - self.next_at) * 1e9) <= 0:
            self.next_at = self.end
        return 'manual'
