"""Software demands and separate, optional physical measurements."""

from dataclasses import dataclass, fields
import json
import math
from pathlib import Path


def number(value):
    return type(value) is int or (type(value) is float and math.isfinite(value))


@dataclass(frozen=True)
class VehicleConfig:
    max_throttle: float = .30
    max_steering: float = .60
    acceleration: float = .60  # normalized units per second
    expiry_s: float = .25

    def __post_init__(self):
        for value in (self.max_throttle, self.max_steering):
            if not number(value) or not 0 < value <= 1:
                raise ValueError('Limits must be in (0, 1].')
        if not number(self.acceleration) or not 0 < self.acceleration <= 10:
            raise ValueError('Acceleration must be in (0, 10].')
        if not number(self.expiry_s) or not .05 <= self.expiry_s <= 1:
            raise ValueError('Expiry must be in [0.05, 1] seconds.')


@dataclass(frozen=True)
class VehicleCommand:
    steering: float = 0.  # negative left, positive right
    throttle: float = 0.  # negative reverse, positive forward

    def __post_init__(self):
        if not all(number(v) and -1 <= v <= 1 for v in (self.steering, self.throttle)):
            raise ValueError('Expected finite normalized demands in [-1, 1].')

    @classmethod
    def from_proposal(cls, wheel, speed):
        """Convert a valid forward-only overlay proposal to software units."""
        if not all(number(v) and 0 <= v <= 100 for v in (wheel, speed)):
            raise ValueError('Expected Wheel and Speed in [0, 100].')
        return cls(wheel / 50 - 1, speed / 100)


NEUTRAL = VehicleCommand()


@dataclass(frozen=True)
class CalibrationProfile:
    """Local measurement notes only. None means unknown. Never a command map."""

    neutral_deg: float | None = None
    left_limit_deg: float | None = None
    right_limit_deg: float | None = None
    moving_throttle_pct: float | None = None
    sustainable_cm_s: float | None = None
    steering_response_ms: float | None = None
    motor_response_ms: float | None = None
    left_radius_cm: float | None = None
    right_radius_cm: float | None = None
    stopping_cm: float | None = None
    app_steering_pct: float | None = None

    def __post_init__(self):
        for item in fields(self):
            value = getattr(self, item.name)
            if value is None:
                continue
            if (not number(value) or (not item.name.endswith('_deg') and value < 0)
                    or (item.name.endswith('_pct') and value > 100)):
                raise ValueError(f'Invalid measurement for {item.name}.')

    @classmethod
    def load(cls, path):
        return cls(**json.loads(Path(path).read_text(encoding='utf-8-sig')))
