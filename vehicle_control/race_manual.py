"""Operator-only input for the supervised short race recorder."""
from .model import NEUTRAL, VehicleCommand, number
from .protocol import IPHONE_THROTTLE, app_packet
from .refresh import PERIOD_S
from .transport import MOTOR_INPUT_TTL_S


class ManualDrive:
    def __init__(self):
        self.keys = frozenset()
        self.next_at = 0.
        self.drive_index = 0
        self.authorized = None

    def sample(self, keys, now):
        if keys-{'w','a','d'} or {'a','d'} <= keys:
            raise ValueError('invalid manual keys')
        released = self.keys-keys
        due = now >= self.next_at
        if not due and not released:
            return None
        if released & {'a','d'} and keys & {'a','d'}:
            raise ValueError('release steering before reversal')
        # Each fresh sample renews the held direction independently of W.
        self.keys = frozenset(keys)
        if due:
            self.next_at = (now if now-self.next_at>PERIOD_S/4 else self.next_at)+PERIOD_S
        turn = float(('d' in keys) - ('a' in keys))
        drive = 128
        if 'w' in keys:
            if due or not self.drive_index:
                self.drive_index += 1
            drive = IPHONE_THROTTLE[min(self.drive_index-1,7)]
        else:
            self.drive_index = 0
        request = VehicleCommand(turn,float('w' in keys))
        demand = VehicleCommand(turn,(drive-128)/18)
        self.authorized = (demand,now) if demand != NEUTRAL else None
        return request,demand

    def packet(self, link, demand, expires_at):
        auth,self.authorized = self.authorized,None
        if demand == NEUTRAL:
            return app_packet(128,128)
        now = link.clock()
        if (not auth or demand != auth[0] or not 0<=now-auth[1]<MOTOR_INPUT_TTL_S
                or not number(expires_at) or not now<expires_at<=now+MOTOR_INPUT_TTL_S
                or link.started_session is None or link.check_lane()!=link.started_session
                or not 0<=link.evidence['lane_age_ms']<100):
            raise PermissionError('Missing current manual authorization')
        steer = 0 if 'a' in self.keys else 255 if 'd' in self.keys else 128
        drive = (131,131,131,138,143,146)[min(self.drive_index-1,5)] if 'w' in self.keys else 128
        if link.steering_codes.get(demand.steering) != steer or demand.throttle != (drive-128)/18:
            raise PermissionError('Manual packet outside verified range')
        payload = app_packet(steer,drive)
        if payload != bytes.fromhex('ca47d5000800000066')+bytes((steer,drive,128,0,0,steer^drive^128,153)):
            raise ValueError('Manual packet mismatch')
        return payload
