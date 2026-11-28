"""
Real-robot driving helpers (laptop side, so no reflash is needed).

1. CommandOdometry - where the robot really is, worked out from the drive commands the laptop
   actually sends. The robot's own estimate assumes speed grows evenly with the command, but
   the motor Uno lifts any command >= 20 into PWM 170..255 (MIN_RUN_PWM), so a "slow" 150
   really runs at PWM 220. That mismatch made maps swirl. Here we model what the Uno does,
   and scale it with speeds measured on the real robot (robot_calibration.json).

2. AutoGate - stop-and-go for auto-explore. The sonar only looks straight ahead about once a
   second (it sweeps -90..+90), so continuous driving outruns it and crashes. The gate drives
   in short, slow bursts and then waits, stopped, until a fresh straight-ahead reading arrives.
"""
import json
import math
import os

# must match motor_controller_uno.ino
UNO_DEADBAND, UNO_MIN_RUN, UNO_MAX = 20, 170, 255
U_ZERO = 100          # speed model: fraction of full = (PWM - U_ZERO) / (255 - U_ZERO)

CAL_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "robot_calibration.json")
DEFAULT_CAL = {"v_full": 1.5, "w_full": 6.0, "dead_time": 0.12}   # m/s, rad/s at PWM 255; s before wheels move


def uno_pwm(c):
    """The PWM the Uno really applies for drive command c (-255..255), signed."""
    a = min(abs(int(c)), 255)
    if a < UNO_DEADBAND:
        return 0
    u = UNO_MIN_RUN + a * (UNO_MAX - UNO_MIN_RUN) // UNO_MAX
    return u if c > 0 else -u


def speed_frac(c):
    """Fraction of full speed a wheel side really turns at for command c (-1..1)."""
    u = uno_pwm(c)
    if u == 0:
        return 0.0
    f = (abs(u) - U_ZERO) / (UNO_MAX - U_ZERO)
    return f if u > 0 else -f


def load_calibration():
    try:
        with open(CAL_PATH) as f:
            cal = json.load(f)
        return {"v_full": float(cal["v_full"]), "w_full": float(cal["w_full"]),
                "dead_time": float(cal.get("dead_time", DEFAULT_CAL["dead_time"])), "measured": True}
    except (OSError, ValueError, KeyError):
        return dict(DEFAULT_CAL, measured=False)


def save_calibration(v_full, w_full, dead_time):
    with open(CAL_PATH, "w") as f:
        json.dump({"v_full": round(v_full, 4), "w_full": round(w_full, 4), "dead_time": round(dead_time, 3)}, f, indent=2)


class CommandOdometry:
    def __init__(self, cal=None):
        cal = cal or load_calibration()
        self.v_full, self.w_full = cal["v_full"], cal["w_full"]
        self.dead_time = cal.get("dead_time", DEFAULT_CAL["dead_time"])
        self.x = self.y = self.th = 0.0
        self._key, self._t_on = (0, 0), 0.0     # current direction, and how long it's been commanded

    @property
    def pose(self):
        return (self.x, self.y, self.th)

    def step(self, cmd, dt, forward_blocked=False):
        """Advance by dt seconds of driving with cmd = (left, right)."""
        if dt <= 0 or dt > 0.5:            # skip gaps (link drops, pauses)
            return
        key = ((cmd[0] > 0) - (cmd[0] < 0), (cmd[1] > 0) - (cmd[1] < 0))
        if key == (0, 0):
            self._key, self._t_on = key, 0.0
            return
        if key != self._key:               # new move: the wheels need dead_time to get going
            self._key, self._t_on = key, 0.0
        before, self._t_on = self._t_on, self._t_on + dt
        dt = max(0.0, self._t_on - self.dead_time) - max(0.0, before - self.dead_time)
        if dt <= 0:
            return
        fl, fr = speed_frac(cmd[0]), speed_frac(cmd[1])
        v = self.v_full * (fl + fr) / 2.0
        w = self.w_full * (fr - fl) / 2.0
        if forward_blocked and v > 0:      # the robot's own safety stop refused to go forward
            return
        mid = self.th + w * dt / 2.0
        self.x += v * dt * math.cos(mid)
        self.y += v * dt * math.sin(mid)
        self.th = (self.th + w * dt + math.pi) % (2 * math.pi) - math.pi


class AutoGate:
    """Slow, stop-and-go version of whatever the explorer asks for.
    Measured on the real robot: even the slowest command the Uno will run moves it at ~0.8 m/s
    with charged batteries, while the sonar looks straight ahead only every ~0.8 s. So speed
    can't be lowered enough; instead every move (straight or turning) is a short burst, then
    the robot stands still until the sonar has had a fresh look. Still scans also map sharper."""
    FWD = 40          # command for driving straight (Uno PWM ~183, close to the slowest it runs)
    TURN = 50         # command for turning in place (Uno PWM ~186)
    BURST_S = 0.2     # move at most this long (~15 cm) ...
    LOOK_S = 0.6      # ... then stand still at least this long, and until a fresh look ahead

    def __init__(self):
        self.until = 0.0          # end of the current burst (0 = no burst running)
        self.look_from = None     # when we stopped to look

    def slow(self, cmd):
        l, r = cmd
        if l == 0 and r == 0:
            return (0, 0)
        if (l > 0) != (r > 0) and l != 0 and r != 0:           # spinning in place
            return (self.TURN if l > 0 else -self.TURN, self.TURN if r > 0 else -self.TURN)
        big = max(abs(l), abs(r))                                # forward/back with steering
        k = self.FWD / big
        return (int(round(l * k)), int(round(r * k)))

    def gate(self, cmd, now, front_seen_at):
        """cmd from the explorer; now = monotonic time; front_seen_at = monotonic time of the
        newest straight-ahead sonar reading. Returns the command to actually send."""
        s = self.slow(cmd)
        if s == (0, 0):
            return s
        if self.look_from is not None:        # stopped, waiting for a fresh look
            if now - self.look_from >= self.LOOK_S and front_seen_at > self.look_from:
                self.look_from = None
            else:
                return (0, 0)
        if self.until == 0.0:
            self.until = now + self.BURST_S
        if now >= self.until:                 # burst over: stop and look
            self.look_from = now
            self.until = 0.0
            return (0, 0)
        return s
