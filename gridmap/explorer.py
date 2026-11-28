"""
Autonomous exploration: a simple, robust "wander and avoid" behaviour that
uses the latest sonar sweep (robot frame):
  * drive forward, steering gently toward the more open side
  * obstacle ahead  -> stop, turn toward the open side, wait for a fresh look
  * very close      -> back up first
  * every so often  -> random turn, so the robot doesn't loop the same path
Works identically for the simulator and the real robot.
"""
import random

FORWARD_PWM = 150
TURN_PWM = 130


class Explorer:
    def __init__(self, seed=None):
        self.rnd = random.Random(seed)
        self.state = "forward"
        self.until = 0.0
        self.turn_dir = 1
        self.next_wander = 10.0
        self.mark = 0          # reading count when a turn finished

    @staticmethod
    def _get(ranges, angles, default=3.0):
        vals = [ranges[a] for a in angles if a in ranges]
        return vals or [default]

    def command(self, now, ranges, n_readings):
        """now: seconds; ranges: {servo_deg: range_m} from the latest sweep;
        n_readings: total readings so far. Returns (left_pwm, right_pwm)."""
        front = min(self._get(ranges, (-15, 0, 15)))
        left = sum(self._get(ranges, (30, 45, 60, 75, 90))) / len(self._get(ranges, (30, 45, 60, 75, 90)))
        right = sum(self._get(ranges, (-30, -45, -60, -75, -90))) / len(self._get(ranges, (-30, -45, -60, -75, -90)))

        if self.state == "back":
            if now < self.until:
                return (-120, -120)
            self._start_turn(now, left, right)
        if self.state == "turn":
            if now < self.until:
                return (-TURN_PWM * self.turn_dir, TURN_PWM * self.turn_dir)
            self.state, self.mark = "look", n_readings
        if self.state == "look":
            # stand still until the sweep has passed over the front again
            if n_readings - self.mark < 14:
                return (0, 0)
            self.state = "forward"

        # forward state
        if front < 0.22:
            self.state, self.until = "back", now + 0.6
            return (-120, -120)
        if front < 0.45:
            self._start_turn(now, left, right)
            return (0, 0)
        if now > self.next_wander:
            self.next_wander = now + self.rnd.uniform(8, 15)
            self._start_turn(now, left, right, randomize=True)
            return (0, 0)
        steer = max(-40, min(40, 30 * (left - right)))
        # slow down near obstacles
        base = FORWARD_PWM if front > 0.8 else 110
        return (int(base - steer), int(base + steer))

    def _start_turn(self, now, left, right, randomize=False):
        if randomize or abs(left - right) < 0.15:
            self.turn_dir = self.rnd.choice((-1, 1))
        else:
            self.turn_dir = 1 if left > right else -1
        self.state = "turn"
        self.until = now + self.rnd.uniform(0.5, 1.4)
