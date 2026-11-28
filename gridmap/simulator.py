"""
A simulated GRIDMAP robot, so you can develop and demo the software without
the hardware. It behaves like the real ESP32 robot:
  * differential drive with wheel slip
  * encoder + gyro odometry that slowly drifts (like the real thing)
  * HC-SR04 sonar on a sweeping servo, with a ~20 deg cone, noise, random
    outliers and missed echoes on shallow-angle walls (specular reflection)
It emits exactly the same packets the firmware sends over Wi-Fi.
"""
import math
import numpy as np

from .config import Config
from .geometry import wrap

# The default room (metres). The robot starts at (0, 0) facing +x.
# Each wall is a line segment (x1, y1, x2, y2).
def _box(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]

DEFAULT_WORLD = (
    _box(-1.0, -1.5, 5.0, 3.0)            # outer room 6 m x 4.5 m
    + [(2.0, 3.0, 2.0, 1.3)]              # partition wall from the top
    + [(3.6, 1.4, 5.0, 1.4)]              # wall making a nook on the right
    + _box(3.1, -0.9, 3.8, -0.3)          # a table / box
    + _box(0.7, 1.6, 1.0, 1.9)            # a pillar
    + _box(-0.6, -1.5, -0.2, -1.1)        # a cupboard in a corner
)


class SimRobot:
    def __init__(self, cfg: Config = None, world=None, seed=None):
        self.cfg = cfg or Config()
        self.rng = np.random.default_rng(seed)
        self.walls = np.array(world or DEFAULT_WORLD, dtype=float)
        self.truth = [0.0, 0.0, 0.0]
        self.odom = [0.0, 0.0, 0.0]
        self.t = 0.0
        self.cmd = (0, 0)
        # systematic errors, like a real robot (slightly different wheels, gyro bias)
        self.enc_scale = (1.0 + self.rng.normal(0, 0.01), 1.0 + self.rng.normal(0, 0.01))
        self.gyro_bias = self.rng.normal(0, 0.0008)        # rad/s left after calibration
        s = self.cfg.sonar
        self.sweep = list(range(s.sweep_min_deg, s.sweep_max_deg + 1, s.sweep_step_deg))
        self.sweep_i, self.sweep_dir = 0, 1
        self.sweep_period = 0.06
        self._next_ping = 0.0
        self._next_odom = 0.0
        self.battery = 8.2
        self.bumped = False
        self.sweeping = True

    # ---------- control ----------
    def set_drive(self, left, right):
        self.cmd = (max(-255, min(255, int(left))), max(-255, min(255, int(right))))

    def kidnap(self):
        """Teleport the robot somewhere random (odometry doesn't notice)."""
        for _ in range(500):
            x = self.rng.uniform(self.walls[:, [0, 2]].min(), self.walls[:, [0, 2]].max())
            y = self.rng.uniform(self.walls[:, [1, 3]].min(), self.walls[:, [1, 3]].max())
            if self._clearance(x, y) > 0.3:
                self.truth = [x, y, self.rng.uniform(-math.pi, math.pi)]
                return

    # ---------- geometry ----------
    def _clearance(self, x, y):
        a = self.walls[:, :2]
        b = self.walls[:, 2:]
        ab = b - a
        t = np.clip(((np.array([x, y]) - a) * ab).sum(1) / (ab * ab).sum(1), 0, 1)
        proj = a + ab * t[:, None]
        return float(np.min(np.hypot(proj[:, 0] - x, proj[:, 1] - y)))

    def _cast(self, ox, oy, ang):
        """Distance and incidence angle of a ray against all walls."""
        dx, dy = math.cos(ang), math.sin(ang)
        x1, y1, x2, y2 = self.walls.T
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        with np.errstate(divide="ignore", invalid="ignore"):
            t = ((x1 - ox) * ey - (y1 - oy) * ex) / den
            u = ((x1 - ox) * dy - (y1 - oy) * dx) / den
        ok = (np.abs(den) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1)
        if not ok.any():
            return math.inf, 0.0
        t = np.where(ok, t, np.inf)
        i = int(np.argmin(t))
        # incidence: angle between ray and wall normal
        nx, ny = -ey[i], ex[i]
        cos_inc = abs(dx * nx + dy * ny) / math.hypot(nx, ny)
        return float(t[i]), math.acos(min(1.0, cos_inc))

    def _sonar(self):
        s = self.cfg.sonar
        servo = math.radians(self.sweep[self.sweep_i])
        x, y, th = self.truth
        ox = x + s.sensor_offset_x * math.cos(th)
        oy = y + s.sensor_offset_x * math.sin(th)
        best = math.inf
        for off in np.linspace(-s.half_angle * 1.1, s.half_angle * 1.1, 9):
            d, inc = self._cast(ox, oy, th + servo + off)
            # shallow-angle hits reflect away (no echo) unless the wall is close
            if inc < math.radians(55) or d < 0.4:
                best = min(best, d)
        if self.rng.random() < 0.02:                    # random outlier
            best = self.rng.uniform(0.05, s.max_range)
        if best >= s.max_range:
            return servo, s.max_range                   # timeout = no echo
        best += self.rng.normal(0, 0.008 + 0.01 * best)
        return servo, float(max(s.min_range, best))

    def _advance_sweep(self):
        self.sweep_i += self.sweep_dir
        if self.sweep_i >= len(self.sweep) - 1 or self.sweep_i <= 0:
            self.sweep_dir *= -1
            self.sweep_i = max(0, min(len(self.sweep) - 1, self.sweep_i))

    # ---------- physics ----------
    def step(self, dt=0.02):
        """Advance the simulation by dt seconds. Returns list of packets."""
        r = self.cfg.robot
        vl = self.cmd[0] / 255.0 * r.max_wheel_speed
        vr = self.cmd[1] / 255.0 * r.max_wheel_speed
        if vl or vr:   # wheel slip noise
            vl *= 1 + self.rng.normal(0, 0.03)
            vr *= 1 + self.rng.normal(0, 0.03)
        v = (vl + vr) / 2
        w = (vr - vl) / r.wheel_base
        x, y, th = self.truth
        nth = wrap(th + w * dt)
        nx = x + v * dt * math.cos(th + w * dt / 2)
        ny = y + v * dt * math.sin(th + w * dt / 2)
        self.bumped = self._clearance(nx, ny) < r.radius
        if self.bumped:            # hit a wall: wheels stall, robot stays put
            vl = vr = 0.0
            nth, nx, ny = th, x, y
            w = 0.0
        self.truth = [nx, ny, nth]

        # odometry (what the ESP32 computes): encoders for distance, gyro for heading
        dl = vl * dt * self.enc_scale[0]
        dr = vr * dt * self.enc_scale[1]
        ds = (dl + dr) / 2
        gyro = w + self.gyro_bias + self.rng.normal(0, 0.002)
        ox, oy, oth = self.odom
        mid = oth + gyro * dt / 2
        self.odom = [ox + ds * math.cos(mid), oy + ds * math.sin(mid), wrap(oth + gyro * dt)]
        self.battery = max(6.4, self.battery - 2e-6 * (abs(self.cmd[0]) + abs(self.cmd[1])) * dt)

        self.t += dt
        out = []
        tms = int(self.t * 1000)
        if self.sweeping and self.t >= self._next_ping:
            self._next_ping = self.t + self.sweep_period
            servo, rng = self._sonar()
            out.append({"k": "s", "t": tms, "x": self.odom[0], "y": self.odom[1],
                        "th": self.odom[2], "a": servo, "r": rng})
            self._advance_sweep()
        if self.t >= self._next_odom:
            self._next_odom = self.t + 0.1
            out.append({"k": "o", "t": tms, "x": self.odom[0], "y": self.odom[1],
                        "th": self.odom[2], "v": round(self.battery, 2), "q": -55,
                        "b": int(self.bumped)})
        return out

    # ---------- ground truth map (for measuring accuracy) ----------
    def truth_grid(self, grid):
        """Boolean array, same shape as grid, True where a real wall is."""
        occ = np.zeros((grid.h, grid.w), dtype=bool)
        for x1, y1, x2, y2 in self.walls:
            n = int(math.hypot(x2 - x1, y2 - y1) / (grid.res / 3)) + 2
            xs = np.linspace(x1, x2, n)
            ys = np.linspace(y1, y2, n)
            ix, iy = grid.world_to_cell(xs, ys)
            ok = grid.in_bounds(ix, iy)
            occ[iy[ok], ix[ok]] = True
        return occ
