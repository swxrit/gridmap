"""
Monte Carlo Localization (MCL) - a particle filter for the robot's pose.

Idea: keep N guesses ("particles") of where the robot might be.
  1. PREDICT  - when the wheels report motion, move every particle by that
                motion plus some random noise (wheels slip, gyro drifts).
  2. WEIGHT   - when a sonar reading arrives, ask each particle: "if the robot
                were really at your pose, what range would the sonar see on
                the map?" Particles whose prediction matches the real reading
                get a higher weight.
  3. RESAMPLE - throw away unlikely particles, duplicate likely ones.
The weighted average of the particles is our pose estimate.

Reference: Thrun, Burgard & Fox, "Probabilistic Robotics", chapters 5, 6, 8.
"""
import math
import numpy as np

from .config import ParticleConfig, SonarConfig
from .geometry import wrap


class ParticleFilter:
    def __init__(self, cfg: ParticleConfig = None, seed=None, n=None):
        self.cfg = cfg or ParticleConfig()
        self.rng = np.random.default_rng(seed)
        self.n = n or self.cfg.n_particles
        self.p = np.zeros((self.n, 3))           # x, y, theta
        self.w = np.full(self.n, 1.0 / self.n)   # weights (sum to 1)
        self.resample_count = 0
        self.injected = 0                        # random particles added (augmented MCL)
        self.w_slow = self.w_fast = None         # long/short-term average likelihood

    # ---------- initialisation ----------
    def init_at(self, pose, xy_std=0.02, th_std=0.02):
        self.p[:, 0] = pose[0] + self.rng.normal(0, xy_std, self.n)
        self.p[:, 1] = pose[1] + self.rng.normal(0, xy_std, self.n)
        self.p[:, 2] = wrap(pose[2] + self.rng.normal(0, th_std, self.n))
        self.w[:] = 1.0 / self.n

    def init_global(self, grid):
        """Robot could be anywhere free on the map ('kidnapped robot')."""
        p = grid.probability()
        iy, ix = np.nonzero(p < grid.cfg.free_threshold)
        if len(ix) == 0:
            raise ValueError("map has no free cells to spread particles over")
        k = self.rng.integers(0, len(ix), self.n)
        self.p[:, 0] = grid.xc[ix[k]] + self.rng.uniform(-grid.res / 2, grid.res / 2, self.n)
        self.p[:, 1] = grid.yc[iy[k]] + self.rng.uniform(-grid.res / 2, grid.res / 2, self.n)
        self.p[:, 2] = self.rng.uniform(-math.pi, math.pi, self.n)
        self.w[:] = 1.0 / self.n

    # ---------- 1. predict ----------
    def predict(self, d):
        """d = (dx, dy, dtheta): odometry motion in the robot's previous frame."""
        dx, dy, dth = d
        trans = math.hypot(dx, dy)
        if trans < 1e-5 and abs(dth) < 1e-5:
            return
        # decompose into rotate - translate - rotate (handles reversing too)
        rot1 = math.atan2(dy, dx) if trans > 1e-4 else 0.0
        if abs(rot1) > math.pi / 2:          # driving backwards
            rot1 = wrap(rot1 - math.pi)
            trans = -trans
        rot2 = wrap(dth - rot1)
        a = self.cfg
        at, ar1, ar2 = abs(trans), abs(rot1), abs(rot2)
        s_r1 = math.sqrt(a.alpha1 * ar1 ** 2 + a.alpha2 * at ** 2) + 1e-4
        s_t = math.sqrt(a.alpha3 * at ** 2 + a.alpha4 * (ar1 ** 2 + ar2 ** 2)) + 1e-4
        s_r2 = math.sqrt(a.alpha1 * ar2 ** 2 + a.alpha2 * at ** 2) + 1e-4
        r1 = rot1 + self.rng.normal(0, s_r1, self.n)
        t = trans + self.rng.normal(0, s_t, self.n)
        r2 = rot2 + self.rng.normal(0, s_r2, self.n)
        self.p[:, 0] += t * np.cos(self.p[:, 2] + r1)
        self.p[:, 1] += t * np.sin(self.p[:, 2] + r1)
        self.p[:, 2] = wrap(self.p[:, 2] + r1 + r2)

    # ---------- 2. weight ----------
    def likelihood(self, z, z_exp, sonar: SonarConfig):
        """Beam model: p(measured z | expected z_exp) as a mixture of
        hit (gaussian), short (unexpected obstacle), max (no echo), random."""
        c = self.cfg
        zmax = sonar.max_range
        no_echo = z >= zmax * 0.98
        p_hit = np.exp(-0.5 * ((z - z_exp) / c.sigma_hit) ** 2) / (c.sigma_hit * math.sqrt(2 * math.pi))
        p_short = np.where(z < z_exp, c.lambda_short * np.exp(-c.lambda_short * z), 0.0)
        p_max = 1.0 if no_echo else 0.0
        p_rand = 1.0 / zmax
        if no_echo:
            # a no-echo reading is only weak evidence (sonar misses walls a lot)
            return c.z_max * p_max + c.z_rand * p_rand + c.z_hit * 0.5 * (z_exp >= zmax * 0.98)
        return c.z_hit * p_hit + c.z_short * p_short + c.z_rand * p_rand

    def update(self, grid, servo_angle, z, sonar: SonarConfig, power=1.0, augmented=False):
        """power < 1 'tempers' the update (trust each reading less).
        augmented=True enables recovery by injecting random particles."""
        z_exp = grid.expected_ranges(self.p, servo_angle, sonar, self.cfg.rays_per_beam)
        lik = self.likelihood(z, z_exp, sonar)
        if power != 1.0:
            lik = lik ** power
        if augmented:
            w_avg = float(np.sum(self.w * lik))
            if self.w_slow is None:
                self.w_slow = self.w_fast = w_avg
            self.w_slow += self.cfg.alpha_slow * (w_avg - self.w_slow)
            self.w_fast += self.cfg.alpha_fast * (w_avg - self.w_fast)
        self.w *= lik + 1e-12
        s = self.w.sum()
        if s <= 0 or not np.isfinite(s):
            self.w[:] = 1.0 / self.n
        else:
            self.w /= s
        if self.n_eff() < self.cfg.resample_ratio * self.n:
            self.resample()
            if augmented:
                self._inject_random(grid)
            return True
        return False

    def _inject_random(self, grid):
        """Augmented MCL (Thrun et al., Table 8.3): if recent readings fit much
        worse than usual (w_fast << w_slow), replace some particles with random
        ones so the filter can find the true pose again."""
        if not self.w_slow:
            return
        p_inject = max(0.0, 1.0 - self.w_fast / self.w_slow)
        k = int(self.rng.binomial(self.n, min(p_inject, 0.25)))
        if k == 0:
            return
        prob = grid.probability()
        iy, ix = np.nonzero(prob < grid.cfg.free_threshold)
        if len(ix) == 0:
            return
        j = self.rng.integers(0, len(ix), k)
        idx = self.rng.choice(self.n, k, replace=False)
        self.p[idx, 0] = grid.xc[ix[j]]
        self.p[idx, 1] = grid.yc[iy[j]]
        self.p[idx, 2] = self.rng.uniform(-math.pi, math.pi, k)
        self.injected += k

    def n_eff(self):
        return 1.0 / np.sum(self.w ** 2)

    # ---------- 3. resample ----------
    def resample(self):
        """Low-variance (systematic) resampling."""
        positions = (self.rng.random() + np.arange(self.n)) / self.n
        cum = np.cumsum(self.w)
        cum[-1] = 1.0
        idx = np.searchsorted(cum, positions)
        self.p = self.p[idx].copy()
        # tiny jitter keeps particles from collapsing onto one point
        self.p[:, 0] += self.rng.normal(0, 0.005, self.n)
        self.p[:, 1] += self.rng.normal(0, 0.005, self.n)
        self.p[:, 2] = wrap(self.p[:, 2] + self.rng.normal(0, 0.003, self.n))
        self.w[:] = 1.0 / self.n
        self.resample_count += 1

    # ---------- estimate ----------
    def estimate(self):
        x = float(np.sum(self.w * self.p[:, 0]))
        y = float(np.sum(self.w * self.p[:, 1]))
        th = math.atan2(float(np.sum(self.w * np.sin(self.p[:, 2]))),
                        float(np.sum(self.w * np.cos(self.p[:, 2]))))
        return (x, y, th)

    def spread(self):
        """Standard deviation of particle positions (m) - our uncertainty."""
        x, y, _ = self.estimate()
        return float(math.sqrt(np.sum(self.w * ((self.p[:, 0] - x) ** 2 + (self.p[:, 1] - y) ** 2))))
