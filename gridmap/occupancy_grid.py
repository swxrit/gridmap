"""
Occupancy grid mapping with a sonar "inverse sensor model".

The map is a 2-D array of cells. Each cell stores the LOG-ODDS that it is
occupied:  l = log(p / (1 - p)).   l = 0 means "unknown" (p = 0.5).

Why log-odds? Combining evidence becomes simple addition:
    l_new = l_old + (evidence from this reading)

For one sonar reading of range r, the HC-SR04 cone (~20 deg wide) tells us:
  * every cell inside the cone closer than r is probably FREE
  * cells on the arc at distance ~r are probably OCCUPIED (we don't know
    exactly where on the arc the echo came from, so we spread the evidence,
    weighting the centre of the beam more)
  * if there was no echo (r >= max range) we only trust a short free zone,
    because sonar often misses walls hit at a shallow angle (specular reflection).
"""
import math
import numpy as np

from .config import GridConfig, SonarConfig


class OccupancyGrid:
    def __init__(self, cfg: GridConfig = None):
        self.cfg = cfg or GridConfig()
        c = self.cfg
        self.res = c.resolution
        self.ox, self.oy = c.origin_x, c.origin_y
        self.w = int(round(c.width_m / c.resolution))
        self.h = int(round(c.height_m / c.resolution))
        # array indexed [iy, ix]  (row = y, column = x)
        self.log_odds = np.zeros((self.h, self.w), dtype=np.float32)
        # world coordinates of every cell centre
        self.xc = self.ox + (np.arange(self.w) + 0.5) * self.res
        self.yc = self.oy + (np.arange(self.h) + 0.5) * self.res
        self.version = 0          # bumps on every update (lets others cache)
        self._occ_cache = (None, None)

    # ---------- coordinate helpers ----------
    def world_to_cell(self, x, y):
        return (np.floor((np.asarray(x) - self.ox) / self.res).astype(int),
                np.floor((np.asarray(y) - self.oy) / self.res).astype(int))

    def in_bounds(self, ix, iy):
        return (ix >= 0) & (ix < self.w) & (iy >= 0) & (iy < self.h)

    # ---------- probability views ----------
    def probability(self):
        return 1.0 - 1.0 / (1.0 + np.exp(self.log_odds))

    def occupied_mask(self):
        """Boolean array of cells we believe are walls (cached per version)."""
        v, m = self._occ_cache
        if v != self.version:
            thr = math.log(self.cfg.occ_threshold / (1 - self.cfg.occ_threshold))
            m = self.log_odds > thr
            self._occ_cache = (self.version, m)
        return m

    def known_mask(self):
        return np.abs(self.log_odds) > 0.05

    def counts(self):
        p = self.probability()
        occ = int((p > self.cfg.occ_threshold).sum())
        free = int((p < self.cfg.free_threshold).sum())
        return {"occupied": occ, "free": free,
                "explored_m2": round((occ + free) * self.res * self.res, 2)}

    # ---------- the mapping step ----------
    def update_sonar(self, sx, sy, beam_theta, r, sonar: SonarConfig):
        """Fuse one sonar reading taken from sensor position (sx, sy) pointing
        along beam_theta (world frame), measured range r."""
        no_echo = r >= sonar.max_range * 0.98 or r <= 0
        if no_echo:
            free_until = sonar.max_free_when_no_echo
        else:
            free_until = r - sonar.obstacle_thickness / 2
        reach = (free_until if no_echo else r + sonar.obstacle_thickness / 2) + self.res

        # only look at the box of cells the cone can touch (fast)
        ix0, iy0 = self.world_to_cell(sx - reach, sy - reach)
        ix1, iy1 = self.world_to_cell(sx + reach, sy + reach)
        ix0, iy0 = max(ix0, 0), max(iy0, 0)
        ix1, iy1 = min(ix1, self.w - 1), min(iy1, self.h - 1)
        if ix0 > ix1 or iy0 > iy1:
            return
        X, Y = np.meshgrid(self.xc[ix0:ix1 + 1], self.yc[iy0:iy1 + 1])
        dx, dy = X - sx, Y - sy
        d = np.hypot(dx, dy)
        ang = (np.arctan2(dy, dx) - beam_theta + np.pi) % (2 * np.pi) - np.pi
        # cells right next to the sensor have meaningless angles: treat them
        # as on-axis so they are simply marked free
        near = d < self.res
        ang = np.where(near, 0.0, ang)
        in_cone = np.abs(ang) <= sonar.half_angle

        # The echo is most likely to come from near the beam axis, so occupied
        # evidence is a narrow gaussian across the cone (1.0 on the axis, 0.14
        # at the edge). Free-space evidence is nearly uniform across the cone:
        # if nothing echoed closer than r, the whole cone up to r was empty.
        rel = ang / sonar.half_angle
        w_occ = np.exp(-0.5 * (rel / 0.5) ** 2)
        w_free = 1.0 - 0.3 * rel ** 2

        sub = self.log_odds[iy0:iy1 + 1, ix0:ix1 + 1]
        free = in_cone & (d < free_until) & (d >= sonar.min_range * 0.5)
        free_w = 0.5 if no_echo else 1.0
        sub[free] += self.cfg.l_free * free_w * w_free[free]

        if not no_echo:
            occ = in_cone & (np.abs(d - r) <= sonar.obstacle_thickness / 2)
            sub[occ] += self.cfg.l_occ * w_occ[occ]

        np.clip(sub, self.cfg.l_min, self.cfg.l_max, out=sub)
        self.version += 1

    # ---------- ray casting (used by the particle filter) ----------
    def expected_ranges(self, poses, servo_angle, sonar: SonarConfig, n_rays=5):
        """For each candidate robot pose (N x 3 array), what range would the
        sonar report on THIS map? Returns array (N,). Casts n_rays across the
        cone and takes the nearest hit, like a real sonar."""
        poses = np.atleast_2d(poses)
        th = poses[:, 2]
        sx = poses[:, 0] + sonar.sensor_offset_x * np.cos(th)
        sy = poses[:, 1] + sonar.sensor_offset_x * np.sin(th)
        offs = np.linspace(-sonar.half_angle, sonar.half_angle, n_rays)
        angles = th[:, None] + servo_angle + offs[None, :]                 # N,K
        steps = np.arange(sonar.min_range, sonar.max_range, self.res * 0.7)  # S
        px = sx[:, None, None] + np.cos(angles)[:, :, None] * steps         # N,K,S
        py = sy[:, None, None] + np.sin(angles)[:, :, None] * steps
        ix = np.floor((px - self.ox) / self.res).astype(np.int32)
        iy = np.floor((py - self.oy) / self.res).astype(np.int32)
        ok = (ix >= 0) & (ix < self.w) & (iy >= 0) & (iy < self.h)
        occ = self.occupied_mask()
        hit = np.zeros(ix.shape, dtype=bool)
        hit[ok] = occ[iy[ok], ix[ok]]
        any_hit = hit.any(axis=2)
        first = hit.argmax(axis=2)
        r = np.where(any_hit, steps[first], sonar.max_range)                # N,K
        return r.min(axis=1)

    # ---------- import / export ----------
    def sparse_cells(self, eps=0.05):
        """(ix, iy, log_odds) for every non-unknown cell - for the database."""
        iy, ix = np.nonzero(np.abs(self.log_odds) > eps)
        return list(zip(ix.tolist(), iy.tolist(), self.log_odds[iy, ix].astype(float).tolist()))

    def load_sparse(self, cells):
        self.log_odds[:] = 0
        for ix, iy, l in cells:
            if 0 <= ix < self.w and 0 <= iy < self.h:
                self.log_odds[iy, ix] = l
        self.version += 1

    def to_gray(self):
        """uint8 image, 0 = wall (black), 255 = free (white), 128 = unknown.
        Row 0 is the TOP of the map (y max) so it displays the right way up."""
        img = (255 * (1.0 - self.probability())).astype(np.uint8)
        return np.flipud(img)
