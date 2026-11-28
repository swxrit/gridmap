"""
The mapping engine. Feed it odometry + sonar readings (from the real robot,
the simulator, or a database replay) and it keeps:
  * the occupancy grid (map)
  * the best estimate of the robot's pose

Two modes:
  mapping       - build a new map. Pose comes from odometry, optionally
                  corrected by the particle filter against the map built so
                  far ("correct=True" -> a simple form of SLAM).
  localization  - the map is fixed (loaded from the database); the particle
                  filter finds where the robot is on it, even if it starts
                  with no idea (global localization).
"""
import math
from collections import deque

from .config import Config
from .geometry import relative, compose, sensor_pose
from .occupancy_grid import OccupancyGrid
from .particle_filter import ParticleFilter


class Mapper:
    def __init__(self, cfg: Config = None, mode="mapping", correct=True,
                 grid: OccupancyGrid = None, start_pose=None, seed=None):
        self.cfg = cfg or Config()
        if mode not in ("mapping", "localization"):
            raise ValueError("mode must be 'mapping' or 'localization'")
        self.mode = mode
        self.correct = correct
        self.grid = grid or OccupancyGrid(self.cfg.grid)
        self.pf = ParticleFilter(self.cfg.pf, seed)
        if mode == "localization" and start_pose is None:
            self.pf = ParticleFilter(self.cfg.pf, seed, n=self.cfg.pf.n_particles_global)
        self.use_pf = (mode == "localization") or correct
        self.pose = tuple(start_pose) if start_pose else (0.0, 0.0, 0.0)
        if mode == "localization" and start_pose is None:
            self.pf.init_global(self.grid)
            self.pose = self.pf.estimate()
        else:
            self.pf.init_at(self.pose)
        self.last_odom = None
        self._adopt_first_odom = (mode == "mapping" and start_pose is None)
        self.n_readings = 0
        self.trail = deque(maxlen=4000)
        self.recent_beams = deque(maxlen=13)   # for drawing sonar rays
        self.latest_by_angle = {}              # servo_deg -> range, for the explorer

    # ------------------------------------------------------------------
    def on_odometry(self, odom):
        odom = tuple(odom)
        if self.last_odom is None:
            self.last_odom = odom
            if self._adopt_first_odom:          # map frame = odometry frame from the first packet
                self.pose = odom
                self.pf.init_at(odom)
            return self.pose
        d = relative(self.last_odom, odom)
        self.last_odom = odom
        if self.use_pf:
            self.pf.predict(d)
            self.pose = self.pf.estimate()
        else:
            self.pose = compose(self.pose, d)
        jump = math.hypot(self.pose[0] - self.trail[-1][0], self.pose[1] - self.trail[-1][1]) \
            if self.trail else 1.0
        if self.trail and jump > 0.3:
            self.trail.clear()          # the estimate snapped to a new place: start a fresh track
        if not self.trail or jump > 0.02:
            self.trail.append(self.pose)
        return self.pose

    def on_reading(self, odom, servo_angle, rng):
        """One sonar reading. odom = robot odometry pose when it was taken,
        servo_angle in radians (0 = straight ahead, + = left), rng in metres."""
        self.on_odometry(odom)
        sonar = self.cfg.sonar
        resampled = False
        if self.mode == "localization":
            resampled = self.pf.update(self.grid, servo_angle, rng, sonar,
                                       power=self.cfg.pf.localization_power, augmented=True)
            self.pose = self.pf.estimate()
        elif self.correct:
            no_echo = rng >= sonar.max_range * 0.98
            enough_map = int(self.grid.occupied_mask().sum()) >= self.cfg.pf.min_occupied_cells
            if enough_map and not no_echo:
                resampled = self.pf.update(self.grid, servo_angle, rng, sonar,
                                           power=self.cfg.pf.mapping_power)
                self.pose = self.pf.estimate()
        if self.mode == "mapping":
            sx, sy, beam = sensor_pose(self.pose, servo_angle, sonar.sensor_offset_x)
            self.grid.update_sonar(sx, sy, beam, rng, sonar)
        sx, sy, beam = sensor_pose(self.pose, servo_angle, sonar.sensor_offset_x)
        self.recent_beams.append((sx, sy, beam, rng))
        self.latest_by_angle[int(round(math.degrees(servo_angle)))] = rng
        self.n_readings += 1
        return resampled

    def uncertainty(self):
        return self.pf.spread() if self.use_pf else None
