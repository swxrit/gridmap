"""Run with:  python -m unittest discover tests   (from the project folder)"""
import math
import os
import sqlite3
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from gridmap.config import Config                     # noqa: E402
from gridmap.occupancy_grid import OccupancyGrid      # noqa: E402
from gridmap.particle_filter import ParticleFilter    # noqa: E402
from gridmap.geometry import relative, compose        # noqa: E402
from gridmap.database import Database                 # noqa: E402
from gridmap.mapper import Mapper                     # noqa: E402
from gridmap.simulator import SimRobot                # noqa: E402
from gridmap.explorer import Explorer                 # noqa: E402
from gridmap.evaluate import map_accuracy             # noqa: E402


class TestGeometry(unittest.TestCase):
    def test_relative_compose_roundtrip(self):
        a, b = (1.0, 2.0, 0.3), (1.5, 2.7, 1.2)
        c = compose(a, relative(a, b))
        for u, v in zip(b, c):
            self.assertAlmostEqual(u, v, places=9)


class TestGrid(unittest.TestCase):
    def test_wall_ahead_is_marked(self):
        cfg = Config()
        g = OccupancyGrid(cfg.grid)
        for _ in range(5):
            g.update_sonar(0, 0, 0.0, 1.0, cfg.sonar)     # wall 1 m straight ahead
        p = g.probability()
        ix, iy = g.world_to_cell(1.0, 0.0)
        fx, fy = g.world_to_cell(0.5, 0.0)
        self.assertGreater(p[iy, ix], 0.65)     # occupied at 1 m
        self.assertLess(p[fy, fx], 0.35)        # free at 0.5 m
        bx, by = g.world_to_cell(-0.5, 0.0)
        self.assertAlmostEqual(p[by, bx], 0.5)  # behind the sensor: unknown

    def test_no_echo_only_clears_short_range(self):
        cfg = Config()
        g = OccupancyGrid(cfg.grid)
        g.update_sonar(0, 0, 0.0, cfg.sonar.max_range, cfg.sonar)
        p = g.probability()
        nx, ny = g.world_to_cell(0.5, 0.0)
        fx, fy = g.world_to_cell(2.5, 0.0)
        self.assertLess(p[ny, nx], 0.5)
        self.assertAlmostEqual(p[fy, fx], 0.5)

    def test_expected_range_matches_wall(self):
        cfg = Config()
        g = OccupancyGrid(cfg.grid)
        for _ in range(6):
            g.update_sonar(0, 0, 0.0, 1.5, cfg.sonar)
        r = g.expected_ranges(np.array([[-cfg.sonar.sensor_offset_x, 0, 0]]), 0.0, cfg.sonar)
        self.assertAlmostEqual(float(r[0]), 1.5, delta=0.1)


class TestParticleFilter(unittest.TestCase):
    def test_predict_moves_cloud(self):
        pf = ParticleFilter(Config().pf, seed=0)
        pf.init_at((0, 0, 0), 0.001, 0.001)
        for _ in range(10):
            pf.predict((0.1, 0.0, 0.0))
        x, y, th = pf.estimate()
        self.assertAlmostEqual(x, 1.0, delta=0.1)
        self.assertAlmostEqual(y, 0.0, delta=0.1)


class TestDatabase(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.db = Database(os.path.join(self.tmp, "t.db"))
        self.cfg = Config()
        self.rid = self.db.get_or_create_robot("r", "simulated", 0.135)

    def tearDown(self):
        self.db.close()

    def test_check_constraint_rejects_bad_range(self):
        sid = self.db.start_session(self.rid, "mapping", self.cfg.grid)
        self.db.add_reading(sid, 0, 0.0, 99.0, (0, 0, 0))
        with self.assertRaises(sqlite3.IntegrityError):
            self.db.flush()

    def test_trigger_blocks_readings_after_end(self):
        sid = self.db.start_session(self.rid, "mapping", self.cfg.grid)
        self.db.end_session(sid)
        self.db.add_reading(sid, 0, 0.0, 1.0, (0, 0, 0))
        with self.assertRaises(sqlite3.IntegrityError):
            self.db.flush()

    def test_localization_needs_a_map(self):
        with self.assertRaises(sqlite3.IntegrityError):
            self.db.start_session(self.rid, "localization", self.cfg.grid, base_map_id=None)

    def test_map_roundtrip_and_generated_state(self):
        sid = self.db.start_session(self.rid, "mapping", self.cfg.grid)
        g = OccupancyGrid(self.cfg.grid)
        for _ in range(4):
            g.update_sonar(0, 0, 0.0, 1.0, self.cfg.sonar)
        mid = self.db.save_map(sid, "m", g)
        g2 = self.db.load_map(mid)
        np.testing.assert_allclose(g.log_odds[np.abs(g.log_odds) > 0.05],
                                   g2.log_odds[np.abs(g.log_odds) > 0.05], atol=1e-5)
        _, rows = self.db.query("SELECT COUNT(*) FROM map_cells WHERE map_id=? AND state='occupied'", (mid,))
        self.assertEqual(rows[0][0], int((g.probability() > 0.65).sum()))
        _, ev = self.db.query("SELECT kind FROM events WHERE session_id=? AND kind='map_saved'", (sid,))
        self.assertEqual(len(ev), 1)   # written by the trigger


class TestEndToEnd(unittest.TestCase):
    def test_sim_mapping_and_replay(self):
        cfg = Config()
        tmp = tempfile.mkdtemp()
        db = Database(os.path.join(tmp, "e.db"))
        rid = db.get_or_create_robot("sim", "simulated", cfg.robot.wheel_base)
        sid = db.start_session(rid, "mapping", cfg.grid)
        sim, m, ex = SimRobot(cfg, seed=4), Mapper(cfg, correct=False), Explorer(seed=4)
        for i in range(int(90 / 0.02)):
            for p in sim.step(0.02):
                if p["k"] == "s":
                    m.on_reading((p["x"], p["y"], p["th"]), p["a"], p["r"])
                    db.add_reading(sid, p["t"], p["a"], p["r"], (p["x"], p["y"], p["th"]))
            if i % 5 == 0:
                sim.set_drive(*ex.command(sim.t, m.latest_by_angle, m.n_readings))
        acc = map_accuracy(m.grid, sim.truth_grid(m.grid))
        self.assertGreater(acc["wall_coverage"], 0.7)
        self.assertGreater(acc["free_correct"], 0.95)
        # replay from the database must give the identical map
        db.flush()
        m2 = Mapper(cfg, correct=False)
        for t, a, r, x, y, th in db.readings(sid):
            m2.on_reading((x, y, th), a, r)
        np.testing.assert_allclose(m.grid.log_odds, m2.grid.log_odds, atol=1e-4)
        db.close()


if __name__ == "__main__":
    unittest.main()


class TestPlanner(unittest.TestCase):
    def _room(self):
        """Known free 2 m x 2 m box with a wall across the middle (gap at the top)."""
        from gridmap.occupancy_grid import OccupancyGrid
        cfg = Config()
        g = OccupancyGrid(cfg.grid)
        X, Y = np.meshgrid(g.xc, g.yc)
        inside = (np.abs(X - 1) < 1) & (np.abs(Y) < 1)
        g.log_odds[inside] = -3.0
        g.log_odds[(np.abs(X - 1) >= 1) & (np.abs(X - 1) < 1.1) & (np.abs(Y) < 1.1)] = 3.0
        g.log_odds[(np.abs(Y) >= 1) & (np.abs(Y) < 1.1) & (np.abs(X - 1) < 1.1)] = 3.0
        g.log_odds[(np.abs(X - 1) < 0.05) & (Y < 0.4) & inside] = 3.0     # dividing wall
        g.version += 1
        return cfg, g

    def test_astar_goes_around_wall(self):
        from gridmap.planner import PlanGrid
        cfg, g = self._room()
        pg = PlanGrid(g, cfg.robot.radius, (0.4, -0.5, 0))
        path = pg.astar(pg.cell(0.4, -0.5), pg.cell(1.6, -0.5))
        self.assertIsNotNone(path)
        ys = [pg.world(i, j)[1] for i, j in path]
        self.assertGreater(max(ys), 0.4)      # had to go over the top of the wall

    def test_frontier_found_at_unknown_edge(self):
        from gridmap.planner import PlanGrid
        cfg, g = self._room()
        X, Y = np.meshgrid(g.xc, g.yc)
        g.log_odds[(X > 1.0) & (np.abs(Y) < 1)] = 0.0                       # right half unknown
        g.version += 1
        pg = PlanGrid(g, cfg.robot.radius, (0.4, -0.5, 0))
        fr = pg.frontiers(min_cells=1)
        self.assertTrue(fr)
        xs = [pg.world(*c.mean(axis=0))[0] for c in fr]
        self.assertTrue(any(0.8 < x < 1.2 for x in xs))

