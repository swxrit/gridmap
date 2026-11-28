"""
The App ties everything together:

   data source (sim / ESP32)  -->  Mapper (grid + particle filter)
                              -->  Database (raw readings, poses, telemetry)
   Explorer / manual driving  -->  drive commands back to the robot
   Web dashboard              <--  state snapshots as JSON
"""
import base64
import math
from collections import deque
import threading
import time

import numpy as np

from .config import Config
from .mapper import Mapper
from .planner import FrontierExplorer
from .realdrive import AutoGate, CommandOdometry, load_calibration


class App:
    def __init__(self, cfg: Config, db, source, mode="mapping", correct=False,
                 map_id=None, seed=None, auto=False):
        self.cfg, self.db, self.source = cfg, db, source
        self.mode = mode
        self.lock = threading.RLock()
        grid = None
        if mode == "localization":
            grid = db.load_map(map_id)
            cfg.grid = grid.cfg
        self.mapper = Mapper(cfg, mode=mode, correct=correct, grid=grid, seed=seed)
        robot_id = db.get_or_create_robot(source.name, source.kind, cfg.robot.wheel_base)
        self.session_id = db.start_session(robot_id, mode, cfg.grid, pose_correction=correct,
                                           base_map_id=map_id,
                                           notes=f"source={source.kind}")
        self.seed = seed
        # real robot: track position on the laptop from the commands really sent (see realdrive.py),
        # and drive auto-explore stop-and-go
        self.physical = getattr(source, "kind", "") == "physical"
        self.calibration = load_calibration() if self.physical else None
        self.lap_odom = CommandOdometry(self.calibration) if self.physical else None
        self.gate = AutoGate()
        self._last_ctrl = None
        self._front_seen = 0.0     # monotonic time of the newest straight-ahead sonar reading
        self.explorer = FrontierExplorer(cfg, seed=seed, mode=mode)
        self._tune_explorer()
        self.auto = auto
        self.manual = (0, 0)
        self.manual_until = 0.0
        self.cmd = (0, 0)
        self.t0_ms = None          # first robot timestamp (robot clock -> session clock)
        self._last_robot_t = 0     # last robot timestamp, to notice a robot restart
        self.t_ms = 0
        self.battery = None
        self.rssi = None
        self.bumped = False
        self._last_pose_log = -1e9
        self._last_flush = time.monotonic()
        self._was_connected = False
        self.running = False
        self.saved_maps = []
        self.flags = 0
        self.events = deque(maxlen=60)        # (t_s, level, text) for the console log
        self.history = deque(maxlen=900)      # 1 sample per second of robot time
        self._last_hist = -1.0
        self._readings_at = deque(maxlen=200)  # wall times of recent readings (rate)
        self.sweep = {}                        # servo_deg -> (range_m, t_s)
        self.last_servo_deg = 0
        self.converged = False
        self._pending_since = None
        self.wall_start = time.time()
        self.link = getattr(source, "port", None) or (
            "SIMULATOR" if source.kind == "simulated" else "WI-FI UDP :4210")
        self.event("info", f"Session {self.session_id} started · {mode} · link {self.link}")
        if self.physical:
            c = self.calibration
            self.event("info" if c["measured"] else "warn",
                       f"Position from laptop odometry · {'calibrated' if c['measured'] else 'NOT calibrated (guessed speeds)'}"
                       f" · {c['v_full']:.2f} m/s, {math.degrees(c['w_full']):.0f}°/s at full power")
        if auto:
            db.log_event(self.session_id, 0, "auto_on")
            self.event("info", "Autonomous exploration engaged")

    def _tune_explorer(self):
        if getattr(self, "physical", False):
            self.explorer.replan_following = 5.0     # the real robot moves in slow hops

    def event(self, level, text):
        self.events.append((round(self.t_ms / 1000.0 if hasattr(self, "t_ms") else 0, 1), level, text))

    # ------------------------------------------------------------------
    def handle_packet(self, p):
        t = int(p.get("t", 0))
        if self.t0_ms is None:
            self.t0_ms = t
        elif t + 1000 < self._last_robot_t:
            # the robot's clock jumped back: it restarted (power dip, reset button, reflash).
            # Re-anchor so the session clock keeps counting forward instead of sticking at 0.
            self.t0_ms = t - self.t_ms
            self.event("warn", "Robot restarted (its clock reset) · session clock continues")
        self._last_robot_t = t
        self.t_ms = max(0, t - self.t0_ms)
        odom = (float(p.get("x", 0)), float(p.get("y", 0)), float(p.get("th", 0)))
        if self.lap_odom is not None:
            odom = self.lap_odom.pose       # the robot's own estimate assumes the wrong speeds
        k = p.get("k")
        if k == "s":
            a, r = float(p["a"]), float(p["r"])
            r = min(max(r, 0.0), self.cfg.sonar.max_range)
            before = self.mapper.pf.resample_count
            self.mapper.on_reading(odom, a, r)
            self.db.add_reading(self.session_id, self.t_ms, a, r, odom)
            deg = int(round(math.degrees(a)))
            self.sweep[deg] = (r, self.t_ms / 1000.0)
            self.last_servo_deg = deg
            if abs(deg) <= 15:
                self._front_seen = time.monotonic()
            self._readings_at.append(self.t_ms / 1000.0)
            if abs(deg) <= 15 and r < 0.25 and self.cmd[0] + self.cmd[1] > 0:
                if not self.events or "Obstacle" not in self.events[-1][2]:
                    self.event("warn", f"Obstacle {r * 100:.0f} cm ahead · evasive turn")
            if self.mode == "localization":
                # hysteresis: a state must hold for a while before we announce it
                u = self.mapper.uncertainty() or 9
                t_s = self.t_ms / 1000.0
                want = (u < 0.12) if not self.converged else not (u > 0.6)
                if want == self.converged:
                    self._pending_since = None
                else:
                    self._pending_since = self._pending_since or t_s
                    hold = 2.0 if not self.converged else 1.5
                    if t_s - self._pending_since >= hold and self.mapper.n_readings > 30:
                        self.converged = want
                        self._pending_since = None
                        x, y, th = self.mapper.pose
                        if want:
                            self.event("ok", f"Localization locked · x {x:.2f} y {y:.2f} · hdg "
                                             f"{math.degrees(th):.0f}° · σ {u * 100:.0f} cm")
                        else:
                            self.event("alert", f"Pose lost (σ {u:.2f} m) · re-acquiring")
        elif k == "o":
            self.mapper.on_odometry(odom)
            self.battery = p.get("v", self.battery)
            self.rssi = p.get("q", self.rssi)
            self.flags = int(p.get("f", self.flags))
            bump = bool(p.get("b", 0))
            if bump and not self.bumped:
                self.db.log_event(self.session_id, self.t_ms, "bump")
                self.event("alert", "Safety stop · contact or obstacle < 15 cm")
            t_s = self.t_ms / 1000.0
            if t_s - self._last_hist >= 1.0:
                self._last_hist = t_s
                m = self.mapper
                truth = self.source.truth()
                err = math.hypot(m.pose[0] - truth[0], m.pose[1] - truth[1]) if truth else None
                self.history.append((round(t_s, 1), m.grid.counts()["explored_m2"],
                                     round(m.uncertainty(), 3) if m.uncertainty() is not None else None,
                                     round(err, 3) if err is not None else None, self.rate()))
            self.bumped = bump
            if self.t_ms - self._last_pose_log >= 200:          # 5 Hz pose track
                self._last_pose_log = self.t_ms
                sid = self.session_id
                self.db.add_pose(sid, self.t_ms, "odometry", odom)
                self.db.add_pose(sid, self.t_ms, "estimate", self.mapper.pose, self.mapper.uncertainty())
                truth = self.source.truth()
                if truth:
                    self.db.add_pose(sid, self.t_ms, "ground_truth", truth)
                if self.t_ms % 1000 < 200:
                    self.db.add_telemetry(sid, self.t_ms, self.battery, self.rssi)

    def control(self):
        now = time.monotonic()
        if self.lap_odom is not None:
            if self._last_ctrl is not None and self.source.connected():
                self.lap_odom.step(self.cmd, now - self._last_ctrl, forward_blocked=self.bumped)
            self._last_ctrl = now
        if self.auto:
            # explorer runs on robot/sim time so it behaves the same at any sim speed
            cmd = self.explorer.command(self.t_ms / 1000.0, self.mapper.latest_by_angle,
                                        self.mapper.n_readings, self.mapper)
            for level, text in self.explorer.events:
                self.event(level, text)
            self.explorer.events.clear()
            if self.physical:
                cmd = self.gate.gate(cmd, now, self._front_seen)
        elif now < self.manual_until:
            cmd = self.manual
        else:
            cmd = (0, 0)
        self.cmd = cmd
        self.source.send_drive(*cmd)

    def run(self):
        """Main loop - runs in its own thread."""
        self.running = True
        next_ctrl = 0.0
        while self.running:
            packets = self.source.poll()
            with self.lock:
                for p in packets:
                    self.handle_packet(p)
                now = time.monotonic()
                if now >= next_ctrl:
                    next_ctrl = now + 0.1                    # 10 Hz control
                    self.control()
                conn = self.source.connected()
                if conn != self._was_connected:
                    self.db.log_event(self.session_id, self.t_ms,
                                      "robot_connected" if conn else "robot_lost")
                    self.event("ok" if conn else "alert",
                               f"Link {'established' if conn else 'LOST'} · {self.link}")
                    self._was_connected = conn
                if now - self._last_flush > 0.5:
                    self._last_flush = now
                    self.db.flush()

    def stop(self, autosave=True):
        self.running = False
        with self.lock:
            self.source.send_drive(0, 0)
            if autosave and self.mode == "mapping" and self.mapper.n_readings > 0:
                self.save_map("autosave")
            self.db.end_session(self.session_id, self.t_ms)

    # ------------------------------------------------------------------
    def save_map(self, name=None):
        with self.lock:
            name = name or f"map-{len(self.saved_maps) + 1}"
            base, k = name, 1
            while name in self.saved_maps:
                k += 1
                name = f"{base}-{k}"
            map_id = self.db.save_map(self.session_id, name, self.mapper.grid)
            self.saved_maps.append(name)
            self.event("ok", f"Map #{map_id} '{name}' committed to database "
                             f"({self.mapper.grid.counts()['explored_m2']} m²)")
            return map_id, name

    def command(self, d):
        """Handle a command from the dashboard."""
        c = d.get("cmd")
        with self.lock:
            if c == "drive":
                self.manual = (int(d.get("l", 0)), int(d.get("r", 0)))
                self.manual_until = time.monotonic() + 0.5
                if self.auto:
                    self.auto = False
                    self.db.log_event(self.session_id, self.t_ms, "auto_off")
                return {"ok": True}
            if c == "stop":
                self.manual, self.manual_until = (0, 0), 0
                if self.auto:
                    self.db.log_event(self.session_id, self.t_ms, "auto_off")
                self.auto = False
                return {"ok": True}
            if c == "auto":
                self.auto = bool(d.get("on", not self.auto))
                if self.auto and self.explorer.state == "done":
                    # a finished run never restarts by itself: start a fresh one from here
                    # (new 360° look, new base point, no old blacklist)
                    self.explorer = FrontierExplorer(self.cfg, seed=self.seed, mode=self.mode)
                    self._tune_explorer()
                self.db.log_event(self.session_id, self.t_ms, "auto_on" if self.auto else "auto_off")
                self.event("info", "Autonomous exploration " + ("engaged" if self.auto else "paused"))
                return {"ok": True, "auto": self.auto}
            if c == "save":
                map_id, name = self.save_map(d.get("name"))
                return {"ok": True, "map_id": map_id, "name": name}
            if c == "kidnap":
                self.source.kidnap()
                self.db.log_event(self.session_id, self.t_ms, "kidnap")
                self.event("alert", "KIDNAP · robot displaced without odometry")
                return {"ok": True}
            if c == "relocalize" and self.mode == "localization":
                self.mapper.pf.init_global(self.mapper.grid)
                self.converged = False
                self.event("info", f"Global re-localization · {self.mapper.pf.n} particles scattered")
                return {"ok": True}
        return {"ok": False, "error": f"unknown command {c!r}"}

    def rate(self):
        now = self.t_ms / 1000.0                 # robot time, so sim speed doesn't matter
        recent = [t for t in self._readings_at if now - t < 2.0]
        return round(len(recent) / 2.0, 1)

    # ------------------------------------------------------------------
    def state(self, grid_version=None):
        with self.lock:
            m = self.mapper
            g = m.grid
            st = {
                "mode": self.mode, "source": self.source.kind, "session_id": self.session_id,
                "connected": self.source.connected(), "t": self.t_ms / 1000.0,
                "pose": [round(v, 4) for v in m.pose],
                "odom": [round(v, 4) for v in (m.last_odom or (0, 0, 0))],
                "truth": [round(v, 4) for v in self.source.truth()] if self.source.truth() else None,
                "uncertainty": round(m.uncertainty(), 3) if m.uncertainty() is not None else None,
                "beams": [[round(a, 3) for a in b] for b in m.recent_beams],
                "trail": [[round(p[0], 3), round(p[1], 3)] for p in list(m.trail)[::2]],
                "auto": self.auto, "cmd": list(self.cmd),
                "battery": self.battery, "rssi": self.rssi,
                "n_readings": m.n_readings, "resamples": m.pf.resample_count,
                "injected": m.pf.injected, "correct": m.correct,
                "robot_radius": self.cfg.robot.radius,
                "stats": g.counts(), "saved_maps": self.saved_maps,
                "flags": self.flags, "link": self.link, "rate": self.rate(),
                "sweep": [[d, round(r, 3), round(self.t_ms / 1000.0 - ts, 2)] for d, (r, ts) in self.sweep.items()],
                "servo": self.last_servo_deg, "converged": self.converged,
                "events": list(self.events)[-14:], "history": list(self.history)[-300:],
                "db_rows": self.db.rows_written, "wall_start": self.wall_start,
                "n_particles": m.pf.n if m.use_pf else 0,
                "plan": [[round(x, 2), round(y, 2)] for x, y in self.explorer.path],
                "goal": [round(v, 2) for v in self.explorer.goal] if self.explorer.goal else None,
                "frontiers": self.explorer.frontier_pts[:40], "nav_state": self.explorer.state,
            }
            if m.use_pf:
                k = max(1, m.pf.n // 250)
                st["particles"] = np.round(m.pf.p[::k, :2], 3).tolist()
            st["grid"] = {"w": g.w, "h": g.h, "res": g.res, "ox": g.ox, "oy": g.oy,
                          "version": g.version}
            if grid_version is None or int(grid_version) != g.version:
                st["grid"]["data"] = base64.b64encode(g.to_gray().tobytes()).decode()
            return st
