"""
Database layer (SQLite - built into Python, no server to install).

Everything the robot senses is written here, in batched transactions, so a
whole run can be analysed with SQL or replayed later to rebuild the map.
"""
import math
import os
import sqlite3
import threading
import time

from .config import GridConfig
from .occupancy_grid import OccupancyGrid

SCHEMA_PATH = os.path.join(os.path.dirname(__file__), "schema.sql")


class Database:
    def __init__(self, path="gridmap.db"):
        self.path = path
        # one connection shared by the mapping thread and the web server
        # threads, protected by a lock
        self.conn = sqlite3.connect(path, check_same_thread=False)
        self.conn.row_factory = sqlite3.Row
        self.lock = threading.RLock()
        self._ensure_math()
        with self.lock:
            self.conn.execute("PRAGMA foreign_keys = ON")
            self.conn.execute("PRAGMA journal_mode = WAL")      # readers don't block the writer
            self.conn.execute("PRAGMA synchronous = NORMAL")
            with open(SCHEMA_PATH) as f:
                self.conn.executescript(f.read())
        self._buf_readings, self._buf_poses, self._buf_tel = [], [], []
        self.rows_written = 0

    def _ensure_math(self):
        """Some SQLite builds lack sqrt(); add it from Python if missing."""
        try:
            self.conn.execute("SELECT sqrt(4)").fetchone()
        except sqlite3.OperationalError:
            self.conn.create_function("sqrt", 1, lambda v: None if v is None else math.sqrt(v),
                                      deterministic=True)

    def close(self):
        self.flush()
        self.conn.close()

    # ---------------- robots & sessions ----------------
    def get_or_create_robot(self, name, kind, wheel_base_m):
        with self.lock, self.conn:
            row = self.conn.execute("SELECT robot_id FROM robots WHERE name = ?", (name,)).fetchone()
            if row:
                return row["robot_id"]
            cur = self.conn.execute(
                "INSERT INTO robots (name, kind, wheel_base_m) VALUES (?, ?, ?)",
                (name, kind, wheel_base_m))
            return cur.lastrowid

    def start_session(self, robot_id, mode, grid_cfg: GridConfig, pose_correction=False,
                      base_map_id=None, notes=None):
        g = grid_cfg
        with self.lock, self.conn:
            cur = self.conn.execute(
                """INSERT INTO sessions (robot_id, mode, base_map_id, pose_correction, resolution_m,
                                         width_cells, height_cells, origin_x, origin_y, notes)
                   VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
                (robot_id, mode, base_map_id, int(bool(pose_correction)), g.resolution,
                 int(round(g.width_m / g.resolution)), int(round(g.height_m / g.resolution)),
                 g.origin_x, g.origin_y, notes))
            sid = cur.lastrowid
            self.conn.execute("INSERT INTO events (session_id, t_ms, kind, detail) VALUES (?, 0, 'start', ?)",
                              (sid, mode))
            return sid

    def end_session(self, session_id, t_ms=0):
        self.flush()
        with self.lock, self.conn:
            self.conn.execute("INSERT INTO events (session_id, t_ms, kind) VALUES (?, ?, 'stop')",
                              (session_id, t_ms))
            self.conn.execute(
                "UPDATE sessions SET ended_at = strftime('%Y-%m-%dT%H:%M:%fZ', 'now') "
                "WHERE session_id = ? AND ended_at IS NULL", (session_id,))

    def session_grid_config(self, session_id):
        r = self.conn.execute("SELECT * FROM sessions WHERE session_id = ?", (session_id,)).fetchone()
        if r is None:
            raise ValueError(f"no session {session_id}")
        return GridConfig(width_m=r["width_cells"] * r["resolution_m"],
                          height_m=r["height_cells"] * r["resolution_m"],
                          resolution=r["resolution_m"], origin_x=r["origin_x"], origin_y=r["origin_y"])

    # ---------------- high-rate data (buffered) ----------------
    def add_reading(self, session_id, t_ms, servo_rad, range_m, odom):
        self._buf_readings.append((session_id, int(t_ms), float(servo_rad), float(range_m),
                                   float(odom[0]), float(odom[1]), float(odom[2])))

    def add_pose(self, session_id, t_ms, source, pose, uncertainty=None):
        self._buf_poses.append((session_id, int(t_ms), source, float(pose[0]), float(pose[1]),
                                float(pose[2]), uncertainty))

    def add_telemetry(self, session_id, t_ms, battery_v=None, rssi=None):
        self._buf_tel.append((session_id, int(t_ms), battery_v, rssi))

    def flush(self):
        """Write all buffered rows in ONE transaction (much faster than one
        commit per row, and all-or-nothing if something fails)."""
        if not (self._buf_readings or self._buf_poses or self._buf_tel):
            return
        r, p, t = self._buf_readings, self._buf_poses, self._buf_tel
        self.rows_written += len(r) + len(p) + len(t)
        self._buf_readings, self._buf_poses, self._buf_tel = [], [], []
        with self.lock, self.conn:
            self.conn.executemany(
                """INSERT INTO sonar_readings (session_id, t_ms, servo_rad, range_m, odom_x, odom_y, odom_theta)
                   VALUES (?, ?, ?, ?, ?, ?, ?)""", r)
            self.conn.executemany(
                """INSERT OR REPLACE INTO poses (session_id, t_ms, source, x, y, theta, uncertainty_m)
                   VALUES (?, ?, ?, ?, ?, ?, ?)""", p)
            self.conn.executemany(
                "INSERT INTO telemetry (session_id, t_ms, battery_v, wifi_rssi_dbm) VALUES (?, ?, ?, ?)", t)

    def log_event(self, session_id, t_ms, kind, detail=None):
        with self.lock, self.conn:
            self.conn.execute("INSERT INTO events (session_id, t_ms, kind, detail) VALUES (?, ?, ?, ?)",
                              (session_id, int(t_ms), kind, detail))

    # ---------------- maps ----------------
    def save_map(self, session_id, name, grid: OccupancyGrid):
        self.flush()
        cells = grid.sparse_cells()
        with self.lock, self.conn:
            cur = self.conn.execute("INSERT INTO maps (session_id, name) VALUES (?, ?)", (session_id, name))
            map_id = cur.lastrowid
            self.conn.executemany("INSERT INTO map_cells (map_id, ix, iy, log_odds) VALUES (?, ?, ?, ?)",
                                  [(map_id, ix, iy, l) for ix, iy, l in cells])
        return map_id

    def load_map(self, map_id):
        with self.lock:
            row = self.conn.execute("SELECT session_id FROM maps WHERE map_id = ?", (map_id,)).fetchone()
            if row is None:
                raise ValueError(f"no map with id {map_id}")
            grid = OccupancyGrid(self.session_grid_config(row["session_id"]))
            cells = self.conn.execute("SELECT ix, iy, log_odds FROM map_cells WHERE map_id = ?",
                                      (map_id,)).fetchall()
        grid.load_sparse([(c[0], c[1], c[2]) for c in cells])
        return grid

    # ---------------- reading back ----------------
    def readings(self, session_id):
        """All readings of a session in time order (for replay)."""
        with self.lock:
            return self.conn.execute(
                """SELECT t_ms, servo_rad, range_m, odom_x, odom_y, odom_theta
                   FROM sonar_readings WHERE session_id = ? ORDER BY t_ms, reading_id""",
                (session_id,)).fetchall()

    def query(self, sql, params=()):
        with self.lock:
            cur = self.conn.execute(sql, params)
            cols = [d[0] for d in cur.description] if cur.description else []
            return cols, [tuple(r) for r in cur.fetchall()]

    def live_stats(self, session_id):
        """Row counts + session summary, with the query time (for the console)."""
        t0 = time.perf_counter()
        with self.lock:
            counts = {}
            for tbl in ("sonar_readings", "poses", "telemetry", "events", "maps", "map_cells"):
                counts[tbl] = self.conn.execute(f"SELECT COUNT(*) FROM {tbl}").fetchone()[0]
            row = self.conn.execute(
                "SELECT n_readings, duration_s, no_echo_pct FROM v_session_summary WHERE session_id = ?",
                (session_id,)).fetchone()
            maps = self.conn.execute("SELECT map_id, name, explored_area_m2 FROM v_map_stats "
                                     "ORDER BY map_id DESC LIMIT 4").fetchall()
        ms = (time.perf_counter() - t0) * 1000
        size = os.path.getsize(self.path) if os.path.exists(self.path) else 0
        return {"counts": counts, "session": tuple(row) if row else None,
                "maps": [tuple(m) for m in maps], "query_ms": round(ms, 2),
                "size_kb": round(size / 1024), "path": os.path.basename(self.path)}

    def sessions(self):
        return self.query("SELECT * FROM v_session_summary ORDER BY session_id DESC")

    def maps(self):
        return self.query("SELECT * FROM v_map_stats ORDER BY map_id DESC")

    # ---------------- dashboard (web UI) ----------------
    def overview(self):
        """Headline numbers, sessions and recent events for the Dashboard page."""
        t0 = time.perf_counter()
        with self.lock:
            q = lambda sql, p=(): self.conn.execute(sql, p).fetchone()[0]
            kpi = {
                "sessions": q("SELECT COUNT(*) FROM sessions"),
                "sessions_week": q("SELECT COUNT(*) FROM sessions WHERE started_at >= "
                                   "strftime('%Y-%m-%dT%H:%M:%fZ','now','-7 days')"),
                "readings": q("SELECT COUNT(*) FROM sonar_readings"),
                "maps": q("SELECT COUNT(*) FROM maps"),
                "area_m2": q("SELECT COALESCE(ROUND(SUM(explored_area_m2), 1), 0) FROM v_map_stats"),
                "events": q("SELECT COUNT(*) FROM events"),
                "alerts": q("SELECT COUNT(*) FROM events WHERE kind IN ('bump','kidnap','robot_lost')"),
            }
            cur = self.conn.execute(
                """SELECT v.session_id, v.robot, v.mode, v.started_at, v.ended_at, v.n_readings,
                          v.duration_s, v.no_echo_pct, v.n_maps, d.distance_m,
                          (SELECT MAX(ms.explored_area_m2) FROM v_map_stats ms
                            WHERE ms.session_id = v.session_id) AS area_m2
                   FROM v_session_summary v
                   LEFT JOIN v_distance_travelled d USING (session_id)
                   ORDER BY v.session_id DESC LIMIT 12""")
            cols = [c[0] for c in cur.description]
            sessions = [dict(zip(cols, r)) for r in cur.fetchall()]
            cur = self.conn.execute(
                """SELECT e.event_id, e.session_id, e.t_ms, e.kind, e.detail FROM events e
                   ORDER BY e.event_id DESC LIMIT 8""")
            events = [dict(zip([c[0] for c in cur.description], r)) for r in cur.fetchall()]
            cur = self.conn.execute(
                "SELECT robot_id, name, kind, wheel_base_m, sensor, created_at FROM robots ORDER BY robot_id")
            robots = [dict(zip([c[0] for c in cur.description], r)) for r in cur.fetchall()]
            counts = {t: q(f"SELECT COUNT(*) FROM {t}") for t in
                      ("robots", "sessions", "sonar_readings", "poses", "telemetry", "events", "maps", "map_cells")}
        size = os.path.getsize(self.path) if os.path.exists(self.path) else 0
        return {"kpi": kpi, "sessions": sessions, "events": events, "robots": robots,
                "counts": counts, "size_kb": round(size / 1024), "path": os.path.basename(self.path),
                "query_ms": round((time.perf_counter() - t0) * 1000, 2)}

    def event_log(self, limit=300):
        with self.lock:
            cur = self.conn.execute(
                """SELECT e.event_id, e.session_id, s.mode, e.t_ms, e.kind, e.detail
                   FROM events e JOIN sessions s USING (session_id)
                   ORDER BY e.event_id DESC LIMIT ?""", (int(limit),))
            cols = [c[0] for c in cur.description]
            return [dict(zip(cols, r)) for r in cur.fetchall()]

    def replay_data(self, session_id):
        """Raw readings + grid geometry of one session, for the Map Viewer replay."""
        t0 = time.perf_counter()
        with self.lock:
            s = self.conn.execute(
                """SELECT session_id, mode, resolution_m, width_cells, height_cells, origin_x, origin_y
                   FROM sessions WHERE session_id = ?""", (int(session_id),)).fetchone()
            if s is None:
                return None
            rows = self.conn.execute(
                """SELECT t_ms, servo_rad, range_m, odom_x, odom_y, odom_theta FROM sonar_readings
                   WHERE session_id = ? ORDER BY t_ms, reading_id""", (int(session_id),)).fetchall()
        return {"session": dict(zip(("session_id", "mode", "res", "w", "h", "ox", "oy"), tuple(s))),
                "readings": [[r[0], round(r[1], 4), round(r[2], 3), round(r[3], 4), round(r[4], 4),
                              round(r[5], 4)] for r in rows],
                "sql": "SELECT t_ms, servo_rad, range_m, odom_x, odom_y, odom_theta\n"
                       "FROM sonar_readings\n"
                       f"WHERE session_id = {int(session_id)}\nORDER BY t_ms;",
                "query_ms": round((time.perf_counter() - t0) * 1000, 2)}

    @staticmethod
    def report_list(path):
        """Parse sql/analytics_queries.sql into numbered queries (comment title + SQL)."""
        if not os.path.exists(path):
            return []
        out, cur = [], None
        for line in open(path):
            s = line.rstrip("\n")
            head = s.lstrip("- ").strip()
            if s.startswith("--") and head[:1].isdigit() and ". " in head[:4]:
                if cur:
                    out.append(cur)
                n, title = head.split(". ", 1)
                cur = {"id": int(n), "title": title, "sql": "", "demo": False}
            elif cur is not None:
                if s.startswith("--"):
                    body = s[2:].strip()
                    if body.upper().startswith(("INSERT", "VALUES", "UPDATE", "DELETE")) or cur["demo"]:
                        cur["demo"] = True
                        cur["sql"] += body + "\n"
                    elif body and not cur["sql"]:
                        cur["title"] += " " + body
                else:
                    cur["sql"] += s + "\n"
        if cur:
            out.append(cur)
        for r in out:
            r["sql"] = r["sql"].strip()
        return [r for r in out if r["sql"]]

    def run_report(self, item, limit=200):
        """Run one named query. Integrity demos run inside a savepoint that is always rolled back."""
        t0 = time.perf_counter()
        with self.lock:
            if item["demo"]:
                self.conn.execute("SAVEPOINT demo")
                try:
                    self.conn.execute(item["sql"])
                    msg, ok = "Accepted (rolled back so nothing was stored)", True
                except sqlite3.Error as e:
                    msg, ok = f"Refused by the database: {e}", False
                finally:
                    self.conn.execute("ROLLBACK TO demo")
                    self.conn.execute("RELEASE demo")
                return {"cols": [], "rows": [], "demo": True, "accepted": ok, "message": msg,
                        "query_ms": round((time.perf_counter() - t0) * 1000, 2)}
            cur = self.conn.execute(item["sql"])
            cols = [d[0] for d in cur.description] if cur.description else []
            rows = [list(r) for r in cur.fetchmany(limit)]
        return {"cols": cols, "rows": rows, "demo": False,
                "query_ms": round((time.perf_counter() - t0) * 1000, 2)}
