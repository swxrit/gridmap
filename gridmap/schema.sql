-- =====================================================================
-- GRIDMAP database schema (SQLite 3.31+)
--
-- Design notes (for the DBMS report / viva):
--  * Normalised to 3NF: every non-key column depends only on its table's key.
--    Robot specs live in `robots`, run settings in `sessions`, raw sensor
--    data in `sonar_readings`, derived maps in `maps` + `map_cells`.
--  * RAW data is the source of truth: any map can be rebuilt from
--    sonar_readings ("replay"), so maps are reproducible.
--  * Referential integrity with FOREIGN KEYs + ON DELETE CASCADE.
--  * Domain integrity with CHECK constraints.
--  * Business rules with TRIGGERs (no data into a finished session).
--  * A GENERATED column derives cell state from log-odds (no redundancy).
--  * Composite indexes on (session_id, t_ms) for time-range queries.
--  * VIEWs + window functions for analytics (distance, pose error, ...).
-- =====================================================================

PRAGMA foreign_keys = ON;

-- ---------------------------------------------------------------------
-- A robot (physical ESP32 robot, or the simulator)
-- ---------------------------------------------------------------------
CREATE TABLE IF NOT EXISTS robots (
    robot_id        INTEGER PRIMARY KEY,
    name            TEXT    NOT NULL UNIQUE,
    kind            TEXT    NOT NULL CHECK (kind IN ('physical', 'simulated')),
    wheel_base_m    REAL    NOT NULL CHECK (wheel_base_m > 0),
    sensor          TEXT    NOT NULL DEFAULT 'HC-SR04 on SG90 servo',
    created_at      TEXT    NOT NULL DEFAULT (strftime('%Y-%m-%dT%H:%M:%fZ', 'now'))
);

-- ---------------------------------------------------------------------
-- One run of the robot: either building a map, or localizing on one
-- ---------------------------------------------------------------------
CREATE TABLE IF NOT EXISTS sessions (
    session_id      INTEGER PRIMARY KEY,
    robot_id        INTEGER NOT NULL REFERENCES robots(robot_id) ON DELETE CASCADE,
    mode            TEXT    NOT NULL CHECK (mode IN ('mapping', 'localization')),
    base_map_id     INTEGER REFERENCES maps(map_id) ON DELETE RESTRICT,  -- map used for localization (can't be deleted while referenced)
    pose_correction INTEGER NOT NULL DEFAULT 0 CHECK (pose_correction IN (0, 1)),
    resolution_m    REAL    NOT NULL CHECK (resolution_m > 0),
    width_cells     INTEGER NOT NULL CHECK (width_cells > 0),
    height_cells    INTEGER NOT NULL CHECK (height_cells > 0),
    origin_x        REAL    NOT NULL,
    origin_y        REAL    NOT NULL,
    started_at      TEXT    NOT NULL DEFAULT (strftime('%Y-%m-%dT%H:%M:%fZ', 'now')),
    ended_at        TEXT,
    notes           TEXT,
    CHECK (ended_at IS NULL OR ended_at >= started_at),
    CHECK (mode <> 'localization' OR base_map_id IS NOT NULL)
);

-- ---------------------------------------------------------------------
-- RAW sensor log: every sonar reading with the odometry pose at that moment
-- ---------------------------------------------------------------------
CREATE TABLE IF NOT EXISTS sonar_readings (
    reading_id      INTEGER PRIMARY KEY,
    session_id      INTEGER NOT NULL REFERENCES sessions(session_id) ON DELETE CASCADE,
    t_ms            INTEGER NOT NULL CHECK (t_ms >= 0),
    servo_rad       REAL    NOT NULL CHECK (servo_rad BETWEEN -1.6 AND 1.6),
    range_m         REAL    NOT NULL CHECK (range_m BETWEEN 0 AND 5),
    odom_x          REAL    NOT NULL,
    odom_y          REAL    NOT NULL,
    odom_theta      REAL    NOT NULL CHECK (odom_theta BETWEEN -3.1416 AND 3.1416)
);
CREATE INDEX IF NOT EXISTS idx_readings_session_time ON sonar_readings(session_id, t_ms);

-- ---------------------------------------------------------------------
-- Pose track: odometry, filtered estimate, and (simulator only) ground truth
-- ---------------------------------------------------------------------
CREATE TABLE IF NOT EXISTS poses (
    pose_id         INTEGER PRIMARY KEY,
    session_id      INTEGER NOT NULL REFERENCES sessions(session_id) ON DELETE CASCADE,
    t_ms            INTEGER NOT NULL,
    source          TEXT    NOT NULL CHECK (source IN ('odometry', 'estimate', 'ground_truth')),
    x               REAL    NOT NULL,
    y               REAL    NOT NULL,
    theta           REAL    NOT NULL,
    uncertainty_m   REAL    CHECK (uncertainty_m IS NULL OR uncertainty_m >= 0),
    UNIQUE (session_id, source, t_ms)
);
CREATE INDEX IF NOT EXISTS idx_poses_session_source_time ON poses(session_id, source, t_ms);

-- ---------------------------------------------------------------------
-- IoT telemetry from the robot (battery, Wi-Fi signal)
-- ---------------------------------------------------------------------
CREATE TABLE IF NOT EXISTS telemetry (
    telemetry_id    INTEGER PRIMARY KEY,
    session_id      INTEGER NOT NULL REFERENCES sessions(session_id) ON DELETE CASCADE,
    t_ms            INTEGER NOT NULL,
    battery_v       REAL    CHECK (battery_v IS NULL OR battery_v BETWEEN 0 AND 20),
    wifi_rssi_dbm   INTEGER CHECK (wifi_rssi_dbm IS NULL OR wifi_rssi_dbm BETWEEN -120 AND 0)
);
CREATE INDEX IF NOT EXISTS idx_telemetry_session_time ON telemetry(session_id, t_ms);

-- ---------------------------------------------------------------------
-- Saved maps (a snapshot of the occupancy grid) ...
-- ---------------------------------------------------------------------
CREATE TABLE IF NOT EXISTS maps (
    map_id          INTEGER PRIMARY KEY,
    session_id      INTEGER NOT NULL REFERENCES sessions(session_id) ON DELETE CASCADE,
    name            TEXT    NOT NULL,
    created_at      TEXT    NOT NULL DEFAULT (strftime('%Y-%m-%dT%H:%M:%fZ', 'now')),
    UNIQUE (session_id, name)
);

-- ... stored SPARSELY: only cells that are not 'unknown'.
-- state is a GENERATED column, so it can never disagree with log_odds.
CREATE TABLE IF NOT EXISTS map_cells (
    map_id          INTEGER NOT NULL REFERENCES maps(map_id) ON DELETE CASCADE,
    ix              INTEGER NOT NULL CHECK (ix >= 0),
    iy              INTEGER NOT NULL CHECK (iy >= 0),
    log_odds        REAL    NOT NULL,
    state           TEXT GENERATED ALWAYS AS (
                        CASE WHEN log_odds >  0.619 THEN 'occupied'   -- p > 0.65
                             WHEN log_odds < -0.619 THEN 'free'       -- p < 0.35
                             ELSE 'uncertain' END) VIRTUAL,
    PRIMARY KEY (map_id, ix, iy)
) WITHOUT ROWID;

-- ---------------------------------------------------------------------
-- Event log (obstacle stops, bumps, map saves, kidnaps, ...)
-- ---------------------------------------------------------------------
CREATE TABLE IF NOT EXISTS events (
    event_id        INTEGER PRIMARY KEY,
    session_id      INTEGER NOT NULL REFERENCES sessions(session_id) ON DELETE CASCADE,
    t_ms            INTEGER NOT NULL,
    kind            TEXT    NOT NULL CHECK (kind IN
                        ('start', 'stop', 'bump', 'map_saved', 'kidnap',
                         'auto_on', 'auto_off', 'robot_connected', 'robot_lost', 'note')),
    detail          TEXT
);
CREATE INDEX IF NOT EXISTS idx_events_session ON events(session_id, t_ms);

-- =====================================================================
-- TRIGGERS (business rules enforced by the database itself)
-- =====================================================================

-- No new sensor data may be added to a session that has ended.
CREATE TRIGGER IF NOT EXISTS trg_readings_session_open
BEFORE INSERT ON sonar_readings
WHEN (SELECT ended_at FROM sessions WHERE session_id = NEW.session_id) IS NOT NULL
BEGIN
    SELECT RAISE(ABORT, 'cannot add readings: session has already ended');
END;

-- Saving a map automatically writes an audit event.
CREATE TRIGGER IF NOT EXISTS trg_map_saved_event
AFTER INSERT ON maps
BEGIN
    INSERT INTO events (session_id, t_ms, kind, detail)
    VALUES (NEW.session_id,
            COALESCE((SELECT MAX(t_ms) FROM sonar_readings WHERE session_id = NEW.session_id), 0),
            'map_saved', 'map_id=' || NEW.map_id || ' name=' || NEW.name);
END;

-- A session cannot be "un-ended".
CREATE TRIGGER IF NOT EXISTS trg_session_end_once
BEFORE UPDATE OF ended_at ON sessions
WHEN OLD.ended_at IS NOT NULL
BEGIN
    SELECT RAISE(ABORT, 'session already ended');
END;

-- =====================================================================
-- VIEWS (analytics)
-- =====================================================================

-- One row per session with headline numbers.
CREATE VIEW IF NOT EXISTS v_session_summary AS
SELECT  s.session_id,
        r.name                                         AS robot,
        s.mode,
        s.started_at,
        s.ended_at,
        COUNT(sr.reading_id)                           AS n_readings,
        ROUND((MAX(sr.t_ms) - MIN(sr.t_ms)) / 1000.0, 1) AS duration_s,
        ROUND(AVG(CASE WHEN sr.range_m >= 2.94 THEN 1.0 ELSE 0.0 END) * 100, 1)
                                                       AS no_echo_pct,
        (SELECT COUNT(*) FROM maps m WHERE m.session_id = s.session_id) AS n_maps
FROM    sessions s
JOIN    robots r            ON r.robot_id = s.robot_id
LEFT JOIN sonar_readings sr ON sr.session_id = s.session_id
GROUP BY s.session_id;

-- Map statistics computed from the sparse cell table.
CREATE VIEW IF NOT EXISTS v_map_stats AS
SELECT  m.map_id,
        m.name,
        m.session_id,
        SUM(c.state = 'occupied')                      AS occupied_cells,
        SUM(c.state = 'free')                          AS free_cells,
        ROUND(SUM(c.state IN ('occupied', 'free')) * s.resolution_m * s.resolution_m, 2)
                                                       AS explored_area_m2,
        m.created_at
FROM    maps m
JOIN    sessions s       ON s.session_id = m.session_id
LEFT JOIN map_cells c    ON c.map_id = m.map_id
GROUP BY m.map_id;

-- Distance driven per session, using the LAG() window function.
CREATE VIEW IF NOT EXISTS v_distance_travelled AS
WITH steps AS (
    SELECT session_id, x, y,
           LAG(x) OVER w AS px,
           LAG(y) OVER w AS py
    FROM   poses
    WHERE  source = 'odometry'
    WINDOW w AS (PARTITION BY session_id ORDER BY t_ms)
)
SELECT  session_id,
        ROUND(SUM(sqrt((x - px) * (x - px) + (y - py) * (y - py))), 2) AS distance_m
FROM    steps
WHERE   px IS NOT NULL
GROUP BY session_id;

-- Simulator only: how far the estimate was from the truth (RMSE).
CREATE VIEW IF NOT EXISTS v_pose_error AS
SELECT  e.session_id,
        COUNT(*)                                                    AS n_samples,
        ROUND(sqrt(AVG((e.x - g.x) * (e.x - g.x) + (e.y - g.y) * (e.y - g.y))), 3) AS estimate_rmse_m,
        ROUND(sqrt(AVG((o.x - g.x) * (o.x - g.x) + (o.y - g.y) * (o.y - g.y))), 3) AS odometry_rmse_m
FROM    poses e
JOIN    poses g ON g.session_id = e.session_id AND g.t_ms = e.t_ms AND g.source = 'ground_truth'
JOIN    poses o ON o.session_id = e.session_id AND o.t_ms = e.t_ms AND o.source = 'odometry'
WHERE   e.source = 'estimate'
GROUP BY e.session_id;

-- Latest battery reading per session (correlated subquery).
CREATE VIEW IF NOT EXISTS v_latest_battery AS
SELECT  t.session_id, t.t_ms, t.battery_v, t.wifi_rssi_dbm
FROM    telemetry t
WHERE   t.t_ms = (SELECT MAX(t2.t_ms) FROM telemetry t2 WHERE t2.session_id = t.session_id);
