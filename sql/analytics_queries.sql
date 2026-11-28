-- =====================================================================
-- GRIDMAP: example analytics queries
-- Run any of these with:
--     python -m gridmap sql "SELECT ..."
-- or open gridmap.db in "DB Browser for SQLite" (free) and paste them.
-- =====================================================================

-- 1. Overview of every run (uses a VIEW with JOIN + LEFT JOIN + GROUP BY)
SELECT * FROM v_session_summary ORDER BY session_id DESC;

-- 2. Saved maps and how much area each one covers
SELECT * FROM v_map_stats ORDER BY explored_area_m2 DESC;

-- 3. Distance driven per session (window function LAG)
SELECT s.session_id, s.mode, d.distance_m
FROM sessions s JOIN v_distance_travelled d USING (session_id);

-- 4. Simulator accuracy: filtered estimate vs raw odometry vs ground truth
SELECT * FROM v_pose_error;

-- 5. Sonar health: how often each servo angle got no echo (GROUP BY + HAVING)
SELECT ROUND(servo_rad * 180 / 3.14159) AS servo_deg,
       COUNT(*)                         AS readings,
       ROUND(AVG(range_m), 2)           AS avg_range_m,
       ROUND(100.0 * SUM(range_m >= 2.94) / COUNT(*), 1) AS no_echo_pct
FROM sonar_readings
WHERE session_id = (SELECT MAX(session_id) FROM sessions)
GROUP BY servo_deg
HAVING COUNT(*) > 10
ORDER BY servo_deg;

-- 6. Readings per second over a session (time bucketing)
SELECT t_ms / 1000 AS second, COUNT(*) AS readings
FROM sonar_readings
WHERE session_id = (SELECT MAX(session_id) FROM sessions)
GROUP BY second ORDER BY second;

-- 7. The closest obstacle ever seen, and where the robot was (subquery)
SELECT session_id, t_ms, range_m, odom_x, odom_y
FROM sonar_readings
WHERE range_m = (SELECT MIN(range_m) FROM sonar_readings WHERE range_m > 0.03);

-- 8. Battery drain per session (aggregate over telemetry)
SELECT session_id,
       MAX(battery_v) AS start_v,
       MIN(battery_v) AS end_v,
       ROUND(MAX(battery_v) - MIN(battery_v), 2) AS drop_v,
       ROUND(AVG(wifi_rssi_dbm)) AS avg_rssi_dbm
FROM telemetry GROUP BY session_id;

-- 9. Event timeline of the latest session
SELECT t_ms / 1000.0 AS t_s, kind, detail
FROM events
WHERE session_id = (SELECT MAX(session_id) FROM sessions)
ORDER BY t_ms;

-- 10. Wall cells of a map as world coordinates (JOIN with session geometry)
SELECT c.ix, c.iy,
       s.origin_x + (c.ix + 0.5) * s.resolution_m AS x_m,
       s.origin_y + (c.iy + 0.5) * s.resolution_m AS y_m
FROM map_cells c
JOIN maps m     ON m.map_id = c.map_id
JOIN sessions s ON s.session_id = m.session_id
WHERE c.map_id = (SELECT MAX(map_id) FROM maps) AND c.state = 'occupied'
LIMIT 50;

-- 11. Compare two maps cell by cell: cells that changed state (self-join)
--     e.g. live map vs. its replay rebuilt from raw readings
SELECT a.ix, a.iy, a.state AS map_a, b.state AS map_b
FROM map_cells a
JOIN map_cells b ON b.ix = a.ix AND b.iy = a.iy
WHERE a.map_id = 1 AND b.map_id = 2 AND a.state <> b.state
LIMIT 50;

-- 12. Rank sessions by explored area per minute (CTE + window RANK)
WITH best AS (
    SELECT m.session_id, MAX(ms.explored_area_m2) AS area
    FROM maps m JOIN v_map_stats ms USING (map_id)
    GROUP BY m.session_id
)
SELECT b.session_id, b.area, v.duration_s,
       ROUND(b.area / (v.duration_s / 60.0), 2) AS m2_per_min,
       RANK() OVER (ORDER BY b.area / v.duration_s DESC) AS rank
FROM best b JOIN v_session_summary v USING (session_id)
WHERE v.duration_s > 0;

-- 13. Integrity demo: this FAILS because of the trigger (session ended)
-- INSERT INTO sonar_readings (session_id, t_ms, servo_rad, range_m, odom_x, odom_y, odom_theta)
-- VALUES ((SELECT MIN(session_id) FROM sessions WHERE ended_at IS NOT NULL), 0, 0, 1, 0, 0, 0);

-- 14. Integrity demo: this FAILS because of a CHECK constraint (battery 99 V is impossible)
-- INSERT INTO telemetry (session_id, t_ms, battery_v) VALUES (1, 0, 99);
