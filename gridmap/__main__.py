"""
GRIDMAP command line.  Run  `python -m gridmap --help`  to see everything.

  python -m gridmap sim                      map the simulated room (dashboard on :8000)
  python -m gridmap robot                    map with the real ESP32 robot (Wi-Fi)
  python -m gridmap localize --map 3         find the robot on saved map #3 (add --sim for simulator)
  python -m gridmap benchmark                fast headless simulator run with accuracy numbers
  python -m gridmap replay --session 2       rebuild a map from the raw readings in the database
  python -m gridmap list                     sessions and saved maps
  python -m gridmap export --map 3 map.png   save a map as an image
  python -m gridmap sql "SELECT * FROM v_session_summary"
"""
import argparse
import math
import os
import sys
import threading
import time
import webbrowser

from .config import Config
from .database import Database


def _print_table(cols, rows, limit=50):
    if not cols:
        print("(no result)")
        return
    rows = rows[:limit]
    w = [max(len(str(c)), *(len(str(r[i])) for r in rows)) if rows else len(str(c)) for i, c in enumerate(cols)]
    print("  ".join(str(c).ljust(w[i]) for i, c in enumerate(cols)))
    print("  ".join("-" * x for x in w))
    for r in rows:
        print("  ".join(str(v).ljust(w[i]) for i, v in enumerate(r)))


def _run_live(args, source, mode, map_id=None):
    from .app import App
    from .server import serve
    cfg = Config()
    db = Database(args.db)
    app = App(cfg, db, source, mode=mode, correct=getattr(args, "slam", False), map_id=map_id,
              seed=getattr(args, "seed", None), auto=getattr(args, "auto", False))
    httpd = serve(app, port=args.port)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    loop = threading.Thread(target=app.run, daemon=True)
    loop.start()
    url = f"http://localhost:{args.port}"
    print(f"\nGRIDMAP {mode} session #{app.session_id} ({source.kind})")
    print(f"  Dashboard: {url}   (open it in your browser)")
    if source.kind == "physical":
        where = getattr(source, "port", None)
        print(f"  Waiting for the robot on {where or f'UDP port {args.udp_port}'} ...")
    print("  Press Ctrl+C to stop. The map is auto-saved to the database.\n")
    if not args.no_browser:
        try:
            webbrowser.open(url)
        except Exception:
            pass
    try:
        while loop.is_alive():
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\nStopping ...")
    app.stop(autosave=True)
    loop.join(timeout=2)
    httpd.shutdown()
    source.close()
    db.close()
    print(f"Session #{app.session_id} saved to {args.db}. Try:  python -m gridmap list")


def cmd_sim(args):
    from .sources import SimSource
    _run_live(args, SimSource(Config(), seed=args.seed, speed=args.speed), "mapping")


def _robot_source(args):
    from .sources import RobotSource
    return RobotSource(args.udp_port, args.robot_ip)


def cmd_robot(args):
    _run_live(args, _robot_source(args), "mapping")


def cmd_localize(args):
    if args.sim:
        from .sources import SimSource
        src = SimSource(Config(), seed=args.seed, speed=args.speed)
        src.kidnap()              # start somewhere the filter doesn't know
    else:
        src = _robot_source(args)
    _run_live(args, src, "localization", map_id=args.map)


def cmd_benchmark(args):
    """Run the simulator flat-out (no dashboard) and report accuracy."""
    import numpy as np
    from .simulator import SimRobot
    from .mapper import Mapper
    from .planner import FrontierExplorer
    from .evaluate import map_accuracy, pose_error
    from .pngio import save_png
    cfg = Config()
    db = Database(args.db)
    sim = SimRobot(cfg, seed=args.seed)
    m = Mapper(cfg, correct=args.slam, seed=args.seed)
    ex = FrontierExplorer(cfg, seed=args.seed)
    rid = db.get_or_create_robot("gridmap-sim", "simulated", cfg.robot.wheel_base)
    sid = db.start_session(rid, "mapping", cfg.grid, pose_correction=args.slam, notes="benchmark")
    db.log_event(sid, 0, "auto_on")
    t0 = time.time()
    last_pose = -1
    steps = int(args.seconds / 0.02)
    for i in range(steps):
        for p in sim.step(0.02):
            odom = (p["x"], p["y"], p["th"])
            tms = p["t"]
            if p["k"] == "s":
                m.on_reading(odom, p["a"], p["r"])
                db.add_reading(sid, tms, p["a"], p["r"], odom)
            else:
                m.on_odometry(odom)
                if tms - last_pose >= 200:
                    last_pose = tms
                    db.add_pose(sid, tms, "odometry", odom)
                    db.add_pose(sid, tms, "estimate", m.pose, m.uncertainty())
                    db.add_pose(sid, tms, "ground_truth", sim.truth)
                    if tms % 1000 < 200:
                        db.add_telemetry(sid, tms, p["v"], p["q"])
        if i % 5 == 0:
            sim.set_drive(*ex.command(sim.t, m.latest_by_angle, m.n_readings, m))
            for lvl, txt in ex.events:
                if args.verbose:
                    print(f"  t={sim.t:6.1f}s  {txt}")
            ex.events.clear()
            if ex.state == "done":
                break
        if i % 500 == 0:
            db.flush()
            pct = 100 * i / steps
            print(f"\r  simulating... {pct:5.1f}%", end="", flush=True)
    print("\r  simulating... 100.0%")
    map_id = db.save_map(sid, "benchmark", m.grid)
    db.end_session(sid, int(sim.t * 1000))
    acc = map_accuracy(m.grid, sim.truth_grid(m.grid))
    _, err = db.query("SELECT estimate_rmse_m, odometry_rmse_m FROM v_pose_error WHERE session_id = ?", (sid,))
    print(f"\nBenchmark: {sim.t:.0f} s simulated ({'exploration complete' if ex.state == 'done' else 'time limit'}) in {time.time() - t0:.1f} s  "
          f"(session #{sid}, map #{map_id})")
    print(f"  sonar readings        {m.n_readings}")
    print(f"  explored area         {acc['explored_m2']} m^2")
    print(f"  wall precision        {acc['wall_precision'] * 100:.1f} %  (mapped walls within 10 cm of a real wall)")
    print(f"  wall coverage         {acc['wall_coverage'] * 100:.1f} %  (seen real walls that appear on the map)")
    print(f"  free-space correct    {acc['free_correct'] * 100:.1f} %")
    if err:
        print(f"  pose RMSE (estimate)  {err[0][0]} m   (raw odometry: {err[0][1]} m)")
    out = args.png or f"benchmark_session{sid}.png"
    save_png(out, m.grid.to_gray(), scale=2)
    print(f"  map image             {out}")
    db.close()


def cmd_replay(args):
    """Rebuild a map from raw readings stored in the database."""
    from .mapper import Mapper
    from .pngio import save_png
    db = Database(args.db)
    rows = db.readings(args.session)
    if not rows:
        sys.exit(f"session {args.session} has no readings")
    cfg = Config()
    cfg.grid = db.session_grid_config(args.session)
    m = Mapper(cfg, correct=args.slam, seed=0)
    t0 = time.time()
    for t_ms, a, r, x, y, th in rows:
        m.on_reading((x, y, th), a, r)
    _, names = db.query("SELECT name FROM maps WHERE session_id = ?", (args.session,))
    taken = {n[0] for n in names}
    k, name = 1, "replay" + ("-slam" if args.slam else "")
    base = name
    while name in taken:
        k += 1
        name = f"{base}-{k}"
    map_id = db.save_map(args.session, name, m.grid)
    print(f"Replayed {len(rows)} readings in {time.time() - t0:.1f} s -> map #{map_id} '{name}' "
          f"({m.grid.counts()['explored_m2']} m^2 explored)")
    if args.png:
        save_png(args.png, m.grid.to_gray(), scale=2)
        print(f"Saved image {args.png}")
    db.close()


def cmd_list(args):
    db = Database(args.db)
    print("\nSESSIONS")
    _print_table(*db.sessions())
    print("\nSAVED MAPS")
    _print_table(*db.maps())
    print()
    db.close()


def cmd_export(args):
    from .pngio import save_png
    db = Database(args.db)
    g = db.load_map(args.map)
    save_png(args.out, g.to_gray(), scale=args.scale)
    print(f"Map #{args.map} -> {args.out}")
    db.close()


def cmd_sql(args):
    db = Database(args.db)
    try:
        cols, rows = db.query(args.query)
        db.conn.commit()
        _print_table(cols, rows, limit=args.limit)
    except Exception as e:
        print("SQL error:", e)
    db.close()


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m gridmap", description="GRIDMAP sonar mapping robot")
    ap.add_argument("--db", default="gridmap.db", help="SQLite database file (default gridmap.db)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    def live(p):
        p.add_argument("--port", type=int, default=8000, help="dashboard port")
        p.add_argument("--no-browser", action="store_true", help="don't open the browser")
        p.add_argument("--auto", action="store_true", help="start exploring immediately")

    def robot_net(p):
        p.add_argument("--udp-port", type=int, default=4210, help="port the robot sends to")
        p.add_argument("--robot-ip", default=None, help="robot IP (optional, learned automatically)")

    p = sub.add_parser("sim", help="map the simulated room with a live dashboard")
    live(p)
    p.add_argument("--slam", action="store_true", help="correct the pose with the particle filter while mapping")
    p.add_argument("--speed", type=float, default=1.0, help="simulation speed (2 = twice real time)")
    p.add_argument("--seed", type=int, default=None)
    p.set_defaults(func=cmd_sim)

    p = sub.add_parser("robot", help="map with the real ESP32 robot")
    live(p)
    robot_net(p)
    p.add_argument("--slam", action="store_true")
    p.set_defaults(func=cmd_robot)

    p = sub.add_parser("localize", help="localize on a saved map (Monte Carlo Localization)")
    live(p)
    robot_net(p)
    p.add_argument("--map", type=int, required=True, help="map id (see `list`)")
    p.add_argument("--sim", action="store_true", help="use the simulator instead of the robot")
    p.add_argument("--speed", type=float, default=1.0)
    p.add_argument("--seed", type=int, default=None)
    p.set_defaults(func=cmd_localize)

    p = sub.add_parser("benchmark", help="fast headless simulator run with accuracy report")
    p.add_argument("--seconds", type=float, default=300)
    p.add_argument("--slam", action="store_true")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--png", default=None)
    p.add_argument("--verbose", action="store_true", help="print exploration events")
    p.set_defaults(func=cmd_benchmark)

    p = sub.add_parser("replay", help="rebuild a map from a session's raw readings")
    p.add_argument("--session", type=int, required=True)
    p.add_argument("--slam", action="store_true")
    p.add_argument("--png", default=None)
    p.set_defaults(func=cmd_replay)

    p = sub.add_parser("list", help="list sessions and maps")
    p.set_defaults(func=cmd_list)

    p = sub.add_parser("export", help="save a map as a PNG image")
    p.add_argument("--map", type=int, required=True)
    p.add_argument("out")
    p.add_argument("--scale", type=int, default=2)
    p.set_defaults(func=cmd_export)

    p = sub.add_parser("sql", help="run an SQL query on the database")
    p.add_argument("query")
    p.add_argument("--limit", type=int, default=50)
    p.set_defaults(func=cmd_sql)

    args = ap.parse_args(argv)
    args.func(args)


if __name__ == "__main__":
    main()
