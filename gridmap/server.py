"""
Tiny web server for the live dashboard (standard library only).
Open http://localhost:8000 in a browser while the app runs.

Endpoints
  GET  /                    the dashboard page
  GET  /api/state?v=N       live state (map image only if version != N)
  POST /api/cmd             {"cmd": "drive"|"stop"|"auto"|"save"|"kidnap"|"relocalize", ...}
  GET  /api/db/sessions     rows of v_session_summary
  GET  /api/db/maps         rows of v_map_stats
  GET  /api/db/overview     dashboard numbers, sessions, events, robots
  GET  /api/db/events       event log (all sessions)
  GET  /api/db/replay?session=N   raw readings of a session (map replay)
  GET  /api/db/reports      the named queries in sql/analytics_queries.sql
  GET  /api/db/report?id=N  run one of them (read-only; demos roll back)
  GET  /api/map.png         current map as a PNG download
"""
import json
import os
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse, parse_qs

from .pngio import png_bytes

WEB_DIR = os.path.join(os.path.dirname(__file__), "web")
REPORTS_PATH = os.path.join(os.path.dirname(os.path.dirname(__file__)), "sql", "analytics_queries.sql")


def make_handler(app):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):     # keep the terminal quiet
            pass

        def _send(self, code, body, ctype="application/json", extra=None):
            if isinstance(body, (dict, list)):
                body = json.dumps(body).encode()
            elif isinstance(body, str):
                body = body.encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urlparse(self.path)
            q = parse_qs(u.query)
            try:
                if u.path in ("/", "/index.html"):
                    with open(os.path.join(WEB_DIR, "index.html"), "rb") as f:
                        return self._send(200, f.read(), "text/html; charset=utf-8")
                if u.path == "/api/state":
                    return self._send(200, app.state(q.get("v", [None])[0]))
                if u.path.startswith("/fonts/") and u.path.endswith(".ttf"):
                    name = os.path.basename(u.path)
                    fp = os.path.join(WEB_DIR, "fonts", name)
                    if os.path.exists(fp):
                        with open(fp, "rb") as f:
                            return self._send(200, f.read(), "font/ttf")
                if u.path == "/api/db/live":
                    return self._send(200, app.db.live_stats(app.session_id))
                if u.path == "/api/db/sessions":
                    cols, rows = app.db.sessions()
                    return self._send(200, {"cols": cols, "rows": rows[:20]})
                if u.path == "/api/db/maps":
                    cols, rows = app.db.maps()
                    return self._send(200, {"cols": cols, "rows": rows[:20]})
                if u.path == "/api/db/overview":
                    return self._send(200, app.db.overview())
                if u.path == "/api/db/events":
                    return self._send(200, app.db.event_log(int(q.get("limit", [300])[0])))
                if u.path == "/api/db/replay":
                    d = app.db.replay_data(int(q.get("session", [app.session_id])[0]))
                    if d:
                        d["sensor_offset"] = app.cfg.sonar.sensor_offset_x
                        d["max_range"] = app.cfg.sonar.max_range
                    return self._send(200 if d else 404, d or {"error": "no such session"})
                if u.path == "/api/db/reports":
                    return self._send(200, [{k: r[k] for k in ("id", "title", "sql", "demo")}
                                            for r in app.db.report_list(REPORTS_PATH)])
                if u.path == "/api/db/report":
                    rid = int(q.get("id", [0])[0])
                    item = next((r for r in app.db.report_list(REPORTS_PATH) if r["id"] == rid), None)
                    if item is None:
                        return self._send(404, {"error": "no such query"})
                    return self._send(200, app.db.run_report(item))
                if u.path == "/api/map.png":
                    with app.lock:
                        img = app.mapper.grid.to_gray()
                    return self._send(200, png_bytes(img), "image/png",
                                      {"Content-Disposition": "attachment; filename=gridmap.png"})
                return self._send(404, {"error": "not found"})
            except Exception as e:  # show errors instead of hanging the page
                return self._send(500, {"error": str(e)})

        def do_POST(self):
            u = urlparse(self.path)
            if u.path != "/api/cmd":
                return self._send(404, {"error": "not found"})
            try:
                n = int(self.headers.get("Content-Length", 0))
                d = json.loads(self.rfile.read(n) or b"{}")
                return self._send(200, app.command(d))
            except Exception as e:
                return self._send(400, {"ok": False, "error": str(e)})

    return Handler


def serve(app, port=8000, host="0.0.0.0"):
    httpd = ThreadingHTTPServer((host, port), make_handler(app))
    httpd.daemon_threads = True
    return httpd
