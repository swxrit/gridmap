"""
Frontier-based exploration with graph search path planning.

1. COST MAP     Walls from the occupancy grid are "inflated" by the robot's
                radius, so a path through free cells is a path the robot fits.
2. FRONTIERS    Free cells that touch unknown space = the edge of what we know.
                Grouped into clusters (connected components).
3. SELECTION    One Dijkstra wavefront from the robot gives the true travel
                distance to every reachable cell; pick the frontier cluster
                with the best size / distance trade-off.
4. PATH         A* from the robot to the chosen frontier, then simplified to a
                few straight segments (line-of-sight shortcutting).
5. FOLLOWING    A lookahead controller turns the path into wheel commands.

Reference: Yamauchi, "A Frontier-Based Approach for Autonomous Exploration" (1997).
"""
import heapq
import math

import numpy as np
from scipy import ndimage

PLAN_RES = 0.10          # plan on a 10 cm grid (2x coarser than the map) for speed
SQ2 = math.sqrt(2)
NEIGH = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
         (1, 1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (-1, -1, SQ2)]


class PlanGrid:
    """Coarse traversability grid built from the occupancy grid."""

    def __init__(self, grid, robot_radius, pose, margin=0.06):
        k = max(1, int(round(PLAN_RES / grid.res)))
        self.k = k
        self.res = grid.res * k
        self.ox, self.oy = grid.ox, grid.oy
        p = grid.probability()
        h, w = (p.shape[0] // k) * k, (p.shape[1] // k) * k
        p = p[:h, :w]
        blocks = p.reshape(h // k, k, w // k, k)
        occ = (blocks > grid.cfg.occ_threshold).any(axis=(1, 3))
        free = (blocks < grid.cfg.free_threshold).mean(axis=(1, 3)) > 0.5
        self.h, self.w = occ.shape
        # inflate walls by robot radius + margin
        r_cells = (robot_radius + margin) / self.res
        dist = ndimage.distance_transform_edt(~occ)
        self.blocked = dist <= r_cells
        self.near_wall = dist <= r_cells + 2          # keep paths away from walls if possible
        self.free = free & ~self.blocked
        self.unknown = ~free & ~occ
        # the robot's own footprint is free even if not yet observed
        ci, cj = self.cell(pose[0], pose[1])
        rr = int(math.ceil(robot_radius / self.res)) + 1
        for di in range(-rr, rr + 1):
            for dj in range(-rr, rr + 1):
                i, j = ci + di, cj + dj
                if 0 <= i < self.h and 0 <= j < self.w and di * di + dj * dj <= rr * rr:
                    self.free[i, j] = not self.blocked[i, j] or (di * di + dj * dj <= 1)
                    self.unknown[i, j] = False

    def cell(self, x, y):
        return (int((y - self.oy) / self.res), int((x - self.ox) / self.res))   # (row, col)

    def world(self, i, j):
        return (self.ox + (j + 0.5) * self.res, self.oy + (i + 0.5) * self.res)

    def ok(self, i, j):
        return 0 <= i < self.h and 0 <= j < self.w and self.free[i, j]

    def step_cost(self, i, j):
        return 3.0 if self.near_wall[i, j] else 1.0

    # ---------------- Dijkstra wavefront ----------------
    def dijkstra(self, start):
        dist = np.full((self.h, self.w), np.inf)
        if not self.ok(*start):
            return dist
        dist[start] = 0.0
        pq = [(0.0, start)]
        while pq:
            d, (i, j) = heapq.heappop(pq)
            if d > dist[i, j]:
                continue
            for di, dj, c in NEIGH:
                ni, nj = i + di, j + dj
                if self.ok(ni, nj):
                    nd = d + c * self.step_cost(ni, nj)
                    if nd < dist[ni, nj]:
                        dist[ni, nj] = nd
                        heapq.heappush(pq, (nd, (ni, nj)))
        return dist

    # ---------------- A* ----------------
    def astar(self, start, goal):
        if not (self.ok(*start) and self.ok(*goal)):
            return None
        def hfun(a):
            di, dj = abs(a[0] - goal[0]), abs(a[1] - goal[1])
            return (di + dj) + (SQ2 - 2) * min(di, dj)          # octile distance
        g = {start: 0.0}
        parent = {start: None}
        pq = [(hfun(start), 0.0, start)]
        while pq:
            _, gc, cur = heapq.heappop(pq)
            if cur == goal:
                path = []
                while cur is not None:
                    path.append(cur)
                    cur = parent[cur]
                return path[::-1]
            if gc > g.get(cur, math.inf):
                continue
            for di, dj, c in NEIGH:
                n = (cur[0] + di, cur[1] + dj)
                if self.ok(*n):
                    ng = gc + c * self.step_cost(*n)
                    if ng < g.get(n, math.inf):
                        g[n] = ng
                        parent[n] = cur
                        heapq.heappush(pq, (ng + hfun(n), ng, n))
        return None

    def line_free(self, a, b):
        n = int(max(abs(a[0] - b[0]), abs(a[1] - b[1]))) * 2 + 1
        for t in np.linspace(0, 1, n):
            i = int(round(a[0] + (b[0] - a[0]) * t))
            j = int(round(a[1] + (b[1] - a[1]) * t))
            if not self.ok(i, j) or self.near_wall[i, j] and not (self.near_wall[a] or self.near_wall[b]):
                return False
        return True

    def simplify(self, path):
        """Line-of-sight shortcutting: keep only the corners."""
        if not path:
            return []
        out = [path[0]]
        i = 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1 and not self.line_free(path[i], path[j]):
                j -= 1
            out.append(path[j])
            i = j
        return out

    # ---------------- frontiers ----------------
    def frontiers(self, min_cells=3):
        unk = self.unknown
        touch = np.zeros_like(unk)
        touch[1:, :] |= unk[:-1, :]
        touch[:-1, :] |= unk[1:, :]
        touch[:, 1:] |= unk[:, :-1]
        touch[:, :-1] |= unk[:, 1:]
        front = self.free & touch
        labels, n = ndimage.label(front, structure=np.ones((3, 3)))
        out = []
        for k in range(1, n + 1):
            cells = np.argwhere(labels == k)
            if len(cells) >= min_cells:
                out.append(cells)
        return out


class FrontierExplorer:
    """Drop-in replacement for the old wander behaviour."""

    FWD = 150
    TURN = 125

    def __init__(self, cfg, seed=None, mode="mapping"):
        self.cfg = cfg
        self.rng = np.random.default_rng(seed)
        self.mode = mode
        self.state = "scan"           # scan -> plan/follow -> ... -> home -> done
        self.state_t = 0.0
        self.scan_start_th = None
        self.scan_turned = 0.0
        self.last_th = None
        self.path = []                # world waypoints
        self.goal = None
        self.frontier_pts = []        # for the console: [x, y, size]
        self.next_plan = 0.0
        self.blacklist = []           # goals we failed to reach
        self.goal_t = 0.0
        self.progress = (0.0, None)
        self.home = None
        self.events = []              # (level, text) to be picked up by the App
        self.backing_until = 0.0
        self.turn_dir = 1
        self.area_hist = []           # (t, explored m2) to detect "no more progress"
        self.replan_following = 1.5    # seconds between re-plans while following a route
        from .explorer import Explorer
        self.wander = Explorer(seed=seed)   # used while the robot doesn't know where it is
        if mode == "localization":
            self.state = "follow"

    # ---------------------------------------------------------------
    def _say(self, level, text):
        self.events.append((level, text))

    def _blacklisted(self, x, y):
        return any(math.hypot(x - bx, y - by) < 0.4 for bx, by, _ in self.blacklist)

    def _ban(self, x, y, now):
        self.blacklist.append((x, y, now))

    def _plan(self, mapper, now):
        self.blacklist = [b for b in self.blacklist if now - b[2] < 40.0]   # bans expire
        pose = mapper.pose
        pg = PlanGrid(mapper.grid, self.cfg.robot.radius, pose)
        start = pg.cell(pose[0], pose[1])
        dist = pg.dijkstra(start)
        target = None
        if self.state == "home":
            target = pg.cell(*self.home)
        elif self.mode == "localization" and self.goal is not None and \
                not self._blacklisted(*self.goal) and np.isfinite(dist[pg.cell(*self.goal)]):
            target = pg.cell(*self.goal)          # keep heading to the current patrol point
        elif self.mode == "localization":
            # patrol: random reachable free cell 1.5-4 m away
            cand = np.argwhere(np.isfinite(dist) & (dist * pg.res > 1.5) & (dist * pg.res < 4.0))
            if len(cand):
                target = tuple(cand[self.rng.integers(len(cand))])
        else:
            best, best_score, best_size = None, math.inf, 0
            self.frontier_pts = []
            area = mapper.grid.counts()["explored_m2"]
            self.area_hist = [(t, a) for t, a in self.area_hist if now - t <= 30.0] + [(now, area)]
            stalled = (now - self.area_hist[0][0] >= 25.0 and area - self.area_hist[0][1] < 0.4)
            for cells in pg.frontiers(min_cells=1):
                d = dist[cells[:, 0], cells[:, 1]]
                if not np.isfinite(d).any():
                    continue
                k = int(np.argmin(d))
                ci = tuple(cells[k])
                wx, wy = pg.world(*ci)
                cx, cy = pg.world(*cells.mean(axis=0))
                self.frontier_pts.append([round(cx, 2), round(cy, 2), int(len(cells))])
                if self._blacklisted(wx, wy):
                    continue
                travel = d[k] * pg.res
                score = travel - 0.08 * min(len(cells), 25)  # prefer near and big
                if len(cells) < 3:
                    score += 1.0                              # tiny fragments last
                if travel < 0.25:
                    score += 2.0                              # we're basically there already
                if score < best_score:
                    best, best_score, best_size = ci, score, len(cells)
            # only tiny fragments left and the map stopped growing: the room is done
            if best is not None and best_size < 3 and stalled:
                best = None
            target = best
            if target is None:
                if self.state != "home":
                    self.state = "home"
                    self._say("ok", f"Exploration complete · {mapper.grid.counts()['explored_m2']} m² mapped · returning to base")
                    target = pg.cell(*self.home)
        if target is None:
            self.path, self.goal = [], None
            return
        cells = pg.astar(start, tuple(target))
        if not cells:
            gx, gy = pg.world(*target)
            self._ban(gx, gy, now)
            self.path, self.goal = [], None
            return
        pts = [pg.world(i, j) for i, j in pg.simplify(cells)]
        new_goal = pts[-1]
        if self.goal is None or math.hypot(new_goal[0] - self.goal[0], new_goal[1] - self.goal[1]) > 0.3:
            length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
            what = "base" if self.state == "home" else ("patrol point" if self.mode == "localization" else "frontier")
            self._say("info", f"A* route to {what} ({new_goal[0]:.1f}, {new_goal[1]:.1f}) · {length:.1f} m · "
                              f"{len(cells)} grid steps")
            self.goal_t = now
            self.progress = (now, mapper.pose)
        self.goal = new_goal
        self.path = pts

    # ---------------------------------------------------------------
    def command(self, now, ranges, n_readings, mapper=None):
        pose = mapper.pose
        if self.home is None:
            self.home = (pose[0], pose[1])
        front = min([ranges.get(a, 3.0) for a in (-15, 0, 15)])

        # safety layer: something unexpectedly close -> back off and re-plan
        if now < self.backing_until:
            return (-120, -120)
        if front < 0.2 and self.state not in ("scan", "done"):
            self.backing_until = now + 0.5
            self.next_plan = now + 0.5
            if self.goal:
                self._ban(self.goal[0], self.goal[1], now)
            return (-120, -120)

        if self.state == "done":
            return (0, 0)

        # localization: routes only make sense once we know where we are
        if self.mode == "localization":
            u = mapper.uncertainty()
            if u is None or u > 0.25:
                self.path, self.goal = [], None
                return self.wander.command(now, ranges, n_readings)

        if self.state == "scan":
            # first, spin once in place so the sonar sees all around
            if self.last_th is not None:
                d = (pose[2] - self.last_th + math.pi) % (2 * math.pi) - math.pi
                self.scan_turned += abs(d)
            self.last_th = pose[2]
            if self.scan_turned < 2 * math.pi:
                return (-95, 95)
            self.state = "follow"
            self._say("info", "Initial 360° scan done · planning first frontier")
            self.next_plan = now

        if now >= self.next_plan:
            self._plan(mapper, now)
            # while following a route, stick with it for a while (a slow, hopping robot never
            # finished a route when it re-planned every 1.5 s); re-plan fast when idle
            self.next_plan = now + (self.replan_following if self.path else 1.5)

        # stuck on the same goal for too long? give up on it
        t0, p0 = self.progress
        if p0 is not None and now - t0 > 8.0:
            if math.hypot(pose[0] - p0[0], pose[1] - p0[1]) < 0.15 and self.goal:
                self._ban(self.goal[0], self.goal[1], now)
                self._say("warn", "No progress toward goal · blacklisted, re-planning")
                self.next_plan = now
            self.progress = (now, pose)

        if not self.path:
            if self.state == "home":
                self.state = "done"
                self._say("ok", "Back at base · mission complete")
            return (0, 0)

        # reached the goal?
        gx, gy = self.path[-1]
        if math.hypot(gx - pose[0], gy - pose[1]) < 0.22:
            if self.state == "home":
                self.state = "done"
                self._say("ok", "Back at base · mission complete")
                return (0, 0)
            self.path = []
            self.goal = None
            self.next_plan = now
            return (0, 0)

        # lookahead point along the path
        while len(self.path) > 1 and math.hypot(self.path[0][0] - pose[0], self.path[0][1] - pose[1]) < 0.25:
            self.path.pop(0)
        tx, ty = self.path[0]
        want = math.atan2(ty - pose[1], tx - pose[0])
        err = (want - pose[2] + math.pi) % (2 * math.pi) - math.pi
        if abs(err) > math.radians(35):
            s = 1 if err > 0 else -1
            return (-self.TURN * s, self.TURN * s)
        base = self.FWD if front > 0.6 else 110
        steer = max(-60, min(60, 110 * err))
        return (int(base - steer), int(base + steer))
