"""Ambulance path along lanelet centerlines (ambulance_path_source: lanelet).

Pure-Python geometry (no ROS deps, unit-testable). The node supplies the
centerline and predecessor lookups from the vector map.

The path is the ego's ORIGINAL route (the preferred lanelets captured when the
goal starts), extended backwards over predecessor lanelets so the ambulance can
start ``initial_gap_m`` behind the ego. It never follows the ego's driven path:
when the ego pulls over, the ambulance stays on the lane centerline and passes
beside it.
"""
import math


def _dedupe(points, eps=1e-3):
    out = []
    for p in points:
        if not out or math.hypot(p[0]-out[-1][0], p[1]-out[-1][1]) > eps:
            out.append((float(p[0]), float(p[1])))
    return out


def _heading(points, end):
    (ax, ay), (bx, by) = (points[-2], points[-1]) if end else (points[0], points[1])
    return math.atan2(by-ay, bx-ax)


def build_centerline(route_ids, centerline_of, predecessors_of, back_needed_m, max_back_lanelets=20):
    """Concatenate the route lanelets' centerlines, then prepend predecessors
    (the one whose end heading best continues the path start) until the part
    before the route start is at least ``back_needed_m`` long.

    centerline_of(id) -> [(x, y), ...]; predecessors_of(id) -> [id, ...].
    Returns (points, lanelet_ids)."""
    if not route_ids:
        raise ValueError('empty route')
    pts, ids = [], []
    for lid in route_ids:
        pts.extend(centerline_of(lid)); ids.append(lid)
    pts = _dedupe(pts)
    if len(pts) < 2:
        raise ValueError('route centerline has fewer than 2 points')
    back, first = 0., route_ids[0]
    for _ in range(max_back_lanelets):
        if back >= back_needed_m:
            break
        start_heading = _heading(pts, end=False)
        best = None
        for pid in predecessors_of(first):
            if pid in ids:
                continue
            c = _dedupe(centerline_of(pid))
            if len(c) < 2:
                continue
            turn = abs(math.remainder(_heading(c, end=True)-start_heading, 2*math.pi))
            if best is None or turn < best[0]:
                best = (turn, pid, c)
        if best is None:
            break
        _, first, c = best
        back += sum(math.dist(a, b) for a, b in zip(c, c[1:]))
        pts = _dedupe(c+pts); ids.insert(0, first)
    return pts, ids


class PolylinePath:
    """Arc-length parametrised polyline; extrapolates straight beyond both ends."""

    def __init__(self, points):
        self.pts = _dedupe(points)
        if len(self.pts) < 2:
            raise ValueError('path needs at least 2 distinct points')
        self.s = [0.]
        for a, b in zip(self.pts, self.pts[1:]):
            self.s.append(self.s[-1]+math.dist(a, b))

    @property
    def length(self):
        return self.s[-1]

    def _segment(self, i):
        (ax, ay), (bx, by) = self.pts[i], self.pts[i+1]
        return ax, ay, bx, by, self.s[i], self.s[i+1]-self.s[i]

    def pose_at(self, s):
        """(x, y, yaw) at arc length s."""
        if s <= 0.:
            i = 0
        elif s >= self.length:
            i = len(self.pts)-2
        else:
            lo, hi = 0, len(self.s)-1
            while hi-lo > 1:
                mid = (lo+hi)//2
                if self.s[mid] <= s:
                    lo = mid
                else:
                    hi = mid
            i = lo
        ax, ay, bx, by, s0, seg = self._segment(i)
        yaw = math.atan2(by-ay, bx-ax)
        t = s-s0
        return ax+t*math.cos(yaw), ay+t*math.sin(yaw), yaw

    def project(self, x, y, hint_s=None, window_m=60.):
        """Arc length of the closest point (segments within ``window_m`` of
        ``hint_s`` when given, else the whole path). Beyond the ends the
        projection extrapolates along the end segments."""
        best = None
        n = len(self.pts)-1
        for i in range(n):
            ax, ay, bx, by, s0, seg = self._segment(i)
            if hint_s is not None and (s0 > hint_s+window_m or s0+seg < hint_s-window_m):
                continue
            ux, uy = (bx-ax)/seg, (by-ay)/seg
            t = (x-ax)*ux+(y-ay)*uy
            lo = -math.inf if i == 0 else 0.
            hi = math.inf if i == n-1 else seg
            t = min(max(t, lo), hi)
            d = math.hypot(ax+t*ux-x, ay+t*uy-y)
            if best is None or d < best[0]:
                best = (d, s0+t)
        if best is None:
            return self.project(x, y)
        return best[1]

    def offset(self, s, lateral):
        """Pose at s shifted ``lateral`` metres to the left."""
        x, y, yaw = self.pose_at(s)
        return x-lateral*math.sin(yaw), y+lateral*math.cos(yaw), yaw


def _cut_at_nearest(points, target):
    """Points of a polyline up to (and including) its point nearest ``target``."""
    best = None
    for i, (a, b) in enumerate(zip(points, points[1:])):
        dx, dy = b[0]-a[0], b[1]-a[1]
        L2 = dx*dx+dy*dy or 1e-12
        t = min(1., max(0., ((target[0]-a[0])*dx+(target[1]-a[1])*dy)/L2))
        p = (a[0]+t*dx, a[1]+t*dy)
        d = math.dist(p, target)
        if best is None or d < best[0]:
            best = (d, i, p)
    _, i, p = best
    return list(points[:i+1])+[p]


def sequence_centerline(ids, centerline_of, join_gap_m=2.):
    """Concatenated centerline of an explicit lanelet sequence. When a lanelet's
    end is more than ``join_gap_m`` from the next one's start (not connected in
    the map, e.g. an emulated turn), it is cut at its point nearest that start."""
    lines = [list(centerline_of(lid)) for lid in ids]
    pts = []
    for k, line in enumerate(lines):
        if k+1 < len(lines) and math.dist(line[-1], lines[k+1][0]) > join_gap_m:
            line = _cut_at_nearest(line, lines[k+1][0])
        pts.extend(line)
    pts = _dedupe(pts)
    if len(pts) < 2:
        raise ValueError('lanelet sequence centerline has fewer than 2 points')
    return pts


def first_conflict(path, route, route_from_s, radius=2., step=1.):
    """First arc length on ``path`` (PolylinePath) within ``radius`` of ``route``
    (PolylinePath) at a route station >= route_from_s: (path_s, route_s) or None."""
    s = 0.
    while s <= path.length:
        x, y, _ = path.pose_at(s)
        rs = route.project(x, y)
        rx, ry, _ = route.pose_at(rs)
        if 0. <= rs <= route.length and rs >= route_from_s and math.hypot(x-rx, y-ry) <= radius:
            return s, rs
        s += step
    return None
