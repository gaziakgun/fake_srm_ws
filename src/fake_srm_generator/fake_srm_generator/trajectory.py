"""Pure-Python geometry helpers (no ROS deps, unit-testable).

Breadcrumb: ego poses recorded with cumulative arc length s.
Ambulance lives at arc length s_amb < s_ego on that same path.
"""
from collections import deque
import math


class Breadcrumb:
    def __init__(self, min_step_m=0.3, max_points=5000):
        self.min_step = min_step_m
        self.pts = deque(maxlen=max_points)  # (x, y, s)

    def reset(self):
        self.pts.clear()

    @property
    def ego_s(self):
        return self.pts[-1][2] if self.pts else 0.0

    def update(self, x, y, yaw):
        """Add ego pose. On first call, seeds a straight line behind the ego
        so the ambulance has somewhere to start before ego has moved."""
        if not self.pts:
            self._yaw0 = yaw
            self.pts.append((x, y, 0.0))
            return
        lx, ly, ls = self.pts[-1]
        d = math.hypot(x - lx, y - ly)
        if d >= self.min_step:
            self.pts.append((x, y, ls + d))

    def pose_at(self, s):
        """(x, y, yaw_enu) at arc length s. Extrapolates backwards along the
        initial heading if s is before the first recorded point, and forwards
        along the last segment if s is beyond the end."""
        if not self.pts:
            raise RuntimeError("breadcrumb empty")
        x0, y0, s0 = self.pts[0]
        if s <= s0 or len(self.pts) == 1:
            yaw = self._first_yaw()
            back = s - s0
            return x0 + back * math.cos(yaw), y0 + back * math.sin(yaw), yaw
        # binary search segment
        pts = self.pts
        lo, hi = 0, len(pts) - 1
        if s >= pts[hi][2]:
            ax, ay, as_ = pts[hi - 1]
            bx, by, bs = pts[hi]
        else:
            while hi - lo > 1:
                mid = (lo + hi) // 2
                if pts[mid][2] <= s:
                    lo = mid
                else:
                    hi = mid
            ax, ay, as_ = pts[lo]
            bx, by, bs = pts[hi]
        seg = bs - as_
        t = (s - as_) / seg if seg > 1e-9 else 0.0
        yaw = math.atan2(by - ay, bx - ax)
        return ax + t * (bx - ax), ay + t * (by - ay), yaw

    def _first_yaw(self):
        if len(self.pts) >= 2:
            (ax, ay, _), (bx, by, _) = self.pts[0], self.pts[1]
            return math.atan2(by - ay, bx - ax)
        return self._yaw0


def ambulance_pose(crumb, s_amb, ego_x, ego_y, ego_yaw, ego_s, lateral_offset=0.0):
    """Ambulance pose at arc length s_amb.
    Behind ego (s_amb <= ego_s): on the breadcrumb.
    Ahead of ego: straight ahead from the ego's current pose along its heading.
    lateral_offset > 0 shifts to the left of the direction of travel."""
    if s_amb <= ego_s:
        x, y, yaw = crumb.pose_at(s_amb)
    else:
        d = s_amb - ego_s
        x = ego_x + d * math.cos(ego_yaw)
        y = ego_y + d * math.sin(ego_yaw)
        yaw = ego_yaw
    if lateral_offset:
        x -= lateral_offset * math.sin(yaw)
        y += lateral_offset * math.cos(yaw)
    return x, y, yaw


def enu_yaw_to_j2735_heading_deg(yaw):
    """ENU yaw (rad, CCW from east) -> heading (deg, CW from north, [0,360))."""
    return (90.0 - math.degrees(yaw)) % 360.0


class RateLock:
    """Fixed-rate tick schedule start + k*period, independent of loop work time.
    If a tick is overrun by more than one period, the schedule restarts from now
    instead of firing the missed ticks back to back: the yield node derives
    ambulance speed from SRM arrival times, so bursts must never happen."""

    def __init__(self, period, clock):
        if not (period > 0 and math.isfinite(period)):
            raise ValueError('period must be finite and > 0')
        self.period, self.clock = period, clock
        self.start = clock()
        self.next = self.start + period
        self.late_ticks = 0

    def sleep(self, sleeper):
        now = self.clock()
        if now > self.next + self.period:   # overrun: drop missed ticks, no burst
            self.late_ticks += 1
            self.next = now
        else:
            sleeper(max(0.0, self.next - now))
        self.next += self.period


def local_xy_to_latlon(x, y, lat0, lon0):
    """Local tangent-plane approx around (lat0, lon0) using WGS84 radii.
    NOT used for publishing: it is not the inverse of the yield node's
    TransverseMercator forward(). See projection.TmercProjection."""
    a = 6378137.0
    e2 = 6.69437999014e-3
    phi = math.radians(lat0)
    sin2 = math.sin(phi) ** 2
    m = a * (1 - e2) / (1 - e2 * sin2) ** 1.5   # meridian radius
    n = a / math.sqrt(1 - e2 * sin2)            # prime vertical radius
    lat = lat0 + math.degrees(y / m)
    lon = lon0 + math.degrees(x / (n * math.cos(phi)))
    return lat, lon
