"""Blind crossing (blind_cross:=true, 2026-11-20): cross on leg odometry, then check FAST-LIO.

Teams lose localisation on the obstacles. Our SLAM half is already handled: the crossing manager
holds slam_toolbox's scans (scan_gate, /slam/hold) from the square-up until the dog is back on
the floor. What is left is FAST-LIO itself (odom -> base_link, the lab's): on the real dog it
went wrong after a trough crossing (2026-11-20), and a FAST-LIO jump mid-crossing also corrupts
how far the crossing manager thinks it has walked, since drive_straight measures on odom.

With blind_cross on, the crossing manager
  1. measures the CROSS segments on the legs' own odometry (/leg_odom2, integrated here from its
     body-frame twist, so it doesn't matter whether the driver fills in the pose): legs can slip,
     but they never jump;
  2. after the crossing stands still for blind_settle s on flat floor (FAST-LIO settles best on
     a still, level dog);
  3. compares how far the body moved by FAST-LIO and by the legs over the whole hold, both in
     the body frame at the start, so the two odometry frames don't need to agree;
  4. if they differ by more than blind_tol_dist m or blind_tol_deg deg, says so loudly and
     publishes /localization/jump with source "fastlio_cross": the mission then stands still
     for its loc_settle before it moves on (mission_runner.on_loc_jump), as for a SLAM jump.

It does not move the map back: slam_toolbox has no "set pose" in mapping mode. A big mismatch
is a cue for a person (restart FAST-LIO between runs, docs/ROBOT_BRINGUP.md).

No ROS imports, so the tests run anywhere.
"""

import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class LegOdometry:
    """Integrates a body-frame twist (vx, vy, wz) into a planar pose (x, y, yaw).

    update(t, vx, vy, wz) with t in seconds (monotonic); a gap longer than max_dt is not
    integrated (a dropped stream must not turn into a jump)."""

    def __init__(self, max_dt=0.5):
        self.max_dt = max_dt
        self.x = self.y = self.yaw = 0.0
        self.t = None
        self.count = 0

    def update(self, t, vx, vy, wz):
        if self.t is not None:
            dt = t - self.t
            if 0.0 < dt <= self.max_dt:
                # midpoint heading: exact enough for a 50+ Hz stream
                yaw_mid = self.yaw + 0.5 * wz * dt
                c, s = math.cos(yaw_mid), math.sin(yaw_mid)
                self.x += (c * vx - s * vy) * dt
                self.y += (s * vx + c * vy) * dt
                self.yaw = wrap(self.yaw + wz * dt)
        self.t = t
        self.count += 1

    def pose(self):
        return (self.x, self.y, self.yaw)

    def age(self, now):
        return float('inf') if self.t is None else now - self.t


def relative_motion(start, end):
    """end in start's body frame: (forward, left, dyaw)."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    return (c * dx + s * dy, -s * dx + c * dy, wrap(end[2] - start[2]))


def cross_check(odom_start, odom_end, leg_start, leg_end, tol_dist=0.25, tol_deg=10.0):
    """Compare a crossing's body motion by FAST-LIO (odom) and by the legs.

    Returns a dict: odom and legs (forward, left, dyaw_deg), diff_dist (m), diff_deg, ok."""
    o = relative_motion(odom_start, odom_end)
    g = relative_motion(leg_start, leg_end)
    diff_dist = math.hypot(o[0] - g[0], o[1] - g[1])
    diff_deg = abs(math.degrees(wrap(o[2] - g[2])))
    return {
        'odom': [round(o[0], 3), round(o[1], 3), round(math.degrees(o[2]), 1)],
        'legs': [round(g[0], 3), round(g[1], 3), round(math.degrees(g[2]), 1)],
        'diff_dist': round(diff_dist, 3),
        'diff_deg': round(diff_deg, 1),
        'ok': diff_dist <= tol_dist and diff_deg <= tol_deg,
    }
