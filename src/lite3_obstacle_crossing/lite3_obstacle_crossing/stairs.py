"""STAIRS: the stairs crossing, one function a teammate owns (caven 2026-11-13, Iyaad).

The mission finds the stairs and lines the dog up in front of them; crossing_manager then calls
STAIRS(run) to get it over them, and takes over again afterwards. See docs/STAIRS_FUNCTION.md
for the contract and how to test it.

Edit STAIRS below. Its default, default_stairs(run), is the crossing every training round has
used so far: the plan from config/obstacles.yaml (H-Step gait, the stairs' segments) driven
straight on odometry, with the stall and tilt checks of crossing_manager.drive_straight.
"""


class StairsRun:
    """What STAIRS gets: the crossing_manager node, the action goal and the stairs track, plus
    the plain moves it needs. Every move checks for cancel and the manual override (and raises
    if either happens: let it propagate)."""

    def __init__(self, cm, gh, obstacle, plan):
        self.cm = cm                  # the CrossingManager node (everything else is on it)
        self.gh = gh                  # the action goal handle (cancel checks, feedback)
        self.obstacle = obstacle      # lite3_obstacle_msgs/Obstacle: the stairs track
        self.plan = plan              # [Segment(gait, distance, speed)] from obstacles.yaml
        self.log = cm.get_logger()

    # --- what the dog sees -------------------------------------------------------------
    def pose(self):
        """(x, y, yaw) of the body in the map frame, or None."""
        return self.cm.robot(self.cm.p['global_frame'])

    def odom_pose(self):
        """(x, y, yaw) in the odom frame (smooth, no SLAM jumps), or None."""
        return self.cm.robot(self.cm.p['odom_frame'])

    def tilt(self):
        """(roll, pitch) in radians from the IMU, or None before the first message."""
        return getattr(self.cm, 'tilt', None)

    def first_step_height(self):
        return float(self.obstacle.entry_step_height)

    def depth(self):
        """Stairs depth seen from the front (m). The far side is often hidden: a lower bound."""
        return float(self.obstacle.depth)

    # --- moves -------------------------------------------------------------------------
    def gait(self, name):
        """Switch gait by name from config/obstacles.yaml (e.g. 'rug_h_step', 'flat_slow').
        Stands still before and after, as the real dog needs."""
        if name != self.cm.current_gait:
            self.cm.switch_gait(name, self.gh)

    def walk(self, distance, speed, timeout=None, check_tilt=True, state='CROSS'):
        """Walk `distance` m straight ahead at `speed` m/s on odometry. Raises Retry on a
        stall or timeout (run.walked() says how far it got) and Abort on too much tilt."""
        if timeout is None:
            timeout = distance / max(speed, 0.02) * self.cm.p['cross_timeout_factor'] \
                + self.cm.p['cross_timeout_extra']
        self.cm.drive_straight(distance, speed, self.gh, state, timeout, check_tilt)

    def walked(self):
        """How far the last walk() got (m)."""
        return float(getattr(self.cm, 'last_along', 0.0))

    def velocity(self, vx=0.0, vy=0.0, wz=0.0):
        """One velocity command (m/s, m/s, rad/s). Send it at ~cmd_rate yourself; stop()."""
        self.cm.check_cancel(self.gh)
        self.cm.send_vel(vx, vy, wz)

    def stop(self, seconds=0.0):
        """Stand still (zero velocity) for `seconds`."""
        self.cm.hold(seconds, self.gh) if seconds > 0 else self.cm.send_vel()

    def state(self, name, progress=0.0):
        """Shown on /crossing_manager/state and the action feedback (e.g. 'CROSS:STEP2')."""
        self.cm.set_state(name, self.gh, progress)

    # --- outcomes ----------------------------------------------------------------------
    def retry(self, why, went_in=0.0):
        """Give up this try: the manager backs out went_in m and tries again (up to its retry
        count), then hands back to the mission."""
        from .crossing_manager import Retryable
        raise Retryable(why, went_in)

    def abort(self, why):
        """Give up on these stairs for good (the dog is stuck on them, or it's unsafe)."""
        from .crossing_manager import Aborted
        raise Aborted(why)


def default_stairs(run):
    """The crossing every training round has used: the obstacles.yaml plan, segment by
    segment, with crossing_manager's stall, tilt and short-of-the-end rules."""
    run.cm.run_plan(run.obstacle, run.plan, run.gh)


def STAIRS(run):
    """Cross the stairs. Called squared up in front of them; return once the body is past
    the top (or wherever the plan ends), or call run.retry(...) / run.abort(...).

    Teammates: replace the body below with your own crossing. Keep default_stairs(run) as the
    fallback until yours passes in the sim and on the dog."""
    default_stairs(run)


__all__ = ['STAIRS', 'StairsRun', 'default_stairs']
