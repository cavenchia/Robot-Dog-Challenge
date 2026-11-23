"""auto_run: lets custom_code drive the dog without Caven's crossing manager (group 14 branch).

custom_code's crossings are written against a `run` object (gait, walk, stop, odom_pose, ...).
In the mission that object comes from the crossing manager. Here AutoRun provides the same calls
on top of a tiny `Dog` interface, so the same crossing code runs from the terrain_auto node, and in
the tests and in a dry run on a simulated dog. No ROS in this file.

Dog interface (duck typed):
    pose()            (x, y, yaw) in the odometry frame, or None
    tilt()            (roll, pitch) in rad, or None
    send_vel(vx, vy, wz)
    set_gait(name)    sends the gait code (no waiting)
    sleep(seconds)
    now()             seconds
    cancelled()       True once a person has taken over (manual override) or Ctrl-C

drive_straight is a small copy of the manager's idea: hold the starting heading, cancel sideways
drift, stop on a stall (no 2 cm of progress in 8 s), on tilt over the limit, and on a timeout. It
has NO map, so none of the manager's wall-at-the-nose check: the dog must have clear floor ahead.
"""

import math
from types import SimpleNamespace

TERRAIN_TYPES = ('terrain_blocks', 'terrain_triangles', 'terrain_cell')

# what each kind of cell is crossed as (types and speeds from config/obstacles.yaml, 23 Nov)
KIND_TO_TYPE = {'troughs': 'terrain_cell', 'triangles': 'terrain_triangles',
                'blocks': 'terrain_blocks', 'step': 'course_step'}
TYPE_SPEED = {'terrain_cell': 0.12, 'terrain_triangles': 0.12, 'terrain_blocks': 0.08,
              'course_step': 0.12}
TYPE_GAIT = {'terrain_cell': 'rug_general', 'terrain_triangles': 'rug_general',
             'terrain_blocks': 'rug_h_step', 'course_step': 'rug_general'}

DEFAULTS = dict(
    cmd_rate=20.0, max_tilt_deg=35.0, approach_speed=0.10, cross_standoff=0.45,
    heading_kp=1.0, lateral_kp=1.0, max_wz=0.2, max_vy=0.08,
    stall_s=8.0, stall_dist=0.02, gait_switch_wait=1.5, settle_time=1.0,
    cross_timeout_factor=3.0, cross_timeout_extra=10.0, flat_gait='flat_slow',
    robot_length=0.61, cell_depth=1.1, exit_margin=0.35, step_exit_margin=0.25)


class Aborted(Exception):
    """Give up: a person has to look at the dog."""


class Retryable(Aborted):
    def __init__(self, msg, backout=0.0):
        super().__init__(msg)
        self.backout = backout


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(x, lim):
    return max(-lim, min(lim, x))


class PrintLog:
    def __init__(self, out=print):
        self._out = out

    def info(self, m):
        self._out(f'[info] {m}')

    def warn(self, m):
        self._out(f'[WARN] {m}')

    def error(self, m):
        self._out(f'[ERROR] {m}')


def build_plan(thing_type, standoff, cfg):
    """One straight leg from the standoff point: standoff + cell depth + half the dog + exit
    margin (a single step: no cell depth, a short exit), the way the crossing manager sizes it."""
    half = cfg['robot_length'] / 2
    if thing_type == 'course_step':
        total = standoff + half + cfg['step_exit_margin']
    else:
        total = standoff + cfg['cell_depth'] + half + cfg['exit_margin']
    return [SimpleNamespace(gait=TYPE_GAIT[thing_type], distance=total,
                            speed=TYPE_SPEED[thing_type])]


class AutoRun:
    """The `run` that custom_code's crossings expect, driving a Dog."""
    Retryable = Retryable
    Aborted = Aborted

    def __init__(self, dog, thing_type, plan, cfg=None, step_height=0.0, exit_side=None, log=None):
        self.dog = dog
        self.type = thing_type
        self.plan = plan
        self.p = dict(DEFAULTS, **(cfg or {}))
        self.cm = SimpleNamespace(p=self.p, drive_straight=self._drive_straight)
        self.gh = None
        self.log = log or PrintLog()
        self.step_height = step_height
        self.exit = exit_side
        self.last_along = 0.0
        self.gait_name = None
        self._last_state = None

    # --- what custom_code asks of a run ------------------------------------------------------
    def kind(self):
        return self.type

    def max_turn(self):
        return 30.0 if self.type in TERRAIN_TYPES else 0.0

    def first_step_height(self):
        return self.step_height

    def odom_pose(self):
        return self.dog.pose()

    def tilt(self):
        return self.dog.tilt()

    def velocity(self, vx=0.0, vy=0.0, wz=0.0):
        self.dog.send_vel(vx, vy, wz)

    def state(self, name, progress=0.0):
        if name != self._last_state:
            self.log.info(f'{name} ({progress * 100:.0f}%)')
            self._last_state = name

    def abort(self, why):
        self.dog.send_vel(0.0, 0.0, 0.0)
        raise Aborted(why)

    def walked(self):
        return self.last_along

    def stop(self, seconds=0.0):
        """Stand still (zero commands, so the dog never sees a gap) for `seconds`."""
        period = 1.0 / self.p['cmd_rate']
        end = self.dog.now() + seconds
        self.dog.send_vel(0.0, 0.0, 0.0)
        while self.dog.now() < end:
            self._check_cancel()
            self.dog.send_vel(0.0, 0.0, 0.0)
            self.dog.sleep(period)

    def gait(self, name):
        """Stand still, switch, stand still: a switch while moving makes the dog fall."""
        if name == self.gait_name:
            return
        self.stop(self.p['settle_time'])
        self.log.info(f'gait {name}')
        self.dog.set_gait(name)
        self.gait_name = name
        self.stop(self.p['gait_switch_wait'])

    def walk(self, distance, speed, timeout=None, check_tilt=True, state='CROSS'):
        self._drive_straight(distance, speed, None, state, timeout, check_tilt)

    # --- the motion ------------------------------------------------------------------------
    def _check_cancel(self):
        if self.dog.cancelled():
            self.dog.send_vel(0.0, 0.0, 0.0)
            raise Aborted('a person took over (manual override) or Ctrl-C')

    def _drive_straight(self, distance, speed, gh, state, timeout, check_tilt, reverse=False):
        p = self.p
        r0 = self.dog.pose()
        if r0 is None:
            self.abort('no odometry to drive on')
        x0, y0, yaw0 = r0
        c, s = math.cos(yaw0), math.sin(yaw0)
        sign = -1.0 if reverse else 1.0
        period = 1.0 / p['cmd_rate']
        timeout = timeout or distance / max(speed, 0.01) * p['cross_timeout_factor'] \
            + p['cross_timeout_extra']
        t0 = self.dog.now()
        last_prog, last_prog_t = 0.0, t0
        self.last_along = 0.0
        self.state(state)
        while True:
            self._check_cancel()
            r = self.dog.pose()
            if r is not None:
                dx, dy = r[0] - x0, r[1] - y0
                along = sign * (c * dx + s * dy)
                lateral = -s * dx + c * dy
                self.last_along = along
                if along >= distance - 0.01:
                    break
                if check_tilt:
                    tilt = self.dog.tilt()
                    if tilt is not None and max(abs(tilt[0]), abs(tilt[1])) > \
                            math.radians(p['max_tilt_deg']):
                        self.abort('tilt over the limit')
                now = self.dog.now()
                if along - last_prog >= p['stall_dist']:
                    last_prog, last_prog_t = along, now
                elif now - last_prog_t > p['stall_s']:
                    self.dog.send_vel(0.0, 0.0, 0.0)
                    raise Retryable(f'stalled after {along:.2f} m', max(along, 0.0))
                if now - t0 > timeout:
                    self.dog.send_vel(0.0, 0.0, 0.0)
                    raise Retryable(f'{distance:.2f} m not done in {timeout:.0f} s', max(along, 0.0))
                wz = clamp(p['heading_kp'] * wrap(yaw0 - r[2]), p['max_wz'])
                vy = clamp(-p['lateral_kp'] * lateral, p['max_vy'])
                v = speed if distance - along > 0.05 else max(0.03, speed * 0.5)
                self.dog.send_vel(sign * v, vy, wz)
            self.dog.sleep(period)
        self.dog.send_vel(0.0, 0.0, 0.0)


class SimDog:
    """A pretend dog for the dry run and the tests: integrates the velocity commands on a clock
    that only advances in sleep(), so nothing waits. Optional faults: it stops at stall_x metres
    forward, reports a tilt, or yaws by drift rad/s."""

    def __init__(self, stall_x=None, tilt=(0.0, 0.0), drift=0.0, cancel_at=None, echo=None):
        self.x = self.y = self.yaw = 0.0
        self.t = 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.stall_x, self._tilt, self.drift = stall_x, tilt, drift
        self.cancel_at, self.echo = cancel_at, echo
        self.events = []                         # ('gait', name) and every distinct command

    def pose(self):
        return (self.x, self.y, self.yaw)

    def tilt(self):
        return self._tilt

    def send_vel(self, vx, vy, wz):
        if (vx, vy, wz) != self.cmd:
            self.events.append(('cmd', round(vx, 3), round(vy, 3), round(wz, 3)))
        self.cmd = (vx, vy, wz)

    def set_gait(self, name):
        self.events.append(('gait', name))
        if self.echo:
            self.echo(f'[sim] gait {name}')

    def sleep(self, seconds):
        vx, vy, wz = self.cmd
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        nx = self.x + (c * vx - s * vy) * seconds
        ny = self.y + (s * vx + c * vy) * seconds
        if self.stall_x is not None and nx > self.stall_x and vx > 0:
            nx, ny = self.x, self.y
        self.x, self.y = nx, ny
        self.yaw = wrap(self.yaw + (wz + self.drift) * seconds)
        self.t += seconds

    def now(self):
        return self.t

    def cancelled(self):
        return self.cancel_at is not None and self.t >= self.cancel_at
