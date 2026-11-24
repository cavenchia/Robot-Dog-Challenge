"""Speed profile for terrain crossings (caven 2026-11-24, "once imu sees a large change then speed
up the robot to push it up the step, then once settled it slows down again so the centring is
accurate"). OFF by default: LITE3_CLIMB_PROFILE=true turns it on, for the real-dog DOE.

While a terrain crossing drives straight, the dog walks at the plan's speed (0.20 m/s). When the
IMU pitch turns nose-up by `trigger_deg` or more from where the crossing started (a front foot
going up a step or a ramp), it switches to `boost` m/s for at least `hold_s`. The boost ends once
the pitch has been back within `settle_deg` of the start for `settle_s` (it is on top and
level), or after `max_boost_s`, and the dog goes back to the plan speed. The last `centre_m` of
the crossing go at `centre_speed`, then the usual 10 cm taper to the stop.

Safety: no boost while rolled `max_roll_deg` or more (the roll rules in C15 take over), nor while
tilted `max_tilt_deg` or more (the crossing aborts at 35), nor going down (nose-down) unless
`boost_down` is set. A new nose-up change re-triggers after a boost has ended (the next step).
Every value is an environment variable so a DOE can vary them without a rebuild.
"""

import math
import os


def _f(name, default):
    try:
        return float(os.environ.get(name, default))
    except ValueError:
        return float(default)


def _b(name, default):
    return os.environ.get(name, default).strip().lower() not in ('false', '0', 'no', '')


class ClimbProfile:

    def __init__(self, base_speed, distance, pitch0, roll0=0.0, env=None, strike=None):
        g = (lambda n, d: float(env.get(n, d))) if env is not None else _f
        gb = (lambda n, d: str(env.get(n, d)).lower() not in ('false', '0', 'no', '')) \
            if env is not None else _b
        self.base = base_speed
        self.distance = distance
        self.pitch0, self.roll0 = pitch0, roll0
        self.boost = g('LITE3_CLIMB_BOOST', '0.35')
        self.trigger = math.radians(g('LITE3_CLIMB_TRIGGER_DEG', '6'))
        self.hold_s = g('LITE3_CLIMB_HOLD_S', '1.5')
        self.settle = math.radians(g('LITE3_CLIMB_SETTLE_DEG', '4'))
        self.settle_s = g('LITE3_CLIMB_SETTLE_S', '0.5')
        self.max_boost_s = g('LITE3_CLIMB_MAX_BOOST_S', '4.0')
        self.centre_m = g('LITE3_CLIMB_CENTRE_M', '0.25')
        self.centre_speed = g('LITE3_CLIMB_CENTRE_SPEED', str(base_speed))
        self.max_roll = math.radians(g('LITE3_CLIMB_MAX_ROLL_DEG', '12'))
        self.max_tilt = math.radians(g('LITE3_CLIMB_MAX_TILT_DEG', '25'))
        self.boost_down = gb('LITE3_CLIMB_BOOST_DOWN', 'false')
        # early-strike reflex (caven 24 Nov, LITE3_STRIKE_REFLEX or profile 'strike'): a foot
        # catching the step shows as the body slowing well under the command, or a sudden
        # nose-up pitch rate. React: the same push speed for strike_s, then back. Nothing
        # per foot (the motion computer owns the legs); no gait or body-height change
        # (never switch gait while moving; no body-height command on /cmd_vel)
        self.strike = gb('LITE3_STRIKE_REFLEX', 'false') if strike is None else bool(strike)
        self.strike_ratio = g('LITE3_STRIKE_SLOW_RATIO', '0.4')
        self.strike_window = g('LITE3_STRIKE_WINDOW_S', '0.5')
        self.strike_rate = math.radians(g('LITE3_STRIKE_PITCH_RATE', '25'))
        self.strike_s = g('LITE3_STRIKE_PUSH_S', '1.5')
        self.strike_cool = g('LITE3_STRIKE_COOLDOWN_S', '2.0')
        self.strike_until = None
        self.strike_ready = 0.0
        self.strikes = 0
        self.flat_strikes = 0
        self._hist = []               # (t, along, pitch, commanded speed)
        self._cmd = base_speed
        self.boost_since = None       # time the current boost started
        self.level_since = None       # time the pitch came back within settle_deg
        self.boosts = 0               # how many boosts this crossing (for the log)
        self.events = []              # (t, text) for the log
        # for the DOE log: updated every tick by track()
        self.t = self.along = self.lateral = self.yaw_err = 0.0
        self.peak_pitch = self.peak_roll = 0.0
        self.boost_time = 0.0
        self._last_t = None

    def speed(self, t, along, roll, pitch):
        """The speed to command at time t (s), `along` m into the crossing, with the IMU's roll
        and pitch (rad, ROS convention: pitch > 0 is nose down)."""
        up = -(pitch - self.pitch0)               # nose-up change since the start
        change = up if not self.boost_down else abs(pitch - self.pitch0)
        rolled = abs(roll - self.roll0) >= self.max_roll
        tilted = max(abs(roll), abs(pitch)) >= self.max_tilt
        if self.boost_since is not None:
            if rolled or tilted:
                self.events.append((t, f'boost cut: roll {math.degrees(roll):.0f} pitch '
                                       f'{math.degrees(pitch):.0f} deg'))
                self.boost_since = None
            else:
                level = abs(pitch - self.pitch0) < self.settle
                if level:
                    self.level_since = self.level_since if self.level_since is not None else t
                else:
                    self.level_since = None
                held = t - self.boost_since >= self.hold_s
                if (held and level and t - self.level_since >= self.settle_s) or \
                        t - self.boost_since >= self.max_boost_s:
                    self.events.append((t, f'boost end after {t - self.boost_since:.1f} s at '
                                           f'{along:.2f} m'))
                    self.boost_since = None
        elif change >= self.trigger and not rolled and not tilted:
            self.boost_since = t
            self.level_since = None
            self.boosts += 1
            self.events.append((t, f'boost {self.boost:.2f} m/s at {along:.2f} m: pitch changed '
                                   f'{math.degrees(change):.0f} deg'))
        v = self.boost if self.boost_since is not None else self.base
        if self.strike:
            v = max(v, self._strike(t, along, pitch, rolled or tilted))
        if self.boost_since is None and self.strike_until is None and \
                self.distance - along <= self.centre_m:
            v = self.centre_speed
        self._cmd = v
        return v

    def _strike(self, t, along, pitch, unsafe):
        """The early-strike reflex's speed (0 when not pushing)."""
        self._hist.append((t, along, pitch, self._cmd))
        while self._hist and t - self._hist[0][0] > max(self.strike_window, 0.25) + 0.05:
            self._hist.pop(0)
        if self.strike_until is not None:
            if unsafe:
                self.events.append((t, 'strike push cut: rolled or tilted'))
                self.strike_until, self.strike_ready = None, t + self.strike_cool
            elif t >= self.strike_until:
                self.events.append((t, f'strike push end at {along:.2f} m'))
                self.strike_until, self.strike_ready = None, t + self.strike_cool
            else:
                return self.boost
            return 0.0
        if unsafe or t < self.strike_ready or t < 1.0 or self.boost_since is not None or \
                self.distance - along <= self.centre_m:
            return 0.0
        old = [h for h in self._hist if t - h[0] >= self.strike_window - 1e-3]
        why = None
        if old:
            t1, a1, _, c1 = old[-1]
            cmd = min(c1, self._cmd)
            v_meas = (along - a1) / max(t - t1, 1e-3)
            if cmd >= 0.1 and v_meas < self.strike_ratio * cmd:
                why = f'speed {v_meas:.2f} of {cmd:.2f} m/s'
        recent = [h for h in self._hist if t - h[0] >= 0.25 - 1e-3]
        if why is None and recent:
            t2, _, p2, _ = recent[-1]
            rate = -(pitch - p2) / max(t - t2, 1e-3)      # nose-up positive
            if rate >= self.strike_rate:
                why = f'nose-up {math.degrees(rate):.0f} deg/s'
        if why is None:
            return 0.0
        if why.startswith('speed') and abs(pitch - self.pitch0) < math.radians(3.0):
            # slowed with the body flat: a wall or a wedge, not a foot on a step edge. Two of
            # those and the reflex is off for this crossing (sim A/B E strike_new t1: 25
            # strikes into a wall, pitch 0, no rise)
            self.flat_strikes += 1
            if self.flat_strikes > 2:
                if self.flat_strikes == 3:
                    self.events.append((t, 'strike reflex off: slowed twice with the body flat '
                                           '(a wall, not a step)'))
                return 0.0
        self.strikes += 1
        self.strike_until = t + self.strike_s
        self.events.append((t, f'strike at {along:.2f} m ({why}): push {self.boost:.2f} m/s '
                               f'for {self.strike_s:.1f} s'))
        return self.boost


    def track(self, t, along, lateral, yaw_err, roll, pitch):
        if self._last_t is not None and (self.boost_since is not None or
                                         self.strike_until is not None):
            self.boost_time += t - self._last_t
        self._last_t = t
        self.t, self.along, self.lateral, self.yaw_err = t, along, lateral, yaw_err
        self.peak_pitch = max(self.peak_pitch, abs(pitch))
        self.peak_roll = max(self.peak_roll, abs(roll))

    def row(self, **extra):
        """One DOE log row (dict) for this crossing."""
        r = dict(boost=self.boost, trigger_deg=round(math.degrees(self.trigger), 1),
                 hold_s=self.hold_s, settle_deg=round(math.degrees(self.settle), 1),
                 centre_speed=self.centre_speed, base=self.base, distance=round(self.distance, 3),
                 time_s=round(self.t, 2), along=round(self.along, 3),
                 overshoot=round(self.along - self.distance, 3), lateral=round(self.lateral, 3),
                 yaw_err_deg=round(math.degrees(self.yaw_err), 1),
                 max_pitch_deg=round(math.degrees(self.peak_pitch), 1),
                 max_roll_deg=round(math.degrees(self.peak_roll), 1), boosts=self.boosts,
                 strikes=self.strikes,
                 boost_time_s=round(self.boost_time, 2))
        r.update(extra)
        return r


def write_row(row, path=None):
    """Append a row to the DOE CSV (LITE3_CLIMB_LOG, default ~/climb_doe.csv)."""
    import csv
    path = os.path.expanduser(path or os.environ.get('LITE3_CLIMB_LOG', '~/climb_doe.csv'))
    new = not os.path.exists(path)
    with open(path, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(row.keys()))
        if new:
            w.writeheader()
        w.writerow(row)
    return path


def label():
    """LITE3_CLIMB_LABEL: the DOE run's profile name, written in every log row."""
    return os.environ.get('LITE3_CLIMB_LABEL', '')


def enabled():
    return _b('LITE3_CLIMB_PROFILE', 'false')
