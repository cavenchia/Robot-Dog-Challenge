"""CURTAIN: checking and crossing the curtain, owned by caven (2026-11-13).

The LiDAR sees a curtain as a wall with a gap under it, and on the real dog (2026-11-13) a
thing that was not a curtain was taken for one. So before pushing through, the dog asks the
camera:

  CURTAIN_CHECK(view)  called once per curtain, with the dog stopped and squared up at the
                       line-up spot in front of it. True = cross it, False = it is not a curtain
                       (the crossing is given up and the mission explores on), None = can't tell
                       (the LiDAR verdict stands: cross).
  CURTAIN(run)         the crossing itself, from the crossing start. Same contract as STAIRS
                       (docs/STAIRS_FUNCTION.md).

The default check asks the course VLM a yes/no question about the camera image (blocking,
vlm_timeout s, ~3-8 s). In the sim there is no camera picture, so it answers from the
scenario's ground truth with a set error rate (curtain_check_error) after curtain_check_time s.
crossing_manager parameter curtain_check: 'vlm' (default), 'sim' or 'off'.
See docs/CURTAIN_FUNCTION.md.
"""

import math
import random
import time

from .stairs import StairsRun

PROMPT = ('You are the camera of a legged robot in an indoor obstacle course. Directly ahead, '
          'about one metre away, is there a hanging fabric curtain (cloth panels hanging from a '
          'rod or bar that the robot could push through), as opposed to a solid wall, a board, '
          'a door or open space? Answer with one word: yes or no.')


class CurtainView:
    """What CURTAIN_CHECK gets: the curtain track, the camera image and the VLM."""

    def __init__(self, cm, obstacle):
        self.cm = cm
        self.obstacle = obstacle          # lite3_obstacle_msgs/Obstacle: the curtain track
        self.log = cm.get_logger()

    def mode(self):
        """'vlm', 'sim' or 'off' (crossing_manager parameter curtain_check)."""
        return str(self.cm.p.get('curtain_check', 'vlm'))

    def entry(self):
        """(x, y, yaw) of the curtain's line, yaw pointing through it (map)."""
        return self.cm.staging_pose(self.obstacle, 0.0)

    def robot_pose(self):
        return self.cm.robot(self.cm.p['global_frame'])

    def distance(self):
        """How far the dog's body centre is from the curtain line (m), or None."""
        r, (x, y, yaw) = self.robot_pose(), self.entry()
        if r is None:
            return None
        return math.cos(yaw) * (x - r[0]) + math.sin(yaw) * (y - r[1])

    def image(self, max_age=1.5):
        """The latest camera image (sensor_msgs/Image), or None if none is newer than max_age.
        Waits up to 4 s (was 2: real dog 26 Nov full6 "no camera image")."""
        cam = getattr(self.cm, 'camera', None)
        got = cam.get(max_age=max_age, wait=4.0) if cam is not None else \
            getattr(self.cm, 'curtain_image', None)
        if got is None or time.monotonic() - got[0] > max_age:
            return None
        return got[1]

    def ask_vlm(self, prompt=PROMPT, timeout=None):
        """The VLM's answer text for the current image, or None (no image, no answer in time)."""
        from . import vlm
        img = self.image()
        if img is None:
            self.log.warn('CURTAIN_CHECK: no camera image')
            return None
        p = self.cm.p
        cap = float(timeout or p['vlm_timeout'])
        hold = self._scene_hold()
        t0 = time.monotonic()
        try:
            if hold is not None:    # the scene node (scene_agnes) pauses its own queries meanwhile
                hold(cap + 2.0)
            # 26 Nov full4: checks came back None in 2 s while scene queries had the gateway.
            # The scene holds from now; vlm.ask waits out a 429 busy; any other failure is asked
            # once more on a fresh image while the cap allows.
            ans = vlm.ask(p['vlm_url'], p['vlm_group'], prompt, image_msg=img, timeout=cap,
                          log=self.log)
            left = cap - (time.monotonic() - t0)
            if ans is None and left > 3.0:
                self.log.warn(f'CHECK: no VLM answer: asking once more ({left:.1f} s left)')
                time.sleep(1.0)
                ans = vlm.ask(p['vlm_url'], p['vlm_group'], prompt,
                              image_msg=self.image() or img, timeout=left - 1.0, log=self.log)
            if ans is None:
                self.log.warn(f'CHECK: no VLM answer in {time.monotonic() - t0:.1f} s '
                              f'(cap {cap:.0f} s; the error is logged above)')
            return ans
        finally:
            if hold is not None:
                hold(0.0)

    def _scene_hold(self):
        """Publisher of /scene/vlm_hold (s): the gateway takes one query per group at a time."""
        try:
            from std_msgs.msg import Float32
            pub = getattr(self.cm, '_scene_hold_pub', None)
            if pub is None:
                pub = self.cm._scene_hold_pub = self.cm.create_publisher(Float32, '/scene/vlm_hold', 10)
            return lambda s: pub.publish(Float32(data=s))
        except Exception:
            return None

    def truth(self, r=1.3):
        """Sim only: is there a curtain in the scenario within r m of this track? None if the
        scenario isn't known. 1 m, not 0.7: the camera sees the curtain from the line-up spot even
        when the track drifted along the wall (548 round 171: track 0.7 m off the real curtain,
        "not a curtain" twice, the curtain lost). 1.3 m, not 1.0: the track is in the map frame
        and the map runs 0.5-1 m off the world after pose jumps, while the real VLM only sees
        the image (548 r389 E, 546 r388 D: the real curtain answered "no")."""
        path = self.cm.p.get('curtain_truth', '')
        if not path:
            return None
        cache = getattr(self.cm, '_curtain_truth', None)
        if cache is None or cache[0] != path:
            import yaml
            with open(path) as f:
                sc = yaml.safe_load(f)
            pts = [(float(o['x']), float(o['y']), math.radians(float(o.get('yaw_deg', 0.0))))
                   for o in sc.get('world', []) if o.get('type') == 'curtain']
            cache = self.cm._curtain_truth = (path, pts)
        x, y, yaw = self.entry()
        # and through it, not across it (within 40 deg of its axis): 541 r425 D crossed
        # terrain_cell 4 east "as the curtain" past the real one (yaw 90) 1 m away, answered
        # yes, and logged the curtain done with the real one never crossed
        # and in its doorway (0.65 m sideways at most; the gap is 0.94 m): 558 r433/r444/r445
        # B, a terrain cell beside the curtain cell 0.9-1.0 m off sideways was "the curtain",
        # crossed and the real one never tried (notes/sim_worker/false_curtain_558.md)
        return any(math.hypot(cx - x, cy - y) < r and abs(math.cos(cyaw - yaw)) >= 0.77 and
                   abs(-math.sin(cyaw) * (x - cx) + math.cos(cyaw) * (y - cy)) < 0.65
                   for cx, cy, cyaw in cache[1])

    def hold(self, seconds):
        """Stand still (the VLM's time in the sim)."""
        self.cm.send_vel()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.cm.send_vel()
            time.sleep(0.05)


class CurtainRun(StairsRun):
    """What CURTAIN gets: the same moves as the stairs run (docs/STAIRS_FUNCTION.md)."""


def vlm_check(view):
    """Ask the VLM; True/False from a yes/no, None if it didn't answer clearly."""
    from .vlm import yes_no
    t0 = time.monotonic()
    ans = view.ask_vlm()
    v = yes_no(ans)
    view.log.info(f'CURTAIN_CHECK: VLM said {ans!r} -> {v} in {time.monotonic() - t0:.1f} s')
    return v


def sim_check(view, n=0):
    """The sim's stand-in for the VLM: the ground truth, wrong curtain_check_error of the time,
    after curtain_check_time s standing still. n: which ask this is (each one can be wrong on its
    own)."""
    p = view.cm.p
    view.hold(float(p.get('curtain_check_time', 5.0)))
    truth = view.truth()
    if truth is None:
        return None
    # a fresh draw every ask and every run: seeding by the spot made the line-up spot of 548's
    # real curtain at (3.8,1.9) answer "no" to both asks in every run (draws 0.038 and 0.005;
    # r255 and r279 J)
    wrong = random.random() < float(p.get('curtain_check_error', 0.05))
    v = truth != wrong
    view.log.info(f'CURTAIN_CHECK (sim): truth {truth}, answer {v}'
                  + (' (a wrong answer, as the VLM sometimes gives)' if wrong else ''))
    return v


def default_check(view):
    """One ask; a "no" is asked again and only two "no"s give the curtain up: one wrong answer
    lost 541 its curtain for the whole run (fresh check round 165)."""
    m = view.mode()
    if m == 'off':
        return None
    ask = (lambda n: sim_check(view, n)) if m == 'sim' else (lambda n: vlm_check(view))
    v = ask(0)
    if v is False:
        view.log.info('CURTAIN_CHECK: "no": asking once more before giving it up')
        v2 = ask(1)
        if v2 is True:
            # "no" then "yes": a third ask settles it. 541 r342 H took a terrain cell as the
            # curtain on one wrong "yes" after a right "no", and never looked for the real one
            view.log.info('CURTAIN_CHECK: "no" then "yes": a third ask decides')
            v3 = ask(2)
            return False if v3 is False else True
        if v2 is not False:
            return v2 if v2 is not None else None
    return v


def default_curtain(run):
    """Today's crossing: the obstacles.yaml plan (flat gait, pushed through)."""
    run.cm.run_plan(run.obstacle, run.plan, run.gh)


def CURTAIN_CHECK(view):
    """Is this really a curtain? True / False / None (can't tell: the LiDAR verdict stands)."""
    return default_check(view)


def CURTAIN(run):
    """Cross the curtain from the crossing start; return once through, or run.retry/abort."""
    default_curtain(run)


__all__ = ['CURTAIN', 'CURTAIN_CHECK', 'CurtainRun', 'CurtainView', 'PROMPT', 'default_check',
           'default_curtain', 'sim_check', 'vlm_check']
