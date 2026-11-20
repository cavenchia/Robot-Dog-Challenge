"""SCENE: reading a QR code, survivor or room, one function a teammate owns (caven 2026-11-13,
Agnes).

Navigation finds the item, walks to its scan spot, faces it square on and stands still for
scan_hold s (3 s). Then mission_runner.do_scan calls SCENE(view) once, with the dog still
standing there. SCENE reads the item from the camera image (QR decode, or a VLM query) and
returns quickly. The mission publishes the location report and walks on. See
docs/SCENE_FUNCTION.md for the contract and how to test it.

Edit SCENE below. Its default, default_scene(view), reads nothing (the sim has no QR or VLM
reading). It returns None, so the report goes out with content None, exactly as in every
training round so far.
"""

import json
import threading
import time


class SceneView:
    """What SCENE gets: the item as navigation saw it, the latest camera image, and a way to
    publish an answer that comes in later (the VLM)."""

    _busy = threading.Lock()          # one background query at a time (VLM server limit)

    def __init__(self, runner, item, x, y, t):
        self.runner = runner          # the MissionRunner node
        self.item = item              # dict: id, name ('QR-2'), type ('qr_code' | 'survivor'
        #                               | 'room_<kind>'), face (rad, the panel's facing), ...
        self.x, self.y = x, y         # where the item is, map frame (m)
        self.t = t                    # seconds since the mission started
        self.log = runner.get_logger()

    # --- inputs -------------------------------------------------------------------------
    def kind(self):
        """What navigation thinks it is: 'qr_code', 'survivor' or 'room_<type>'."""
        return self.item['type']

    def name(self):
        return self.item['name']

    def image(self, max_age=1.0):
        """The latest camera image (sensor_msgs/Image, parameter scene_image_topic), or None
        if there is none newer than max_age s."""
        got = getattr(self.runner, 'scene_image', None)
        if got is None or time.monotonic() - got[0] > max_age:
            return None
        return got[1]

    def robot_pose(self):
        """(x, y, yaw) of the dog in the map frame, or None."""
        from .ros_utils import lookup_xyyaw
        r = self.runner
        return lookup_xyyaw(r.tf_buffer, r.frame, r.robot_frame)

    def team(self):
        return self.runner.get_parameter('team_id').value

    # --- outputs ------------------------------------------------------------------------
    def publish_result(self, content, kind=None):
        """Publish the item's location report again, now with content (the QR text or the
        VLM's answer), e.g. from a background thread once the VLM replies. kind overrides the
        item type ('qr_code', 'survivor', 'room_kitchen', ...) if the reader knows better."""
        from . import location_report
        from std_msgs.msg import String
        r = self.runner
        rep = location_report.make_report(self.team(), kind or self.kind(), self.name(),
                                          self.x, self.y, self.t,
                                          r.get_parameter('report_cell').value,
                                          content=content, start=r.start_pose,
                                          seen_from=getattr(self, 'seen_from', None))
        rep['tasks'] = r.tasks.submit(rep)
        r.report_pub.publish(String(data=json.dumps(rep)))
        self.log.info(location_report.to_text(rep))

    def in_background(self, fn, *args):
        """Run fn(*args) on a thread so the dog walks on while it works (the VLM query).
        One at a time: False (and fn not run) if the last one is still going."""
        if not SceneView._busy.acquire(blocking=False):
            self.log.warn(f'SCENE: a query is still running: {self.name()} not sent')
            return False

        def go():
            try:
                fn(*args)
            except Exception as e:      # a reader error never stops the mission
                self.log.error(f'SCENE background job failed on {self.name()}: {e!r}')
            finally:
                SceneView._busy.release()
        threading.Thread(target=go, daemon=True).start()
        return True


def default_scene(view):
    """Reads nothing: the report goes out with content None (every training round so far)."""
    return None


def SCENE(view):
    """Read the item in front of the dog. Called once per item, with the dog standing square
    on it, after scan_hold s still. Return within about a second:

      - the content now (the QR text) as a string, or
      - None, and later view.publish_result(answer) from view.in_background(...) (the VLM).

    Teammates: replace the body below with your reader. Keep default_scene(view) as the
    fallback until yours works in the sim and on the dog."""
    return default_scene(view)


__all__ = ['SCENE', 'SceneView', 'default_scene']
