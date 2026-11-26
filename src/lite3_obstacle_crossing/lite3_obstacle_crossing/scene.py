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
        cam = getattr(self.runner, 'camera', None)
        got = cam.get(max_age=max_age, wait=2.0) if cam is not None else \
            getattr(self.runner, 'scene_image', None)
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


# ------------------------------------------------------------------------ the real reader
# Agnes + caven 2026-11-16: on the dog the reading is split in two.
#   while walking   scene_spotter (live, light): spots QR codes, hazard signs, survivor posters
#                   (and rooms with CLIP if enabled) and puts them on /objectives/seen
#   at the stop     SCENE below: the QR text (spotter's read, else decode here), or one query to
#                   the course VLM in the background for rooms, survivors and hazard signs
# docs/SCENE_ON_DOG.md has the why (CPU) and how to run it.

SCENE_TYPES = ('kitchen', 'market', 'workshop', 'clinic', 'cleaning_room')
OBJECT_LABELS = ('medical_kit', 'hand_tools', 'food', 'water', 'utensils')
HAZARD_LABELS = ('high_voltage', 'radioactive', 'chemical', 'biological', 'flammable')

PROMPT = (
    'You are the camera of a search-and-rescue robot dog in a mock shopping mall after an '
    'earthquake. The arena is a grid of low plywood walls; small dead-end rooms hold toy props, '
    'printed pictures of survivors, QR codes and warning signs. Look at this photo and answer '
    'with one JSON object only, no other text:\n'
    '{"scene_type": one of "kitchen", "market", "workshop", "clinic", "cleaning_room" or "none", '
    '"objects": a list of the ones clearly visible from "medical_kit", "hand_tools", "food", '
    '"water", "utensils", '
    '"hazards": a list of the warning signs visible from "high_voltage", "radioactive", '
    '"chemical", "biological", "flammable", '
    '"survivor": true if a printed picture of a person is on a wall, '
    '"qr_text": the text of a readable QR code or "", '
    '"confidence": 0 to 1}\n'
    'Hazard signs are yellow warning triangles, on a wall, a cabinet, a container or a bottle: '
    'lightning bolt = high_voltage, three-blade trefoil = radioactive, biohazard symbol = '
    'biological, flame = flammable, flask, skull or the three-circle chemical-weapon symbol = '
    'chemical. Leave out other triangles (magnet, laser, wave, sun, radio mast, "!").')

QR_PROMPT = ('Read the QR code in this photo. Answer with JSON only: {"qr_text": the decoded text '
             'or ""}')


def _vlm_params(view):
    """vlm_url / vlm_group / vlm_timeout from the mission node (declared here, so the
    launch can pass them without touching mission_runner)."""
    r = view.runner
    out = {}
    for name, default in (('vlm_url', 'http://192.168.10.141:8000/query'),
                          ('vlm_group', 'group14_a141'), ('vlm_timeout', 10.0)):
        try:
            if not r.has_parameter(name):
                r.declare_parameter(name, default)
            out[name] = r.get_parameter(name).value
        except Exception:
            out[name] = default
    out['vlm_group'] = out['vlm_group'] or view.team()      # group##_XXXX, booklet v5
    return out


def _spotter_text(view):
    """The QR text scene_spotter already read for this item (its 'text' field), or ''."""
    for it in list(getattr(view.runner, 'items_now', []) or []):
        if it.get('id') == view.item.get('id') and it.get('text'):
            return str(it['text'])
    return ''


def _decode_now(view, tries=4):
    """Decode the QR code from the latest frames (the dog is standing still): text or ''."""
    from . import scene_vision, vlm
    last = None
    for _ in range(tries):
        msg = view.image(max_age=2.0)
        if msg is not None and msg is not last:
            last = msg
            img = vlm.to_bgr(msg)
            if img is not None:
                for text, _pts in scene_vision.decode_qr(img):
                    if text:
                        return text
        time.sleep(0.2)
    return ''


def summarize(kind, ans):
    """(content, kind) from the VLM's JSON answer for an item navigation called kind: a short
    content string with the official words location_report looks for, and the room type if it
    named one. Hazard items lead with the hazard, rooms with the object."""
    scene = str(ans.get('scene_type') or '').strip().lower().replace(' ', '_')
    scene = scene if scene in SCENE_TYPES else ''
    objs = [o for o in (ans.get('objects') or []) if o in OBJECT_LABELS]
    hz = [h for h in (ans.get('hazards') or []) if h in HAZARD_LABELS]
    words = [scene] if scene else []
    if kind == 'hazard':
        words += hz[:1] + objs[:1]
    elif kind == 'survivor':
        pass                       # survivors score on scene_type only
    else:
        words += objs[:1] + hz[:1]
    if ans.get('qr_text'):
        words.append(f'qr: {ans["qr_text"]}')
    new_kind = f'room_{scene}' if kind.startswith('room') and scene else None
    return ' '.join(words) or 'none', new_kind


def _ask_and_publish(view, msg, prompt):
    from . import vlm
    p = _vlm_params(view)
    t0 = time.monotonic()
    raw = vlm.ask(p['vlm_url'], p['vlm_group'], prompt, image_msg=msg,
                  timeout=p['vlm_timeout'], log=view.log)
    if raw is None:
        view.log.warn(f'SCENE: no VLM answer for {view.name()} '
                      f'({time.monotonic() - t0:.1f} s)')
        return
    ans = vlm.parse_json(raw) or {}
    if view.kind() == 'qr_code':
        text = str(ans.get('qr_text') or '').strip()
        view.log.info(f'SCENE: VLM read {view.name()} in {time.monotonic() - t0:.1f} s: '
                      f'"{text}"')
        if text:
            view.publish_result(text)
        return
    content, kind = summarize(view.kind(), ans)
    view.log.info(f'SCENE: VLM on {view.name()} in {time.monotonic() - t0:.1f} s: {content} '
                  f'| {raw[:200]!r}')
    view.publish_result(content, kind=kind)


def _queue(view, fn, *args, wait=15.0):
    """view.in_background, but if a query is still running, wait for it (up to wait s) on a
    thread instead of dropping this one."""
    if view.in_background(fn, *args):
        return True

    def later():
        end = time.monotonic() + wait
        while time.monotonic() < end:
            if view.in_background(fn, *args):
                return
            time.sleep(0.25)
        view.log.warn(f'SCENE: {view.name()} dropped, the VLM was busy for {wait:.0f} s')
    threading.Thread(target=later, daemon=True).start()
    return False


def dog_scene(view):
    """The reader used on the dog (and with the mock AI server)."""
    if view.kind() == 'qr_code':
        text = _spotter_text(view) or _decode_now(view)
        if text:
            view.log.info(f'SCENE: {view.name()} QR "{text}"')
            return text
        msg = view.image(max_age=2.0)
        if msg is not None:
            _queue(view, _ask_and_publish, view, msg, QR_PROMPT)
        return None
    msg = view.image(max_age=2.0)
    if msg is None:
        view.log.warn(f'SCENE: no camera image for {view.name()}')
        return None
    _queue(view, _ask_and_publish, view, msg, PROMPT)
    return None


def agnes_scene(view):
    """scene_agnes (Agnes's scene node) judges and reports everything itself: ask it to judge this
    view first (/scene/look) and walk on. No VLM query here: the gateway takes one per group."""
    look = getattr(view.runner, 'scene_look', None)
    if look is not None:
        look(f'scan {view.name()}', wait=0.0)
    return None


def SCENE(view):
    """Read the item in front of the dog. Called once per item, with the dog standing square
    on it, after scan_hold s still. Return within about a second:

      - the content now (the QR text) as a string, or
      - None, and later view.publish_result(answer) from view.in_background(...) (the VLM).

    The mission node's scene_reader parameter picks the reader: 'dog' (dog_scene: QR decode
    + VLM) or 'none' (default_scene, the sim)."""
    try:
        r = view.runner
        if not r.has_parameter('scene_reader'):
            r.declare_parameter('scene_reader', 'none')
        mode = r.get_parameter('scene_reader').value
    except Exception:
        mode = 'none'
    if mode == 'dog':
        return dog_scene(view)
    if mode == 'agnes':
        return agnes_scene(view)
    return default_scene(view)


__all__ = ['SCENE', 'SceneView', 'default_scene', 'dog_scene', 'agnes_scene', 'summarize', 'PROMPT']
