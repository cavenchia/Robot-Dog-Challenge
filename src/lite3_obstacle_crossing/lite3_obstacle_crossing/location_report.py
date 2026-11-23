"""Location reports and the competition task reports (booklet v5, 2026-11-14).

The mission calls make_report() once per scanned item (QR code, survivor, room) and again when
an answer arrives later (the QR text or the VLM's reply, scene.SceneView.publish_result). Each
report is published on /mission/location_report (std_msgs/String, JSON) and logged
("LOCATION REPORT | ..."). TaskReporter then turns it into the booklet's task results and POSTs
them to the scoring server.

Scoring server (booklet v5 section F):
  POST http://192.168.10.141:8001/task_report, JSON, one request per task result.
  {"group_id": "group14_a141", "task_id": "M01", "task_type": "object",
   "scene_type": "clinic", "label": "medical_kit", "pos": [3.06, 2.04], "message": ""}
  Only the latest valid submission per task_id counts; none after the run ends.
  Unused fields: "" for strings, null for pos.

  M01 object  (label + scene_type + pos)     M02 hazard   (label + scene_type + pos)
  M03 first survivor (scene_type + pos)      M05 second survivor (scene_type + pos)
  M04 QR code (message only)
  Each of M01/M02/M03/M05: 5 points for the identification, 5 more for pos if the
  identification is right. pos is right within 0.5 m of the cell centre in x and y.

Arena frame (booklet v5): origin at the centre of the start cell, +x the dog's forward
direction at the start, +y to its left; cell centres every 1.02 m (1.00 m walls + 0.02 m
posts). We turn map coordinates into it with the dog's pose at the start of the mission
(MissionRunner.start_pose: the dog must be put down at the centre of the marked start cell,
facing the marked direction), then snap to the nearest cell centre.

Items hang on walls, i.e. on the edge of the cell they belong to. The cell is found from a
point `inset` m (0.4) from the item towards where the dog stood to scan it (about a metre out,
square on), which lands inside the room the dog was looking into.
"""

import json
import math
import queue
import re
import threading
import urllib.error
import urllib.request

FORMAT_VERSION = 'booklet-v6.1'
CELL = 1.02                         # m between cell centres (booklet v5)

SCENE_TYPES = ('clothes_shop', 'fitness_centre', 'kitchen', 'market', 'workshop', 'clinic',
               'cleaning_room', 'furniture_shop')   # booklet v6.1
OBJECT_LABELS = ('medical_kit', 'hand_tools', 'food', 'water', 'utensils')
HAZARD_LABELS = ('high_voltage', 'radioactive', 'chemical', 'biological', 'flammable')

# words a VLM or a QR text may use for the official ones (checked after the exact names)
# booklet v6.1 has 8 scene types; 'shop'/'store' are NOT mapped to market any more, because
# clothes_shop and furniture_shop are rooms of their own.
SYNONYMS = {
    'cleaning room': 'cleaning_room', 'janitor': 'cleaning_room', 'laundry': 'cleaning_room',
    'supermarket': 'market', 'grocery': 'market', 'food shop': 'market', 'market stall': 'market',
    'clothes shop': 'clothes_shop', 'clothing': 'clothes_shop', 'boutique': 'clothes_shop',
    'apparel': 'clothes_shop', 'fashion': 'clothes_shop',
    'fitness centre': 'fitness_centre', 'fitness center': 'fitness_centre', 'gym': 'fitness_centre',
    'dumbbell': 'fitness_centre', 'treadmill': 'fitness_centre',
    'furniture shop': 'furniture_shop', 'furniture store': 'furniture_shop',
    'furniture': 'furniture_shop', 'sofa': 'furniture_shop',
    'hospital': 'clinic', 'medical room': 'clinic', 'pharmacy': 'clinic',
    'garage': 'workshop', 'tool room': 'workshop',
    'food preparation': 'kitchen', 'cooking': 'kitchen',
    'first aid': 'medical_kit', 'medical kit': 'medical_kit', 'medkit': 'medical_kit',
    'hand tools': 'hand_tools', 'tools': 'hand_tools', 'hammer': 'hand_tools',
    'wrench': 'hand_tools', 'screwdriver': 'hand_tools',
    'bottle of water': 'water', 'water bottle': 'water',
    'cutlery': 'utensils', 'spoon': 'utensils', 'fork': 'utensils', 'knife': 'utensils',
    'high voltage': 'high_voltage', 'electric': 'high_voltage', 'voltage': 'high_voltage',
    'radiation': 'radioactive', 'toxic': 'chemical', 'corrosive': 'chemical',
    'biohazard': 'biological', 'fire': 'flammable', 'flame': 'flammable',
}


def _norm(text):
    return ' ' + re.sub(r'[^a-z0-9]+', ' ', str(text or '').lower()).strip() + ' '


def find_word(text, vocab):
    """The first official word of vocab named in text (exact names first, then SYNONYMS),
    or ''. Case, spaces, '-' and '_' don't matter."""
    t = _norm(text)
    hits = []
    for w in vocab:
        i = t.find(' ' + w.replace('_', ' ') + ' ')
        if i >= 0:
            hits.append((i, w))
    if not hits:
        for phrase, w in sorted(SYNONYMS.items(), key=lambda kv: -len(kv[0])):
            if w in vocab:
                i = t.find(' ' + phrase + ' ')
                if i >= 0:
                    hits.append((i, w))
    return min(hits)[1] if hits else ''


def item_kind(obj_type):
    if obj_type.startswith('room'):
        return 'room'
    return obj_type


def to_arena(x, y, start):
    """Map (x, y) to the arena frame given start = (sx, sy, syaw), the dog's map pose at the
    centre of the start cell. start None: map frame = arena frame."""
    if start is None:
        return float(x), float(y)
    sx, sy, syaw = start
    dx, dy = x - sx, y - sy
    c, s = math.cos(syaw), math.sin(syaw)
    return c * dx + s * dy, -s * dx + c * dy


def room_point(x, y, seen_from, inset=0.4):
    """A point inset m from the item (x, y) towards where the dog stood (seen_from = (x, y,
    ...)), so a wall item lands in the cell the dog was looking into."""
    if seen_from is None:
        return x, y
    dx, dy = seen_from[0] - x, seen_from[1] - y
    d = math.hypot(dx, dy)
    if d < 1e-6:
        return x, y
    k = min(inset, d) / d
    return x + k * dx, y + k * dy


def snap(v, cell=CELL):
    return round(round(v / cell) * cell, 2)


def make_report(team, obj_type, name, x, y, t, cell_size=CELL, content=None, start=None,
                seen_from=None):
    """One scanned item. x, y: the item in the map frame; start: the dog's map pose at the
    start (arena origin); seen_from: the dog's map pose when it scanned the item."""
    px, py = room_point(x, y, seen_from)
    ax, ay = to_arena(px, py, start)
    cell = [int(round(ax / cell_size)), int(round(ay / cell_size))]
    kind = item_kind(obj_type)
    # a QR text names ANOTHER room ("My friend is in the market"): not this one's type
    scene = find_word(obj_type[5:] if kind == 'room' else '', SCENE_TYPES) or \
        ('' if kind == 'qr_code' else find_word(content, SCENE_TYPES))
    label = '' if kind == 'qr_code' else find_word(content, OBJECT_LABELS + HAZARD_LABELS)
    return {
        'format': FORMAT_VERSION,
        'team': team,
        'item': kind,
        'name': name,
        'x': round(float(x), 2),            # the item, map frame
        'y': round(float(y), 2),
        'cell': cell,                       # arena cell (col along +x, row along +y)
        'pos': [round(cell[0] * cell_size, 2), round(cell[1] * cell_size, 2)],
        'scene_type': scene,
        'label': label,
        't': round(float(t), 1),
        'content': content,
    }


def to_text(r):
    extra = ''.join(f' | {k}={r[k]}' for k in ('scene_type', 'label') if r.get(k))
    return (f'LOCATION REPORT | {r["team"]} | {r["item"]} | {r["name"]} | '
            f'x={r["x"]:.2f} m y={r["y"]:.2f} m (map frame), arena cell {tuple(r["cell"])} '
            f'pos={r.get("pos")}{extra} | t={r["t"]:.1f} s'
            + (f' | {r["content"]}' if r.get('content') else ''))


def parse_hints(text):
    """Mission hints typed in before the run from the mission sheet, e.g.
    'M01=clinic:medical_kit M02=:high_voltage M03=kitchen M05=market'.
    Returns {'M01': ('clinic', 'medical_kit'), ...} with official words only."""
    out = {}
    for part in re.split(r'[\s,;]+', str(text or '').strip()):
        m = re.match(r'(M0[1-5])\s*[=:]\s*([^:]*)(?::(.*))?$', part, re.I)
        if not m:
            continue
        scene = find_word(m.group(2), SCENE_TYPES)
        label = find_word(m.group(3) or '', OBJECT_LABELS + HAZARD_LABELS)
        out[m.group(1).upper()] = (scene, label)
    return out


class TaskReporter:
    """Turns location reports into booklet task results and POSTs them (background thread,
    latest result per task wins, a slow or dead server never blocks the mission).

    url '' = don't POST (sim): results are still worked out, logged and returned."""

    def __init__(self, url, group_id, hints='', log=None, timeout=3.0, retries=3):
        self.url, self.group_id = url, group_id
        self.hints = parse_hints(hints)
        self.log = log
        self.timeout, self.retries = timeout, retries
        self.sent = {}                  # task_id -> the last result made
        self.scene_at = {}              # arena cell -> scene_type seen there
        self.survivor_cell = {}         # 'M03'/'M05' -> arena cell of that survivor
        self.lock = threading.Lock()
        self.pending = {}
        self.wake = queue.Queue()
        self.thread = None

    # ---- turning reports into results -------------------------------------------------
    def _result(self, task_id, task_type, scene='', label='', pos=None, message=''):
        return {'group_id': self.group_id, 'task_id': task_id, 'task_type': task_type,
                'scene_type': scene, 'label': label, 'pos': pos, 'message': message}

    def results_for(self, rep):
        """The task results this report gives (maybe none)."""
        cell = tuple(rep['cell'])
        scene = rep.get('scene_type') or ''
        if scene:
            self.scene_at[cell] = scene
        scene = scene or self.scene_at.get(cell, '')
        out = []
        kind = rep['item']
        if kind == 'qr_code':
            text = (rep.get('content') or '').strip()
            if text:
                out.append(self._result('M04', 'qr', scene, message=text))
                hint = find_word(text, SCENE_TYPES)     # "My friend is in the market."
                if hint and not self.hints.get('M05', ('', ''))[0]:
                    self.hints['M05'] = (hint, '')
        elif kind == 'survivor':
            task = self._survivor_task(cell, scene)
            if task:
                scene = scene or self.hints.get(task, ('', ''))[0]
                if scene:       # survivor results need a valid scene_type
                    self.survivor_cell[task] = cell
                    out.append(self._result(task, 'survivor', scene, pos=rep['pos']))
        label = rep.get('label') or ''
        if label and scene and kind != 'qr_code':
            task, ttype = ('M01', 'object') if label in OBJECT_LABELS else ('M02', 'hazard')
            want = self.hints.get(task, ('', ''))[1]
            had = self.sent.get(task)
            # the mission sheet names the label: only that one. Otherwise keep the first one
            # found (a later, different object would replace it: only the latest counts)
            if (want and label != want) or (not want and had and had['label'] != label):
                return out
            out.append(self._result(task, ttype, scene, label, rep['pos']))
        return out

    def _survivor_task(self, cell, scene):
        for task, c in self.survivor_cell.items():      # the same survivor again: update it
            if c == cell:
                return task
        free = [k for k in ('M03', 'M05') if k not in self.survivor_cell]
        if not free:
            return None
        for k in free:                                   # a room the mission sheet names
            if scene and self.hints.get(k, ('', ''))[0] == scene:
                return k
        # M03 names a room; M05 is "the other survivor" (organisers, 2026-11). A survivor in a
        # different room than M03's goes to M05, never to M03.
        m03_room = self.hints.get('M03', ('', ''))[0]
        if 'M03' in free and m03_room and scene and scene != m03_room:
            return 'M05' if 'M05' in free else None
        return free[0]

    def submit(self, rep):
        """Work out and send the results for one location report. Returns them."""
        with self.lock:
            res = self.results_for(rep)
            for r in res:
                self.sent[r['task_id']] = r
                if self.log:
                    self.log(f'TASK REPORT | {json.dumps(r)}')
                if self.url:
                    self.pending[r['task_id']] = r
        if res and self.url:
            self._start()
            self.wake.put(1)
        return res

    # ---- sending ----------------------------------------------------------------------
    def _start(self):
        if self.thread is None:
            self.thread = threading.Thread(target=self._run, daemon=True)
            self.thread.start()

    def _run(self):
        while True:
            self.wake.get()
            while True:
                with self.lock:
                    if not self.pending:
                        break
                    task_id = sorted(self.pending)[0]
                    r = self.pending.pop(task_id)
                ok = False
                for _ in range(self.retries):
                    ok = self.post(r)
                    if ok:
                        break
                    with self.lock:
                        if task_id in self.pending:     # a newer result replaced it
                            break

    def post(self, r):
        """POST one result. True once the server answered (accepted or rejected)."""
        try:
            req = urllib.request.Request(self.url, data=json.dumps(r).encode(), method='POST',
                                         headers={'Content-Type': 'application/json'})
            try:
                with urllib.request.urlopen(req, timeout=self.timeout) as resp:
                    body = resp.read()
            except urllib.error.HTTPError as e:     # a rejection may come as 4xx with JSON
                body = e.read()
            try:
                ans = json.loads(body.decode() or '{}')
            except ValueError:
                ans = {'status': 'answered', 'message': body[:200].decode(errors='replace')}
        except Exception as e:      # network down, timeout, bad JSON: try again
            if self.log:
                self.log(f'TASK REPORT {r["task_id"]}: not sent ({e!r})')
            return False
        if self.log:
            self.log(f'TASK REPORT {r["task_id"]}: {ans.get("status")} '
                     f'{ans.get("reason") or ans.get("message") or ""}')
        return True
