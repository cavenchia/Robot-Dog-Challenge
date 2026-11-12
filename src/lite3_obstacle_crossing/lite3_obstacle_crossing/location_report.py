"""Location reports for scanned items (QR codes, survivors, rooms).

PLACEHOLDER FORMAT (caven, 2026-11-12): the organisers have not published the real format yet.
Everything about the format lives in this file; when it comes out, change FORMAT_VERSION,
make_report() and to_text() and nothing else. The mission calls make_report() once per item,
the first time it is successfully scanned, and publishes:

  /mission/location_report  std_msgs/String  json.dumps(make_report(...))
  its log                   "LOCATION REPORT | ..." (to_text)

Fields (placeholder):
  format    FORMAT_VERSION
  team      group id (booklet: group14; the VLM server may want group14_a141)
  item      'qr_code' | 'survivor' | 'room'
  name      what the recogniser called it ('QR-2', 'Survivor-1'; the QR text on the robot)
  x, y      where the item is, in metres, in the start frame: origin where the dog started,
            x straight ahead at the start, y to its left (the SLAM map frame)
  cell      (col, row) of the course grid cell it was seen in, counted from the start cell
            (cell size from the mission, 1.1 m on the real course)
  t         seconds since the mission started
  content   the QR text or the VLM's answer, when there is one (None until then)
"""

import math

FORMAT_VERSION = 'placeholder-2026-11-12'


def item_kind(obj_type):
    if obj_type.startswith('room'):
        return 'room'
    return obj_type


def make_report(team, obj_type, name, x, y, t, cell_size=1.1, content=None):
    return {
        'format': FORMAT_VERSION,
        'team': team,
        'item': item_kind(obj_type),
        'name': name,
        'x': round(float(x), 2),
        'y': round(float(y), 2),
        'cell': [int(math.floor(x / cell_size + 0.5)), int(math.floor(y / cell_size + 0.5))],
        't': round(float(t), 1),
        'content': content,
    }


def to_text(r):
    return (f'LOCATION REPORT | {r["team"]} | {r["item"]} | {r["name"]} | '
            f'x={r["x"]:.2f} m y={r["y"]:.2f} m (start frame), cell {tuple(r["cell"])} | '
            f't={r["t"]:.1f} s' + (f' | {r["content"]}' if r.get('content') else ''))
