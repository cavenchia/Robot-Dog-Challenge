"""objective_camera: a stand-in for the camera + recogniser on the real dog (the sim renders no
QR codes or room scenes the stack could read).

From the dog's true pose (/sim/status) and the scenario's objectives it publishes, twice a
second, what the head camera would see on /objectives/seen (std_msgs/String, JSON list):

  {"id": 3, "type": "qr_code", "name": "QR-2", "range": 2.1, "bearing_deg": -12.0,
   "face_deg": 171.0}

range and bearing are from the camera (0.25 m ahead of base_link), bearing_deg from the dog's
heading (left +), face_deg the direction the panel faces, also from the dog's heading. Relative
values, so the mission puts them in its own map frame with its own pose, as it would with a
real detection. An objective is seen within max_range, inside the camera's half_fov, facing the
dog within max_incidence, with no wall in between. On the robot this node is replaced by the
QR decoder / VLM front end publishing the same message (docs/LOCATION_REPORT.md).
"""

import json
import math

import rclpy
import yaml
from rclpy.node import Node
from std_msgs.msg import String

NAMES = {'qr_code': 'QR', 'survivor': 'Survivor'}


def objective_names(objs):
    """'QR-1', 'QR-2', 'Survivor-1', 'Room-1' ... in scenario order, per type."""
    count, out = {}, []
    for o in objs:
        base = NAMES.get(o['type'], 'Room' if o['type'].startswith('room') else o['type'])
        count[base] = count.get(base, 0) + 1
        out.append(f'{base}-{count[base]}')
    return out


def _crosses(a, b, w):
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    c, d = (w[0], w[1]), (w[2], w[3])
    return side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0


def visible(objs, walls, x, y, yaw_deg, max_range=3.5, half_fov=40.0, max_incidence=70.0):
    """[(index, range, bearing_deg, face_deg)] the camera at pose (x, y, yaw_deg) sees."""
    yaw = math.radians(yaw_deg)
    cx, cy = x + 0.25 * math.cos(yaw), y + 0.25 * math.sin(yaw)
    out = []
    for i, o in enumerate(objs):
        fy = math.radians(o.get('yaw_deg', 0.0))
        dx, dy = o['x'] - cx, o['y'] - cy
        d = math.hypot(dx, dy)
        if d > max_range or d < 0.3:
            continue
        b = math.degrees(math.atan2(dy, dx)) - yaw_deg
        b = (b + 180.0) % 360.0 - 180.0
        if abs(b) > half_fov:
            continue
        if -(dx * math.cos(fy) + dy * math.sin(fy)) / d < math.cos(math.radians(max_incidence)):
            continue
        p = (o['x'] + 0.05 * math.cos(fy), o['y'] + 0.05 * math.sin(fy))
        if any(_crosses((cx, cy), p, w) for w in walls):
            continue
        f = (o.get('yaw_deg', 0.0) - yaw_deg + 180.0) % 360.0 - 180.0
        out.append((i, d, b, f))
    return out


class ObjectiveCamera(Node):
    def __init__(self):
        super().__init__('objective_camera')
        self.declare_parameter('scenario', '')
        self.declare_parameter('max_range', 3.5)
        with open(self.get_parameter('scenario').value) as f:
            sc = yaml.safe_load(f)
        self.objs = sc.get('objectives', []) or []
        self.names = objective_names(self.objs)
        self.walls = [(o['x1'], o['y1'], o['x2'], o['y2']) for o in sc['world']
                      if o['type'] == 'wall']
        self.pose = None
        self.pub = self.create_publisher(String, '/objectives/seen', 10)
        self.create_subscription(String, '/sim/status', self.on_status, 10)
        self.create_timer(0.5, self.tick)
        self.get_logger().info(f'{len(self.objs)} objectives: {", ".join(self.names)}')

    def on_status(self, m):
        st = json.loads(m.data)
        self.pose = (st['x'], st['y'], st['yaw_deg'])

    def tick(self):
        if self.pose is None or not self.objs:
            return
        seen = visible(self.objs, self.walls, *self.pose,
                       max_range=self.get_parameter('max_range').value)
        self.pub.publish(String(data=json.dumps([
            dict(id=i, type=self.objs[i]['type'], name=self.names[i], range=round(d, 3),
                 bearing_deg=round(b, 1), face_deg=round(f, 1)) for i, d, b, f in seen])))


def main():
    rclpy.init()
    node = ObjectiveCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
