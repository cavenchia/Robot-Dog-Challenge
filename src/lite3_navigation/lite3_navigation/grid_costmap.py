"""grid_costmap: Nav2's global map drawn from the course's cell grid (caven 2026-11-24: "generate
the cost map based on the cell grid"). Opt-in, LITE3_GRID_COSTMAP=true; off by default.

  ros2 run lite3_navigation grid_costmap

The course is a grid of 1.02 m cells with walls only on cell edges. Today the global costmap is
the SLAM map plus raw LiDAR marks, so a drifting map, a scan over the boards from a tilted dog
or 10 cm trough ribs can close a way or put the dog's own spot inside wall cost (E tr206_M
trial 1: 712 "no valid path" from a pocket by a wall). Here the SLAM map is only evidence:

- every cell edge gets a label, wall / open / unseen, from how much of its middle 0.8 m the
  SLAM map shows occupied within a band either side of the edge line;
- the published map has each wall edge as a straight thin line exactly on the grid edge, open
  and unseen edges and the cells' insides free, with a small cost that grows away from the
  cell-centre lines (lanes: routes run centre to centre, rule B10);
- labels are re-checked on every map: a wall label reopens when the edge strip is seen as free
  floor in 5 maps in a row (a wrong wall is never stuck for good), and a wall is never painted
  lethal within 0.30 m of the dog (the planner can always start);
- confirmed obstacles (the detector's footprints, which the known_layer used to draw) are
  whole cells: a cell a quarter or more under footprints is lethal 0.10 m inside its edges, a
  footprint spilling into the next cell doesn't block it, and the cell the dog stands in is
  never drawn (a dog on a tile or by a wrong track can still plan off it);
- the live LiDAR at cell size: a cell whose middle (0.15 m in from its edges) the local
  costmap marks 8%+ lethal is an obstacle cell too, before the detector tracks what is there
  (a box tile, a prop); it clears once seen whole and empty in 3 local maps;
- outside the arena outline the SLAM map passes through unchanged (the final cell, the way
  out); before the mission publishes its grid (/mission/grid) the whole SLAM map does.

The live LiDAR safety stays in Nav2 too: the local costmap (MPPI, its voxel and known layers)
and the collision monitor are unchanged. The global costmap drops its known_layer (drawn here) and
its voxel layer (LITE3_GRID_LIVE_RANGE=<m> keeps one marking only that close; navigation.launch.py).

Topics: in /map, /mission/grid (latched JSON: start, bounds, cell); out /lite3_nav/grid_map
(OccupancyGrid, latched, the global costmap's static layer reads it in grid mode),
/lite3_nav/grid_edges (JSON labels, for logs and the visualisation). LITE3_GRID_DUMP=<dir>
saves an .npz per map (SLAM map, grid map, labels, dog pose, Nav2's global costmap) for the
side-by-side pictures (tools/grid_costmap_viz.py).

The pure functions below have no ROS imports (test_grid_costmap.py).
"""

import math

import numpy as np

OCC_MIN = 65          # as explore.OCC_MIN: a SLAM cell at least this is occupied
WALL_FRAC = 0.6       # this share of the edge's middle occupied: wall (as wall_line_on_edge)
FREE_FRAC = 0.7       # this share seen free: open (an edge never called a wall)
REOPEN_FRAC = 0.8     # a wall edge reopens only seen this free in REOPEN_N new maps in a row
REOPEN_N = 5
BAND = 0.12           # m either side of the edge line searched for the wall (map drift ~4 cm)
SPAN = 0.40           # m either side of the edge middle sampled
LANE_FREE = 0.12      # m from a cell-centre line with no lane cost
LANE_RAMP = 0.30      # m over which the lane cost rises to LANE_MAX
LANE_MAX = 15         # 0-100 map value (Nav2 static layer, trinary off: ~38 of 254)
START_CLEAR = 0.30    # m round the dog where a wall is drawn just under lethal
NEAR_LETHAL = 97
OBST_SHARE = 0.25     # this share of a cell under confirmed obstacle footprints: obstacle cell
OBST_INSET = 0.10     # m an obstacle cell's lethal square stays inside its edges


def local_uv(xs, ys, start):
    """Map points -> start frame (u ahead, v left)."""
    sx, sy, syaw = start
    c, s = math.cos(syaw), math.sin(syaw)
    dx, dy = np.asarray(xs) - sx, np.asarray(ys) - sy
    return c * dx + s * dy, -s * dx + c * dy


def to_map(u, v, start):
    sx, sy, syaw = start
    c, s = math.cos(syaw), math.sin(syaw)
    return sx + c * u - s * v, sy + s * u + c * v


def grid_size(bounds, cell):
    xmin, xmax, ymin, ymax = bounds
    return max(1, int(round((xmax - xmin) / cell))), max(1, int(round((ymax - ymin) / cell)))


def edges(bounds, cell):
    """Every cell edge as (key, (u0, v0), (u1, v1)) in the start frame. key ('u', i, j): the
    edge at u = xmin + i * cell across cell column j (between cells (i-1, j) and (i, j));
    ('v', i, j): the edge at v = ymin + j * cell along cell row i. Outline edges included."""
    xmin, _, ymin, _ = bounds
    ni, nj = grid_size(bounds, cell)
    out = []
    for i in range(ni + 1):
        for j in range(nj):
            u = xmin + i * cell
            out.append((('u', i, j), (u, ymin + j * cell), (u, ymin + (j + 1) * cell)))
    for j in range(nj + 1):
        for i in range(ni):
            v = ymin + j * cell
            out.append((('v', i, j), (xmin + i * cell, v), (xmin + (i + 1) * cell, v)))
    return out


def sample(data, info, x, y):
    """SLAM values at map points (-1 off the map)."""
    res, ox, oy = info
    H, W = data.shape
    jj = np.floor((np.asarray(x) - ox) / res).astype(int)
    ii = np.floor((np.asarray(y) - oy) / res).astype(int)
    ok = (ii >= 0) & (ii < H) & (jj >= 0) & (jj < W)
    out = np.full(np.shape(ii), -1, dtype=np.int16)
    out[ok] = data[ii[ok], jj[ok]]
    return out


def edge_evidence(data, info, start, a, b, span=SPAN, band=BAND, step=0.05):
    """(occupied share, seen-free share) of the edge a-b's middle 2 * span: per point along it,
    occupied if any map cell within band across is occupied; free if none is and the cells on
    the line and 0.05 m either side are seen."""
    (u0, v0), (u1, v1) = a, b
    L = math.hypot(u1 - u0, v1 - v0)
    tu, tv = (u1 - u0) / L, (v1 - v0) / L
    nu, nv = -tv, tu
    mu, mv = (u0 + u1) / 2.0, (v0 + v1) / 2.0
    ts = np.arange(-span, span + 1e-9, step)
    ds = np.arange(-band, band + 1e-9, 0.04)
    T, D = np.meshgrid(ts, ds, indexing='ij')
    x, y = to_map(mu + T * tu + D * nu, mv + T * tv + D * nv, start)
    vals = sample(data, info, x, y)
    occ = (vals >= OCC_MIN).any(axis=1)
    mid = np.abs(ds) <= 0.051
    free = ~occ & (vals[:, mid] >= 0).all(axis=1)
    n = float(len(ts))
    return occ.sum() / n, free.sum() / n


class EdgeLabels:
    """Wall / open / unseen per cell edge, re-checked on every map (hysteresis)."""

    def __init__(self):
        self.label = {}          # key -> 'wall' | 'open'   (missing: unseen)
        self.reopen = {}         # key -> maps in a row a wall edge was seen free
        self.changes = []        # (key, old, new) of the last update

    def update(self, evidence):
        """evidence: {key: (occ, free)}. Returns the changes."""
        self.changes = []
        for k, (occ, free) in evidence.items():
            old = self.label.get(k)
            new = old
            if occ >= WALL_FRAC:
                new = 'wall'
                self.reopen[k] = 0
            elif old == 'wall':
                if free >= REOPEN_FRAC:
                    self.reopen[k] = self.reopen.get(k, 0) + 1
                    if self.reopen[k] >= REOPEN_N:
                        new = 'open'
                        self.reopen[k] = 0
                else:
                    self.reopen[k] = 0
            elif free >= FREE_FRAC or (old is None and free >= 0.5 and occ < 0.2):
                new = 'open'
            if new != old:
                self.label[k] = new
                self.changes.append((k, old, new))
        return self.changes


def obstacle_cells(points, start, bounds, cell, res=0.05, share=OBST_SHARE):
    """Cells (i, j) at least share covered by obstacle footprint points (map x, y; the
    detector's /obstacles/footprints, filled outlines): an obstacle fills one cell on this
    course, so a footprint spilling a few cm into the next cell doesn't block that one."""
    if points is None or len(points) == 0:
        return set()
    xmin, _, ymin, _ = bounds
    ni, nj = grid_size(bounds, cell)
    u, v = local_uv(points[:, 0], points[:, 1], start)
    # rasterise at res in the start frame, so duplicate points count once
    ku = np.floor((u - xmin) / res).astype(int)
    kv = np.floor((v - ymin) / res).astype(int)
    per = int(round(cell / res))
    ok = (ku >= 0) & (kv >= 0) & (ku < ni * per) & (kv < nj * per)
    occ = set(zip(ku[ok].tolist(), kv[ok].tolist()))
    count = {}
    for a, b in occ:
        c = (a // per, b // per)
        count[c] = count.get(c, 0) + 1
    return {c for c, n in count.items() if n >= share * per * per}


LIVE_INSET = 0.15     # m of a cell's rim left out of the live check (walls stand on the edges)
LIVE_ON = 0.08        # share of the cell's middle lethal in the local costmap: live-blocked
LIVE_OFF = 0.03       # under this share, seen whole, LIVE_CLEAR_N times in a row: clear again
LIVE_CLEAR_N = 3


class LiveCells:
    """Cells the live LiDAR shows something standing in (the local costmap's voxel marks, 13 cm
    and up: a box tile, a prop, the stairs) before the detector has a track for it. Sim trial 2
    with only the grid: Nav2 planned straight over the blocks box in front of the start (no
    track yet) and the dog got stuck rolled on it. Only a cell's middle counts, so a wall on
    its edge doesn't; a cell clears again once seen whole and empty in LIVE_CLEAR_N maps."""

    def __init__(self):
        self.cells = set()
        self.clear = {}

    def update(self, cost, cinfo, odom_to_map, start, bounds, cell):
        """cost: local costmap values (0-100, -1), cinfo (res, ox, oy) in odom; odom_to_map
        (x, y, yaw) of odom in the map frame."""
        res, ox, oy = cinfo
        H, W = cost.shape
        xs = ox + (np.arange(W) + 0.5) * res
        ys = oy + (np.arange(H) + 0.5) * res
        X, Y = np.meshgrid(xs, ys)
        tx, ty, tyaw = odom_to_map
        c, s = math.cos(tyaw), math.sin(tyaw)
        MX, MY = tx + c * X - s * Y, ty + s * X + c * Y
        U, V = local_uv(MX, MY, start)
        xmin, _, ymin, _ = bounds
        ni, nj = grid_size(bounds, cell)
        fi, fj = (U - xmin) / cell, (V - ymin) / cell
        i, j = np.floor(fi).astype(int), np.floor(fj).astype(int)
        ru, rv = (fi - i) * cell, (fj - j) * cell
        mid = (ru >= LIVE_INSET) & (ru <= cell - LIVE_INSET) & \
            (rv >= LIVE_INSET) & (rv <= cell - LIVE_INSET) & \
            (i >= 0) & (i < ni) & (j >= 0) & (j < nj)
        if not mid.any():
            return self.cells
        side = int((cell - 2 * LIVE_INSET) / res) ** 2
        key = i[mid] * nj + j[mid]
        lethal = cost[mid] >= 100
        tot = np.bincount(key, minlength=ni * nj)
        hit = np.bincount(key, weights=lethal.astype(float), minlength=ni * nj)
        for k in np.nonzero(tot)[0]:
            cc = (int(k) // nj, int(k) % nj)
            share = hit[k] / max(side, tot[k])
            if share >= LIVE_ON:
                self.cells.add(cc)
                self.clear[cc] = 0
            elif cc in self.cells and tot[k] >= 0.9 * side and share < LIVE_OFF:
                self.clear[cc] = self.clear.get(cc, 0) + 1
                if self.clear[cc] >= LIVE_CLEAR_N:
                    self.cells.discard(cc)
                    self.clear[cc] = 0
        return self.cells


def render(data, info, start, bounds, cell, labels, robot=None, lanes=True, obstacles=()):
    """The grid map: int8 array the shape of the SLAM map. Inside the outline (0.06 m past it
    on every side) the cells are free with the lane cost, wall edges lethal (100) lines on the
    grid, unseen edges unknown (-1); outside, the SLAM map. Near the dog (START_CLEAR) a wall
    is NEAR_LETHAL, so the planner never starts in lethal cost."""
    res, ox, oy = info
    H, W = data.shape
    xs = ox + (np.arange(W) + 0.5) * res
    ys = oy + (np.arange(H) + 0.5) * res
    X, Y = np.meshgrid(xs, ys)
    U, V = local_uv(X, Y, start)
    xmin, xmax, ymin, ymax = bounds
    pad = 0.06
    inside = (U >= xmin - pad) & (U <= xmax + pad) & (V >= ymin - pad) & (V <= ymax + pad)
    out = data.astype(np.int16).copy()
    if lanes:
        cu = xmin + (np.floor((U - xmin) / cell) + 0.5) * cell
        cv = ymin + (np.floor((V - ymin) / cell) + 0.5) * cell
        d = np.minimum(np.abs(U - cu), np.abs(V - cv))
        lane = np.round(LANE_MAX * np.clip((d - LANE_FREE) / LANE_RAMP, 0.0, 1.0))
        out[inside] = lane[inside]
    else:
        out[inside] = 0
    half = max(res * 0.75, 0.04)      # line half-width: 2 cells at 0.05 m
    near = np.zeros_like(inside)
    here = None
    if robot is not None:
        near = np.hypot(X - robot[0], Y - robot[1]) < START_CLEAR
        ru, rv = local_uv(robot[0], robot[1], start)
        here = (int(math.floor((ru - xmin) / cell)), int(math.floor((rv - ymin) / cell)))
    for (i, j) in obstacles:
        if (i, j) == here:
            continue          # the dog is on it (crossing, or a wrong track under it)
        u0, v0 = xmin + i * cell + OBST_INSET, ymin + j * cell + OBST_INSET
        u1, v1 = xmin + (i + 1) * cell - OBST_INSET, ymin + (j + 1) * cell - OBST_INSET
        m = (U >= u0) & (U <= u1) & (V >= v0) & (V <= v1)
        out[m] = 100
        out[m & near] = NEAR_LETHAL
    for key, (u0, v0), (u1, v1) in edges(bounds, cell):
        lab = labels.get(key)
        if lab == 'open':
            continue
        if key[0] == 'u':
            m = (np.abs(U - u0) <= half) & (V >= v0 - half) & (V <= v1 + half)
        else:
            m = (np.abs(V - v0) <= half) & (U >= u0 - half) & (U <= u1 + half)
        if lab == 'wall':
            out[m] = 100
            out[m & near] = NEAR_LETHAL
        else:
            # unseen (not enough of it seen to say): the SLAM map's own unknown and occupied
            # bits on the edge line stay (a half-seen wall is still drawn where it was seen)
            keep = m & ((data < 0) | (data >= OCC_MIN))
            out[keep] = np.where(data[keep] >= OCC_MIN, 100, -1)
            out[keep & near & (data >= OCC_MIN)] = NEAR_LETHAL
    return out.astype(np.int8)


def build(data, info, start, bounds, cell, labels: EdgeLabels, robot=None, lanes=True,
          obstacles=(), relabel=True):
    """Evidence -> labels -> map, in one call (relabel False: draw with the labels as they
    are, for a dog that moved without a new map). Returns (map, changes)."""
    ch = []
    if relabel:
        ev = {k: edge_evidence(data, info, start, a, b) for k, a, b in edges(bounds, cell)}
        ch = labels.update(ev)
    return render(data, info, start, bounds, cell, labels.label, robot, lanes, obstacles), ch


def cells_of(key):
    """The two cells an edge separates (one may be off the grid), for log lines."""
    ax, i, j = key
    return ((i - 1, j), (i, j)) if ax == 'u' else ((i, j - 1), (i, j))


# --------------------------------------------------------------------------------------------
# ROS node

def main():
    import json
    import os
    import time

    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import String
    import tf2_ros

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)

    def grid_of(m):
        i = m.info
        return (np.asarray(m.data, dtype=np.int16).reshape(i.height, i.width),
                (i.resolution, i.origin.position.x, i.origin.position.y))

    class GridCostmap(Node):
        def __init__(self):
            super().__init__('grid_costmap')
            d = self.declare_parameter
            self.frame = d('map_frame', 'map').value
            self.robot_frame = d('robot_frame', 'base_link').value
            self.lanes = bool(d('lanes', True).value)
            self.buffer = tf2_ros.Buffer()
            self.listener = tf2_ros.TransformListener(self.buffer, self)
            self.pub = self.create_publisher(OccupancyGrid, '/lite3_nav/grid_map', latched)
            self.edge_pub = self.create_publisher(String, '/lite3_nav/grid_edges', latched)
            self.grid = None
            self.labels = EdgeLabels()
            self.map = None
            self.costmap = None
            self.dump = os.environ.get('LITE3_GRID_DUMP', '').strip()
            if self.dump:
                os.makedirs(self.dump, exist_ok=True)
                self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                         lambda m: setattr(self, 'costmap', m), latched)
            self.n = 0
            self.t0 = time.monotonic()
            self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
            self.create_subscription(String, '/mission/grid', self.on_grid, latched)
            # confirmed obstacles (the known_layer's points): drawn as whole cells
            self.footprints = None
            self.create_subscription(PointCloud2, '/obstacles/footprints', self.on_footprints,
                                     10)
            self.new_map = False
            # the live layer at cell size: the local costmap's marks (LiveCells)
            self.live = LiveCells()
            self.odom = d('odom_frame', 'odom').value
            self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self.on_local, 1)
            self.create_timer(1.0, self.tick)
            self.dirty = False
            self.get_logger().info('grid costmap: /map + /mission/grid -> /lite3_nav/grid_map')

        def on_grid(self, m):
            try:
                g = json.loads(m.data)
                self.grid = (tuple(float(v) for v in g['start']),
                             tuple(float(v) for v in g['bounds']), float(g['cell']))
            except (ValueError, KeyError, TypeError):
                return
            self.labels = EdgeLabels()
            self.live = LiveCells()
            ni, nj = grid_size(self.grid[1], self.grid[2])
            self.get_logger().info(f'grid costmap: {ni} x {nj} cells of {self.grid[2]:.2f} m')
            self.dirty = True

        def on_map(self, m):
            self.map = m
            self.dirty = True
            self.new_map = True

        def on_local(self, m):
            if self.grid is None:
                return
            try:
                t = self.buffer.lookup_transform(self.frame, m.header.frame_id or self.odom,
                                                 Time())
            except Exception:
                return
            r = t.transform.rotation
            yaw = math.atan2(2.0 * (r.w * r.z + r.x * r.y), 1.0 - 2.0 * (r.y * r.y + r.z * r.z))
            data, cinfo = grid_of(m)
            before = set(self.live.cells)
            start, bounds, cell = self.grid
            self.live.update(data, cinfo, (t.transform.translation.x, t.transform.translation.y,
                                           yaw), start, bounds, cell)
            if self.live.cells != before:
                self.get_logger().info(f'grid live cells: {sorted(self.live.cells)}')
                self.dirty = True

        def on_footprints(self, m):
            try:
                a = point_cloud2.read_points(m, field_names=('x', 'y'), skip_nans=True)
                if getattr(a, 'dtype', None) is not None and a.dtype.names:
                    pts = np.column_stack([a['x'], a['y']]).astype(float)
                else:
                    pts = np.array([(p[0], p[1]) for p in a], dtype=float)
                pts = pts.reshape(-1, 2)
            except Exception:
                return
            self.footprints = pts
            self.dirty = True

        def robot(self):
            try:
                t = self.buffer.lookup_transform(self.frame, self.robot_frame, Time())
            except Exception:
                return None
            r = t.transform.rotation
            yaw = math.atan2(2.0 * (r.w * r.z + r.x * r.y), 1.0 - 2.0 * (r.y * r.y + r.z * r.z))
            return t.transform.translation.x, t.transform.translation.y, yaw

        def tick(self):
            if self.map is None:
                return
            robot = self.robot()
            if not self.dirty and robot is None:
                return
            m = self.map
            data, info = grid_of(m)
            if self.grid is None:
                out, ch = data.astype(np.int8), []
            else:
                start, bounds, cell = self.grid
                obst = obstacle_cells(self.footprints, start, bounds, cell) | self.live.cells
                # labels move only on a new SLAM map: REOPEN_N counts maps, not ticks
                out, ch = build(data, info, start, bounds, cell, self.labels,
                                robot[:2] if robot else None, self.lanes, obst,
                                relabel=self.new_map)
                self.new_map = False
                self.obst = obst
            g = OccupancyGrid()
            g.header.frame_id = m.header.frame_id
            g.header.stamp = self.get_clock().now().to_msg()
            g.info = m.info
            g.data = out.ravel().tolist()
            self.pub.publish(g)
            self.dirty = False
            if self.grid is None:
                return
            for k, old, new in ch:
                a, b = cells_of(k)
                self.get_logger().info(f'grid edge {a}|{b}: {old or "unseen"} -> {new}')
            if ch or self.n == 0:
                self.edge_pub.publish(String(data=json.dumps(
                    {f'{k[0]},{k[1]},{k[2]}': v for k, v in self.labels.label.items()})))
            self.n += 1
            if self.dump:
                self.save(data, info, out, robot)

        def save(self, data, info, out, robot):
            kw = dict(slam=data.astype(np.int8), info=np.array(info), grid=out,
                      t=time.monotonic() - self.t0,
                      start=np.array(self.grid[0]), bounds=np.array(self.grid[1]),
                      cell=self.grid[2],
                      obst=np.array(sorted(getattr(self, 'obst', ())) or np.zeros((0, 2)),
                                    dtype=int).reshape(-1, 2),
                      live=np.array(sorted(self.live.cells) or np.zeros((0, 2)),
                                    dtype=int).reshape(-1, 2),
                      labels=json.dumps({f'{k[0]},{k[1]},{k[2]}': v
                                         for k, v in self.labels.label.items()}))
            if robot is not None:
                kw['robot'] = np.array(robot)
            c = self.costmap
            if c is not None:
                kw['cost'], kw['cost_info'] = grid_of(c)[0].astype(np.int8), \
                    np.array(grid_of(c)[1])
            try:
                np.savez_compressed(os.path.join(self.dump, f'grid_{self.n:05d}.npz'), **kw)
            except OSError:
                pass

    rclpy.init()
    node = GridCostmap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
