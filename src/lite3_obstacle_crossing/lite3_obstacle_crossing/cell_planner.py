"""Whole-route planning on the course grid (caven 2026-11-16: "a plan that would put slam to
shame"; docs: Navigation review and redesign).

The course is a grid of 1.02 m cells with walls on cell edges and every obstacle filling one
cell. The planner searches the cells, not the costmap: each move is one cell N/S/E/W with a
cost in seconds, a terrain cell is a crossing (not a wall, as Nav2 sees it), and a cell with an
obstacle in it is passed straight through (no turning on terrain or stairs). The goal is the
cell whose value (what is still to find there) best beats the time to get there, and the
route to it is kept until the map changes.

Pure Python, no ROS: mission_runner supplies the costs and values from its cell map, SLAM walls
and obstacle tracks.
"""
import heapq

# (di, dj) per heading index
DIRS = ((1, 0), (-1, 0), (0, 1), (0, -1))
TURN_S = 4.0      # seconds per 90 deg turn on the spot
STRAIGHT_S = 2.0  # a goal whose route starts straight ahead wins a near tie by this much


def turn_cost(a, b):
    """Seconds to turn from heading index a to b (None: no heading yet, free)."""
    if a is None or a == b:
        return 0.0
    da, db = DIRS[a], DIRS[b]
    dot = da[0] * db[0] + da[1] * db[1]
    return TURN_S * (2.0 if dot < 0 else 1.0)


def heading_of(c, n):
    d = (n[0] - c[0], n[1] - c[1])
    return DIRS.index(d) if d in DIRS else None


def times_from(ni, nj, start, start_dir, edge_cost, through_only=lambda c: False,
               turn_extra=None):
    """Dijkstra over (cell, heading): the least time to reach each cell and the path there.
    edge_cost(c, n) -> seconds, or None when there is no way from c into n. A cell where
    through_only(c) is true (an obstacle in it) is left in the heading it was entered with,
    unless turn_extra(c) gives seconds (a terrain cell in a corner, turned in small steps with
    a pause between: caven 2026-11-21); None there keeps it straight-through.
    Returns {cell: (seconds, [start, ..., cell])}."""
    best = {}
    out = {start: (0.0, [start])}
    pq = [(0.0, 0, start, start_dir, (start,))]
    k = 1
    while pq:
        t, _, c, h, path = heapq.heappop(pq)
        if best.get((c, h), 1e18) < t:
            continue
        for d, (di, dj) in enumerate(DIRS):
            n = (c[0] + di, c[1] + dj)
            if not (0 <= n[0] < ni and 0 <= n[1] < nj) or n in path:
                continue
            extra = 0.0
            if c != start and through_only(c) and h is not None and d != h:
                extra = turn_extra(c) if turn_extra is not None else None
                if extra is None:
                    continue
                extra *= 2.0 if DIRS[d][0] == -DIRS[h][0] and DIRS[d][1] == -DIRS[h][1] else 1.0
            e = edge_cost(c, n)
            if e is None:
                continue
            tn = t + turn_cost(h, d) + extra + e
            if tn < best.get((n, d), 1e18):
                best[(n, d)] = tn
                p = path + (n,)
                if tn < out.get(n, (1e18,))[0]:
                    out[n] = (tn, list(p))
                heapq.heappush(pq, (tn, k, n, d, p))
                k += 1
    return out


def plan_route(ni, nj, start, start_dir, edge_cost, value, through_only=lambda c: False,
               keep=None, keep_bonus=15.0, tie=None, turn_extra=None, straight_bonus=STRAIGHT_S):
    """The best goal cell and the route there: the least (time - value) over cells of value
    > 0, the goal kept last time (keep) counted keep_bonus seconds better so a route is not
    dropped for a near tie, and a route whose first step goes straight on (start_dir)
    straight_bonus seconds better (caven 2026-11-21: prefer straight ahead, fewer turns, the dog
    keeps moving); an exact tie goes to the least tie(n) (when given), then the lower index.
    Returns (goal, path, seconds, score) or None."""
    reach = times_from(ni, nj, start, start_dir, edge_cost, through_only, turn_extra)
    best = None
    for n, (t, path) in reach.items():
        if n == start:
            continue
        v = value(n)
        if v <= 0:
            continue
        s = t - v - (keep_bonus if n == keep else 0.0)
        if start_dir is not None and len(path) > 1 and heading_of(path[0], path[1]) == start_dir:
            s -= straight_bonus
        if best is None or s < best[3] - 1e-9 or (abs(s - best[3]) < 1e-9 and (
                (tie(n), n) < (tie(best[0]), best[0]) if tie is not None else n < best[0])):
            best = (n, path, t, s)
    return best


def next_step(path, needs_stop):
    """Where to walk next along a route: (from cell, to cell) of the first step that is not a
    plain walk through known floor (needs_stop(c, n) true: an unvisited cell, a crossing, the
    goal), so a run of visited floor cells is one Nav2 walk."""
    for a, b in zip(path, path[1:]):
        if needs_stop(a, b):
            return a, b
    return (path[-2], path[-1]) if len(path) > 1 else None
