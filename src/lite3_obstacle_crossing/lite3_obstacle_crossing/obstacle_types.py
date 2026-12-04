"""Obstacle type definitions (from obstacles.yaml), classification and tracking.

No ROS imports, so this is unit-testable on its own.
"""

from dataclasses import dataclass, field
import math
import os

import numpy as np
import yaml

from .geometry import Candidate, wrap_angle


def _range(v, default=(0.0, float('inf'))):
    if v is None:
        return default
    return float(v[0]), float(v[1])



# tracks of these types are never "crossed" for lying next to another type's crossed region
DISTINCT_TYPES = ('curtain', 'stairs')
# the real stairs' first step reads 0.13-0.16 m averaged over a track (4x6b rounds 60-64)
STAIRS_MIN_STEP = 0.115
STAIRS_MAX_WIDTH = 1.0      # the stairs read 0.78 (sim), 0.87 and 0.96 (real dog); a tile 1.05 (sim)
ANCHOR_OBS = 30        # a track seen this often is pinned near where it is (obstacles are static)
ANCHOR_R = 0.4         # m: candidates further than this from the pinned spot start a new track
RAIL_MAX = 0.88        # max_height over this is a curtain post or bar, not a handrail


# one or two terrain votes against this many times as many unknown: no type. 30 (the sim A/B
# on R115, trial 2: 30 passed 4/6, 8 passed 2/6, stairs untracked). LITE3_TERRAIN_NOISE_X=8
# drops the real dog's full2 one-vote start-cell phantoms (8526bea)
TERRAIN_NOISE_X = float(os.environ.get('LITE3_TERRAIN_NOISE_X', '30') or 30)


@dataclass
class Segment:
    """One straight leg of a crossing, driven at constant speed in one gait."""
    gait: str
    distance: float            # m; may be negative-free "auto" handled by CrossingPlan
    speed: float               # m/s forward
    auto: bool = False         # distance = obstacle depth + robot length/2 + exit_margin


@dataclass
class ObstacleType:
    name: str
    entry_step_height: tuple = (0.0, float('inf'))
    face_width: tuple = (0.0, float('inf'))
    depth: tuple = (0.0, float('inf'))
    max_height: tuple = (0.0, float('inf'))
    # free height under it: a hanging curtain has its bottom edge here, everything else 0
    clearance: tuple = (0.0, 0.0)
    inner_height: tuple = (0.0, float('inf'))   # height of the low part, without walls/posts
    edge_roughness: tuple = (0.0, float('inf'))  # spread of the edge heights across the entry
    edge_steps: tuple = (0.0, float('inf'))      # height changes along the low part of the face
    top_spread: tuple = (0.0, float('inf'))      # p90 - p10 of the heights inside (level top: ~0)
    holes: tuple = (0.0, float('inf'))           # share of floor cells inside (slat/trough gaps)
    # inner_height - entry_step_height: how far the inside rises above the front edge (a level
    # plateau: ~0; slats or a pipe on a raised floor: 4-10 cm)
    inner_rise: tuple = (-float('inf'), float('inf'))
    segments: list = field(default_factory=list)
    exit_margin: float = 0.3
    min_depth: float = 0.0     # measured depth; the camera often sees less (far side hidden)
    # crossing depth used at most: 0 for a single step (the course edge), where the dog only
    # steps up and stops to look again instead of driving through whatever lies beyond
    max_depth: float = float('inf')
    # only take this type from closer than this (m); further away the candidate updates the
    # track's position only. A course step and a trough cell look alike from far off: the gaps
    # between the troughs only show from close by.
    classify_range: float = float('inf')
    cross: bool = True
    # walk into it and expect it to give way (a curtain). If the dog stalls it is not what we
    # thought: back out, and the obstacle is not tried again.
    push_through: bool = False

    def extent(self, depth):
        """How deep the obstacle is taken to be: the measured depth, at least min_depth, at most
        max_depth. Used for the crossing, the Nav2 footprint and the crossed region."""
        return min(max(depth, self.min_depth), self.max_depth)

    def matches(self, c: Candidate):
        def inside(v, r):
            return r[0] <= v <= r[1]
        return (inside(c.entry_step_height, self.entry_step_height)
                and inside(c.face_width, self.face_width)
                and inside(c.depth, self.depth)
                and inside(c.max_height, self.max_height)
                and inside(getattr(c, 'clearance', 0.0), self.clearance)
                and inside(getattr(c, 'inner_height', 0.0), self.inner_height)
                and inside(getattr(c, 'edge_roughness', 0.0), self.edge_roughness)
                and inside(getattr(c, 'edge_steps', 0), self.edge_steps)
                and inside(getattr(c, 'top_spread', 0.0), self.top_spread)
                and inside(getattr(c, 'holes', 0.0), self.holes)
                and inside(getattr(c, 'inner_height', 0.0) - c.entry_step_height, self.inner_rise))


@dataclass
class Config:
    types: list
    gaits: dict                # name -> cmd_code
    flat_gait: str = 'flat_slow'
    robot_length: float = 0.61
    generic_by_step: list = field(default_factory=list)   # [(max_step, gait)], for "unknown"
    # tie-breaker ONLY (caven 2026-11-21): a candidate that matches both the stairs and the
    # triangles cell is the stairs if something stands this tall in it (the handrail uprights:
    # real 0.70-0.84 m; sim triangles' side walls 0.60), else the triangles. Nothing else uses it
    stairs_rail_height: float = 0.64

    def type_by_name(self, name):
        for t in self.types:
            if t.name == name:
                return t
        return None

    def classify(self, c: Candidate, hint=None, dist=0.0):
        """Type name for a candidate seen from dist metres, or None when the matching type is
        only trusted from closer (its classify_range)."""
        if hint:
            t = self.type_by_name(hint)
            if t is not None:
                return t.name
        for t in self.types:
            if t.matches(c):
                if BOX_TILES and t.name == 'stairs' and c.entry_step_height > 0.14 and \
                        c.max_height < self.stairs_rail_height:
                    # a ~20 cm box tile reads like the stairs' first step and top tread (step
                    # 0.16-0.22, top 0.20-0.25): without the handrails in view a step over 14 cm
                    # is not the stairs (the stairs read 0.11-0.13 in sim and on the dog;
                    # 3x5_real D tr14 t1: false stairs on the blocks and triangles boxes)
                    continue
                if BOX_TILES and t.name == 'stairs' and c.face_width > STAIRS_MAX_WIDTH + 0.10:
                    # wider than any stairs read (0.78-0.96 m between their walls): a low wide
                    # face is a tile or the floor's edge. 3x5_real trial 1 on 6ffe946: false
                    # stairs 21 at w 1.23, h 0.23, {unknown 319, stairs 198}
                    continue
                if t.name in ('stairs', 'terrain_triangles'):
                    other = self.type_by_name('terrain_triangles' if t.name == 'stairs'
                                              else 'stairs')
                    if other is not None and other.matches(c):
                        # and narrower than a tile between its walls: a triangles tile on a box
                        # read rail-high (side walls 0.60 + noise) at w 1.05 and became a false
                        # stairs {stairs 29, triangles 21} (3x5_real E tr12 t1); the stairs read
                        # 0.78 (sim), 0.87 and 0.96 (real dog) wide
                        t = self.type_by_name('stairs' if c.max_height >= self.stairs_rail_height
                                              and c.face_width <= STAIRS_MAX_WIDTH
                                              else 'terrain_triangles')
                return t.name if dist <= t.classify_range else None
        # a hanging thing we don't know is never "unknown" (which may be stepped over by height)
        return 'blocked' if getattr(c, 'clearance', 0.0) > 0 else 'unknown'

    def plan(self, type_name, depth, entry_step_height, start_offset=0.0):
        """Return the list of Segments to drive for an obstacle, with auto distances filled.

        start_offset is how far before the face the crossing starts (base_link to face). An
        auto segment ends with base_link robot_length/2 + exit_margin past the far side.
        """
        t = self.type_by_name(type_name)
        if type_name == 'blocked':
            return []
        if t is None or not t.segments:
            gait = None
            for max_step, g in self.generic_by_step:
                if entry_step_height <= max_step:
                    gait = step_up_gait(g, entry_step_height, type_name)
                    break
            if gait is None:
                return []
            margin = t.exit_margin if t else 0.3
            return [Segment(gait, start_offset + depth + self.robot_length / 2 + margin,
                            STEPUP_SPEED if is_step_up(entry_step_height, type_name)
                            else max(0.12, TERRAIN_MIN_SPEED))]
        out = []
        depth = t.extent(depth)
        for s in t.segments:
            d = start_offset + depth + self.robot_length / 2 + t.exit_margin if s.auto \
                else s.distance
            speed = min(s.speed, STEPUP_SPEED) if is_step_up(entry_step_height, type_name) \
                else s.speed
            if type_name != 'stairs':
                speed = max(speed, TERRAIN_MIN_SPEED)
            out.append(Segment(step_up_gait(s.gait, entry_step_height, type_name), d, speed))
        return out


# m/s on every terrain tile, step up/down and the curtain (caven 2026-11-24: "do more momentum.
# increase min speed to 0.2m/s for all terrains"; was 0.10, caven 2026-11-22 "slowly"). Also the
# least speed of any non-stairs crossing plan. LITE3_TERRAIN_MIN_SPEED=0.10 restores the old one
TERRAIN_MIN_SPEED = float(os.environ.get('LITE3_TERRAIN_MIN_SPEED', '0.20') or 0.20)
STEPUP_SPEED = TERRAIN_MIN_SPEED


# Every terrain tile is taken as sitting on a ~20 cm box (caven 2026-11-22: many tiles on the
# real test mazes are a 20 cm step up from the floor). The measured entry step is not trusted
# for this: on a troughs box (frame and slats to 20 cm, trough bottoms at 10 cm) the detector
# read 0.05 m from the floor, the walk-over went on in rug_h_step at walk speed and fell at
# the 20 cm edge (3x5_real smoke on 471e1cb). LITE3_BOX_TILES=false trusts the measurement.
BOX_TILES = os.environ.get('LITE3_BOX_TILES', 'true').lower() not in ('false', '0', 'no')
BOX_STEP = 0.20


def entry_step(step, type_name=''):
    """The entry step to plan with: the measured one, or BOX_STEP for a terrain tile or a
    course_step (3x5_real D real_703: the 20 cm pipe box read course_step, {unknown 130,
    course_step 32}, was stepped up onto in H-Step and fell at its 20 cm edge; the real
    course has no base edge, so a course_step there is a box read low)."""
    step = float(step or 0.0)
    if BOX_TILES and (type_name.startswith('terrain') or type_name == 'course_step'):
        return max(step, BOX_STEP)
    return step


def is_step_up(step, type_name=''):
    return type_name not in ('stairs', 'curtain') and entry_step(step, type_name) > 0.15


def step_up_gait(gait, step, type_name=''):
    """The gait for an entry `step` m up. General is rated for 12 cm: over 10 cm, H-Step (sim
    r625 falls at 14-15 cm edges in General). A ~20 cm box tile (over 15 cm): rugged General,
    as the other teams step up (caven 2026-11-22: less likely to fall over), at most
    STEPUP_SPEED; LITE3_STEPUP_GAIT=rug_h_step switches back. The stairs and the curtain keep
    their own."""
    if type_name in ('stairs', 'curtain'):
        return gait
    step = entry_step(step, type_name)
    if step > 0.15:
        # (blocks too: caven 2026-11-22 "standardize for now")
        return os.environ.get('LITE3_STEPUP_GAIT', '') or 'rug_general'
    if step > 0.10 and gait in ('rug_general', 'flat_slow'):
        return 'rug_h_step'
    return gait


def cap_plan(plan, max_total):
    """Shorten a crossing plan from its end so the whole of it is at most max_total metres.
    Segments cut to nothing are dropped (at least the first one is kept)."""
    out, left = [], max_total
    for seg in plan:
        if left <= 1e-3 and out:
            break
        d = min(seg.distance, max(left, 0.0))
        out.append(Segment(seg.gait, d, seg.speed, seg.auto))
        left -= d
    return out


def load_config(path):
    with open(path) as f:
        raw = yaml.safe_load(f)
    gaits = {k: int(str(v), 0) for k, v in raw['gaits'].items()}
    types = []
    for name, d in (raw.get('obstacle_types') or {}).items():
        segs = []
        for s in d.get('segments', []):
            dist = s.get('distance', 'auto')
            segs.append(Segment(gait=s['gait'], distance=0.0 if dist == 'auto' else float(dist),
                                speed=float(s.get('speed', 0.12)), auto=(dist == 'auto')))
        tg = os.environ.get('LITE3_TERRAIN_GAIT', '')
        if tg and name.startswith('terrain'):
            # one gait for every terrain cell, e.g. 'rug_h_step:0.08' (the A/B arm A of
            # caven 2026-11-21; unset: each type's own segments)
            g_, _, v_ = tg.partition(':')
            segs = [Segment(gait=g_, distance=x.distance, speed=float(v_ or x.speed),
                            auto=x.auto) for x in segs]
        for s in segs:
            if s.gait not in gaits:
                raise ValueError(f'obstacle type {name}: unknown gait {s.gait}')
        types.append(ObstacleType(
            name=name,
            entry_step_height=_range(d.get('entry_step_height')),
            face_width=_range(d.get('face_width')),
            depth=_range(d.get('depth')),
            max_height=_range(d.get('max_height')),
            segments=segs,
            exit_margin=float(d.get('exit_margin', 0.3)),
            min_depth=float(d.get('min_depth', 0.0)),
            clearance=_range(d.get('clearance'), (0.0, 0.0)),
            inner_height=_range(d.get('inner_height')),
            edge_roughness=_range(d.get('edge_roughness')),
            edge_steps=_range(d.get('edge_steps')),
            top_spread=_range(d.get('top_spread')),
            holes=_range(d.get('holes')),
            inner_rise=_range(d.get('inner_rise'), (-float('inf'), float('inf'))),
            max_depth=float(d.get('max_depth', float('inf'))),
            classify_range=float(d.get('classify_range', float('inf'))),
            cross=bool(d.get('cross', True)),
            push_through=bool(d.get('push_through', False))))
    generic = [(float(m), g) for m, g in (raw.get('unknown_obstacles_by_step') or [])]
    return Config(types=types, gaits=gaits, flat_gait=raw.get('flat_gait', 'flat_slow'),
                  robot_length=float(raw.get('robot_length', 0.61)), generic_by_step=generic,
                  stairs_rail_height=float(raw.get('stairs_rail_height', 0.64)))


RECENT = 30


def distinct_as(t):
    """The type a track is its own cell as (never the far side of a cell crossed beside it):
    the curtain or the stairs, or the curtain for any track with 6+ curtain votes. 558's
    curtain track {terrain_cell 35, curtain 10} was marked crossed when terrain_cell 20 beside
    it was crossed, and never tried (r425 B, r433 B, notes/sim_worker/curtain_typing_558.md)."""
    if t.type in DISTINCT_TYPES:
        return t.type
    return 'curtain' if t.type_votes.get('curtain', 0) >= 6 else None


@dataclass
class Track:
    id: int
    type: str
    x: float
    y: float
    yaw: float
    entry_width: float
    entry_step_height: float
    face_width: float
    depth: float
    max_height: float
    observations: int = 1
    last_seen: float = 0.0
    first_seen: float = 0.0
    crossed: bool = False
    inherited: bool = False         # crossed only because it was born in a crossed region
    type_votes: dict = field(default_factory=dict)
    snap_votes: dict = field(default_factory=dict)  # from depth snapshots (unweighted)
    recent: list = field(default_factory=list)      # the last RECENT type names voted
    inner_height: float = 0.0
    clearance: float = 0.0
    anchor: tuple = None            # (x, y) once seen ANCHOR_OBS times: it moves no further


class Tracker:
    """Fuses per-cloud candidates into persistent obstacle tracks (world frame).

    Obstacles are static during a run, so tracks never move far: a candidate is
    matched to a track if its entry point is within ``match_dist`` and its
    crossing direction within ``match_yaw``. Matched tracks are smoothed with an
    exponential moving average.
    """

    def __init__(self, match_dist=0.6, match_yaw=math.radians(35), alpha=0.3,
                 confirm_count=5, drop_unconfirmed_after=5.0, confirm_by_type=None,
                 hold_by_type=None):
        self.match_dist = match_dist
        # A curtain is seen in ones and twos (the camera, 20 deg down, sees the cloth only from
        # about a metre; the LiDAR merges it with the posts): sightings 10-20 s apart were each
        # dropped after 5 s and it never reached 5 (5x6 seed 230: four 'curtain?' tracks at the
        # same spot, explore turned in front of it for 90 s). Keep them longer, confirm sooner.
        # the stairs on 10 clouds, not 5: a type that sends the dog over in H-Step. E real_716r5
        # (the pipe as '26:stairs' on x5) and D tr150 t2 (a triangles box as 'stairs 15' on 5
        # looks {stairs 2, triangles 2, unknown 1}) were crossed or tried as the stairs
        self.confirm_by_type = {'curtain': 3, 'stairs': 10} if confirm_by_type is None \
            else confirm_by_type
        self.hold_by_type = {'curtain': 60.0} if hold_by_type is None else hold_by_type
        self.match_yaw = match_yaw
        self.alpha = alpha
        self.rail_height = 0.64     # the stairs' handrails over this read stairs (set from config)
        self.axis_yaw = 0.0         # the course grid's axes in the map frame (the start heading)
        self.confirm_count = confirm_count
        self.drop_unconfirmed_after = drop_unconfirmed_after
        self.tracks = []
        self._next_id = 1
        # (cx, cy, yaw, half_depth, half_width, type) of crossed obstacles. The far side of a crossed
        # obstacle shows up as a new face afterwards; tracks born inside these are crossed too.
        self.crossed_regions = []
        # the stairs found by their top tread (stairs_top.py, LITE3_STAIRS_TOP): firm StairsTop
        # objects and open frames (handrails, (x, y)), set by obstacle_detector. See
        # apply_stairs_tops(). Messages for the detector's log go in top_events.
        self.stairs_tops = []
        self.open_frames = []
        self.top_events = []
        self.top_typed = set()      # track ids typed stairs by a top (logged once)

    def confirmed(self, t: Track):
        return t.observations >= self.confirm_by_type.get(t.type, self.confirm_count)

    def update(self, candidates, types, now, weight=1, snap=False):
        """candidates: list of Candidate; types: list of type names (same order). A type of
        None updates the position only (seen too far away to trust the classification).
        weight: type votes per candidate (a depth snapshot cloud's count more).
        snap: from a depth snapshot. Once a track has 2 snapshot votes, they alone set its
        type (the depth camera sees step edges sharply, the LiDAR's 1 deg rings don't)."""
        for c, tname in zip(candidates, types):
            best, best_d = None, None
            for t in self.tracks:
                d = math.hypot(c.entry_xy[0] - t.x, c.entry_xy[1] - t.y)
                if t.anchor is not None and math.hypot(c.entry_xy[0] - t.anchor[0],
                                                       c.entry_xy[1] - t.anchor[1]) > ANCHOR_R:
                    # obstacles don't move: a well-seen track takes no candidate far from
                    # where it settled. E real_712l's curtain 8 crept 1.0 m and 28 deg in 50 s
                    # off the real curtain, a step at a time, and the curtain tries followed it
                    continue
                if d < self.match_dist and abs(wrap_angle(c.yaw - t.yaw)) < self.match_yaw:
                    if best is None or d < best_d:
                        best, best_d = t, d
            if best is None:
                t = Track(self._next_id, tname or 'unknown', float(c.entry_xy[0]),
                          float(c.entry_xy[1]), c.yaw, c.entry_width, c.entry_step_height,
                          c.face_width, c.depth, c.max_height, last_seen=now, first_seen=now,
                          type_votes={tname: weight} if tname else {},
                          snap_votes={tname: 1} if tname and snap else {},
                          inner_height=c.inner_height, clearance=c.clearance)
                t.crossed = t.inherited = self.in_crossed_region(t.x, t.y)
                self._next_id += 1
                self.tracks.append(t)
                continue
            a = self.alpha
            best.x += a * (c.entry_xy[0] - best.x)
            best.y += a * (c.entry_xy[1] - best.y)
            best.yaw = wrap_angle(best.yaw + a * wrap_angle(c.yaw - best.yaw))
            for attr in ('entry_width', 'entry_step_height', 'face_width', 'depth', 'max_height',
                         'inner_height', 'clearance'):
                setattr(best, attr, getattr(best, attr) + a * (getattr(c, attr) - getattr(best, attr)))
            best.observations += 1
            best.last_seen = now
            if best.anchor is None and best.observations >= ANCHOR_OBS:
                best.anchor = (best.x, best.y)
            if tname:
                best.type_votes[tname] = best.type_votes.get(tname, 0) + weight
                if snap:
                    best.snap_votes[tname] = best.snap_votes.get(tname, 0) + 1
                best.recent = (best.recent + [tname])[-RECENT:]
            snap_named = {k: v for k, v in best.snap_votes.items() if k != 'unknown'}
            if sum(best.snap_votes.values()) >= 2 and snap_named:
                # depth snapshots (2+ from a standing dog) set the type alone: each frame was
                # already typed on the camera's sharp step edges, so none of the rules for
                # many noisy LiDAR votes below apply. The stairs win a tie (a must-do)
                top = max(snap_named.values())
                best.type = 'stairs' if snap_named.get('stairs', 0) == top else \
                    max(snap_named.items(), key=lambda kv: kv[1])[0]
            else:
                # the most-voted real type wins; 'unknown' only if nothing else was ever seen
                named = {k: v for k, v in best.type_votes.items() if k != 'unknown'}
                others = sum(v for k, v in named.items() if k != 'stairs')
                # or a stairs-high top behind it: 540's real stairs {unknown 10, stairs 7}, step
                # 0.06-0.08 averaged but inner 0.29-0.31 (a terrain cell reads 0.09-0.20, 542's
                # platform-edge false stairs 0.19-0.22), stayed "unknown" next to the dog (r357 A,
                # r359 A: "stairs not found" with it 0.4 m ahead)
                # 0.27, not 0.24: 546's blocks (0.15 on a 0.1 base, inner 0.25) kept their stairs
                # votes as a confident false stairs at (2.8,0.5) in 3 runs (r366-r370 I)
                tall = best.inner_height >= 0.27 and named.get('stairs', 0) >= 5 and \
                    named.get('stairs', 0) >= others
                # (nor rail-high, 0.60-0.85, with 10+ stairs votes over all the other named
                # ones: A tr192 t1's real stairs {unknown 598, stairs 72, triangles 15, cell 14}
                # h 0.67, averaged step 0.06, became terrain_triangles; a phantom beside them
                # took the stairs type)
                rail_keep = 0.60 <= best.max_height <= 0.85 and \
                    named.get('stairs', 0) >= 10 and named.get('stairs', 0) >= others
                if best.entry_step_height < STAIRS_MIN_STEP and not tall and not rail_keep and \
                        not (named.get('stairs', 0) >= 8 and named.get('stairs', 0) >= 3 * others):
                    # (not a strong stairs majority: 542 r245 B's real stairs {stairs 12, cell 1,
                    # triangles 1} flipped to terrain_cell when the averaged step dipped)
                    # stairs votes on a track whose averaged first step is a terrain cell's: a
                    # few frames at 13 cm out of many at 8-12 (4x6b r73 seed 500, r74 seed 504: 60-140
                    # s and 2-4 collisions on a "stairs" that was a platform cell)
                    named.pop('stairs', None)
                if named.get('curtain', 0) < 2 and best.observations >= 10:
                    # one curtain vote in 20 looks typed the hurdles a curtain; the dog spent
                    # most of the run lining up on it (4x6c round 125 seed 518, lower curtain)
                    named.pop('curtain', None)
                ns_, nu_ = named.get('stairs', 0), best.type_votes.get('unknown', 0)
                # rail-high (0.60+, the walls read 0.55) with 10+ stairs votes: kept up to 15x
                # unknown. A tr172 t1 (trial 1, the third such run): the real stairs {unknown 160,
                # stairs 15}, h 0.65, stayed unknown and were never tried
                # (0.85 at most: real stairs read h 0.55-0.82 with the rails. D real_700r8 on
                # 00a3985: the pipe tile merged with something tall, h 0.92, {unknown 108, stairs
                # 13}, kept as stairs 18, 96 refused crossings, the real stairs never tracked)
                rail_ = 0.60 <= best.max_height <= 0.85 and ns_ >= 10 and nu_ < 15 * ns_
                if (ns_ < 3 and nu_ >= 10) or \
                        (nu_ >= (4 if best.max_height >= 0.60 else 3) * ns_ and
                         ns_ < 30 and
                         # (not rail-high with 20+ stairs votes: A tr161 t1's real stairs
                         # {stairs 25, unknown 125}, h 0.69, went back to unknown, never tried;
                         # the walls read 0.55)
                         # (3x under rail height, not 4x: A tr172 t1's troughs {stairs 10,
                         # unknown 37}, h 0.46, held as stairs, two pre-stage give-ups)
                         not (best.max_height >= 0.60 and ns_ >= 20) and not rail_) or \
                        (nu_ >= 10 * ns_ and not rail_):
                    # (10x unknown drops even 30+ stairs votes: E tr43 t1's dead-end phantom
                    # {stairs 123, unknown 1901} held a flat dead end as stairs all run; the
                    # tr27 real stairs were 4x)
                    # (not 30+ stairs votes: 3x5_real A tr27 t1's real stairs, {unknown 451,
                    # stairs 111} over 573 looks, lost their stairs type and were never tried)
                    # and {unknown 42, stairs 8}: a block field crossed as stairs, stalled, needed
                    # a person (4x6c round 126 seed 510). Real stairs read {stairs 2, unknown 5}
                    # one stairs vote in 17 looks typed the troughs stairs; the dog spent its
                    # last 100 s on them (4x6c round 122 seed 518)
                    named.pop('stairs', None)
                # (0.30, not 0.23, whatever the share: B real_716r9 track 2 h 0.23 {stairs 72,
                # unknown 71} held as stairs, the real stairs never tracked; the lowest real
                # stairs read 0.39, today's 0.60-0.85)
                if best.max_height < 0.30 or (best.max_height < 0.35 and
                        named.get('stairs', 0) < 0.5 * sum(best.type_votes.values())):
                    # (0.35 / a half: E real_716e's triangles tile {stairs 74, unknown 116},
                    # h 0.30, held a cell as stairs-like; the lowest real stairs read 0.39)
                    # (under 0.23 m whatever the share: the platform top alone is 0.25. E
                    # real_716d: the pipe tile {stairs 86, unknown 100}, h 0.20)
                    # no rail-high side and a stairs minority: a plain box, not the stairs. E
                    # real_718c: the 20 cm box by the start {stairs 36, unknown 206, triangles 7},
                    # h 0.20, held as stairs 250 frames and never walked onto. Real stairs read
                    # h 0.55-0.82 with the rails, but down to 0.39 (E tr35 t1): 0.30, not 0.40
                    named.pop('stairs', None)
                if best.face_width > 0.98 and \
                        named.get('stairs', 0) < best.type_votes.get('unknown', 0):
                    # box-wide (a 1.02 m cell; stairs faces read 0.78-0.82 in sim, up to 0.96 on the
                    # real dog: STAIRS_MAX_WIDTH)
                    # and an unknown majority: not the stairs. D tr184 t1: track 7 w 1.01 h 0.83
                    # {unknown 145, stairs 130, terrain_cell 45}, 0.9 m from the real stairs,
                    # crossed 3 times, 11 collisions, -105 pts
                    named.pop('stairs', None)
                if best.max_height < 0.55 and named.get('stairs', 0) < 10 and \
                        best.face_width >= 0.92:
                    # under rail height, box-wide (1.0 m; stairs faces read 0.78-0.82) and few
                    # stairs votes: not the stairs. E real_713r8: {unknown 18, stairs 7}, h 0.41,
                    # w 0.99, by the west wall, held as stairs 33 for 420 s, 6 wall hits. (540's
                    # real stairs {unknown 10, stairs 7} h 0.4 read 0.7 wide: kept)
                    named.pop('stairs', None)
                if named and max(named.values()) < 3 and best.face_width > 1.2:
                    # two named votes on a face wider than a cell (tiles read up to ~1.05): no
                    # type. D tr194 t2: triangles 16 {triangles 2, unknown 5} w 1.50 h 0.63 in
                    # front of the trial-2 stairs held the line-up and pre-stage line as
                    # "on or past" / "runs over" a tile, 4 stairs tries lost
                    named = {}
                if named and max(named.values()) < 3 and \
                        best.type_votes.get('unknown', 0) >= (
                            TERRAIN_NOISE_X if all(k.startswith('terrain') for k in named)
                            else 30) * \
                        max(named.values()):
                    # (8x for terrain types, was 30x: real dog 26 Nov full2 replay, triangles 26 {unknown 22,
                    # triangles 1} in the start cell, blocks 24 {unknown 10, blocks 1} past the
                    # left wall. Real tiles early on read {terrain 2, unknown 5}: kept)
                    # one or two named votes in hundreds of unknown looks is noise, not a type:
                    # D tr98 t2's real stairs {unknown 1890, triangles 1} were "triangles" and
                    # never tried as the stairs
                    named = {}
                best.type = max(named.items(), key=lambda kv: kv[1])[0] if named else 'unknown'
                if best.type == 'stairs' and best.max_height < 0.55 and \
                        named.get('stairs', 0) < 10 and any(
                            t2 is not best and 0.60 <= t2.max_height <= 0.85 and
                            t2.type_votes.get('stairs', 0) >= 10 and
                            t2.type_votes.get('stairs', 0) > named.get('stairs', 0) and
                            math.hypot(t2.x - best.x, t2.y - best.y) < 1.0
                            for t2 in self.tracks):
                    # low and thin beside a rail-high track with 10+ stairs votes: that one is
                    # the stairs. E tr199 t1 tried track 14 (h 0.42, {unknown 8, stairs 5}) twice,
                    # 0.6 m from the real stairs track 2 (h 0.80, stairs 17), never tried
                    named.pop('stairs', None)
                    best.type = max(named.items(), key=lambda kv: kv[1])[0] if named \
                        else 'unknown'
                if best.type == 'stairs' and best.max_height > 0.90 and \
                        best.face_width > 0.96:
                    # taller than any real stairs top (0.66-0.82 with the rails) and box-wide:
                    # a wall or curtain bar behind a ledge. J real_704r11: '20:stairs' h 0.99
                    # w 0.99 step 0.11 d 0.20 {stairs 25}, ~70 s lost, the real stairs 21
                    # (h 0.75) elsewhere
                    named.pop('stairs', None)
                    best.type = max(named.items(), key=lambda kv: kv[1])[0] if named \
                        else 'unknown'
                if rail_ and 'stairs' in named and (
                        best.type in ('terrain_cell', 'course_step', 'terrain_blocks') or
                        (best.type == 'terrain_triangles' and best.max_height >= 0.68)):
                    # rail-high (0.60-0.85) with 10+ stairs votes kept: the stairs, over a
                    # cell/step/blocks plurality (real tiles never read 0.60+). D tr187 t1: the
                    # real stairs {unknown 369, terrain_cell 54, stairs 39}, h 0.64, ended as
                    # terrain_cell, tried twice as a box, 0 points. Triangles too at 0.68+
                    # (their sides read up to 0.60): E tr199 t1's real stairs {unknown 238,
                    # triangles 40, stairs 17} h 0.80 were never tried
                    best.type = 'stairs'
                if best.type == 'terrain_triangles' and best.max_height >= 0.55 and \
                        named.get('stairs', 0) >= 0.8 * named['terrain_triangles']:
                    # (rail-high only, 0.55+: the terrain-profile trial-2 run typed the tile
                    # past curtain 1 stairs 24 at h 0.49 {triangles 7, stairs 7}, crossed it in
                    # H-Step and fell at its 18 cm edge)
                    # near a tie the stairs win: the stairs are a must-do and the triangles are not,
                    # and the real stairs went untried as triangles {triangles 27, stairs 22} and
                    # {stairs 23, triangles 22} (4x6c round 117 seed 510, fresh check seed 536)
                    best.type = 'stairs'
                if best.type == 'stairs' and best.max_height < 0.55 and \
                        named.get('terrain_triangles', 0) >= named.get('stairs', 0):
                    # a tie won by the stairs on dict order, under rail height: the tile
                    best.type = 'terrain_triangles'
                if best.type == 'terrain_triangles' and best.max_height >= 0.68 and any(
                        t2 is not best and t2.type == 'stairs' and
                        math.hypot(t2.x - best.x, t2.y - best.y) < 0.6 for t2 in self.tracks):
                    # rail-high (triangles' sides read up to 0.60) right beside a stairs track:
                    # a piece of those stairs split off, not a triangles tile. D real_715r8:
                    # track 29 {triangles 26, unknown 22, stairs 3} h 0.75, 0.18 m from stairs
                    # 12, and neither was crossed
                    best.type = 'unknown'
                if best.type == 'terrain_triangles' and any(
                        t2 is not best and t2.type == 'stairs' and
                        t2.type_votes.get('stairs', 0) >= 10 and
                        math.hypot(t2.x - best.x, t2.y - best.y) < 0.4 for t2 in self.tracks):
                    # any height within 0.4 m of a firm stairs track (a triangles tile next to
                    # the stairs sits a cell, ~1 m, off): a piece of the stairs. A tr188 t1
                    # crossed the stairs as triangles 48 in rug_general, 0.2 m from stairs
                    # track 3 {stairs 80}, which was never tried
                    best.type = 'unknown'
                if str(best.type).startswith('terrain') and best.face_width > 1.10 and \
                        best.max_height >= 0.70:
                    # wider than a tile (they read up to ~1.05) and wall-high: a wall or a wall
                    # corner, not a tile. F/I CLIMB t1: triangles 17/20 w 1.18 h 0.83 on trial
                    # 1's (2,1) pocket wall, crossed into the wall 3-6 times, 7-11 collisions
                    best.type = 'unknown'
                if best.type in ('terrain_cell', 'course_step') and \
                        named.get('stairs', 0) >= 6 and best.inner_height >= 0.27 and \
                        named['stairs'] >= 0.8 * named[best.type]:
                    # (with a stairs-high top only: a platform edge by 549's curtain and 549's
                    # blocks came out confident stairs in r386 H, r389 I)
                    # the same near-tie rule for a terrain cell or a course step: real stairs
                    # stayed terrain_cell 0.15 m from the dog for 86 s (542 r383 B), and 546's
                    # stairs read terrain_cell or course_step from the east (set 23)
                    best.type = 'stairs'
                if best.type in ('terrain_cell', 'course_step') and \
                        named.get('curtain', 0) >= 6 and \
                        named['curtain'] >= 0.6 * named[best.type]:
                    # near a tie the curtain wins too (a must-do; the camera check still asks): 548
                    # r375 I's real curtain {terrain_cell 11, curtain 9, course_step 4} turned
                    # terrain_cell during its look, was never picked again and never crossed
                    best.type = 'curtain'
                if best.type in ('terrain_cell', 'course_step') and \
                        named.get('curtain', 0) >= 8 and \
                        best.recent.count('curtain') >= 0.6 * max(best.recent.count(best.type), 1):
                    # (8, not 10: 558 r495 F b's curtain track froze at {cell 26, curtain 9} by
                    # 29 s, its last looks the cloth, and stayed terrain_cell to 283 s)
                    # or near a tie over the last RECENT looks: 558's curtain stands on a
                    # platform, its track saw the platform edge (terrain_cell) for the first 30-50
                    # looks and the cloth after, {cell 49, curtain 20} and {cell 50, curtain 13}, no
                    # curtain try in r415/r425/r431 (notes/sim_worker/curtain_typing_558.md)
                    best.type = 'curtain'
            # the stairs stand square to the grid: a face 25+ deg off its axes is not them
            # (3x5_real trial 1 on c0b6a8e: false stairs 6 at yaw 142, rail-high from the real
            # stairs' handrail past a wall, and its line-up spot in a corner, 3 attempts)
            off = abs((best.yaw - self.axis_yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4)
            on_axis = not BOX_TILES or off <= math.radians(25.0)
            # a blocks field is never the stairs: the 3x5_real D real_706 blocks tile (curtain
            # post beside it read rail-high) typed stairs by the rules below with no stairs vote,
            # {unknown 109, terrain_cell 29, terrain_blocks 23} by the end, two failed stairs
            # tries and ~150 s lost. Real stairs never drew a blocks vote (course_1239 replay,
            # tr14, tr17)
            not_rails = best.type_votes.get('terrain_blocks', 0) >= 3
            # and nothing taller than a handrail: the real rails are 0.70-0.84 (read 0.55-0.70
            # near box tiles, sim stairs 0.67-0.82), a curtain's posts and bar read 0.90+ and
            # typed the tile behind the curtain stairs with no stairs vote (3x5_real D
            # real_706 blocks tile h 0.90-0.95, real_708 pipe tile h 1.01-1.12 {unknown 54})
            not_rails = not_rails or best.max_height > RAIL_MAX
            # nor a confident triangles tile: E real_717c's pipe tile {triangles 61, unknown 30,
            # stairs 2}, step 0.19-0.21, w 0.94, h 0.68-0.90 met the rail rules, was crossed as
            # stairs in H-Step and fell at its 20 cm edge. Real stairs that drew triangles
            # votes stayed near a tie ({triangles 27, stairs 22}): the tie rule above types them
            tri = best.type_votes.get('terrain_triangles', 0)
            not_rails = not_rails or (tri >= 20 and tri >= 10 * best.type_votes.get('stairs', 0))
            # nor a face right behind a confirmed curtain: its posts and bar are the "rails"
            # there, and a tile behind the curtain is on the real course (both test mazes).
            # 3x5_real D real_708b: the pipe tile 0.57 m from curtain 1, h averaged 0.87,
            # {unknown 172, stairs 3, course_step 3}, typed stairs and crossed as stairs
            # (a firm curtain, 20+ looks: a handrail seen edge-on reads as a thin curtain a few
            # times. Local trial 2 on 96ea64e: '22:curtain (1.97,5.22) h 0.88 x7' 0.55 m from
            # the real stairs '25' {unknown 35, terrain_cell 1} kept them untyped; they were
            # crossed as terrain_cell with no credit. Real curtains here read x200+)
            not_rails = not_rails or any(
                t is not best and t.type == 'curtain' and self.confirmed(t) and
                t.observations >= 20 and
                math.hypot(t.x - best.x, t.y - best.y) < 0.75 for t in self.tracks)
            # a track that is firmly something else: 100+ votes for one other named type and
            # 10x the stairs votes. D tr139 t1: a box tile {course_step 254, unknown 22,
            # triangles 19, cell 4, stairs 1} h 0.66 was made stairs, crossed in H-Step and fell
            # at its 20 cm edge. The sim stairs' other named votes stay under 30 (R5: course_step
            # 18, terrain_cell 20, triangles 28)
            sv_ = best.type_votes.get('stairs', 0)
            not_rails = not_rails or any(
                k not in ('stairs', 'unknown') and v >= 100 and v >= 10 * sv_
                for k, v in best.type_votes.items())
            # nor with 2 stairs votes or fewer while another track anywhere has 20+: one stairs
            # a course. A tr188 t1: track 14 {stairs 1, unknown 9, terrain_cell 13} h 0.64 at
            # (1.67,0.57), facing the outer wall, held as stairs with the real stairs track 3
            # {stairs 80} 2 m off
            not_rails = not_rails or (sv_ <= 2 and any(
                t2 is not best and t2.type == 'stairs' and
                t2.type_votes.get('stairs', 0) >= 20 for t2 in self.tracks))
            if on_axis and not not_rails and \
                    best.type in ('unknown', 'terrain_cell', 'course_step', 'terrain_triangles') and \
                    best.max_height >= self.rail_height and best.face_width <= STAIRS_MAX_WIDTH and \
                    0.09 <= best.entry_step_height <= (0.15 if BOX_TILES else 0.17) and \
                    best.clearance <= 0.0 and \
                    best.depth <= 0.6 and best.type_votes.get('stairs', 0) >= 1 and \
                    40 * best.type_votes.get('stairs', 0) >= best.type_votes.get('unknown', 0) and \
                    best.observations >= 10:
                # (at least 1 stairs vote per 40 unknown: 3x5_real D real_708b typed the pipe
                # tile behind the curtain stairs on {unknown 172, stairs 3, ...} with its
                # averaged height down to 0.87, crossed it "as stairs" and stuck at the curtain.
                # The real stairs read {unknown 22, stairs 1} and {stairs 10})
                # handrail-high and a stairs-like first step, under any label: the real stairs
                # (course_1239 replay, 22 Nov) voted {unknown 22, cell 4, curtain 3, triangles 3,
                # step 2, stairs 1}: step 0.11, inner 0.14, depth 0.19, rails read 0.55-0.70
                # (median 0.67). Box tiles stay under ~0.46, walls 0.55, sim triangles' sides 0.60
                best.type = 'stairs'
            # (terrain_cell too: the 3x5_real tr17 t2 stairs read terrain_cell on 1 vote of 36,
            # w 0.79, h 0.82, step 0.11, and were walked onto untyped)
            if BOX_TILES and on_axis and not not_rails and \
                    best.type in ('unknown', 'course_step', 'terrain_triangles', 'terrain_cell') and \
                    best.max_height >= self.rail_height + \
                    (0.04 if best.type == 'terrain_triangles' else 0.0) and \
                    0.70 <= best.face_width <= 0.90 and \
                    0.05 <= best.entry_step_height <= 0.22 and best.clearance <= 0.0 and \
                    best.depth <= 0.6 and best.observations >= 10 and \
                    (best.max_height < 0.83 or best.type_votes.get('stairs', 0) >= 1) and \
                    not (best.type_votes.get('stairs', 0) == 0 and any(
                        t2 is not best and t2.type == 'stairs' and
                        t2.type_votes.get('stairs', 0) >= 10 and
                        math.hypot(t2.x - best.x, t2.y - best.y) < 1.2 for t2 in self.tracks)):
                # (not with no stairs vote of its own beside a voted stairs track: one stairs a
                # course, that is their far side or rail. E tr177 t1: track 35 {unknown 42,
                # terrain_cell 9}, h 0.71 w 0.81, 0.6 m past the real stairs 2 {stairs 170})
                # (0.90, not 0.95, stairs votes or not: A tr56 t1's '8:stairs' w 0.93 h 0.80
                # step 0.06 {unknown 83, stairs 4} was crossed twice in rug_h_step and stalled
                # 0.38 m on. With no stairs vote, B h-set
                # boxes typed stairs on no stairs vote: 703h #1 triangles box w 0.95 {unknown 58,
                # triangles 15}, 704h #19 w 0.95 {unknown 55, triangles 5}, 702h #12 troughs
                # w 0.91 {unknown 109}. Real stairs faces read 0.78-0.82 wide, triangles 0-3)
                # (D real_703g: the same box at h 0.84 {unknown 156, course_step 41}, so under
                # 0.83, not 0.84)
                # (with no stairs vote, not over 0.84: the rails read 0.55-0.82; A real_703d's
                # box in front of curtain 3 (0.9 m off) read h 0.87 off the curtain bar,
                # {unknown 102, course_step 24}, typed stairs, crossed in H-Step, fell at 20 cm)
                # (step up to 0.22 and triangles too: the 4x5 sim stairs read terrain_triangles,
                # step 0.20, w 0.78, h 0.70, {unknown 13, triangles 1}; a first step beside a box
                # or on a floor estimate gone off reads that high. Triangles need 4 cm over the
                # rail height: a triangles tile's side walls read up to 0.60)
                # a stairs-wide low face with the handrails above it, even with no stairs vote:
                # the trial-2 stairs read only as 0.79-wide course_step faces, step 0.06-0.09,
                # {unknown 30, course_step 6} (3x5_real D tr14 t2), crossed without credit. Box
                # tiles are 1.0+ wide and under ~0.46 high
                best.type = 'stairs'
            if best.inherited and best.crossed and distinct_as(best) is not None and \
                    not self.in_crossed_region(best.x, best.y, types=(distinct_as(best),)):
                # a curtain or the stairs is its own cell, not the far side of the terrain cell
                # walked over beside it: the fixed course's curtain was born "crossed" 0.4 m off
                # a walked-over cell and never tried (4x6b rounds 65-66)
                best.crossed = best.inherited = False
        if self.stairs_tops or self.open_frames:
            self.apply_stairs_tops()
        self.tracks = [t for t in self.tracks
                       if self.confirmed(t) or now - t.last_seen <
                       self.hold_by_type.get(t.type, self.drop_unconfirmed_after)]
        return self.tracks

    def apply_stairs_tops(self):
        """The stairs by their top tread (stairs_top.py; Iyaad 26 Nov, bag full1).

        - For each firm top, the not-crossed track facing it square (its crossing direction
          within 35 deg of the stairs' axis, either way: the stairs go up and down) with its entry
          in front of the top (up to 1 m before its near edge) is the stairs; the one seen most
          if several. Other tile-typed tracks there are pieces of the stairs: unknown. From the
          line-up spot the LiDAR can't see the first step, so the measured first edge is the
          second riser (0.22-0.24 in full1) and the vote rules above never typed them.
        - A curtain track on a firm top's handrail line (parallel to its axis, at one of its long
          ends), or on an open frame, is a handrail: dropped. full1: the rails beside the stairs
          were six curtain tracks."""
        for top in self.stairs_tops:
            near = []
            for t in self.tracks:
                if t.crossed or t.type == 'curtain':
                    continue
                if abs(math.cos(t.yaw - top.axis_yaw)) < math.cos(math.radians(35.0)):
                    continue
                rel = np.asarray(top.centre, float) - np.array([t.x, t.y])
                along = rel @ np.array([math.cos(t.yaw), math.sin(t.yaw)])
                lat = rel @ np.array([-math.sin(t.yaw), math.cos(t.yaw)])
                if -0.1 <= along <= top.width / 2 + 1.0 and abs(lat) <= top.length / 2 + 0.1:
                    near.append(t)
            # seen often enough to be a confirmed stairs track already: typing a younger one
            # stairs made it unconfirmed (stairs confirm on 10), and it was dropped as soon as
            # the dog looked away (full1 replay: three stairs tracks lost that way in 90 s)
            ready = [t for t in near
                     if t.observations >= self.confirm_by_type.get('stairs', self.confirm_count)]
            if not ready:
                continue
            best = max(ready, key=lambda t: t.observations)
            if best.id not in self.top_typed:
                self.top_typed.add(best.id)
                self.top_events.append(
                    f'track {best.id} ({best.type}) typed stairs by the top tread at '
                    f'({top.centre[0]:.2f},{top.centre[1]:.2f})')
            best.type = 'stairs'
            dup = set()
            for t in near:
                if t is best:
                    continue
                if math.hypot(t.x - best.x, t.y - best.y) < 0.5:
                    # a second track on the same stairs face (best is anchored, so a candidate a
                    # little off starts a new one): full2 replay, '14:unknown' 0.23 m from the
                    # stairs track 9. The real run crossed such an unknown stairs track in rugged
                    # General (track 48, 498 s). One stairs track: drop the copy
                    dup.add(t.id)
                elif str(t.type).startswith('terrain') or t.type in ('course_step', 'stairs'):
                    t.type = 'unknown'
            if dup:
                self.top_events.append(f'tracks {sorted(dup)}: a second track on the face of '
                                       f'stairs {best.id}: dropped')
                self.tracks = [t for t in self.tracks if t.id not in dup]
        drop = set()
        for t in self.tracks:
            if t.type != 'curtain' or t.crossed:
                continue
            for top in self.stairs_tops:
                ax = np.asarray(top.axis, float)
                lng = np.array([-ax[1], ax[0]])
                rel = np.array([t.x, t.y]) - np.asarray(top.centre, float)
                a, b = float(rel @ ax), float(rel @ lng)
                # a rail sheet's normal (the track's crossing direction) is across the stairs
                across = abs(math.cos(t.yaw - top.axis_yaw)) < math.cos(math.radians(55.0))
                if across and abs(abs(b) - top.length / 2) <= 0.3 and abs(a) <= top.width / 2 + 0.9:
                    drop.add(t.id)
            if any(math.hypot(t.x - x, t.y - y) < 0.4 for x, y in self.open_frames):
                drop.add(t.id)
        if drop:
            self.top_events.append(f'curtain tracks {sorted(drop)} are handrails / open frames: '
                                   'dropped')
            self.tracks = [t for t in self.tracks if t.id not in drop]

    def in_crossed_region(self, x, y, margin=0.4, types=None):
        for cx, cy, yaw, hd, hw, tname in self.crossed_regions:
            if types is not None and tname not in types:
                continue
            dx, dy = x - cx, y - cy
            a = math.cos(yaw) * dx + math.sin(yaw) * dy
            b = -math.sin(yaw) * dx + math.cos(yaw) * dy
            if abs(a) <= hd + margin and abs(b) <= hw + margin:
                return True
        return False

    def mark_crossed(self, track_id, extent=None, min_thickness=0.1):
        """extent: callable (type name, measured depth) -> the depth to use (the camera often
        measures only the front part; a course step is only its edge)."""
        for t in self.tracks:
            if t.id == track_id:
                t.crossed = True
                hd = max(extent(t.type, t.depth) if extent else t.depth, min_thickness) / 2
                self.crossed_regions.append((t.x + hd * math.cos(t.yaw), t.y + hd * math.sin(t.yaw),
                                             t.yaw, hd, t.face_width / 2, t.type))
        for t in self.tracks:
            own = distinct_as(t)
            if not t.crossed and self.in_crossed_region(t.x, t.y) and \
                    (own is None or self.in_crossed_region(t.x, t.y, types=(own,))):
                t.crossed = t.inherited = True


def nearest_track(tracks, robot_xy, type_name='', confirmed_only=True, tracker=None,
                  include_crossed=False):
    best, best_d = None, None
    for t in tracks:
        if confirmed_only and tracker is not None and not tracker.confirmed(t):
            continue
        if t.crossed and not include_crossed:
            continue
        if type_name and t.type != type_name:
            continue
        d = float(np.hypot(t.x - robot_xy[0], t.y - robot_xy[1]))
        if best is None or d < best_d:
            best, best_d = t, d
    return best
