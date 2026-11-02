"""Raised clusters seen without a usable entry ("unexplored"), for the mission to walk around.

The detector only reports an obstacle once it sees a face it could step onto. Seen side-on, the
terrain box is just a 60 cm wall and the stairs a 15/25/15 cm profile 18 cm wide, so neither
gives an entry and the obstacle stays invisible to the mission. These tracks remember such
clusters so mission_runner can drive round to look at their other sides.
"""

import math

import numpy as np


class UnexploredTracker:

    def __init__(self, match_dist=0.7, max_extent=2.2, min_extent=0.25, alpha=0.3,
                 confirm_count=3):
        self.match_dist = match_dist
        # longer than any obstacle seen side-on (box 1.6 m): a room/arena wall. Was 3.0; in Gazebo
        # with real Nav2 the dog spent minutes trying to look behind 2.6-2.8 m arena wall pieces.
        self.max_extent = max_extent
        self.min_extent = min_extent
        self.alpha = alpha
        self.confirm_count = confirm_count
        self.tracks = []
        self._next_id = 1001              # well away from obstacle track ids

    def update(self, rejected, now, min_thickness=0.0):
        """rejected: [(Rect, max_height, num_points)] from detect_obstacles.

        min_thickness drops thin clusters (wall segments, curtains). The detector uses it for the
        Mid-360: in a walled arena it reports many wall pieces, and walking round a wall to look at
        its "other side" sent the dog to goals outside the arena. It is 0 for the camera, because
        the terrain box seen side-on is exactly such a thin wall and must still be explored."""
        for rect, max_h, _ in rejected:
            extent = 2 * float(np.max(rect.half))
            if extent > self.max_extent or extent < self.min_extent:
                continue
            if 2 * float(np.min(rect.half)) < min_thickness:
                continue
            c = np.asarray(rect.center, dtype=float)
            best = None
            for t in self.tracks:
                d = float(np.hypot(*(t['center'] - c)))
                if d < self.match_dist + float(np.max(t['half'])) and (best is None or d < best[0]):
                    best = (d, t)
            u = np.asarray(rect.axes[0], dtype=float)
            if best is None:
                self.tracks.append(dict(id=self._next_id, center=c, half=np.asarray(rect.half, float),
                                        yaw=math.atan2(u[1], u[0]), max_height=max_h,
                                        observations=1, last_seen=now))
                self._next_id += 1
            else:
                t = best[1]
                a = self.alpha
                t['center'] = (1 - a) * t['center'] + a * c
                t['half'] = np.maximum(t['half'] * (1 - a) + a * np.asarray(rect.half), rect.half)
                t['max_height'] = max(t['max_height'], max_h)
                t['observations'] += 1
                t['last_seen'] = now

    def prune(self, obstacles):
        """Drop clusters that turned out to be part of a known obstacle.
        obstacles: [(x, y, yaw, depth, face_width)] entry poses of tracked obstacles."""
        keep = []
        for t in self.tracks:
            near = False
            for x, y, yaw, depth, width in obstacles:
                # centre of the known obstacle, half way along its depth
                cx, cy = x + math.cos(yaw) * depth / 2, y + math.sin(yaw) * depth / 2
                r = 0.5 * math.hypot(max(depth, 0.5), width) + 0.4
                if math.hypot(t['center'][0] - cx, t['center'][1] - cy) < r:
                    near = True
                    break
            if not near:
                keep.append(t)
        self.tracks = keep

    def confirmed(self, t):
        return t['observations'] >= self.confirm_count
