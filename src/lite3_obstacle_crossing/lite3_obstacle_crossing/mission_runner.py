"""mission_runner: runs a list of steps from a YAML file.

Steps (see config/mission_example.yaml):
  - goto: [x, y, yaw_deg]                 Nav2 goal in the global frame
    or goto: {pose: [x, y, yaw_deg], retries: 2, timeout: 120, on_fail: operator}
  - cross: {type: stairs}                 cross the nearest confirmed, uncrossed obstacle of a type
      optional: search_spin: true         turn on the spot, stopping to look, until found (default)
                search_waypoints: [[x, y, yaw_deg], ...]   drive these while looking
                inspect_unknown: true   then drive up to obstacles seen too far away to classify
                explore: true           then walk round raised things seen with no entry (an
                                        obstacle seen side-on) and look from their other sides
                timeout: 60             search timeout (s)
                cross_timeout: 400      give up on one crossing goal after this (s)
                retries: 1              search + cross again this many times on failure
                on_fail: operator       see below
  - explore: {bounds: [xmin, xmax, ymin, ymax], timeout: 900}
                                          explore the arena on the SLAM map: frontiers inside
                                          the bounds, crossing every obstacle it can (gateways),
                                          inspecting ones it can't classify yet. Bounds are the
                                          arena outline in the START frame (x ahead, y left of
                                          the dog where it started), measured on the day. Ends
                                          when nothing is left or at the timeout. See explore.py.
      optional: gateway_bonus: 2.0        prefer an obstacle this many metres over a frontier
                cross: true               false: map only, never cross
  - exit: {timeout: 120}                  leave through the gap found in the arena outline
                                          during explore (a frontier outside the bounds)
  - wait: 2.0                             seconds
  - gait: flat_medium                     send a gait from obstacles.yaml
  - auto_mode: true                       send lite3_auto

Top level, next to `steps:`, `on_fail:` sets the default for every step, and
`wait_for_start: true` holds the mission (state WAITING_START, the dog not moving) until "start"
comes on /mission/command (the teleop's g key), after Nav2 is up. So the whole stack can be
launched and checked first, and the dog only walks off when the operator says so.

Failures. A failed step is retried `retries` times (goto default goto_retries, cross default
cross_retries). When the retries are used up, `on_fail` decides:
  operator (default)  stop, publish WAITING_OPERATOR on /mission/state and wait for
                      "retry", "skip" or "abort" on /mission/command (the teleop's r / n / k keys)
  skip                log it and go on to the next step
  stop                end the mission

Manual override. While /manual_override is True the mission publishes nothing on /cmd_vel,
cancels its Nav2 goal and waits. When control is handed back it retries the step it was on,
or skips it if the operator chose skip (for example after driving the dog over the obstacle).

The dog finds obstacles itself: nothing in the mission says where an obstacle is.
"""

import collections
import json
import math
import os
import re
import threading
import time
import traceback
from types import SimpleNamespace
import numpy as np

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float32, String, UInt32
import tf2_ros

from nav2_msgs.action import NavigateToPose
try:
    from nav2_msgs.action import ComputePathToPose
except ImportError:                    # stand-in nav2_msgs in the headless tests
    ComputePathToPose = None
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from transfer_interfaces.msg import MotionSimpleCMD
from lite3_obstacle_msgs.action import CrossObstacle
from lite3_obstacle_msgs.msg import ObstacleArray

from . import lite3_commands as cmds
from . import location_report
from .cell_planner import heading_of, next_step, plan_route, times_from
from .explore import (FREE_MAX, OCC_MIN, Bounds, CellMap, Grid, cell_centre, dead_end_opening, crosses_through_gap, find_frontiers, gap_share,
                      gap_centre, gap_stretch, grid_route, seen_exit_gap, outward_sides,
                      fit_standoff, free_standoff, seen_free,
                      free_distance, near_any, path_inside, path_length, phantom_walls,
                      unseen_barriers, open_run_across, turn_sweep_clear)
from .obstacle_types import BOX_STEP, BOX_TILES, STEPUP_SPEED, is_step_up, load_config, step_up_gait
# caven 2026-11-25 card "All five cuts": the ribs rules, the stuck-on-a-tile ladder (frozen walk
# on, 10 deg frozen turns, box-centre move, roll side step, back-off until level, gap walk on,
# grid square-up) and the furniture filter are gone. A dog stuck on a tile gets tile_recover()
# (one straight move till level, twice per spot), then the one HANDOVER alarm.
# Unseen tile: walking on plain floor and the nose pitches up this many deg -> stop and step
# back (plan steps and Nav2 legs alike; was 8 and 5 under two flags). 0 turns it off
STEP_BACK_PITCH = float(os.environ.get('LITE3_STEP_BACK_PITCH', '6') or 0)
NAV_STEP_BACK_PITCH = STEP_BACK_PITCH
# caven 2026-11-25 card: a tile reading a first step over this is never stairs-shaped
STAIRS_SHAPED_MAX_STEP = float(os.environ.get('LITE3_STAIRS_SHAPED_MAX_STEP', '0.22') or 0.22)
STALL_PUSH = float(os.environ.get('LITE3_STALL_PUSH', '0.3') or 0.0)
# z over the start floor (m) that counts as raised (no back-off / side step, C15)
RAISED_MIN_Z = float(os.environ.get('LITE3_RAISED_MIN_Z', '0.12') or 0.12)
# the outer wall remembered on the SLAM map (on_map). LITE3_WALL_MEMORY=false turns it off
WALL_MEMORY = os.environ.get('LITE3_WALL_MEMORY', 'true').lower() not in ('false', '0', 'no')
# at one spot (0.3 m) this long (s), level or leaning: HANDOVER on /mission/state and the teleop
# bell (detect only). One alarm for every stuck case (was 60 s leaning / 150 s any). 60, not 45:
# a room scan may hold one spot up to 40 s. LITE3_STUCK_HANDOVER_S=0 turns it off
STUCK_HANDOVER_S = float(os.environ.get('LITE3_STUCK_HANDOVER_S', '60') or 0.0)
# stepped 30 deg turns on a tile are allowed rolled under this (deg, caven 2026-11-25 card)
TURN_ROLL_MAX = 15.0
# the final cell is one more cell outside the maze, past the exit gap (caven 25 Nov, real
# course). LITE3_FINAL_OUTSIDE=true or the exit step's final_outside: true (mission_auto.yaml)
# the final stop (caven 26 Nov: "stop in the final cell for 3 seconds with all four feet inside
# and clear of the frame"): held FINAL_HOLD_S still; the feet stand about FOOT_X ahead/behind
# and FOOT_Y beside the body centre, and stay FOOT_CLEAR inside the cell's frame
FINAL_HOLD_S = float(os.environ.get('LITE3_FINAL_HOLD_S', '4.0'))
FOOT_X, FOOT_Y, FOOT_CLEAR = 0.20, 0.15, 0.12
FINAL_OUTSIDE = os.environ.get('LITE3_FINAL_OUTSIDE', 'false').lower() in ('true', '1', 'yes')
# walked out with must-dos done but scans wanted: back in for them. Off since 25 Nov (caven card)
SCAN_BACK_IN = os.environ.get('LITE3_SCAN_BACK_IN', 'false').lower() in ('true', '1', 'yes')
# tile to tile (caven 2026-11-23: the trial maze has tiles side by side): a square-on walk
# from one tile into the next. LITE3_BOX_TO_BOX=false refuses it again (96ea64e/5fb367b)
BOX_TO_BOX = os.environ.get('LITE3_BOX_TO_BOX', 'true').lower() not in ('false', '0', 'no')
# up on a tile with the next cell 90 deg to the side and no straight way off: a slow sideways
# walk off (caven 2026-11-26 card). Default OFF since caven's 26 Nov 10:57Z card (A/B: no gain);
# LITE3_SIDE_WALK_OFF=true turns it on
SIDE_WALK_OFF = os.environ.get('LITE3_SIDE_WALK_OFF', 'false').lower() not in ('false', '0', 'no')
SIDE_WALK_SPEED = 0.10
# caven 26 Nov 11:10Z: on a junction tile (3+ open sides) look around first, not straight off
TURN_BACKOFF = os.environ.get('LITE3_TURN_BACKOFF', 'false').lower() not in ('0', 'false', 'off', 'no')  # ~180 deg on a tile: back off first (real dog only: robot.launch.py sets it; caven card 16:20Z)
TURN_TILT_MAX = float(os.environ.get('LITE3_TURN_TILT_MAX', '12'))  # deg: no stepped turn on a tile from here
STAIRS_FAR_FINAL = os.environ.get('LITE3_STAIRS_FAR_FINAL', 'true').lower() in ('1', 'true', 'on')
OFF_TILT_MIN_M = float(os.environ.get('LITE3_OFF_TILT_MIN_M', '0.0'))  # walk off: no tilt stop before
TALL_STAIRS_H = float(os.environ.get('LITE3_TALL_STAIRS_H', '0.70'))   # retype as stairs from
# first-step floor for the height retype (sims 0.12: E1509/B1561 phantoms at 0.08; the real dog
# 0.08 from robot.launch.py)
TALL_STAIRS_STEP_MIN = float(os.environ.get('LITE3_TALL_STAIRS_STEP_MIN', '0.12'))
# a stairs track taller than this is a wall line (sims 0.95; the real dog 1.20 from robot.launch.py,
# its handrails may read tall)
STAIRS_MAX_H = float(os.environ.get('LITE3_STAIRS_MAX_H', '0.95'))
# square-on cell walk: stop at this nose-up pitch (deg; 0 = off). Off: the same blind walk up
# the untracked stairs is how trial 2 passed in R163-R170 (B tr1598 lost the stairs at 25)
SQUARE_PITCH_STOP = float(os.environ.get('LITE3_SQUARE_PITCH_STOP', '0'))
# a needed survivor / QR seen from afar: one scan trip of up to 2 cells (pending caven's card)
# real dog (robot.launch.py sets it): no sim-made refusal vetoes the curtain or the stairs
# outright; the must-dos get 4 failed tries, not 2 (live testing 26 Nov)
MUSTDO_FIRST = os.environ.get('LITE3_MUSTDO_FIRST', 'false').lower() in ('1', 'true', 'on')
SCAN_PENDING = os.environ.get('LITE3_SCAN_PENDING', 'true').lower() in ('1', 'true', 'on')
JUNCTION_LOOK = os.environ.get('LITE3_JUNCTION_LOOK', 'true').lower() not in ('false', '0', 'no')
# at the start, the grid's origin moved so the start cell's back/side walls sit half a cell off
# (fit_start_to_walls, capped 0.30 m). LITE3_START_FIT=false: the start pose as it is
START_FIT = os.environ.get('LITE3_START_FIT', 'true').lower() not in ('false', '0', 'no')
# no Nav2 way into a cell and no tracked tile there: marked blocked from this side, no blind
# square-on walk (caven 2026-11-26 card, 6a46262). LITE3_BLOCKED_MARK=false: the square-on walk
# as before (A/B: trial 2 passes fell from ~62% to 2 of 8 with it, (1,0)'s untyped blocks)
# OFF by default since caven's 26 Nov 07:31Z card "Yes, switch it off" (A/B 3/6 each, every
# opening freeze with it on). LITE3_BLOCKED_MARK=true turns it on
BLOCKED_MARK = os.environ.get('LITE3_BLOCKED_MARK', 'false').lower() in ('true', '1', 'yes')
# up on a tile, the walk off ahead refused: tile_walk_off's straight back-off may go over the
# measured step edge behind (the tile's own edge), caven 2026-11-26 card. LITE3_EDGE_BACKOFF=false
# refuses it again. OFF by default since 26 Nov 06:40Z: the step-edge map can't tell the way down
# from a ledge up (K tr1033b t1 backed UP triangles' 21 cm ledge, tilt 24 to the end; 1 clean of 7).
# LITE3_EDGE_BACKOFF=true turns it on
EDGE_BACKOFF = os.environ.get('LITE3_EDGE_BACKOFF', 'false').lower() in ('true', '1', 'yes')
# caven 26 Nov 21:15Z card "Back out through the cloth": stuck on a tile just past the crossed
# curtain with no room either way, one slow back-off the way it came, through the cloth
CURTAIN_BACKOUT = os.environ.get('LITE3_CURTAIN_BACKOUT', 'true').lower() in ('true', '1', 'yes')
from .override import MISSION_STATE_TOPIC, OverrideListener, latched_qos
from .step_edges import edge_check, edge_check_back, edge_check_move, swept_points
from .ros_utils import lookup_roll_side, lookup_nose_pitch
from .ros_utils import lookup_xyyaw, lookup_z_tilt, lookup_side_lean, make_pose_stamped, pose_xyyaw, velocity_qos, simple_cmd_qos

ON_FAIL = ('operator', 'skip', 'stop')
NEEDS_PERSON = 'needs a person'     # crossing_manager says this when it stopped on the obstacle
NOT_PASSABLE = 'did not give way'   # crossing_manager: a curtain that wasn't one
# depth_first explore: metres of walking a must-do crossing is worth over the nearest target
# (caven 2026-11-10: the stairs and the curtain are musts, terrain cells are on-the-way points)
# curtain 3.0 (was 2.0): 514 took a terrain gateway north at 24 s with the curtain tracked
# from 18 s, went deep and never got back to it (4x6b_boards round 148)
MUST_BONUS = {'stairs': 3.0, 'curtain': 3.0}


# a crossing that lifted the body this much over the start floor was the stairs: every
# real stairs crossing in r257-r259 logged +0.15 m, terrain and curtains +0.04 m at most
STAIRS_CLIMB = 0.10


class Paused(Exception):
    """Manual override engaged in the middle of a step."""


class LastStop(BaseException):
    """The clock is nearly out with the dog in a cell on the exit wall: stop there. Not an
    Exception, so the broad "except Exception" guards inside steps do not swallow it."""


class NeedsOperator(Exception):
    """The crossing stopped part-way onto an obstacle. Retrying on our own is not safe."""


# what the dog never turns on, even in a turn cell. caven 2026-11-11: on the real course
# triangles and blocks can be turn cells; only the stairs and the curtain are always straight
# through (the curtain cell is flat floor, so only the stairs need listing)
NO_TURN_TYPES = ('stairs',)
NAV_MAX_RECOVERIES = 3


class MissionRunner(Node):

    def __init__(self):
        super().__init__('mission_runner')
        self.declare_parameter('mission_file', '')
        self.declare_parameter('config_file', '')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('cmd_vel_best_effort', False)
        self.declare_parameter('search_spin_speed', 0.3)   # rad/s
        self.declare_parameter('start_delay', 2.0)
        # Wait for Nav2 to report active before the first step (std_srvs/Trigger of the Nav2
        # lifecycle manager). Empty disables. If the service never appears (another Nav2 setup)
        # the mission starts anyway after nav2_service_wait.
        self.declare_parameter('nav2_active_service', '/lifecycle_manager_navigation/is_active')
        self.declare_parameter('nav2_service_wait', 10.0)
        self.declare_parameter('nav2_active_timeout', 180.0)
        self.declare_parameter('inspect_standoff', 1.6)
        self.declare_parameter('search_step_deg', 40.0)
        self.declare_parameter('search_dwell', 2.0)
        self.declare_parameter('explore_clearance', 1.5)   # viewpoint distance beyond the cluster edge
        self.declare_parameter('explore_max', 4)            # clusters to walk round per search
        self.declare_parameter('goto_timeout', 120.0)
        self.declare_parameter('goto_retries', 2)
        self.declare_parameter('cross_timeout', 400.0)
        self.declare_parameter('cross_retries', 1)
        self.declare_parameter('on_fail', 'operator')
        self.declare_parameter('operator_timeout', 0.0)    # 0 = wait for the operator forever
        self.declare_parameter('release_command_wait', 1.0)
        self.declare_parameter('map_topic', '/map')
        # Nav2's global costmap: frontier goals are checked against it. The SLAM map comes from
        # a scan at body height and doesn't show a 10 cm rim, so a frontier at the edge of an
        # unseen box can lie on the box itself (Gazebo: the dog stepped onto the rim in flat_slow).
        self.declare_parameter('costmap_topic', '/global_costmap/costmap')
        # The goal's own cells only: the dog's centre must not be in collision there (99 is
        # Nav2's "inscribed", 100 lethal). Frontier goals sit ~0.35 m from walls, so a wider
        # radius or a lower cost would throw out every one of them (it did in the arenas).
        self.declare_parameter('goal_clear_radius', 0.10)   # m round a goal that is checked
        self.declare_parameter('goal_max_cost', 98)         # highest costmap value (0-100) allowed
        self.declare_parameter('planner_action', 'compute_path_to_pose')
        self.declare_parameter('frontier_timeout', 45.0)   # s per frontier goal
        self.declare_parameter('frontier_clearance', 0.35)  # goal this far from walls (m)
        self.declare_parameter('frontier_min_size', 0.3)    # ignore frontiers shorter than this (m)
        self.declare_parameter('gateway_bonus', 2.0)        # prefer crossing over a frontier (m)
        self.declare_parameter('inspect_bonus', 1.0)
        # where the crossing starts lining up: crossing_manager nav_standoff. 1.1 m left the
        # dog's tail in the wall of a 1.2 m corner cell before an obstacle (grid course seed 2)
        self.declare_parameter('gateway_standoff', 0.85)
        # A full turn at the start and after each crossing. Off (caven, 2026-11-10): every turn is
        # a chance of a misstep, more so on or next to uneven terrain. The dog turns only as far
        # as it needs to: to face where it is going (face) or what it looks at.
        self.declare_parameter('explore_look_around', False)
        # caven 2026-11-11: at the start, turn round once only when two or more ways are open
        # (the LiDAR sees all round; the camera, which types obstacles, only ahead)
        self.declare_parameter('explore_start_look', False)   # 27 s full turn at the start; the 360 deg LiDAR maps the start cell anyway (caven, 2026-11-12)
        # Last resort before explore ends with goals Nav2 has no plan to: walk straight towards
        # the nearest one in this gait, over whatever low terrain is in the way (the SLAM map
        # only has walls). In a tight grid the way on is often a cell the detector never typed,
        # which Nav2 treats as a wall (Gazebo, tight grid rounds 2-6). '' turns it off.
        # (LITE3_BOX_TILES: the step-up gait, rugged General; every H-Step walk on the 3x5_real
        # trials risked a 19-20 cm box edge)
        self.declare_parameter('explore_walk_gait', step_up_gait('rug_h_step', BOX_STEP, 'terrain')
                               if BOX_TILES else 'rug_h_step')
        self.declare_parameter('explore_walk_speed',
                               float(os.environ.get('LITE3_EXPLORE_WALK_SPEED', str(STEPUP_SPEED))))
        self.declare_parameter('explore_walk_max', 6)        # walks per explore step
        # most a turn on the spot may be while the dog stands on a terrain cell (deg)
        self.declare_parameter('terrain_turn_max_deg', 30.0)
        # the stand between those 30 deg turn steps on a terrain cell, for the dog to settle
        # (caven 2026-11-21: "only turn in small bouts so the dog can stabilise itself")
        self.declare_parameter('terrain_turn_pause', 1.2)
        # stand this long on first entering each floor cell (0 = keep walking). LITE3_CELL_STOP
        # in the environment (sim A/B, caven 2026-11-21: stop at every cell for the LiDAR)
        # On by default at 2 s since caven 2026-11-21 (sim A/B r616-618, LiDAR-only: 2 s stand
        # 1/6 passes, 40 pts vs continuous 0/6, -95 pts). LITE3_CELL_STOP=0 turns it off
        self.declare_parameter('cell_stop_s', float(os.environ.get('LITE3_CELL_STOP', '2')))
        # terrain_cells: a terrain cell is a label, not a crossing (caven 2026-11-21): in plan
        # mode the dog walks centre to centre, stops on the flat before it, switches to the
        # cell's gait, walks straight to its middle in one committed move, settles, and turns
        # there in 30 deg bouts only if the route turns. No line-up, no side-entry rule.
        # OFF by default since 2026-11-22 (caven, after 3 sim A/Bs: on 11/66 vs off 16/65, off
        # more points and fewer collisions every time); LITE3_TERRAIN_CELLS=true turns it on
        self.declare_parameter('terrain_cells',
                               os.environ.get('LITE3_TERRAIN_CELLS', 'false').lower() == 'true')
        self.declare_parameter('terrain_cell_settle', 1.5)   # s standing before and after
        # planner cell costs as walking time (caven 2026-11-21): a new cell with its cell stop,
        # a visited one the same less the stop, a terrain cell (settle, walk, settle)
        self.declare_parameter('cell_new_s', 10.0)
        self.declare_parameter('terrain_cell_s', 15.0)
        # cell_centres: plan mode drives cell centre to cell centre, one cell per step, turning
        # only in a cell's middle (caven 2026-11-21: stay off the walls, incl. the inner wall
        # of U-turns). On by default (caven 2026-11-22); LITE3_CELL_CENTRES=false turns it off
        self.declare_parameter('cell_centres',
                               os.environ.get('LITE3_CELL_CENTRES', 'true').lower() == 'true')
        # 'full': the scan and look extras as tuned through set 46; 'simple': on-the-way scans
        # only (see simple_extras), the default since caven 2026-11-21. LITE3_EXTRAS in the
        # environment (sim A/B: LITE3_EXTRAS=full for the old behaviour)
        self.declare_parameter('extras', os.environ.get('LITE3_EXTRAS', 'simple'))
        # a Nav2 walk stops for settle_after_step s when the body level changes by settle_dz
        # (onto or off a terrain cell or the course base; caven 2026-11-21, the real dog flipped
        # going terrain -> room floor -> terrain without a pause)
        self.declare_parameter('settle_dz', 0.04)   # any step, whatever its size (no room = 10 cm drop assumed)
        self.declare_parameter('settle_after_step', 1.5)
        # plan mode: a terrain cell may be a corner of the route (turned in those steps), not
        # only passed straight through. Off since caven 2026-11-21 11:24 UTC (A/B r604-r606:
        # corner routes failed; LITE3_TERRAIN_CORNERS=true turns it on)
        self.declare_parameter('terrain_corner_s', 120.0)   # planner seconds a corner costs
        self.declare_parameter('terrain_corners', os.environ.get(
            'LITE3_TERRAIN_CORNERS', 'false').lower() in ('1', 'true', 'yes'))
        # confirmed tracks of these types Nav2 walks over itself (terrain_gate takes them out of
        # its costmaps, caven 2026-11-11): no stop at them, and a "gateway" over one is a Nav2
        # goal past its far edge, with the crossing manager only if that fails. [''] = none.
        self.declare_parameter('nav_through_types', ['terrain_cell', 'terrain_blocks',
                                                     'terrain_triangles', 'course_step'])
        self.declare_parameter('guard_ahead', 0.9)  # stop a frontier goal at a new track this close
        self.declare_parameter('explore_look_dwell', 1.5)
        # 'cells' (caven 2026-11-15: "it should just go"): one target at a time, the next
        # unvisited cell, kept until reached or failed twice; only the must-dos interrupt.
        # 'targets': the older ranking of every frontier, crossing and lead each step.
        # 'plan' (default since 2026-11-21: every sim since set 36 ran it, and the real dog had
        # fallen back to 'targets' with no explore_mode set): the whole route on the grid.
        # LITE3_EXPLORE_MODE in the environment sets the default (sim A/B runs)
        self.declare_parameter('explore_mode', os.environ.get('LITE3_EXPLORE_MODE', 'plan'))
        # cells mode: 'last' takes another way on before a seen curtain (caven 2026-11-15, sets
        # 18-20), 'first' crosses it as soon as it is typed (caven 2026-11-14; default since
        # 2026-11-21, as every sim ran: curtain first won 98/326 vs 75/322)
        self.declare_parameter('curtain_policy', os.environ.get('LITE3_CURTAIN_POLICY', 'first'))
        # 'zones' (caven 2026-11-23, opt-in for an A/B): the start side of a seen curtain is
        # explored first (rooms, tiles); the curtain is crossed once the time left falls to
        # what the far side needs (zones_after_s, + zones_stairs_s with the stairs not done), or
        # when nothing is left on the start side
        self.declare_parameter('zones_after_s',
                               float(os.environ.get('LITE3_ZONES_AFTER', '150')))
        self.declare_parameter('zones_stairs_s',
                               float(os.environ.get('LITE3_ZONES_STAIRS', '90')))
        # plan mode, on by default (caven 2026-11-21, A/B r601-r603 on 15/24 vs off 9/24;
        # LITE3_PLAN_COMMIT=false turns it off): hold the picked goal cell until it is reached
        # or fails; only a confirmed curtain, stairs or the exit may take over. Glimpse looks
        # only on the planned route, and no exploring again once a real exit walk has started
        self.declare_parameter('plan_commit', os.environ.get('LITE3_PLAN_COMMIT', 'true').lower()
                               in ('1', 'true', 'yes'))
        # Before ending explore: look squarely at walls with unknown space behind them that the
        # camera never faced (a curtain is a wall to SLAM; see explore.unseen_barriers).
        # explore {scan_walls: true}: before ending, face every wall the camera hasn't seen from
        # within 2 m (QR codes and scenes hang on them), at most scan_look_max looks
        self.declare_parameter('scan_look_max', 40)
        # walk_speed: the walking top speed (Nav2's vx_max, 0.40 m/s). The walk-out time budget
        # uses exit_speed_factor x walk_speed (turns, crossings and stops on the way: 0.5 gives
        # the 0.20 m/s measured in sim), so speeding the dog up changes the reserve with it
        # (caven 2026-11-21). exit_speed > 0 overrides it with a fixed m/s
        self.declare_parameter('walk_speed', float(os.environ.get('LITE3_WALK_SPEED', '0.40')))
        self.declare_parameter('exit_speed_factor', 0.5)
        self.declare_parameter('exit_speed', 0.0)           # m/s, 0 = walk_speed x factor
        # booklet v5 (2026-11-14): the run ends in the final cell (the drone launch area, its
        # wall towards the drone target left out). Stop in it facing out, +10 for the stop
        self.declare_parameter('exit_final_cell', True)
        # exit_far_wall: only take a way out through the far wall (the one the dog faces at the
        # start). Off by default (caven 2026-11-21: the exit can be in any outer wall, even
        # behind the start). Turn it on (LITE3_EXIT_FAR_WALL=true) if the course on the day
        # has its final cell in the far wall
        self.declare_parameter('exit_far_wall',
                               os.environ.get('LITE3_EXIT_FAR_WALL', 'false').lower() == 'true')
        self.declare_parameter('exit_by_cells',
                               os.environ.get('LITE3_EXIT_BY_CELLS', 'true').lower() == 'true')
        self.declare_parameter('exit_margin', 20.0)         # s kept back on top of the walk (caven 2026-11-21: 20, was 60)
        self.declare_parameter('clock_cross_max', 60.0)     # s per crossing on the clock (a good one takes 25-45 s; round 6 seed 9 lost 2 x 90 s)
        self.declare_parameter('look_spare', 40.0)          # s spare needed for wall looks
        # one time budget for looks at stairs/unknown leads past the curtain with the stairs
        # still to find (caven 2026-11-21: replaces the per-lead look caps). After it, the
        # dog walks unvisited cells; walking into a cell types the stairs anyway
        self.declare_parameter('lead_look_budget', 30.0)
        # scan stops (caven 2026-11-12): a QR code, survivor or room counts only once the dog
        # has walked up to it and held still square on for scan_hold s, saying it is sending
        # the image to the VLM server. Only the convenient ones: scan spot within scan_detour m.
        self.declare_parameter('scan_hold', 3.0)
        self.declare_parameter('scan_detour', 1.2)          # m, straight line to the scan spot (2.0 cost 30-45 s a run, 4x6c r130-131)
        self.declare_parameter('scan_spare', 0.0)           # s on top of the exit reserve (caven 2026-11-21: 0, was 60)
        self.declare_parameter('scan_budget', 40.0)         # s of scan detours per run at most
        # booklet v5 (2026-11-14): one group id for the VLM and the scoring server, 1.02 m
        # between cell centres, results POSTed to report_url ('' = don't send: the sim).
        # mission_hints: the mission sheet, typed in before the run, e.g.
        # 'M01=clinic:medical_kit M02=:high_voltage M03=kitchen' (location_report.parse_hints)
        self.declare_parameter('team_id', 'group14_a141')
        self.declare_parameter('report_cell', 1.02)         # m, arena cell pitch for the report
        self.declare_parameter('report_url', '')
        self.declare_parameter('mission_hints', '')
        self.declare_parameter('wall_look_max', 10)         # at most this many looks per explore
        self.declare_parameter('wall_look_dist', 1.5)       # m in front of the wall
        self.declare_parameter('wall_look_dwell', 2.5)      # s looking
        # s holding still facing a wall piece on a scan: a QR decode on the dog or a photo for
        # the VLM (Lab 6: answers in 3-8 s, they come back while the dog walks on); the sim
        # scorer counts an objective only after 3 s held (practice.DWELL)
        self.declare_parameter('scan_dwell', 3.5)
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        with open(gp('mission_file')) as f:
            mission = yaml.safe_load(f)
        self.steps = mission['steps']
        # a time limit for the whole mission (the 5-minute challenge course): explore keeps
        # back enough of it to walk out, the clock starts at the first step
        self.time_limit = mission.get('time_limit')
        self.mission_t0 = None
        self._clock_state = {}          # exit_reserve's cache outside explore
        self.config = load_config(gp('config_file'))
        self.floor_z = None             # base_link height on the floor (first look)
        self.frame = gp('global_frame')
        self.robot_frame = gp('robot_frame')
        self.spin_speed = gp('search_spin_speed')
        self.start_delay = gp('start_delay')
        self.inspect_standoff = gp('inspect_standoff')
        self.search_step_deg = gp('search_step_deg')
        self.search_dwell = gp('search_dwell')
        self.explore_clearance = gp('explore_clearance')
        self.explore_max = gp('explore_max')
        self.goto_timeout = gp('goto_timeout')
        self.goto_retries = gp('goto_retries')
        self.cross_timeout = gp('cross_timeout')
        self.cross_retries = gp('cross_retries')
        self.on_fail = mission.get('on_fail', gp('on_fail'))
        self.wait_for_start = bool(mission.get('wait_for_start', False))
        self.operator_timeout = gp('operator_timeout')
        self.release_command_wait = gp('release_command_wait')
        # a step that raises an unexpected exception (a bug) runs again this many times
        # before it counts as failed (then on_fail decides)
        self.declare_parameter('crash_retries', 3)
        self.crash_retries = int(gp('crash_retries'))
        if self.on_fail not in ON_FAIL:
            raise ValueError(f'on_fail must be one of {ON_FAIL}')
        cb = ReentrantCallbackGroup()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=cb)
        self.cross = ActionClient(self, CrossObstacle, 'cross_obstacle', callback_group=cb)
        self.nav_through = set(self.get_parameter('nav_through_types').value) - {''}
        self.crossed_pub = self.create_publisher(UInt32, '/obstacle_crossed', 10)
        self.cmd_pub = self.create_publisher(Twist, gp('cmd_vel_topic'),
                                             velocity_qos(gp('cmd_vel_best_effort')))
        self.simple_pub = self.create_publisher(MotionSimpleCMD, '/simple_cmd', simple_cmd_qos())
        # the last gait sent by anyone (ours, the crossing manager's): a walk in the gait the
        # dog is already in sends nothing. 546 r515 D failed on "gait switch to rug_h_step
        # while moving", 8 switches all rug_h_step -> rug_h_step from straight walks
        self.last_gait_code = None
        self.create_subscription(MotionSimpleCMD, '/simple_cmd', self.on_simple_seen,
                                 simple_cmd_qos())
        self.state_pub = self.create_publisher(String, MISSION_STATE_TOPIC, latched_qos())
        # depth snapshot mode (obstacle_detector snapshot_topic): one depth look per cell stop
        self.snapshot_pub = self.create_publisher(Float32, '/lite3_nav/depth_snapshot', 10)
        # the course grid for the crossing manager (curtain entries onto their cell's middle)
        self.grid_pub = self.create_publisher(String, '/mission/grid', latched_qos())
        # tracks written off as walls (2+ crossings with no rise): crossing_manager no longer
        # refuses a line-up spot for standing on one (I tr308 t1)
        self.written_off_pub = self.create_publisher(String, '/mission/written_off',
                                                     latched_qos())
        self.obstacles = None
        self._hint_lock = threading.RLock()
        self.create_subscription(ObstacleArray, '/obstacles', self.on_obstacles, 10,
                                 callback_group=cb)
        self.unexplored = None
        self.explored_ids = set()
        self.create_subscription(ObstacleArray, '/obstacles/unexplored',
                                 lambda m: setattr(self, 'unexplored', m), 10, callback_group=cb)
        self.manager_state = ''
        self.create_subscription(String, '/crossing_manager/state',
                                 lambda m: setattr(self, 'manager_state', m.data), 10,
                                 callback_group=cb)
        self.override = OverrideListener(self, cb, on_mark=self.on_operator_mark)
        self.map = None
        self.create_subscription(
            OccupancyGrid, gp('map_topic'), self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE), callback_group=cb)
        self.costmap = None
        self.create_subscription(
            OccupancyGrid, gp('costmap_topic'), lambda m: setattr(self, 'costmap', m),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE), callback_group=cb)
        self.planner = (ActionClient(self, ComputePathToPose, gp('planner_action'),
                                     callback_group=cb) if ComputePathToPose else None)
        self.views = []            # (x, y, yaw) the dog has been at: what the camera has faced
        # QR codes / survivors / rooms the camera has seen ({id: dict}), and the scanned ones
        self.items, self.scanned, self.scan_tries = {}, set(), {}
        self.items_seen_t, self.items_now = 0.0, []
        # SLAM delocalisation (lite3_navigation loc_guard): stand still a moment
        self.declare_parameter('loc_settle', 3.0)
        self.loc_jump = None
        self.create_subscription(String, '/localization/jump', self.on_loc_jump, 10,
                                 callback_group=cb)
        self.create_subscription(String, '/objectives/seen', self.on_items, 10,
                                 callback_group=cb)
        # rooms from the LiDAR alone (obstacle_detector, rooms.py): never entered; looked into
        # from the corridor cell in front (caven 2026-11-21: square up facing the room, a photo
        # straight in and one 30 deg each side, then walk on). room_photos: on by default (caven 2026-11-21)
        self.lidar_rooms = []
        self.declare_parameter('room_photos', os.environ.get('LITE3_ROOM_PHOTOS', 'true'))
        self.create_subscription(String, '/lite3_nav/rooms', self.on_lidar_rooms, 10,
                                 callback_group=cb)
        # measured step edges round the dog (obstacle_detector, step_edges.py): no back-off or
        # side step near one (caven 2026-11-22, box_one test). LITE3_EDGE_GUARD=false: off
        self.step_edges = None
        self.step_edges_t = 0.0
        self.edge_guard_on = os.environ.get('LITE3_EDGE_GUARD', 'true').lower() not in \
            ('0', 'false', 'no', 'off')
        self.create_subscription(OccupancyGrid, '/lite3_nav/step_edges', self.on_step_edges, 10,
                                 callback_group=cb)
        self.scan_pub = self.create_publisher(String, '/mission/scan', 10)
        self.report_pub = self.create_publisher(String, '/mission/location_report', 10)
        self.tasks = location_report.TaskReporter(
            self.get_parameter('report_url').value, self.get_parameter('team_id').value,
            self.get_parameter('mission_hints').value, log=self.get_logger().info)
        # the camera image for SCENE (scene.py, docs/SCENE_FUNCTION.md); '' = none
        self.declare_parameter('scene_image_topic', '/camera/color/image_raw')
        self.scene_image = None
        if self.get_parameter('scene_image_topic').value:
            try:
                # on the dog: .../compressed (JPEG); sim: raw. Only while a photo is wanted
                # (a scene photo or QR read): see camera_feed
                from .camera_feed import CameraFeed
                self.camera = CameraFeed(self, self.get_parameter('scene_image_topic').value,
                                         cb)
            except ImportError:
                pass
        # scene_agnes (scene_reader 'agnes', robot.launch.py scene:=true): Agnes's node judges
        # every view and reports M01-M05 itself; the mission asks it to judge room photos first
        # and waits for the answer (caven 2026-11-21: wait for the VLM, cap ~8 s)
        self.scene_judged, self.scene_status = [], None
        if not self.has_parameter('scene_reader'):
            self.declare_parameter('scene_reader', 'none')
        if self.get_parameter('scene_reader').value == 'agnes':
            from rclpy import qos as _qos
            self.scene_look_pub = self.create_publisher(String, '/scene/look', 10)
            self.create_subscription(String, '/scene/judged', self.on_scene_judged, 20,
                                     callback_group=cb)
            self.create_subscription(
                String, '/scene/status', self.on_scene_status,
                _qos.QoSProfile(depth=1, durability=_qos.DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=_qos.ReliabilityPolicy.RELIABLE), callback_group=cb)
        self.create_timer(0.5, self.record_view, callback_group=cb)
        self.create_timer(0.25, self.climb_watch, callback_group=cb)
        self.start_pose = None
        self.exits = []            # frontier goals outside the arena bounds (the way out)
        self.bounds = None
        self.done = False
        self.success = False
        self.skipped = []

    def log(self, s):
        self.get_logger().info(s)

    def decision(self, frm, to, why, straight=None):
        """One line per decision (caven 2026-11-21), grep-able as DECISION, so the time each
        rule costs in a run can be measured: 'DECISION 123.4 s cell (3,2) -> (3,3): nearest
        unvisited, straight'."""
        t0 = getattr(self, 'mission_t0', None)
        t = f'{time.monotonic() - t0:.1f} s ' if t0 else ''
        how = '' if straight is None else (', straight' if straight else ', turn')
        self.log(f'DECISION {t}{frm} -> {to}: {why}{how}')

    def climb_watch(self):
        """caven 26 Nov 11:28Z card "Yes, rise + next cell": any walk (plan step, square-on
        walk, crossing) that rises 0.12 m+ over the start floor and comes down again in another
        cell gives the stairs credit once a stairs or stairs-shaped track lies on its path,
        even one tracked later. E tr1233 / tr1196 / tr1165, B tr1230 t2: over the stairs on a
        plan step, the scorer's stairs yes, no credit, back for them and stuck."""
        try:
            MissionRunner._climb_watch(self)
        except Exception as e:      # noqa: BLE001 - a watcher: never take the node down
            self.get_logger().warn(f'climb watch: {e!r}', throttle_duration_sec=30.0)

    def _climb_watch(self):
        if 'stairs' in getattr(self, 'crossed_types', set()) or \
                getattr(self, 'floor_z', None) is None or getattr(self, 'cells', None) is None:
            return
        zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if zt is None or robot is None:
            return
        rise = zt[0] - self.floor_z
        c = self.cells.of(robot[0], robot[1])
        segs = self.__dict__.setdefault('climb_segs', [])
        cl = getattr(self, '_climb', None)
        if rise < 0.05:
            if cl is not None and cl['high'] and c is not None and c != cl['cell']:
                segs.append((cl['xy'], (robot[0], robot[1]), cl['top'], cl['top_xy']))
                self.log(f'climb: rose {cl["top"]:+.2f} m from {cl["cell"]} and came down in '
                         f'{c}: a stairs crossing if a stairs track lies on that path')
            self._climb = {'cell': c, 'xy': (robot[0], robot[1]), 'high': False, 'top': 0.0,
                           'top_xy': (robot[0], robot[1])}
        elif cl is not None:
            if rise > cl['top']:
                cl['top'], cl['top_xy'] = rise, (robot[0], robot[1])
            if rise >= 0.12:
                cl['high'] = True
        if not segs:
            return
        for o in (self.obstacles.obstacles if getattr(self, 'obstacles', None) else []):
            h_o = float(getattr(o, 'max_height', 0.0) or 0.0)
            # (or any tile-like track 0.70 m+ tall up to 1.6 m wide: H tr1441 t2, the real
            # stairs as terrain_triangles 25 h 0.70 w 1.39 step 0.09, climbed +0.13, no credit)
            tall_ = o.type not in ('curtain', 'curtain?') and 0.70 <= h_o <= 0.95 and \
                float(getattr(o, 'face_width', 0.0) or 0.0) <= 1.6
            if not getattr(o, 'confirmed', False) or not (
                    o.type == 'stairs' or tall_ or (o.type not in ('curtain', 'curtain?') and
                                                    self.stairs_shaped_crossing(o) and
                                                    h_o >= 0.60)):
                continue
            tx, ty, tyaw = pose_xyyaw(o.entry_pose)
            ct, st = math.cos(tyaw), math.sin(tyaw)
            depth = max(float(o.depth), 0.9)
            w = max(float(o.face_width), 0.6) / 2 + 0.1
            for a, b, top, txy in segs:
                # the highest point of the climb must be on the track itself (G tr1280, D tr1295:
                # the start blocks' +0.18 rise was credited to a low track next to the path)
                al = ct * (txy[0] - tx) + st * (txy[1] - ty)
                ac = -st * (txy[0] - tx) + ct * (txy[1] - ty)
                # and the walk went over it end to end: up before its near edge, down past its
                # far edge (J real_711 on R144: (2.5,2.8)->(2.5,3.8) along stairs at (2.55,3.32)
                # rose +0.13, part way up and back, credited)
                al_a = ct * (a[0] - tx) + st * (a[1] - ty)
                al_b = ct * (b[0] - tx) + st * (b[1] - ty)
                # (no rise floor over 0.12: sim stairs climbs rise only +0.13-0.15 at the body)
                # (either way over: the stairs tracked from their far side later, H tr1400/1401
                # walked them west from (4,0) before stairs 24/26 were tracked from the east)
                d_ = float(o.depth) - 0.15
                # (and along the climb axis, within 35 deg: J tr1455 real_717, a walk
                # (1.2,2.7)->(2.4,2.4) across terrain_cell 26 credited as the stairs)
                wl_ = math.hypot(b[0] - a[0], b[1] - a[1])
                along_ = wl_ > 0.3 and abs(ct * (b[0] - a[0]) + st * (b[1] - a[1])) >= \
                    math.cos(math.radians(35.0)) * wl_
                if along_ and -0.15 <= al <= depth + 0.15 and abs(ac) <= w and (
                        (al_a <= 0.15 and al_b >= d_) or (al_b <= 0.15 and al_a >= d_)):
                    self.log(f'climb: the walk ({a[0]:.1f},{a[1]:.1f})->({b[0]:.1f},{b[1]:.1f}) '
                             f'rose {top:+.2f} m over {o.type} {o.id}: the stairs are done '
                             '(caven 26 Nov card)')
                    self.__dict__.setdefault('crossed_types', set()).add('stairs')
                    self.stairs_credit_xy = (tx, ty)
                    self.stairs_credit_pose = (tx, ty, tyaw, max(float(o.depth), 0.95))
                    self.stairs_credit_id = o.id
                    return

    def record_view(self):
        p = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if p is None:
            return
        self.track_walk_out(p)
        self.stuck_watch(p)
        zt_r = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
        if zt_r is not None:
            self.__dict__.setdefault('tilt_hist', collections.deque(maxlen=40)).append(
                (time.monotonic(), p[0], p[1], zt_r[1]))
        tr = self.__dict__.setdefault('walk_trail', [])
        if not tr:
            # the whole body's footprint where it stands first (the start)
            hl = self.config.robot_length / 2
            for k in range(-int(hl / 0.1), int(hl / 0.1) + 1):
                for w_ in (-0.12, 0.0, 0.12):
                    tr.append((p[0] + k * 0.1 * math.cos(p[2]) - w_ * math.sin(p[2]),
                               p[1] + k * 0.1 * math.sin(p[2]) + w_ * math.cos(p[2])))
        if not tr or math.hypot(p[0] - tr[-1][0], p[1] - tr[-1][1]) >= 0.1:
            tr.append((p[0], p[1]))
            if len(tr) > 3000:
                del tr[:1000]
        cells = getattr(self, 'cells', None)
        if cells is not None and not getattr(self, 'crossing', False):
            # a plain walk through the curtain's cloth counts too: 540 r492 E walked through
            # it "into cell (3,3)" at 285 s and never logged it crossed
            c_now = cells.of(p[0], p[1])
            last = getattr(self, 'cell_change_pose', None)
            if c_now is not None and (last is None or cells.of(last[0], last[1]) != c_now):
                if last is not None and not self.done_curtain() and \
                        self.walked_through_curtain(last, p, firm=True):
                    self.__dict__.setdefault('crossed_types', set()).add('curtain')
                self.cell_change_pose = p
        if cells is not None and BOX_TILES and \
                cells.of(p[0], p[1]) not in (None, cells.current) and self.leaning_steep(10.0):
            # leaning 10+ deg (half over a box edge): the body point in a new cell is not a
            # visit yet. Real dog 25 Nov box_one (blocks): the step down froze with the hind
            # legs on the blocks at 22-26 deg, (2, 0) counted as visited, MISSION COMPLETE
            pass
        elif cells is not None and cells.visit(p[0], p[1]):
            # every cell walked through counts, crossings included: from the explore loop only
            # 545 stayed "in" its start cell for 140 s while it crossed two (r185)
            self.new_cell = cells.current
            self.__dict__.setdefault('cell_first_t', {})[cells.current] = time.monotonic()
            self.log(f'explore: new cell {cells.current} ({len(cells.first)} visited)')
        if self.views:
            x, y, yaw = self.views[-1]
            dyaw = abs(math.atan2(math.sin(p[2] - yaw), math.cos(p[2] - yaw)))
            if math.hypot(p[0] - x, p[1] - y) < 0.15 and dyaw < math.radians(10.0):
                return
        self.views.append(p)

    def on_items(self, m):
        """What the camera's recogniser sees now (objective_camera in the sim): put each item
        in the map frame with the current pose and keep a running average."""
        try:
            seen = json.loads(m.data)
        except ValueError:
            return
        p = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if p is None:
            return
        self.items_now, self.items_seen_t = seen, time.monotonic()
        cx, cy = p[0] + 0.25 * math.cos(p[2]), p[1] + 0.25 * math.sin(p[2])
        for it in seen:
            b = p[2] + math.radians(it['bearing_deg'])
            x, y = cx + it['range'] * math.cos(b), cy + it['range'] * math.sin(b)
            f = p[2] + math.radians(it['face_deg'])
            k = it['id']
            o = self.items.get(k)
            if o is None:
                self.items[k] = dict(id=k, type=it['type'], name=it['name'], x=x, y=y,
                                     face=f, n=1)
                self.log(f'seen {it["name"]} ({it["type"]}) at ({x:.1f},{y:.1f}), '
                         f'{it["range"]:.1f} m off')
            else:
                # close looks count more: from 3.5 m a drifting pose put QR-3 0.6 m off and the
                # scan faced the wrong spot (4x6c round 130 seed 511)
                n = min(o['n'], 9 if it['range'] > 2.0 else 2)
                o['x'] = (o['x'] * n + x) / (n + 1)
                o['y'] = (o['y'] * n + y) / (n + 1)
                o['n'] += 1

    def item_live(self, k):
        if time.monotonic() - self.items_seen_t > 1.5:
            return None
        return next((it for it in self.items_now if it['id'] == k), None)

    def item_in_view(self, k, max_bearing=25.0, max_range=1.9, max_incidence=55.0):
        """Item k in the camera's view now: near the middle, close, and square enough on
        (incidence: the panel's facing against the line back to the camera)."""
        it = self.item_live(k)
        if it is None:
            return False
        inc = abs((it['face_deg'] - it['bearing_deg'] - 180.0 + 180.0) % 360.0 - 180.0)
        return abs(it['bearing_deg']) <= max_bearing and it['range'] <= max_range and \
            inc <= max_incidence

    def scan_spot(self, o):
        """Where to stand to scan item o: a metre or so out from its wall, square on (a little
        to the side if that is not free floor). (x, y, yaw) or None."""
        # up to 40 deg off square: a QR code or survivor on a room's side wall (1-1.1 m rooms)
        # has no free spot a metre straight out, only from the room's open end at an angle
        # (r186-187: rooms scanned, the QR codes and survivors beside them never)
        for da in (0.0, 0.35, -0.35, 0.7, -0.7):
            a = o['face'] + da
            # (a QR code within 0.8 m first, never past 1.0: it decodes at ~0.8 m. H tr1532/
            # 1533/1542/1543, L1491/1501/1528: QR-1's spots 1.4 m off, out of reach, never read)
            for d in ((0.8, 0.6, 1.0) if str(o.get('type', '')) == 'qr_code'
                      else (1.0, 1.3, 0.8, 0.6)):
                x, y = o['x'] + d * math.cos(a), o['y'] + d * math.sin(a)
                if any(math.hypot(x - fx, y - fy) < 0.3 for fx, fy in
                       getattr(self, 'scan_spot_failed', {}).get(o.get('id'), ())):
                    continue
                if self.known_free(x, y) and self.goal_clear(x, y) and \
                        self.in_sight(x, y, o['x'], o['y']):
                    return x, y, a + math.pi
        return None

    def scan_wanted(self, o):
        """Does a scan of item o still pay (booklet v5)? Only the five missions score: the rooms
        whose type the mission text names (M01 object, M02 hazard), two survivors (M03, M05)
        and one QR message (M04). With no missions given, everything does."""
        m = getattr(self, 'missions', None)
        if not m:
            return True
        t = str(o['type'])
        done = [str(self.items[k]['type']) for k in self.scanned if k in self.items]
        if t.startswith('room_'):
            want = list(m.get('rooms', []))
            for d in done:
                if d in want:
                    want.remove(d)
            return t in want
        if t == 'survivor':
            return done.count('survivor') < int(m.get('survivors', 2))
        if t == 'qr_code':
            return done.count('qr_code') < int(m.get('qr', 1))
        return True

    def on_scene_judged(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        d['rx'] = time.monotonic()
        self.scene_judged = (self.scene_judged + [d])[-20:]

    def on_scene_status(self, m):
        try:
            st = json.loads(m.data)
        except ValueError:
            return
        tasks = st.get('tasks') or {}
        # reported = the server took it (practice/competition), or a dry run would have sent it
        done = sorted(t for t, d in tasks.items()
                      if d.get('payload') and d.get('status') not in ('rejected', 'error'))
        if done != (self.scene_status or {}).get('done'):
            self.log(f'scene: tasks reported {done or "none"} (brain {st.get("brain")})')
        self.scene_status = {'done': done, 'brain': st.get('brain')}
        # the cells scene_agnes has decided are rooms (kitchen, ...): never walked into. Real
        # dog 25 Nov flat_rooms trial 2: "ROOM none -> kitchen (cell [2.04, 0.0])", but "room
        # cells: []" all run and explore walked (3, 1)
        rooms = set()
        for k, v in (st.get('cells') or {}).items():
            r = (v or {}).get('room')
            if r in (None, '', 'none'):
                continue
            try:
                x_, y_ = (float(t) for t in k.split(','))
            except ValueError:
                continue
            rooms.add((x_, y_))
        if rooms != getattr(self, 'scene_room_xy', set()):
            self.log(f'scene: room cells at {sorted(rooms)}')
        self.scene_room_xy = rooms

    def scene_late_answers(self):
        """Answers that came after their wait ran out (a slow queue, not a lost wire). One to a
        dead-end or room photo still decides that cell: a room named -> a room cell, never
        walked in; no room -> clear. Real dog 26 Nov full8: (2, 2) "cleaning_room" 11.3 s and
        (0, 0) "kitchen" 11.9 s after asking, both walked into later."""
        asked = self.__dict__.setdefault('scene_looks_asked', {})
        for d in list(getattr(self, 'scene_judged', None) or []):
            k = d.get('look')
            if k not in asked or asked[k] is None:
                continue
            self.log(f'scene: late answer to "{k}", {d["rx"] - asked[k]:.1f} s after asking: '
                     f'{d.get("scene_type")}' + (f' ({d["error"]})' if d.get('error') else ''))
            asked[k] = None
            m_ = re.match(r'(?:dead end|room) \((\d+), (\d+)\)', str(k))
            if not m_ or d.get('error') or d.get('brain') == 'none':
                continue
            c_ = (int(m_.group(1)), int(m_.group(2)))
            st_ = str(d.get('scene_type') or 'none').strip().lower()
            if st_ not in ('', 'none', 'null', 'corridor', 'empty'):
                self.__dict__.setdefault('look_room_cells', set()).add(c_)
                self.log(f'scene: {c_} is a room ({st_}, a late answer): never walked into')
            elif str(k).startswith('dead end'):
                self.__dict__.setdefault('dead_end_clear', set()).add(c_)

    def scene_look(self, why, wait=8.0):
        """Ask scene_agnes to judge the view in front of the dog now; with wait > 0, stand
        still until its answer (or wait s). The answer dict, or None."""
        pub = getattr(self, 'scene_look_pub', None)
        if pub is None:
            return None
        asked = self.__dict__.setdefault('scene_looks_asked', {})
        MissionRunner.scene_late_answers(self)
        lid = f'{why} {time.monotonic():.1f}'
        asked[lid] = time.monotonic()
        pub.publish(String(data=json.dumps({'id': lid})))
        if wait <= 0:
            return None
        t0 = time.monotonic()
        self.log(f'scene: {why}: photo to the VLM, waiting for its answer (cap {wait:.0f} s)')
        while time.monotonic() - t0 < wait:
            for d in list(self.scene_judged):
                if d.get('look') == lid:
                    asked[lid] = None
                    self.log(f'scene: {why}: answer in {time.monotonic() - t0:.1f} s: '
                             f'{d.get("scene_type")} objects {d.get("objects")} hazard '
                             f'{d.get("hazard")} survivor {d.get("survivor")}'
                             + (f' ({d["error"]})' if d.get('error') else '')
                             + (' (no VLM)' if d.get('brain') == 'none' else ''))
                    return d
            self.stop()
            time.sleep(0.1)
        self.log(f'scene: {why}: no answer in {wait:.0f} s, walking on')
        return None

    def scene_tasks_done(self):
        """scene_agnes has reported all five missions: further rooms score nothing."""
        st = getattr(self, 'scene_status', None)
        return bool(st) and len(st.get('done') or []) >= 5

    def missions_done(self):
        """Every mission's item scanned: no more room visits."""
        if self.scene_tasks_done():
            return True
        m = getattr(self, 'missions', None)
        if not m:
            return False
        return not any(self.scan_wanted({'type': t}) for t in
                       list(m.get('rooms', [])) + ['survivor', 'qr_code'])

    def scan_convenient(self, robot, max_d=None, types=None, budget=True, room_cap=None,
                        cells_max=1):
        """Scan the nearest item seen and not yet scanned whose scan spot is within
        scan_detour m (caven 2026-11-12: rush out, but stop for those along the way). True if
        it tried one."""
        max_d = self.get_parameter('scan_detour').value if max_d is None else max_d
        # (caven 2026-11-21: no run-wide scan budget, no 30 s cooldown, one try per item; the
        # rules kept are the 1.2 m detour, spare time and the 40 s per room)
        best = None
        again_ = self.__dict__.setdefault('scan_again', set())
        both_done_ = self.done_type('stairs') and self.done_curtain()
        for k, o in list(self.items.items()):  # the scene callback adds to it (r353 J crash)
            # (one second try after a failed one, before the stairs and curtain are both done:
            # caven 26 Nov 21:50Z card "Yes, once, with spare time"; G tr1641 t2 QR-1)
            if k in self.scanned or (self.scan_tries.get(k, 0) >= 1 and
                                     not (k in again_ and not both_done_ and
                                          self.scan_tries.get(k, 0) < 2)):
                continue
            if types is not None and not str(o['type']).startswith(types):
                continue
            if not self.scan_wanted(o):
                continue
            sp = self.scan_spot(o)
            dd = math.hypot(o['x'] - robot[0], o['y'] - robot[1])
            if sp is None and 0.5 <= dd <= 1.8 and \
                    self.in_sight(robot[0], robot[1], o['x'], o['y']):
                # no free spot in front of it (a side wall in a 1 m room): scan from where the
                # dog stands. 540 saw QR-2 0.4-1.6 m off and never tried (r188)
                sp = (robot[0], robot[1], math.atan2(o['y'] - robot[1], o['x'] - robot[0]))
            elif sp is None and 0.15 < dd < 0.5:
                # right beside it, too close for the camera: back off along the line to 0.9 m.
                # 549 passed Room-5 at 0.5 m and QR-2 at 0.4 m with no scan (r198)
                ux, uy = (robot[0] - o['x']) / dd, (robot[1] - o['y']) / dd
                bx, by = o['x'] + 0.9 * ux, o['y'] + 0.9 * uy
                if self.goal_clear(bx, by):
                    sp = (bx, by, math.atan2(-uy, -ux))
            if sp is None:
                continue
            cm = getattr(self, 'cells', None)
            if cm is not None and self.done_type('stairs') and self.done_curtain() and \
                    cm.of(sp[0], sp[1]) != cm.of(robot[0], robot[1]):
                # caven 26 Nov 18:27Z card: stairs and curtain done, scans from the dog's own
                # cell only. J tr1487 real_719, G1465, E1475: in the final cell, a scan of
                # Room-3 from (2.6,3.3) walked it out and it never came back
                continue
            # (no "not out of the curtain line-up cell" or "not off the planned route" rules:
            # caven 2026-11-21)
            if self.simple_extras() and cm is not None:
                # simple extras: a scan spot in the dog's cell or one next to it only (never
                # a detour of more than a cell), each item once
                rc, sc_ = cm.of(robot[0], robot[1]), cm.of(sp[0], sp[1])
                if rc is None or sc_ is None or \
                        abs(rc[0] - sc_[0]) + abs(rc[1] - sc_[1]) > cells_max \
                        or (self.scan_tries.get(k, 0) >= 1 and k not in again_):
                    continue
            if room_cap is not None and getattr(self, 'cells', None) is not None and \
                    self.__dict__.setdefault('room_scan_s', {}).get(
                        self.cells.of(sp[0], sp[1]), 0.0) >= room_cap:
                continue
            d = math.hypot(sp[0] - robot[0], sp[1] - robot[1])
            if d <= max_d and (best is None or d < best[0]):
                best = (d, o, sp)
        if best is None:
            return False
        _, o, (sx, sy, syaw) = best
        k = o['id']
        if k in again_:
            again_.discard(k)       # the second try: the last one
            self.scan_tries[k] = 2
        else:
            self.scan_tries[k] = self.scan_tries.get(k, 0) + 1
        second_ = self.scan_tries[k] >= 2
        near = math.hypot(sx - robot[0], sy - robot[1]) <= 0.3
        L = None if near else self.plan_length(sx, sy)
        if not near and (L is None or L > max_d + 1.0):
            self.log(f'scan: {o["name"]} scan spot ({sx:.1f},{sy:.1f}): ' +
                     ('no Nav2 plan' if L is None else f'{L:.1f} m by Nav2') + ': not on the way')
            return True
        t_scan = time.monotonic()
        self.log(f'scan: going to scan {o["name"]} ({o["type"]}) from ({sx:.1f},{sy:.1f})')
        self.set_state(f'SCAN:{o["name"]}')
        if math.hypot(sx - robot[0], sy - robot[1]) > 0.25 and \
                not self.goto(sx, sy, math.degrees(syaw), timeout=8.0):
            p = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if p is None or math.hypot(sx - p[0], sy - p[1]) > 0.35 or \
                    not self.item_in_view(k, max_bearing=60.0):
                # Nav2 didn't get there: turning on the spot after it cost 19 s and found
                # nothing square on (4x6w round 137 seed 510)
                # one more try later from another spot (the first one failed is skipped):
                # 547's QR-1 spot (0.4,1.2) in the medical room was out of reach in 17 of 20
                # runs, while a spot at an angle from the start cell is open floor
                bad = self.__dict__.setdefault('scan_spot_failed', {}).setdefault(k, [])
                bad.append((sx, sy))
                self.scan_cooldown = (robot[0], robot[1], time.monotonic())
                self.log(f'scan: {o["name"]}: could not reach the scan spot: no scan' +
                         (', another spot later' if len(bad) < 2 else ''))
                self.scan_tries[k] = 1 if len(bad) < 2 and not second_ else 2
                if self.scan_tries[k] == 1:
                    again_.add(k)
                self.note_scan_time(sx, sy, t_scan)
                return True
        self.face(o['x'], o['y'], min_deg=8.0, dwell=0.5)
        it = self.item_live(k)
        if it is not None and abs(it['bearing_deg']) > 8.0:
            # aim at where the camera sees it now, not at the map estimate
            p = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if p is not None:
                b = p[2] + math.radians(it['bearing_deg'])
                self.face(p[0] + math.cos(b), p[1] + math.sin(b), min_deg=8.0, dwell=0.5)
        if not self.do_scan(o):
            # one go per item: a second try from the same wrong side cost 21 s (4x6c round
            # 130 seed 515)
            # but one retry after a "not square in view": the spot came from a far, rough
            # estimate (543 r300: Survivor-2 seen from 2.9 m, 0.4 m off, never tried again;
            # r302 scanned it, M05). The next try plans a new spot from the refined estimate
            rt = self.__dict__.setdefault('scan_retried', set())
            if k not in rt and not second_:
                rt.add(k)
                self.scan_tries[k] = 1
                again_.add(k)
                self.log(f'scan: {o["name"]}: one more try later from a new spot')
            else:
                self.scan_tries[k] = 2
        self.note_scan_time(sx, sy, t_scan)
        return True

    def simple_extras(self):
        """extras 'simple' (caven 2026-11-21: simpler decisions, keep moving): items scanned
        only from the dog's cell or the next one, once each; no stairs look-rounds, room wall
        looks, cell glances or wall scans before the exit."""
        return self.get_parameter('extras').value == 'simple'

    def same_cell(self, a, b):
        """a and b in the same course cell (within 1 m without a cell map): a failed try is
        retried only from a different cell (caven 2026-11-21)."""
        cells = getattr(self, 'cells', None)
        if cells is not None:
            ca, cb = cells.of(a[0], a[1]), cells.of(b[0], b[1])
            if ca is not None and cb is not None:
                return ca == cb
        return math.hypot(a[0] - b[0], a[1] - b[1]) < 1.0

    def lead_look_phase(self):
        """Past the curtain with the stairs still to find: the lead look budget applies."""
        return self.done_curtain() and not self.done_type('stairs')

    def lead_looks_left(self):
        """True while looks at stairs/unknown leads are allowed: always before the curtain,
        past it while lead_look_budget s of looks are not used up."""
        if not self.lead_look_phase():
            return True
        try:
            budget = float(self.get_parameter('lead_look_budget').value)
        except Exception:
            budget = 30.0
        return getattr(self, 'lead_look_spent', 0.0) < budget

    @staticmethod
    def is_lead_look(t):
        return t[1] == 'inspect' and t[2][0].type in ('stairs', 'unknown') and \
            not t[2][0].confirmed

    def note_scan_time(self, sx, sy, t_scan):
        """Scan time spent, for the run's budget and per room (the cell of the scan spot)."""
        dt = time.monotonic() - t_scan
        self.scan_spent = getattr(self, 'scan_spent', 0.0) + dt
        if getattr(self, 'cells', None) is not None:
            c = self.cells.of(sx, sy)
            rs = self.__dict__.setdefault('room_scan_s', {})
            rs[c] = rs.get(c, 0.0) + dt

    def do_scan(self, o):
        """Hold still facing item o for scan_hold s, saying the image goes to the VLM server.
        A success only if it stayed in view all along."""
        k = o['id']
        if not self.item_in_view(k):
            self.log(f'scan: {o["name"]} not square in view from here: no scan')
            return False
        self.stop()
        t = time.monotonic() - (self.mission_t0 or time.monotonic())
        ev = dict(id=k, name=o['name'], type=o['type'], t=round(t, 1))
        self.log(f'SCAN: {o["name"]} ({o["type"]}) in view: holding still '
                 f'{self.get_parameter("scan_hold").value:.0f} s, sending the image to the VLM '
                 'server')
        self.scan_pub.publish(String(data=json.dumps(dict(ev, event='sending'))))
        end = time.monotonic() + self.get_parameter('scan_hold').value
        lost = 0
        while time.monotonic() < end:
            self.check_pause()
            self.stop()
            if not self.item_in_view(k):
                lost += 1
            time.sleep(0.1)
        if lost > 10:
            self.log(f'scan: {o["name"]} out of view during the hold: not scanned')
            self.scan_pub.publish(String(data=json.dumps(dict(ev, event='failed'))))
            return False
        self.scanned.add(k)
        # where it is from this look, about a metre off and square on: the running estimate
        # from afar was 0.35-0.8 m out (4x6c round 132)
        it, p = self.item_live(k), lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if it is not None and p is not None:
            b = p[2] + math.radians(it['bearing_deg'])
            o['x'] = p[0] + 0.25 * math.cos(p[2]) + it['range'] * math.cos(b)
            o['y'] = p[1] + 0.25 * math.sin(p[2]) + it['range'] * math.sin(b)
        # the SLAM map frame: on the robot it starts where the dog stands (the start frame);
        # in the sim it is the course's world frame, so reports compare with the yaml
        rx, ry = o['x'], o['y']
        # SCENE (scene.py): read the item from the camera image while the dog is still square
        # on it: QR decode or the VLM query. It returns at once; an answer that comes later
        # is published through view.publish_result
        from .scene import SCENE, SceneView
        view = SceneView(self, o, rx, ry, t)
        view.seen_from = p
        try:
            content = SCENE(view)
        except Exception as e:          # never let the reader stop the mission
            self.get_logger().error(f'SCENE failed on {o["name"]}: {e!r}')
            content = None
        rep = location_report.make_report(self.get_parameter('team_id').value, o['type'],
                                          o['name'], rx, ry, t,
                                          self.get_parameter('report_cell').value,
                                          content=content, start=self.start_pose, seen_from=p)
        rep['tasks'] = self.tasks.submit(rep)
        self.scan_pub.publish(String(data=json.dumps(dict(ev, event='scanned'))))
        self.report_pub.publish(String(data=json.dumps(rep)))
        self.log(location_report.to_text(rep))
        return True

    def set_state(self, s):
        if s != getattr(self, 'cur_state', None):
            self.cur_state_t = time.monotonic()
        self.cur_state = s
        try:
            self.state_pub.publish(String(data=s))
        except Exception:       # shutting down: the context is gone (real dog 24 Nov, on Ctrl-C)
            pass

    # states whose walks may stand in a new cell on the way (the cell stop inside a goal)
    CELL_STAND_STATES = ('EXPLORE', 'EXPLORE:FRONTIER', 'EXPLORE:WALK', 'EXPLORE:INSPECT',
                         'ROUTE')

    def cell_stand_due(self):
        """The cell stop (caven 2026-11-21, B7) inside a multi-cell goal: True once, when the
        dog first comes within 0.4 m of a floor cell's centre while exploring. The explore
        loop alone only ran between goals, so a 3-cell Nav2 goal stood in none of the cells
        it passed (sim r622-623: 2-7 stands a run)."""
        cells = getattr(self, 'cells', None)
        if cells is None or getattr(self, 'cur_state', None) not in self.CELL_STAND_STATES:
            return False
        stop_s = float(self.get_parameter('cell_stop_s').value or 0.0)
        if stop_s <= 0.0:
            return False
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if robot is None:
            return False
        c = cells.of(robot[0], robot[1])
        stood = self.__dict__.setdefault('cell_stood', set())
        if c is None or c in stood:
            return False
        (cx, cy), _ = cell_centre(cells, c)
        if math.hypot(robot[0] - cx, robot[1] - cy) > 0.4:
            return False
        left = self.time_left()
        if left is not None and left < 45.0:
            return False
        under = self.track_under(robot)
        if self.raised() or (under is not None and under[0].type != 'curtain'):
            return False
        stood.add(c)
        self.log(f'goto: new cell {c}: standing {stop_s:.1f} s')
        return True

    def cell_stand(self, stop_s):
        """The cell stop itself: stand still stop_s and ask the detector for a depth snapshot
        meanwhile (ignored unless the detector runs with snapshot_topic set)."""
        self.snapshot_pub.publish(Float32(data=float(max(0.5, stop_s - 0.2))))
        self.sleep(stop_s)

    # ---------------------------------------------------------------- motion helpers
    def check_pause(self):
        if self.override.engaged:
            raise Paused()
        self.last_stop_check()
        j, self.loc_jump = self.loc_jump, None
        if j is not None and time.monotonic() - getattr(self, 'loc_still_t', -1e9) < 20.0:
            # one stand-still per 20 s: a run of jumps every 2-3 s stopped 510 five times
            # (round 142)
            self.get_logger().warn('localisation jump again: already stood still',
                                   throttle_duration_sec=5.0)
            j = None
        if j is not None:
            self.loc_still_t = time.monotonic()
            self.big_jump_seen = True     # pose z may be off from here (the stairs rise check)
            # the map jumped under the dog (a bad scan match): stand still so SLAM matches
            # from a still robot before it moves on (caven 2026-11-12, another team's run)
            settle = self.get_parameter('loc_settle').value
            self.get_logger().error(
                f'LOCALISATION JUMP: the map moved {j.get("dist", 0):.2f} m, '
                f'{j.get("dyaw_deg", 0):.0f} deg at once: standing still {settle:.0f} s')
            end = time.monotonic() + settle
            while time.monotonic() < end:
                if self.override.engaged:
                    raise Paused()
                self.stop()
                time.sleep(0.1)

    def on_loc_jump(self, m):
        # any jump, crossing or not: the cell walk's tries don't count for 10 s after one
        self.loc_jump_t = time.monotonic()
        if getattr(self, 'crossing', False) or \
                time.monotonic() - getattr(self, 'cross_end_t', -1e9) < 8.0:
            # SLAM is paused over a crossing and re-matches when it resumes: that catch-up is
            # expected, not a delocalisation (several a run, 3 s after "SLAM resumed", round
            # 142)
            return
        try:
            self.loc_jump = json.loads(m.data)
        except ValueError:
            self.loc_jump = {}

    def on_map(self, m):
        """The SLAM map, with the outer wall remembered: an outline cell seen as wall in 3+ maps
        stays wall. A scan from a dog tilted on a tile passes over the 0.55 m boards and marks
        them free, and the exit then went for trial 1's west wall at y 3.4-3.6 (E tr180 t1,
        E tr183 t1, A tr181 t1: "stopped in the final cell" on the side wall, 0 points).
        LITE3_WALL_MEMORY=false turns it off."""
        b = getattr(self, 'bounds', None)
        if b is None or not WALL_MEMORY:
            self.map = m
            return
        try:
            info = m.info
            res = info.resolution
            H, W = info.height, info.width
            data = np.asarray(m.data, dtype=np.int16).reshape(H, W)
            mem = self.__dict__.setdefault('wall_mem', {})
            # outline band cells (within 0.15 m of a side), in this map's grid
            xs = info.origin.position.x + (np.arange(W) + 0.5) * res
            ys = info.origin.position.y + (np.arange(H) + 0.5) * res
            X, Y = np.meshgrid(xs, ys)
            co, si = math.cos(b.start[2]), math.sin(b.start[2])
            dx, dy = X - b.start[0], Y - b.start[1]
            u, v = co * dx + si * dy, -si * dx + co * dy
            near_side = (((np.abs(u - b.xmin) <= 0.15) | (np.abs(u - b.xmax) <= 0.15)) &
                         (v >= b.ymin - 0.15) & (v <= b.ymax + 0.15)) | \
                        (((np.abs(v - b.ymin) <= 0.15) | (np.abs(v - b.ymax) <= 0.15)) &
                         (u >= b.xmin - 0.15) & (u <= b.xmax + 0.15))
            released = self.__dict__.setdefault('wall_mem_free', set())
            occ = near_side & (data >= OCC_MIN)
            for jj, ii in zip(*np.nonzero(occ)):
                k = (int(math.floor(X[jj, ii] / 0.05)), int(math.floor(Y[jj, ii] / 0.05)))
                if k not in released:
                    mem[k] = mem.get(k, 0) + 1
            # seen free from close by (1.5 m) with the dog level on the floor: not wall, for
            # good. E tr186 t2 kept (0.2,5.0)-(0.8,5.2), inside the real exit gap, as wall 8
            # times (something in the gap read occupied 3+ times) and walked the exit wall
            # 200 s. Tilted scans (what this memory is for) never release a cell.
            robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if robot is not None and mem and not getattr(self, 'crossing', False) and \
                    not self.raised():
                near = near_side & (data == 0) & \
                    ((X - robot[0]) ** 2 + (Y - robot[1]) ** 2 <= 1.5 ** 2)
                for jj, ii in zip(*np.nonzero(near)):
                    k = (int(math.floor(X[jj, ii] / 0.05)), int(math.floor(Y[jj, ii] / 0.05)))
                    if k in mem:
                        del mem[k]
                    released.add(k)
            fix = 0
            fxs, fys = [], []
            for (kx, ky), n in mem.items():
                if n < 3:
                    continue
                ii = int(math.floor((kx * 0.05 + 0.025 - info.origin.position.x) / res))
                jj = int(math.floor((ky * 0.05 + 0.025 - info.origin.position.y) / res))
                if 0 <= ii < W and 0 <= jj < H and data[jj, ii] < OCC_MIN:
                    data[jj, ii] = 100
                    fix += 1
                    fxs.append(kx * 0.05 + 0.025)
                    fys.append(ky * 0.05 + 0.025)
            if fix:
                m.data = data.astype(np.int8).ravel().tolist()
                # where, so a kept board across the real gap shows in the log (E tr183 t2)
                self.get_logger().info(f'map: {fix} outer-wall cells seen as wall before kept '
                                       f'as wall at {sorted({(round(x_ * 5) / 5, round(y_ * 5) / 5) for x_, y_ in zip(fxs, fys)})[:20]}',
                                       throttle_duration_sec=30.0)
        except Exception as e:      # noqa: BLE001 - never lose the map over this
            self.get_logger().warn(f'wall memory: {e!r}', throttle_duration_sec=30.0)
        self.map = m

    def stop(self):
        if not self.override.engaged:
            try:
                self.cmd_pub.publish(Twist())
            except Exception:       # shutting down: the context is already gone
                pass

    def sleep(self, seconds):
        """Sleep, but wake up for a manual override."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.check_pause()
            time.sleep(0.05)

    def wait_future(self, fut, timeout=None, on_pause=None, stop_if=None):
        start = time.monotonic()
        while not fut.done():
            if self.override.engaged:
                if on_pause:
                    on_pause()
                raise Paused()
            if timeout and time.monotonic() - start > timeout:
                return None
            if stop_if is not None and stop_if():
                return None
            try:
                if not str(getattr(self, 'manager_state', '')).startswith('STAIRS:AI'):
                    self.last_stop_check()      # (never stop the dog mid-stairs in AI)
            except LastStop:
                if on_pause:
                    on_pause()          # cancels the goal: the dog must stand still now
                raise
            time.sleep(0.05)
        return fut.result()

    def note_z(self, z):
        """Pose z spread over the run: a pose whose z moves at all (gait bob, 2 mm+) is live.
        558 r492 G crossed false stairs 17 at +0.00 m as its first crossing (z not yet "live"
        from a 1.5 cm rise), counted the stairs done and found "0 way(s) out"; a dead z reads
        the same value every time."""
        lo = getattr(self, 'z_seen_lo', None)
        hi = getattr(self, 'z_seen_hi', None)
        self.z_seen_lo = z if lo is None else min(lo, z)
        self.z_seen_hi = z if hi is None else max(hi, z)
        if self.z_seen_hi - self.z_seen_lo >= 0.002:
            self.z_live = True

    def run_action(self, client, goal, name, timeout, stop_if=None):
        """Send a goal and wait for the result. Cancels it on timeout or manual override.
        Returns the result wrapper or None."""
        if name == 'cross_obstacle':
            # the highest the body got on the crossing, over the start floor: the stairs climb
            # 0.2 m+, terrain cells 0.1 m or so
            self.cross_rise = None
            outer = stop_if

            def track_rise():
                zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
                if zt is not None:
                    self.note_z(zt[0])
                if zt is not None and self.floor_z is not None:
                    dz = zt[0] - self.floor_z
                    if self.cross_rise is None or dz > self.cross_rise:
                        self.cross_rise = dz
                return outer() if outer is not None else None
            try:
                self.crossing = True
                return self._run_action(client, goal, name, timeout, track_rise)
            finally:
                self.crossing = False
                self.cross_end_t = time.monotonic()
        if name == 'navigate_to_pose' and not self.done_type('stairs'):
            # a Nav2 walk over the stairs counts too: 542 r275 (laptop) walked its real stairs
            # as a terrain cell, the scorer counted them, and it looked for the stairs until
            # 38 s left. Terrain walks rise 0.04 m at most, the stairs 0.15 m
            rise = [None]
            outer2 = stop_if

            def walk_rise():
                zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
                if zt is not None:
                    self.note_z(zt[0])
                # a level body only: leaning 25 deg on the stairs edge read +0.12 m and called
                # the untyped stairs done (548 r379 F)
                if zt is not None and self.floor_z is not None and zt[1] < math.radians(15):
                    dz = zt[0] - self.floor_z
                    if rise[0] is None or dz > rise[0]:
                        rise[0] = dz
                return outer2() if outer2 is not None else None
            r = self._run_action(client, goal, name, timeout, walk_rise)
            # (not under LITE3_BOX_TILES: a walk onto a 20 cm box tile rises as much)
            if not BOX_TILES and rise[0] is not None and rise[0] >= STAIRS_CLIMB + 0.02:
                self.__dict__.setdefault('crossed_types', set())
                if 'stairs' not in self.crossed_types:
                    self.log(f'walk: body rose {rise[0]:+.2f} m over the start floor: walked '
                             'over the stairs, the stairs are done')
                    self.crossed_types.add('stairs')
                    self.stairs_t = time.monotonic()
            return r
        return self._run_action(client, goal, name, timeout, stop_if)

    def _run_action(self, client, goal, name, timeout, stop_if=None):
        if not client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(f'{name} action server not available')
            return None
        recov = [0]

        def feedback(msg):
            recov[0] = getattr(msg.feedback, 'number_of_recoveries', 0)

        nav = name == 'navigate_to_pose'
        handle = self.wait_future(client.send_goal_async(goal, feedback_callback=feedback)
                                  if nav else client.send_goal_async(goal), 10.0)
        if handle is not None and not handle.accepted and name == 'cross_obstacle' and \
                self.manager_state not in ('', 'IDLE'):
            # the manager is still busy with a goal the mission gave up on (a cancel it only
            # sees between steps): 549 r385 J's curtain check went on in the background, was
            # confirmed and then cancelled, and the new try was rejected. Wait for it, once
            self.log(f'{name}: the crossing manager is still busy ({self.manager_state}): '
                     'waiting for it')
            end = time.monotonic() + 30.0
            while time.monotonic() < end and self.manager_state not in ('', 'IDLE'):
                self.check_pause()
                time.sleep(0.2)
            time.sleep(0.5)         # the busy lock goes a moment after the IDLE state
            handle = self.wait_future(client.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            self.get_logger().error(f'{name} goal rejected')
            return None
        if nav:
            # Nav2 with no plan (or stuck) spends the whole timeout in recoveries: "no valid path"
            # for 25 s, twice per crossing, in most 4x6b round 51 runs. Out after 3 of them
            outer, max_rec = stop_if, NAV_MAX_RECOVERIES

            prog = {'t': time.monotonic(), 'p': lookup_xyyaw(self.tf_buffer, self.frame,
                                                              self.robot_frame)}

            def stop_if():
                if recov[0] >= max_rec:
                    return f'{recov[0]} Nav2 recoveries, no way there'
                # not moving: pinned on a wall, Nav2 "failed to make progress" for 40 s goals,
                # six collisions and no move for 250 s (round 57 seed 500)
                now, p = time.monotonic(), lookup_xyyaw(self.tf_buffer, self.frame,
                                                         self.robot_frame)
                if p is not None and (prog['p'] is None or math.hypot(
                        p[0] - prog['p'][0], p[1] - prog['p'][1]) > 0.10 or
                        abs(math.atan2(math.sin(p[2] - prog['p'][2]),
                                       math.cos(p[2] - prog['p'][2]))) > 0.3):
                    prog['t'], prog['p'] = now, p
                elif now - prog['t'] > 12.0:
                    return 'no progress for 12 s'
                elif now - prog['t'] > 3.0 and p is not None and self.map is not None and \
                        now - prog.get('wall_t', 0.0) > 1.0:
                    # not moving for 3 s with a wall within 0.10 m of the body on the map:
                    # pressing on it, a collision each time. H tr353 t2: 13 collisions with
                    # Nav2-sized commands on two walls, 130 points
                    prog['wall_t'] = now
                    g_ = Grid.from_msg(self.map)
                    half_ = self.config.robot_length / 2
                    # (nose or tail only: a 1.02 m cell leaves ~0.3 m beside the body anyway)
                    for k_ in (0, 4):
                        if free_distance(g_, p[0], p[1], p[2] + k_ * math.pi / 4, skip=0.0,
                                         max_range=half_ + 0.3, half_width=0.15) < half_ + 0.08:
                            return 'no progress for 3 s against a wall on the map'
                return outer() if outer is not None else None

        def cancel():
            self.get_logger().warn(f'cancelling {name}')
            handle.cancel_goal_async()

        stopped = []
        guard = None
        if stop_if is not None:
            def guard():
                why = stop_if()
                if why:
                    stopped.append(why)
                return bool(why)
        res = handle.get_result_async()
        try:
            r = self.wait_future(res, timeout, on_pause=cancel, stop_if=guard)
        except Exception:
            # a bug in a stop_if check (anything but Paused / LastStop, which cancel through
            # on_pause): never leave a Nav2 goal walking on with no one watching it. A
            # crossing is left to the crossing manager, which finishes or backs out itself
            if nav:
                cancel()
            raise
        if r is None and not stopped and name == 'cross_obstacle' and \
                self.manager_state.startswith('STAIRS:AI'):
            # in the AI stairs gait: never cancel it on the stairs. stairs.py has its own caps
            # (2.3 m, 60 s) and the crossing manager's AI guard, and Exit AI always runs
            self.log(f'{name}: over time in {self.manager_state}; letting the AI stairs finish')
            r = self.wait_future(res, 65.0)
        if r is None and not stopped and name == 'cross_obstacle' and \
                self.manager_state.startswith(('CROSS', 'SETTLE', 'SWITCH')):
            # never cut a crossing with the feet on the cell: the dog stopped half on it, still
            # in the crossing gait, and the next Nav2 goal started from there (caven 2026-11-11).
            # The crossing manager walks off or backs out by itself within its own budget.
            self.log(f'{name}: over time in {self.manager_state}; letting it finish the cell')
            r = self.wait_future(res, 30.0, on_pause=cancel)
        if r is None:
            if stopped:
                self.log(f'{name} stopped: {stopped[0]}')
                if stopped[0].startswith('no progress'):
                    here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                    if here is not None and 'against a wall' in stopped[0] and \
                            name == 'navigate_to_pose':
                        # the bearing to the goal from here: goto won't send the dog that way
                        # from here again for 90 s (H tr370 t2: 27 wall cancels, each next goal
                        # into the same wall, 17 collisions)
                        gp = goal.pose.pose.position
                        self.__dict__.setdefault('wall_cancels', []).append(
                            (here[0], here[1], math.atan2(gp.y - here[1], gp.x - here[0]),
                             time.monotonic()))
                    again = 0
                    if here is not None:
                        spots = self.__dict__.setdefault('stall_spots', [])
                        again = sum(math.hypot(here[0] - p[0], here[1] - p[1]) < 0.35
                                    for p in spots)
                        spots.append(here[:2])
                    cancel()
                    self.stop()
                    self.sleep(0.5)
                    if again >= 2 and here is not None:
                        # pinned at the same spot three times: 0.15 m never got loose. 545
                        # r229 D sat against the west wall for 200 s (9 collisions), 548 E
                        # for 250 s after a crossing
                        self.log(f'pinned here {again + 1} times: backing off further and '
                                 'side-stepping')
                        self.back_off(0.4)
                        now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                        self.side_step(now or here, 0.25)
                    else:
                        self.back_off(0.15)     # pinned on a wall: step out of the touch
            else:
                self.get_logger().error(f'{name} timed out after {timeout:.0f} s')
            cancel()
            self.stop()
            self.sleep(0.5)
        return r

    def goto(self, x, y, yaw_deg, timeout=None, stop_if=None):
        # Nav2 off a box tile: never in H-Step (it fell stepping off a 16 cm box edge in
        # rug_h_step, 3x5_real trial 2): the step-up gait, switched standing still
        self.box_gait_if_raised('goto')
        if not self.level_first('goto'):
            return False
        if BOX_TILES and self.up_on_box():
            return self.box_goto(x, y)
        if BOX_TILES:
            zt_g = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
            if zt_g is not None and zt_g[1] >= math.radians(6.0):
                # leaning 6+ deg on a tile (no measured edge, so not "up on a box"): no Nav2 leg, it turns in place as it goes. E tr497 t1: tilt 12, a 10 deg
                # stepped turn, then a frontier goal's Nav2 leg spun the dog 34 deg, tilt 21,
                # frozen (caven: turns on terrain 30 deg at most, with a pause)
                self.log(f'goto ({x:.1f},{y:.1f}): leaning {math.degrees(zt_g[1]):.0f} deg on a '
                         'tile: no Nav2 leg')
                return False
        here_w = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if BOX_TILES and here_w is not None and self.crossed_tile_under(here_w) is not None:
            # level on a tile it crossed (troughs ribs on the floor: z barely up): no Nav2 leg
            # over its inside either (C12), a square-on walk off it. G tr392 t1: at tilt 0 on
            # terrain_cell 16 (trial 1's troughs) after the box-centre move, a Nav2 goal put a
            # foot on a rib (tilt 12), settled, rolled to 21 for the rest of the run
            t_ = self.crossed_tile_under(here_w)
            self.log(f'goto: on {t_.type} {t_.id} (crossed): no Nav2 leg over it')
            return self.box_goto(x, y)
        if here_w is not None and math.hypot(x - here_w[0], y - here_w[1]) > 0.2:
            bw = math.atan2(y - here_w[1], x - here_w[0])
            for wx_, wy_, wb_, wt_ in getattr(self, 'wall_cancels', []):
                if time.monotonic() - wt_ < 90.0 and \
                        math.hypot(here_w[0] - wx_, here_w[1] - wy_) < 0.2 and \
                        abs(math.atan2(math.sin(bw - wb_), math.cos(bw - wb_))) < \
                        math.radians(30.0):
                    self.log(f'goto ({x:.1f},{y:.1f}): a goal this way from here stopped '
                             'against a wall within 90 s: not again')
                    return False
        g = NavigateToPose.Goal()
        g.pose = make_pose_stamped(self.frame, self.get_clock().now().to_msg(), x, y,
                                   math.radians(yaw_deg))
        # the 40 s room cap is a hard one (caven 2026-11-14): a goal started inside the room
        # stops when it runs out. 549 spent 78 s in its room cell on scan-spot goals (r210)
        # only goals inside the room: one leaving it is what the cap wants. 549's frontier
        # goal out of its room was stopped by the cap after 40 s of Nav2 (r218)
        in_room = getattr(self, 'room_cell', None) is not None and \
            getattr(self, 'cells', None) is not None and \
            self.cells.of(x, y) == self.room_cell
        t0 = getattr(self, 'room_t0', 0.0)

        room = getattr(self, 'room_cell', None)
        # a height change on the way (onto or off a terrain cell or the course base, a room at
        # lab-floor height 10 cm below): stop and settle, then go on. caven 2026-11-21: the real
        # dog stepped terrain -> room -> terrain without a pause and flipped
        zs, z_ref, settle = [], [None], [False]

        def height_changed():
            zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
            if zt is None:
                return False
            zs.append(zt[0])
            del zs[:-5]
            if len(zs) < 5:
                return False
            lvl = sum(zs) / len(zs)
            if max(zs) - min(zs) > 0.025:
                # still stepping: no stop half on an edge. caven 2026-11-21: commit to the step
                # (hesitating on the way in was part of the flip), settle once on the new level
                return False
            if z_ref[0] is None:
                z_ref[0] = lvl
                return False
            if abs(lvl - z_ref[0]) > self.get_parameter('settle_dz').value:
                z_ref[0] = lvl
                return True
            return False

        stand = [False]
        # caven 2026-11-25 card "Yes, stop and step back" (Nav2 legs): from plain floor, the
        # nose pitched up 5+ deg (LITE3_NAV_STEP_BACK_PITCH) is an edge the map doesn't show: stop, step back.
        # D tr464 t2: a frontier goal climbed trial 2's untracked stairs side, the settle and
        # 0.4 m walk on pushed it further up, frozen at tilt 17
        nav_p0 = here_w
        nav_pitch = BOX_TILES and NAV_STEP_BACK_PITCH > 0 and here_w is not None and \
            not self.raised() and self.track_under(here_w) is None
        pitched = [None]

        def stop(stop_if=stop_if):
            if nav_pitch:
                pu_ = lookup_nose_pitch(self.tf_buffer, self.frame, self.robot_frame)
                if pu_ is not None and pu_ >= math.radians(NAV_STEP_BACK_PITCH):
                    pitched[0] = pu_
                    return f'the nose pitched up {math.degrees(pu_):.0f} deg (an edge)'
            if settle[0] is not None and height_changed():
                settle[0] = True
                return 'a height change: settling'
            if self.cell_stand_due():
                stand[0] = True
                return 'a new cell: standing'
            if in_room and time.monotonic() - t0 > 40.0:
                return 'the 40 s room cap'
            if room is not None and time.monotonic() - t0 > 50.0:
                # a goal out of the room still gets 10 s past the cap to leave it: 547 r241 G
                # sat 60 s in its room cell on a 2.3 m frontier goal out of it (73 s room)
                here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                if here is not None and self.cells.of(here[0], here[1]) == room:
                    return 'still in the room cell 10 s past its 40 s cap'
            return stop_if() if stop_if is not None else None
        end = time.monotonic() + (timeout or self.goto_timeout)
        settles = 0
        for k in range(16):
            settle[0] = False if settles < 4 else None  # (after 4 settles, on without them)
            stand[0] = False
            r = self.run_action(self.nav, g, 'navigate_to_pose',
                                max(end - time.monotonic(), 3.0), stop_if=stop)
            if pitched[0] is not None:
                self.stop()
                cur = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                if cur is not None:
                    hl_ = self.config.robot_length / 2
                    self.__dict__.setdefault('pitch_edges', []).append(
                        (cur[0] + hl_ * math.cos(cur[2]), cur[1] + hl_ * math.sin(cur[2]),
                         time.monotonic()))
                self.pitch_step_back(nav_p0, f'Nav2 leg pitched up '
                                     f'{math.degrees(pitched[0]):.0f} deg')
                return False
            if stand[0] and not settle[0]:
                # the cell stop: stand, then on with the same goal
                self.stop()
                self.cell_stand(float(self.get_parameter('cell_stop_s').value))
                if time.monotonic() > end - 3.0:
                    break
                g.pose.header.stamp = self.get_clock().now().to_msg()
                continue
            if not settle[0]:
                break
            settles += 1
            self.stop()
            self.log(f'goto: height changed {zs[-1] - zs[0]:+.2f} m on the way: settling '
                     f'{self.get_parameter("settle_after_step").value:.1f} s')
            self.sleep(self.get_parameter('settle_after_step').value)
            zs.clear()
            if BOX_TILES and self.leaning_steep(10.0) and not self.leaning_steep():
                # leaning 10-12 deg after the settle: on a box edge too, at a slant. A tr264 t1
                # resumed Nav2 at tilt 11.8, stopped for a second height change, "no progress
                # for 12 s", then tilt 21 and rolled, frozen to the end. The mission picks
                # again with its box rules (square-on walks, no Nav2 over a tile)
                self.log('goto: still leaning 10+ deg after settling (a box edge at a slant): '
                         'no more Nav2 on this goal')
                return False
            if BOX_TILES and self.leaning_steep():
                # still leaning 12+ deg after the settle: on a box edge Nav2 took at a slant.
                # Resuming Nav2 rolled the dog 38 deg (3x5_real D tr11 t1, tilt 24 deg after the
                # settle). Never backwards off a box edge (caven 2026-11-22, box_one test):
                # straight on, slowly, in one committed move; the mission picks again
                side = lookup_side_lean(self.tf_buffer, self.frame, self.robot_frame)
                if side is not None and side > math.radians(12.0):
                    # rolled to the side: walking on along the edge tipped it (A real_716, D
                    # real_702). Stay; the mission's level-off decides
                    self.log(f'goto: still leaning 12+ deg after settling, rolled '
                             f'{math.degrees(side):.0f} deg to the side: no walk on, no more '
                             'Nav2 on this goal')
                    return False
                zt0 = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
                if zt0 is not None and zt0[1] >= math.radians(18.0):
                    # steeper than a ramp face: half over the edge, no walk on (see level_first)
                    self.log(f'goto: still leaning {math.degrees(zt0[1]):.0f} deg after '
                             'settling: no walk on, no more Nav2 on this goal')
                    return False
                self.log('goto: still leaning 12+ deg on a box edge after settling: walking '
                         'straight on 0.4 m, no more Nav2 on this goal')
                # the committed walk on finishes the step (C1), tracked tile or not: real dog
                # 25 Nov box_one, this walk on mid step-down was vetoed "raised and leaning 16
                # deg on an untracked cell: no walk", frozen with the hind legs on the blocks
                self._walk_on_ok = True
                try:
                    self.walk_straight(0.4, self.get_parameter('explore_walk_gait').value,
                                       speed=STEPUP_SPEED, stall_s=12.0)
                finally:
                    self._walk_on_ok = False
                return False
            if time.monotonic() > end - 3.0:
                break
            g.pose.header.stamp = self.get_clock().now().to_msg()
        return r is not None and r.status == GoalStatus.STATUS_SUCCEEDED

    def obstacle_ahead(self, ignore):
        """A guard for exploring goals: the reason to stop if a track the dog hasn't crossed
        (any type, even one not confirmed yet) has its entry just ahead, else None. A frontier
        goal is often on a terrain cell the camera hasn't seen yet, and Nav2 drove onto it in
        the flat gait (grid course seeds 1 and 2, 2026-11-10). Each track stops the dog once."""
        if self.obstacles is None:
            return None
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if robot is None:
            return None
        ahead = self.get_parameter('guard_ahead').value
        c, s = math.cos(robot[2]), math.sin(robot[2])
        for o in self.obstacles.obstacles:
            if o.crossed or o.id in ignore or o.depth < 0.10 or self.walkable(o) or \
                    o.id in getattr(self, 'no_guard', ()) or \
                    MissionRunner.start_weak_track(self, o, robot):
                continue
            dx = o.entry_pose.position.x - robot[0]
            dy = o.entry_pose.position.y - robot[1]
            along, lateral = c * dx + s * dy, -s * dx + c * dy
            if 0.0 < along < ahead and abs(lateral) < 0.5:
                ignore.add(o.id)
                # (kept for the cell walk: a track that stopped a walk into a cell is a way in
                # to cross, whatever cell its own pose points at)
                self.__dict__.setdefault('guard_stops', {})[o.id] = time.monotonic()
                return f'{o.type} {o.id} {along:.2f} m ahead'
        return None

    def have_obstacle(self, type_name):
        if self.obstacles is None:
            return False
        return any(o.confirmed and not o.crossed and o.type == type_name
                   for o in self.obstacles.obstacles)

    def spin_search(self, type_name, timeout):
        """Turn on the spot in search_step_deg steps, stopping search_dwell s at each so the
        detector gets steady views, until a confirmed obstacle of the type shows up or one
        full turn is done."""
        start = time.monotonic()
        steps = int(math.ceil(360.0 / self.search_step_deg))
        for _ in range(steps + 1):
            end = time.monotonic() + self.search_dwell
            while time.monotonic() < end:
                self.check_pause()
                if self.have_obstacle(type_name):
                    self.stop()
                    return True
                self.stop()
                time.sleep(0.05)
            if time.monotonic() - start > timeout:
                break
            self.turn(math.radians(self.search_step_deg))
        self.stop()
        return self.have_obstacle(type_name)

    def turn(self, angle):
        """Turn by angle (rad, left positive) on the spot using TF."""
        last = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        turned = 0.0
        sign = 1.0 if angle >= 0 else -1.0
        angle = abs(angle)
        t_end = time.monotonic() + angle / self.spin_speed * 2 + 3
        # pinned: no 3 deg of progress in 6 s ends it (3 s could cut a slow start). The junction look round past 541's
        # curtain ran each 90 deg step to its timeout, ~29 s, then "not turning" (r293 J)
        best, best_t = 0.0, time.monotonic()
        while turned < angle and time.monotonic() < t_end:
            self.check_pause()
            if abs(turned) > best + math.radians(3):
                best, best_t = abs(turned), time.monotonic()
            elif time.monotonic() - best_t > 6.0:
                break
            t = Twist()
            t.angular.z = sign * self.spin_speed
            self.cmd_pub.publish(t)
            time.sleep(0.05)
            cur = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if cur and last:
                turned += sign * math.atan2(math.sin(cur[2] - last[2]),
                                            math.cos(cur[2] - last[2]))
            last = cur or last
        self.stop()
        return abs(turned)

    def lean_txt(self):
        """' (tilt T, roll R)' for the turn log lines (workers check the roll-15 card)."""
        zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
        side = lookup_side_lean(self.tf_buffer, self.frame, self.robot_frame)
        t = f'{math.degrees(zt[1]):.0f}' if zt is not None else '?'
        r = f'{math.degrees(side):.0f}' if side is not None else '?'
        return f' (tilt {t}, roll {r})'

    def recent_tilt_here(self, robot, secs=15.0, r=0.4):
        """The largest body tilt (rad) sampled in the last secs s in the dog's own cell (or
        within r m of it with no cells): on trial 1's troughs the body reads level for a moment
        between tilts of 12+. F tr521 t1: tilt 12.4 at 43.7 at the troughs' near edge, then at
        49.3 on their far edge, same cell, the frontier's face() turned 165 deg in one go and
        Nav2 followed, tilt 21."""
        now = time.monotonic()
        cells = getattr(self, 'cells', None)
        c = cells.of(robot[0], robot[1]) if cells is not None else None

        def near(h):
            if c is not None:
                return cells.of(h[1], h[2]) == c
            return math.hypot(h[1] - robot[0], h[2] - robot[1]) < r
        recent = [h[3] for h in getattr(self, 'tilt_hist', ()) if now - h[0] < secs and near(h)]
        return max(recent) if recent else 0.0

    def face(self, x, y, min_deg=35.0, dwell=1.0, force=False, look=False):
        """Turn on the spot to face (x, y) and look for dwell s before driving there, so the
        camera has seen the floor on the way. Nav2 turns while it drives, and the camera
        (20 deg down, about 0.3 m blind in front) saw a terrain cell right beside the start
        cell only once the dog was on it (grid course seed 1, 2026-11-10)."""
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if robot is None:
            return
        err = math.atan2(y - robot[1], x - robot[0]) - robot[2]
        err = math.atan2(math.sin(err), math.cos(err))
        if abs(err) < math.radians(min_deg):
            return
        if BOX_TILES and not look and self.leaning_steep(10.0) and \
                not self.leaning_steep(15.0) and abs(err) > math.radians(30.0) and \
                MissionRunner.lean_turn(self, robot, err):
            self.sleep(dwell)
            return
        if BOX_TILES and self.leaning_steep(12.0):
            # leaning 12+ deg, on a tracked cell or not: no turn to face anything (F tr319 t1:
            # rolled 21 half over terrain_cell 6's edge with no track under it, "looking at
            # unknown 10" turned into the wall 12 times, -120)
            self.get_logger().info(f'leaning 12+ deg: not turning {math.degrees(err):.0f} deg '
                                   'to face it', throttle_duration_sec=5.0)
            # the one stuck-on-a-tile move instead (two tries a spot, then the HANDOVER): H
            # tr1014 t2 sat at tilt 24 from 46 s to 720 s on this line x28, tile_recover never
            # called
            if not getattr(self, '_leveling', False):
                self._leveling = True
                try:
                    self.tile_recover(robot, 'leaning 12+ deg, no turn')
                finally:
                    self._leveling = False
            return
        step = math.radians(self.get_parameter('terrain_turn_max_deg').value)
        under = self.track_under(robot)
        if BOX_TILES and not look and abs(err) > step and \
                (under is None or under[0].type not in NO_TURN_TYPES) and \
                not self.leaning_steep(10.0) and (self.raised() or self.up_on_box()):
            # up on a tile top: no turn there, walk straight off first and turn on the floor
            # (caven 2026-11-26 card "Yes, walk off first, turn on floor"; 6 trial-1 sims
            # tipped to roll 21+ turning in 30 deg steps on the triangles top)
            if self.tile_walk_off(robot, err) is not None:
                return
        if force and under is not None and under[0].type in NO_TURN_TYPES:
            # never on the stairs, not even when the forced turn (nose against a wall, no other
            # way) asks for one (caven 2026-11-21: no turning on the stairs). Every terrain
            # cell turns in 30 deg steps with a pause between
            force = False
        if force and self.leaning_steep():
            force = False       # leaning 12+ deg: maybe untyped stairs, no forced turn either
        if force and abs(err) > step and not self.step_off_terrain(robot):
            # last resort on the way out (challenge round 4, seed 7: stuck 70 s on the last
            # cell of a row, facing the outer wall with its tail still on the cell): turn in
            # small steps with a pause between, never one big turn
            e2 = self.sweep_ok(robot, err)
            if e2 is None:
                self.log(f'stuck on a terrain cell: not turning {math.degrees(err):.0f} deg, '
                         'both ways sweep a wall here')
                # walls block every turn: the one stuck-on-a-tile move, then the turn again
                # (E780 t1, flat trial 1: on triangles 5's top, this line x24 to the end)
                if self.tile_recover(robot, 'stuck on a terrain cell'):
                    r2 = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
                    e2 = self.sweep_ok(r2, err)
                    if e2 is None:
                        return
                    robot = r2
                else:
                    return
            err = e2
            self.log(f'stuck on a terrain cell: turning {math.degrees(err):.0f} '
                     f'deg in {math.degrees(step):.0f} deg steps' + self.lean_txt())
            self.forced_deg = getattr(self, 'forced_deg', 0.0) + math.degrees(abs(err))
            # settle first: it may have just stepped up or down onto the cell (caven
            # 2026-11-21: a flip from terrain to floor height and back without time to settle)
            self.stop()
            self.sleep(self.get_parameter('terrain_turn_pause').value)
            self.stepped_turn(robot, err, step, min_deg)
            self.sleep(dwell)
            return
        stuck_on = abs(err) > step and not self.step_off_terrain(robot)
        if stuck_on and self.map is not None:
            # a wall inside the turning circle: every turn there was a hit (4x6c round 109
            # seed 514: 5 hits turning on the blocks in the same spot, 513 one more)
            dists = [free_distance(Grid.from_msg(self.map), robot[0], robot[1],
                                   robot[2] + k * math.pi / 6, skip=0.0, max_range=1.0,
                                   half_width=0.05) for k in range(12)]
            room = min(dists)
            if room < self.config.robot_length / 2 + 0.03 and BOX_TILES and \
                    self.tile_turn_step(robot, err, step):
                return
            if room < self.config.robot_length / 2 + 0.03 and \
                    self.tile_recover(robot, 'on a tile by a wall'):
                return
            if room < self.config.robot_length / 2 + 0.03 and not self.leaning_steep(8.0):
                # level by a wall: the one shuffle first, then the turn (E tr1345 t1, tilt 1.2
                # on the blocks past the curtain: "wall 0.28 m off: not turning here", handover
                # a cell short of the final cell; caven 26 Nov 12:46Z card)
                r_ = MissionRunner.turn_room_shuffle(self, robot, err)
                if r_ is not None:
                    e_ = math.atan2(y - r_[1], x - r_[0]) - r_[2]
                    e_ = self.sweep_ok(r_, math.atan2(math.sin(e_), math.cos(e_)))
                    if e_ is not None:
                        self.stepped_turn(r_, e_, step, min_deg)
                        self.sleep(dwell)
                        return
            if room < self.config.robot_length / 2 + 0.03:
                self.get_logger().info(f'on a terrain cell with a wall {room:.2f} m off: not '
                                       'turning here', throttle_duration_sec=10.0)
                # and move off that wall, or it stays there: 547 sat at (0.77,3.64) from 80 s
                # to the end, every Nav2 goal "no way there" from inside the wall's inflation
                # (rounds 179, 182). Away from the nearest wall: back, forward or sideways.
                now = time.monotonic()
                if now - getattr(self, 'wall_unstick_t', 0.0) > 8.0:
                    self.wall_unstick_t = now
                    k = dists.index(room)
                    ang = k * math.pi / 6
                    # the same spot again and again: something else. 543 r340 C backed off
                    # 0.2 m from the wall ahead every ~14 s for 110 s, each SLAM leg after it
                    # straight back in, 9 collisions at (2.35,4.95)
                    hist = [h for h in getattr(self, 'wall_unstick_hist', [])
                            if now - h[0] < 60.0 and
                            math.hypot(h[1] - robot[0], h[2] - robot[1]) < 0.3]
                    hist.append((now, robot[0], robot[1]))
                    self.wall_unstick_hist = hist
                    if len(hist) >= 3 and len(hist) % 2 == 1:
                        self.log(f'on a terrain cell by a wall: {len(hist)} times here in '
                                 '60 s: a side step instead')
                        self.side_step(robot, 0.15)
                        self.clear_global_costmap()
                    elif math.cos(ang) > 0.5:
                        self.back_off(0.2)
                    elif math.cos(ang) < -0.5:
                        gait = self.get_parameter('explore_walk_gait').value
                        # room ahead too: 548 r334 E walked 0.2 m on into the wall in front,
                        # a collision every 8 s at (2.2,0.64) from 116 s to the end
                        half = self.config.robot_length / 2
                        fwd = free_distance(Grid.from_msg(self.map), robot[0], robot[1],
                                            robot[2], skip=half, max_range=1.0,
                                            half_width=0.2)
                        if fwd < 0.3:
                            self.log(f'on a terrain cell, wall {room:.2f} m behind and '
                                     f'{fwd:.2f} m ahead: a side step instead')
                            self.side_step(robot, 0.15)
                        elif gait and self.move_blocked(robot, robot[2]):
                            # walked on into a wall the map doesn't show from here before:
                            # E tr142 t1 rerun, 7 of 12 hits at (1.75,2.6) yaw 103 were this
                            # 0.2 m walk on, every ~40 s
                            self.log(f'on a terrain cell, wall {room:.2f} m behind: the walk '
                                     'on from here went nowhere before, a side step instead')
                            self.side_step(robot, 0.15)
                        elif gait:
                            self.log(f'on a terrain cell, wall {room:.2f} m behind: '
                                     'walking 0.2 m on')
                            went = self.walk_straight(0.2, gait)
                            if went is not None and went < 0.08:
                                self.blind_blocked = getattr(self, 'blind_blocked', []) + \
                                    [(time.monotonic(), robot[0], robot[1], robot[2])]
                    else:
                        self.side_step(robot, 0.15)
                return
        if stuck_on and self.leaning_steep(10.0):
            # (10, not 12: B real_709c, z +0.05 tilt 11.8 just off a box, "turning -113 deg in
            # 30 deg steps", fell at 38 deg; half on a tile edge, not a level box top)
            # leaning 12+ deg on a cell: likely stairs the detector never typed. Turning there
            # rolled the dog over (3x5_real trial 2 on e507619: leaning 17 deg on the untyped
            # stairs, "turning -90 deg in 30 deg steps", fell at a 34 deg slope). caven
            # 2026-11-21: no turning on the stairs
            self.get_logger().info(f'on a cell leaning 10+ deg: not turning '
                                   f'{math.degrees(err):.0f} deg here (maybe the stairs)',
                                   throttle_duration_sec=5.0)
            return
        if stuck_on and (self.in_turn_cell() or self.may_turn_on(robot)):
            # a terrain cell in a 90 deg turn (caven 2026-11-11: obstacles sit in the turns
            # too): the way on is to the side, so turn in small steps with a pause between
            e2 = self.sweep_ok(robot, err)
            if e2 is None:
                r2 = MissionRunner.turn_room_shuffle(self, robot, err)
                if r2 is not None:
                    robot = r2
                    e2 = self.sweep_ok(robot, err)
            if e2 is None and not self.leaning_steep(6.0) and \
                    MissionRunner.sweep_refused_long(self, robot) and \
                    not any(time.monotonic() - h[0] < 600.0 and
                            math.hypot(h[1] - robot[0], h[2] - robot[1]) < 0.3
                            for h in getattr(self, 'turn_stalls', [])):
                # level (under 6 deg) and refused here 45 s+: the same forced 30 deg steps as
                # on the floor, stopping at a stall. G tr1496: level on the box top at
                # (0.47,1.63), this refusal x13 from 268 to 587 s
                self.log(f'in a turn on a terrain cell, refused here 45 s+, level: turning '
                         f'{math.degrees(err):.0f} deg in 30 deg steps' + self.lean_txt())
                self.stepped_turn(robot, err, math.radians(30.0), min_deg)
                self.sleep(dwell)
                return
            if e2 is None:
                self.log(f'in a turn on a terrain cell: not turning {math.degrees(err):.0f} deg, '
                         'both ways sweep a wall here')
                return
            err = e2
            self.log(f'in a turn on a terrain cell: turning {math.degrees(err):.0f} deg in '
                     f'{math.degrees(step):.0f} deg steps' + self.lean_txt())
            self.turn_cell_deg = getattr(self, 'turn_cell_deg', 0.0) + math.degrees(abs(err))
            # settle first: it may have just stepped up or down onto the cell (caven
            # 2026-11-21: a flip from terrain to floor height and back without time to settle)
            self.stop()
            self.sleep(self.get_parameter('terrain_turn_pause').value)
            self.stepped_turn(robot, err, step, min_deg)
            self.sleep(dwell)
            return
        if stuck_on:
            # still on a cell: a turn there is where a foot slips (caven, 2026-11-10). Mixed
            # course 4 turned 556 deg on a tilted cell looking at walls from it
            self.get_logger().info(f'on a terrain cell: not turning {math.degrees(err):.0f} deg '
                                   'here', throttle_duration_sec=5.0)
            return
        if self.map is not None:
            # the short way round sweeps the body through a wall on the map, the long way
            # doesn't: the long way. D tr140 t2: 27 body hits turning in place at (0.69,4.32)
            # in a corner of the outer walls, 437 s, -235 pts
            g = Grid.from_msg(self.map)
            half = self.config.robot_length / 2
            if not turn_sweep_clear(g, robot[0], robot[1], robot[2], err, half, 0.19) and \
                    not look and (self.raised() or self.up_on_box()):
                # on a tile top, level, walls in both sweeps: the one shuffle first (caven 26
                # Nov 12:46Z card; F tr1285 t1 turned -93 deg with a wall in both sweeps, tipped
                # to 15.9 deg beside the final cell)
                e_ = self.sweep_ok(robot, err)
                if e_ is None:
                    r_ = MissionRunner.turn_room_shuffle(self, robot, err)
                    if r_ is not None:
                        robot = r_
                        err = math.atan2(y - robot[1], x - robot[0]) - robot[2]
                        err = math.atan2(math.sin(err), math.cos(err))
            if not turn_sweep_clear(g, robot[0], robot[1], robot[2], err, half, 0.19):
                other = err - math.copysign(2 * math.pi, err)
                if turn_sweep_clear(g, robot[0], robot[1], robot[2], other, half, 0.19):
                    self.log(f'turning {math.degrees(other):.0f} deg the long way round: the '
                             f'short way ({math.degrees(err):.0f}) sweeps a wall')
                    err = other
                elif look:
                    # only a look, and both ways sweep a wall (the body already at one): not
                    # worth a hit. Trial 2's exit corner (0.5-0.9,4.3-4.4): "facing its outer
                    # wall 1.5 s" turned into the wall, 4-27 body hits a run (D tr140, E tr145)
                    self.log(f'not turning {math.degrees(err):.0f} deg for a look: both ways '
                             'sweep a wall here')
                    return
                elif not force and not MissionRunner.sweep_refused_long(self, robot):
                    # a turn the body can't make without a hit, either way: not at all. D tr162
                    # t2: 10 spin hits at (0.51,4.39) in trial 2's exit corner, turning to the
                    # SLAM route's 0.24 m legs. The caller sees it didn't turn
                    # (refused at one spot for 45 s+: the forced 30 deg steps below, which stop
                    # at a stall, once a stall there. F tr1396/1419: level on the blocks past
                    # the curtain, every move refused to the end)
                    self.log(f'not turning {math.degrees(err):.0f} deg: both ways sweep a wall '
                             'here')
                    return
                else:
                    # forced (the exit): in 30 deg steps, which stop at a stall and give up
                    # after 3 stalls here, not one long spin into the wall
                    if any(time.monotonic() - h[0] < 600.0 and
                           math.hypot(h[1] - robot[0], h[2] - robot[1]) < 0.3
                           for h in getattr(self, 'turn_stalls', [])):
                        # walls in both sweeps on the map and a step here already stalled: the
                        # wall is real. B tr1301 t1: forced 30 deg steps at (2.42,3.50) at 583,
                        # 614 and 636 s, a wall hit each time
                        self.log(f'not turning {math.degrees(err):.0f} deg: both ways sweep a '
                                 'wall and a forced step here stalled already')
                        return
                    self.log(f'turning {math.degrees(err):.0f} deg with a wall in both sweeps: '
                             '30 deg steps' + self.lean_txt())
                    self.stepped_turn(robot, err, math.radians(30.0), min_deg)
                    self.sleep(dwell)
                    return
        self.turn(err)
        self.sleep(dwell)

    def sweep_refused_long(self, robot):
        """A both-ways-sweep turn refused within 0.3 m of here for 45 s+ (the first refusal
        noted now): True once that has gone on long enough for the forced 30 deg steps."""
        if robot is None:
            return False
        now = time.monotonic()
        sp = self.__dict__.setdefault('sweep_refusals', [])
        for h in sp:
            if math.hypot(h[1] - robot[0], h[2] - robot[1]) < 0.3:
                return now - h[0] >= 45.0
        sp.append((now, robot[0], robot[1]))
        return False

    def lean_turn(self, robot, err):
        """caven 26 Nov 13:00Z card "Yes, stepped turns": leaning 10-15 deg on a tile (not the
        stairs) with no way ahead or back: turns in 30 deg steps (terrain_turn_max_deg) with
        the settle pause, stopping if the tilt rises 5 deg over the start or reaches 15, or a
        step stalls; then the straight walk in (lean_walk_ahead). Once a spot (0.3 m). L
        tr1298 t1: all 4 done, 13-14 deg on the blocks past the curtain, the final cell 96 deg
        to the side, a step edge behind: no turn, handover. True if it turned."""
        under = self.track_under(robot)
        if not (self.raised() or self.up_on_box() or under is not None) or \
                (under is not None and under[0].type in NO_TURN_TYPES) or self.map is None:
            return False
        spots = self.__dict__.setdefault('lean_turn_spots', [])
        if any(math.hypot(a - robot[0], b - robot[1]) < 0.3 for a, b in spots):
            return False
        g = Grid.from_msg(self.map)
        half = self.config.robot_length / 2
        fwd = free_distance(g, robot[0], robot[1], robot[2], skip=0.2, max_range=1.0,
                            half_width=0.2) - half - 0.08
        if fwd >= 0.10 and abs(err) < math.radians(20.0):
            return False            # a way on ahead: that first
        e2 = self.sweep_ok(robot, err)
        if e2 is None or abs(e2) > math.pi:
            # (the short way only: F tr1360 t1 took the long way round, 279 deg in 30 deg
            # steps at tilt 14, and tipped to 16 on the way)
            return False
        spots.append((robot[0], robot[1]))
        zt0 = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
        t0 = zt0[1] if zt0 is not None else math.radians(12.0)
        step = math.radians(self.get_parameter('terrain_turn_max_deg').value)
        self.log(f'leaning {math.degrees(t0):.0f} deg on a tile: turning '
                 f'{math.degrees(e2):.0f} deg in {math.degrees(step):.0f} deg steps '
                 '(caven 26 Nov card)')
        self.box_gait_if_raised('lean turn')
        self.stop()
        self.sleep(self.get_parameter('terrain_turn_pause').value)
        left = e2
        while abs(left) > math.radians(5.0):
            part = max(-step, min(step, left))
            done = self.turn(part)
            self.stop()
            self.sleep(self.get_parameter('terrain_turn_pause').value)
            zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
            if zt is not None and (zt[1] > t0 + math.radians(5.0) or
                                   zt[1] >= math.radians(15.0)):
                self.log(f'lean turn: tilt rose to {math.degrees(zt[1]):.0f} deg: no more steps')
                break
            if done is not None and done < abs(part) / 3:
                self.log(f'lean turn: a step stalled ({math.degrees(done):.0f} deg)')
                break
            left -= math.copysign(abs(done) if done is not None else abs(part), part)
            MissionRunner.turn_recentre(self, ' (lean turn)')
        return True

    def turn_recentre(self, why=''):
        """caven 26 Nov 13:20Z: turning on a terrain tile, keep to the cell's middle (full8:
        lost its centre turning on the triangles). Between turn steps on a tile, level under
        10 deg, base 0.08+ m from the cell centre: one slow straight move towards it (forward/
        sideways mix, 0.08 m/s), at most 0.15 m, only as far as the SLAM map is clear, stopping
        if the tilt rises 3 deg. Not on the stairs. LITE3_TURN_RECENTRE=false turns it off."""
        if os.environ.get('LITE3_TURN_RECENTRE', 'false').lower() in ('0', 'false', 'no') or \
                getattr(self, 'cells', None) is None or self.map is None:
            return
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        zt0 = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
        if robot is None or zt0 is None or zt0[1] >= math.radians(10.0):
            return
        under = self.track_under(robot)
        if under is None or under[0].type in NO_TURN_TYPES:
            # (the tile's own middle, so a tracked tile only: B tr1326 t1 on R144 re-centred
            # 0.15 m towards the CELL middle on triangles 6 three times, the third tipped it to
            # 19 deg, then down into the room cell beside it)
            return
        t_ = under[0]
        tx_, ty_, tyaw_ = pose_xyyaw(t_.entry_pose)
        dep_ = max(float(t_.depth), 0.3)
        mx, my = tx_ + dep_ / 2 * math.cos(tyaw_), ty_ + dep_ / 2 * math.sin(tyaw_)
        dx, dy = mx - robot[0], my - robot[1]
        off = math.hypot(dx, dy)
        if off < 0.08:
            return
        # (once per turn spot: the moves added up, 3 in one turn in B tr1326)
        sp_ = self.__dict__.setdefault('recentre_spots', [])
        if any(math.hypot(a - robot[0], b - robot[1]) < 0.25 and time.monotonic() - t < 60.0
               for a, b, t in sp_):
            return
        mv = math.atan2(dy, dx)
        rel = mv - robot[2]
        g = Grid.from_msg(self.map)
        ext = abs(math.cos(rel)) * self.config.robot_length / 2 + abs(math.sin(rel)) * 0.19
        room = free_distance(g, robot[0], robot[1], mv, skip=0.0, max_range=1.0,
                             half_width=0.15) - ext - 0.05
        d = min(off, 0.10, room)
        if d < 0.04:
            return
        sp_.append((robot[0], robot[1], time.monotonic()))
        self.log(f'turning on {t_.type} {t_.id}{why}: {off:.2f} m off its middle, {d:.2f} m back '
                 'towards it (caven 26 Nov)')
        sp = 0.08
        vx, vy = sp * math.cos(rel), sp * math.sin(rel)
        end = time.monotonic() + d / sp
        while time.monotonic() < end:
            self.check_pause()
            t = Twist()
            t.linear.x, t.linear.y = vx, vy
            self.cmd_pub.publish(t)
            time.sleep(0.05)
            zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
            if zt is not None and zt[1] > zt0[1] + math.radians(3.0):
                self.log(f're-centre: tilt rose to {math.degrees(zt[1]):.0f} deg: stopped, '
                         'back the way it came')
                self.cmd_pub.publish(Twist())
                # undo what it moved, slowly (the edge is that way)
                back_end = time.monotonic() + max(0.0, d / sp - (end - time.monotonic()))
                while time.monotonic() < back_end:
                    t = Twist()
                    t.linear.x, t.linear.y = -vx, -vy
                    self.cmd_pub.publish(t)
                    time.sleep(0.05)
                break
        self.stop()
        self.sleep(0.5)

    def turn_room_shuffle(self, robot, err):
        """Level (under 8 deg) on a tile top with the turn's body sweep hitting a wall both
        ways: one slow straight move of 0.05-0.25 m, forward or back along the body, to the
        nearest spot where the turn clears the map, once a spot (0.3 m). E tr1265 t1: level on
        the blocks past the curtain, 0.40 m clear ahead, "both ways sweep a wall here" x15,
        handover a cell short of the final cell. LITE3_TURN_SHUFFLE=false turns it off. The
        new pose, or None."""
        if os.environ.get('LITE3_TURN_SHUFFLE', 'true').lower() in ('0', 'false', 'no') or \
                not BOX_TILES or self.map is None or self.leaning_steep(8.0):
            return None
        spots = self.__dict__.setdefault('turn_shuffle_spots', [])
        if any(math.hypot(a - robot[0], b - robot[1]) < 0.3 for a, b in spots):
            return None
        g = Grid.from_msg(self.map)
        half = self.config.robot_length / 2
        fwd = free_distance(g, robot[0], robot[1], robot[2], skip=half, max_range=1.0,
                            half_width=0.2) - 0.08
        back = free_distance(g, robot[0], robot[1], robot[2] + math.pi, skip=half,
                             max_range=1.0, half_width=0.2) - 0.08
        c, s_ = math.cos(robot[2]), math.sin(robot[2])
        for d in (0.05, 0.10, 0.15, 0.20, 0.25):
            for sg, room in ((1.0, fwd), (-1.0, back)):
                if d > room:
                    continue
                px, py = robot[0] + sg * d * c, robot[1] + sg * d * s_
                if self.sweep_ok((px, py, robot[2]), err) is None:
                    continue
                spots.append((robot[0], robot[1]))
                self.log(f'on a tile top, level, the turn sweeps a wall both ways: '
                         f'{d:.2f} m {"on" if sg > 0 else "back"} first, where it clears')
                self.box_gait_if_raised('turn room')
                if sg > 0:
                    self.walk_straight(d, self.get_parameter('explore_walk_gait').value,
                                       speed=STEPUP_SPEED)
                else:
                    self.back_off(d)
                self.stop()
                self.sleep(1.0)
                return lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
        return None

    def sweep_ok(self, robot, err):
        """err, or the long way round, whichever turn's body sweep clears the SLAM map; None if
        neither (or err as is with no map). E tr166 t2: "stuck on a terrain cell: turning -158
        deg in 30 deg steps" on a false terrain_cell at trial 2's stairs foot, 6 spin hits."""
        if self.map is None:
            return err
        g = Grid.from_msg(self.map)
        half = self.config.robot_length / 2
        if turn_sweep_clear(g, robot[0], robot[1], robot[2], err, half, 0.19):
            return err
        other = err - math.copysign(2 * math.pi, err)
        if turn_sweep_clear(g, robot[0], robot[1], robot[2], other, half, 0.19):
            return other
        return None

    def stepped_turn(self, robot, err, step, min_deg):
        """Turn err in steps of at most `step` with a settle pause between. A step that turns
        under a third of what it asked is a stall (a corner on a wall the map doesn't show):
        stop there and remember it, so later turns there know no turn gets the dog out. Local
        trial 1 on 509c83b: on triangles 3 by a wall, "turning 164 deg in 30 deg steps" six
        times, none of it turned, no slow back-off tried, frozen from ~140 s to the end."""
        sgn_ = 1 if err > 0 else -1
        # (10 min, not 2: B tr644 t2 turned into the same wall at (2.82,2.47) 11 times, 3
        # stalls per 2-min window, -110 pts)
        here_ = [h for h in getattr(self, 'turn_stalls', [])
                 if time.monotonic() - h[0] < 600.0 and
                 math.hypot(h[1] - robot[0], h[2] - robot[1]) < 0.3 and
                 (len(h) < 4 or h[3] == sgn_)]
        if len(here_) >= 3:
            # three stalled stepped turns this way from here within 2 min: each is a push into
            # a wall the map doesn't show. A real_705r3: "stepped turn stalled" x43 by the start
            # wall, 42 collisions
            self.log(f'stepped turn {"left" if sgn_ > 0 else "right"}: stalled 3 times here '
                     'already, not again')
            return False
        # any stepped turns at this spot (0.3 m) in the last 2 min: 5 is enough, then none (the
        # HANDOVER alarm). L tr1063 t1: level on the blocks top behind the curtain, stepped turns
        # into the wall again and again, 9 collisions, -90 points
        now_t = time.monotonic()
        st_ = [h for h in getattr(self, 'turn_spots', []) if now_t - h[0] < 120.0]
        if sum(1 for h in st_ if math.hypot(h[1] - robot[0], h[2] - robot[1]) < 0.3) >= 5:
            self.get_logger().info('stepped turn: 5 here in the last 2 min already: not again',
                                   throttle_duration_sec=10.0)
            self.turn_spots = st_
            return False
        zt_s = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
        rl_s = lookup_side_lean(self.tf_buffer, self.frame, self.robot_frame)
        if BOX_TILES and (self.raised() or self.up_on_box()) and (
                (zt_s is not None and zt_s[1] >= math.radians(TURN_TILT_MAX)) or
                (rl_s is not None and rl_s >= math.radians(TURN_TILT_MAX))):
            # no stepped turn from a tilt or roll of TURN_TILT_MAX+ deg on a tile (real dog 26 Nov
            # fullB1: 175-177 deg stepped turns at tilt 9 roll 8-9 on tile tops). 12, was 8:
            # caven 26 Nov 15:57Z card "Turn up to 12"; R153 froze 500 s+ at a steady 8/8
            self.log(f'stepped turn: tilted {TURN_TILT_MAX:.0f}+ deg on a tile: not starting'
                     + self.lean_txt())
            return False
        self.turn_spots = st_ + [(now_t, robot[0], robot[1])]
        lean0 = self.leaning_steep(10.0)
        # (what each step really turned comes off err, not what it asked: F tr1309 t1 on the
        # triangles top, four stepped turns of 55-96 deg "done" and still 55-96 deg off each
        # time. At most 3 steps over the plan)
        n_max = int(abs(err) / max(step, 1e-3)) + 4
        while abs(err) > math.radians(min_deg) and n_max > 0:
            n_max -= 1
            if BOX_TILES and not lean0 and self.leaning_steep(10.0):
                # a step tilted the dog 10+ deg from under 10: a foot onto something the map
                # doesn't show (the stairs behind). No more steps. B real_700r17: forced 30 deg
                # steps by the stairs, tilt 28, then fell at a 28 cm edge
                self.log('stepped turn: tilted 10+ deg by the turn: no more steps' +
                         self.lean_txt())
                return False
            part = max(-step, min(step, err))
            done = self.turn(part)
            self.sleep(self.get_parameter('terrain_turn_pause').value)
            if done is not None and done < abs(part) / 3:
                self.log(f'stepped turn stalled: {math.degrees(done):.0f} of '
                         f'{math.degrees(abs(part)):.0f} deg')
                self.turn_stalls = [h for h in getattr(self, 'turn_stalls', [])
                                    if time.monotonic() - h[0] < 600.0] + \
                    [(time.monotonic(), robot[0], robot[1], sgn_)]
                return False
            err -= math.copysign(abs(done), part) if done is not None else part
            MissionRunner.turn_recentre(self, ' (stepped turn)')
        return True

    def face_to_walk(self, x, y, min_deg, dwell, force=False):
        """Face (x, y) before a straight walk. Where the dog won't turn on a terrain cell, turn
        in small steps anyway on the way out (force) or when the map is blocked right in front
        of it (nothing else gets it out of a corner). The pose if it now faces within 35 deg of
        (x, y), else None."""
        def off(p):
            e = math.atan2(y - p[1], x - p[0]) - p[2]
            return abs(math.atan2(math.sin(e), math.cos(e)))
        self.face(x, y, min_deg=min_deg, dwell=dwell)
        now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if now is None:
            return None
        if off(now) > math.radians(35) and self.map is not None:
            ahead = free_distance(Grid.from_msg(self.map), now[0], now[1], now[2], skip=0.2,
                                  max_range=1.0, half_width=0.2)
            # cornered: turn anyway, but not without end (round 8: 855-945 deg turned on
            # terrain in two runs). The way out always may.
            if ahead < self.config.robot_length / 2 + 0.25 and \
                    getattr(self, 'forced_deg', 0.0) < 360.0:
                force = True
                # nose at the wall: its corners hit it as it turns (round 5 seed 3: pinned
                # 2 cm off the top wall, every turn refused)
                if ahead < self.config.robot_length / 2 + 0.12:
                    self.back_off(0.2)
        if off(now) > math.radians(35) and force:
            self.face(x, y, min_deg=min_deg, dwell=dwell, force=True)
            now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or now
        return now if off(now) <= math.radians(35) else None

    def tile_on_leg(self, robot, heading, d):
        """A confirmed terrain or stairs track, crossed or not, whose footprint the
        line from the dog d m along heading (plus half a body length) passes over, not counting
        one the dog already stands on. None if clear."""
        if self.obstacles is None:
            return None
        under = self.track_under(robot)
        under_id = under[0].id if under is not None else None
        c, s_ = math.cos(heading), math.sin(heading)
        n = max(1, int((d + self.config.robot_length / 2) / 0.1))
        pts = [(robot[0] + c * k * 0.1, robot[1] + s_ * k * 0.1) for k in range(1, n + 1)]
        for t in self.obstacles.obstacles:
            if t.id == under_id or not t.confirmed or \
                    not (t.type.startswith('terrain') or t.type == 'stairs'):
                continue
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            ct, st = math.cos(tyaw), math.sin(tyaw)
            depth = max(float(t.depth), 0.3)
            for px, py in pts:
                a = ct * (px - tx) + st * (py - ty)
                b = -st * (px - tx) + ct * (py - ty)
                if 0.05 < a < depth and abs(b) < t.face_width / 2:
                    return t
        return None

    def stairs_on_leg(self, robot, heading, d, crossed_only=False):
        """A track the line d m along heading passes over that is the stairs in any form:
        typed stairs, ever typed stairs, or the track the stairs credit went to (0.6 m), e.g.
        the real stairs crossed as terrain_triangles. None if clear. (569d967: never a planned
        way back over the stairs; A tr443 t2's exit walk went back over 'triangles 14'.)"""
        if self.obstacles is None:
            return None
        sc_ = getattr(self, 'stairs_credit_xy', None)
        ever = getattr(self, 'ever_stairs', set())
        under = self.track_under(robot)          # (not the one it stands on: walking off it)
        under_id = under[0].id if under is not None else None
        c, s_ = math.cos(heading), math.sin(heading)
        n = max(1, int((d + self.config.robot_length / 2) / 0.1))
        pts = [(robot[0] + c * k * 0.1, robot[1] + s_ * k * 0.1) for k in range(1, n + 1)]
        for t in self.obstacles.obstacles:
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            if t.id == under_id or (crossed_only and not t.crossed):
                continue
            if not (t.type == 'stairs' or t.id in ever or
                    (sc_ is not None and math.hypot(tx - sc_[0], ty - sc_[1]) < 0.6)):
                continue
            ct, st = math.cos(tyaw), math.sin(tyaw)
            depth = max(float(t.depth), 0.3)
            w2 = max(float(t.face_width), float(getattr(t, 'entry_width', 0.0) or 0.0)) / 2
            for px, py in pts:
                a = ct * (px - tx) + st * (py - ty)
                b = -st * (px - tx) + ct * (py - ty)
                if -0.05 < a < depth + 0.05 and abs(b) < w2:
                    return t
        return None

    def pitch_edge_on_leg(self, robot, heading, d, margin=0.35):
        """An edge the dog pitched up on earlier (pitch_edges) within margin of the body's
        path d m along heading (plus half a body length), or None. J tr454 t2: stepped back
        from trial 2's untracked stairs at 91 s, then an exit route leg walked onto them."""
        pe = getattr(self, 'pitch_edges', [])
        if not pe:
            return None
        c, s_ = math.cos(heading), math.sin(heading)
        L = d + self.config.robot_length / 2
        for ex_, ey_, t_ in pe:
            if time.monotonic() - t_ > 240.0:
                continue        # (4 min: not for good, it may be the only way on)
            a = c * (ex_ - robot[0]) + s_ * (ey_ - robot[1])
            b = -s_ * (ex_ - robot[0]) + c * (ey_ - robot[1])
            if 0.0 < a < L + margin and abs(b) < 0.25 + margin:
                return (ex_, ey_)
        return None

    def track_under(self, robot):
        """(track, how far past its far edge the dog's tail still is short of) if the dog's
        body is on a track's footprint, else None."""
        if self.obstacles is None:
            return None
        half = self.config.robot_length / 2
        nr_ = getattr(self, 'no_rise_fails', {})
        for t in self.obstacles.obstacles:
            if t.id in getattr(self, 'not_cells', ()) or nr_.get(t.id, 0) >= 2:
                # (written off as a wall, 2+ crossings with no rise: E tr383 t1 sat "on
                # triangles 10", a start-wedge phantom, its tile rules holding the dog there)
                continue
            if t.type in ('curtain', 'curtain?'):
                continue        # a cloth is never the tile underfoot (D tr1559b: "on curtain
                # 4: walking on to turn mid-cell" / backing off, looped ~113 times)
            if t.type != 'stairs' and max(float(t.face_width), float(t.depth)) > 1.3 and \
                    not MissionRunner.raised(self):
                # more than a cell wide or deep, the dog level on the floor: not a tile under
                # it (H tr1563: phantom triangles 17 w 1.59 in flat (4, 0), tile turns into the
                # walls, 4 collisions)
                continue
            if t.type == 'unknown':
                # wall feet and cell side boards beside a platform cell (challenge course
                # 2026-11-10: a 1.7 m "unknown" along the wall froze every turn in a corner).
                # A real untracked cell under the feet still shows in raised().
                continue
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            c, s_ = math.cos(tyaw), math.sin(tyaw)
            along = c * (robot[0] - tx) + s_ * (robot[1] - ty)
            lat = -s_ * (robot[0] - tx) + c * (robot[1] - ty)
            depth = max(t.depth, 0.3)
            if -half + 0.05 < along < depth + half - 0.05 and \
                    abs(lat) < max(t.face_width, t.entry_width) / 2 + 0.10:
                return t, depth + half + 0.05 - along
        return None

    def raised(self):
        """Is the body higher than on the floor at the start, or leaning? A cell the detector
        never tracked (the next of three back to back): mixed course 18 turned on one, half on
        and half off its side, and fell (33 deg roll)."""
        zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
        if zt is None:
            return False
        if self.floor_z is None:
            self.floor_z = zt[0]
            return False
        dz = zt[0] - self.floor_z
        # level and 7+ cm lower: the lab floor off the course base, not a cell (3x6 round 18
        # seed 108: out of the arena, it kept "walking off" an untracked cell until 300 s)
        lab_floor = dz < -0.07 and zt[1] < math.radians(3.0)
        # level and lower than at the start is not "raised": 549 read z -0.04 as raised and
        # spent 150 s on stalled walk-offs and slow turns (r180). Re-basing the floor there
        # instead made 548's flat floor read +0.04 for the rest of the run (r181)
        below = dz < 0 and zt[1] < math.radians(3.0)
        if BOX_TILES and dz < -0.04 and zt[1] < math.radians(3.0):
            # FAST-LIO z sinks 5-15 cm on each step off a box (real dog, course_1254: -0.07
            # before the pipe tile, -0.22 after stepping back down to the same floor). Level
            # and lower: that is the floor now, or the next box would read only +0.05 and the
            # walk off it go in H-Step. (The real course has no lower floor than the hall's)
            self.get_logger().info(f'floor z re-based {dz:+.3f} m (odom z drift)',
                                   throttle_duration_sec=5.0)
            self.floor_z = zt[0]
            dz = 0.0
            below = False
        up = (abs(dz) > RAISED_MIN_Z and not lab_floor and not below) or \
            zt[1] > math.radians(6.0)
        if up:
            self.get_logger().info(f'raised: z {zt[0] - self.floor_z:+.3f} m from the start floor, '
                                   f'tilt {math.degrees(zt[1]):.1f} deg', throttle_duration_sec=5.0)
        return up

    def step_off_terrain(self, robot):
        """On a track: walk straight on off its far side in explore_walk_gait when the dog
        faces along it and the SLAM map is clear that far (back-to-back cells lie in line).
        Raised with no track under it: walk on up to 0.6 m while the map is clear.
        True if the dog is not on a track or raised (any more)."""
        hit = self.track_under(robot)
        if hit is None:
            if not self.raised():
                return True
            gait = self.get_parameter('explore_walk_gait').value
            if not gait or self.map is None:
                return False
            zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
            # leaning along the heading only (a ramp taken head-on) is no side slope: 541 and
            # 547 held 20-40 s on "raised and leaning 12-13 deg" just past the curtain in 5 of 6
            # runs (r472-r474 F, G), the ramp cell in line with the way on
            side = lookup_side_lean(self.tf_buffer, self.frame, self.robot_frame)
            # (under LITE3_BOX_TILES under 10 deg: z +0.05 at tilt 11.8 is half over a box
            # edge, not a ramp; the 0.40 m walk on fell at 32-38 deg twice, A real_700c and
            # D tr19 t1, falls_outside_crossing.md 3 and 16)
            pitch_only = zt is not None and zt[1] < math.radians(10 if BOX_TILES else 16) and \
                side is not None and side < math.radians(4)
            if zt is not None and zt[1] > math.radians(7) and not pitch_only:
                # leaning: on a ramp or ridge, where walking on blind went over the side (4x6b
                # rounds 52, 54, 56, seed 503: three falls off the sim triangles this way)
                self.get_logger().info(f'raised and leaning {math.degrees(zt[1]):.0f} deg on an '
                                       'untracked cell: not walking on blind',
                                       throttle_duration_sec=5.0)
                return False
            # 0.27 m either side: the legs are wider than the body (0.2 ran into a wall,
            # mixed course 18, 7 collisions)
            free = free_distance(Grid.from_msg(self.map), robot[0], robot[1], robot[2],
                                 skip=0.35, max_range=1.5, half_width=0.27)
            d = min(0.4 if zt is not None and zt[1] > math.radians(7) else 0.6,
                    free - self.config.robot_length / 2 - 0.10)
            if d < 0.2:
                return False
            self.log(f'raised off the floor on an untracked cell: walking {d:.2f} m on '
                     'before turning')
            # remember the untracked box: no Nav2 leg back across it (real dog 25 Nov box_one:
            # after this walk off the blocks, a look goal sent Nav2 back over their edge)
            self.__dict__.setdefault('untracked_boxes', []).append((robot[0], robot[1]))
            self.set_state('EXPLORE:STEP_OFF')
            self.walk_straight(d, gait)
            return not self.raised()
        t, rest = hit
        if t.type == 'curtain' and not self.raised():
            # a curtain cell is flat floor: nothing to step off. r324 J 541b stood by its
            # crossed curtain and "walked on to turn in the middle" into the cloth 4 times,
            # 10 collisions and ~170 s there
            return True
        if t.type == 'course_step' and not self.raised():
            # a step the dog is not up on is not under it: 549 started beside its false
            # course_step 2 and walked into the wall "to turn in the middle" all run (r181)
            return True
        gait = self.get_parameter('explore_walk_gait').value
        _, _, tyaw = pose_xyyaw(t.entry_pose)
        off = abs(math.atan2(math.sin(robot[2] - tyaw), math.cos(robot[2] - tyaw)))
        if not gait or self.map is None or off > math.radians(25) or rest > 1.5:
            return False
        free = free_distance(Grid.from_msg(self.map), robot[0], robot[1], robot[2], skip=0.35,
                             max_range=rest + 0.6, half_width=0.2)
        # a wall at the nose sits inside that skip (round 20 seed 309: pinned on the outer
        # wall, 'walking 0.61 m off' and stalling every 5 s)
        near = free_distance(Grid.from_msg(self.map), robot[0], robot[1], robot[2], skip=0.2,
                             max_range=0.6, half_width=0.15)
        free = min(free, near)
        # the nose stops short of the wall: 0.15 m into it walked a cornered dog back into the
        # wall after every back-off (round 7 seed 5)
        if free < rest + self.config.robot_length / 2 + 0.05 and t.type == 'stairs' and \
                self.raised() and not getattr(self, 'stairs_walk_off', set()) >= {t.id}:
            # still on the stairs after the crossing (cut short at a "wall" that was their own
            # down flight or rail): walk on off them in the stairs gait, once. The cell after
            # the stairs is always flat floor (caven 2026-11-11). 546 ended its crossing on
            # the stairs, 27.5 deg tilt, and was boxed in there for 160 s (r183)
            self.__dict__.setdefault('stairs_walk_off', set()).add(t.id)
            d = min(rest + 0.35, 0.8)
            self.log(f'still on stairs {t.id} ({rest:.2f} m to its end): walking {d:.2f} m on '
                     'off them in the stairs gait')
            self.set_state('EXPLORE:STEP_OFF')
            self.walk_straight(d, 'rug_h_step')
            return not self.raised()
        if free < rest + self.config.robot_length / 2 + 0.05:
            self.get_logger().info(f'on {t.type} {t.id}: {rest:.2f} m to its end but the map '
                                   f'is blocked {free:.2f} m ahead', throttle_duration_sec=5.0)
            # a wall across the end: a cell in a turn (4x5 round 20, 5 of 10 runs stuck on
            # one). Walk on to its middle, nose ~0.15 m off the wall, and let face() turn there
            fwd = min(rest, free - self.config.robot_length / 2 - 0.15)
            if free < self.config.robot_length / 2 + 0.08:
                self.back_off(0.15)           # nose on the wall: its corners hit it turning
            elif fwd > 0.12 and BOX_TILES and self.on_box_tile() and \
                    self.box_move_edge(robot, 0.0, fwd) is not None:
                # up on a box: not over a measured step edge to "turn in the middle". E tr286
                # t1: level on terrain_cell 1's top (z +0.20), "walking 0.14 m on" went over
                # its edge, tilt 24, rolled 21, frozen to the end
                self.log(f'on {t.type} {t.id}: a wall {free:.2f} m ahead, but no {fwd:.2f} m '
                         f'walk on to the middle: {self.box_move_edge(robot, 0.0, fwd)}')
            elif fwd > 0.12:
                self.log(f'on {t.type} {t.id}: a wall {free:.2f} m ahead, walking {fwd:.2f} m '
                         'on to turn in the middle of the cell')
                self.set_state('EXPLORE:TURN_CELL')
                self.walk_straight(fwd, gait)
                moved = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                if moved is not None and \
                        math.hypot(moved[0] - robot[0], moved[1] - robot[1]) < 0.5 * fwd:
                    # stalled: something the map doesn't show is at the nose, and the turn
                    # right after put a foot on a 60 cm wall top (4x6b round 65 seed 502, a
                    # fall after "walk stalled at 0.00 of 0.14 m" and a 113 deg turn)
                    self.log(f'on {t.type} {t.id}: the walk on stalled: backing off before '
                             'turning')
                    self.back_off(0.15)
            now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
            # not on cells with ledges or gaps: a turn on triangles dropped a foot off the
            # 20 cm ledge (4x5 rounds 22-24, seed 309, three falls in the same spot)
            if t.type not in NO_TURN_TYPES:
                self.turn_cell_at = now[:2]
            return False
        room_ = self.outline_room(robot)
        if rest > room_:
            # its end at the course outline: the walk off it goes into the outer wall. F tr583
            # t1, trial 1's blocks after curtain 7: "walking the 0.24 m off its end" stalled
            # at 0.00 into the west wall, then a turn there tipped it to 13
            self.log(f'on {t.type} {t.id}: {rest:.2f} m to its end, but the course outline is '
                     f'{max(room_, 0.0):.2f} m off: no walk off that end into the wall')
            if t.type not in NO_TURN_TYPES:
                self.turn_cell_at = robot[:2]
            return False
        self.log(f'on {t.type} {t.id}: walking the {rest:.2f} m off its end before turning')
        self.set_state('EXPLORE:STEP_OFF')
        self.walk_straight(rest, gait)
        now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        return now is not None and self.track_under(now) is None and not self.raised()

    def outline_room(self, robot, yaw=None):
        """How far straight ahead (along yaw, default the heading) base_link may go before the
        nose is 0.15 m off the course outline (as the crossing manager's cap_at_wall), wall
        on the map or not. inf with no outline or from outside it."""
        b = getattr(self, 'bounds', None)
        if b is None or robot is None or not b.inside(robot[0], robot[1], 0.0):
            return float('inf')
        yaw = robot[2] if yaw is None else yaw
        u0, v0 = b.local(robot[0], robot[1])
        du, dv = math.cos(yaw - b.start[2]), math.sin(yaw - b.start[2])
        t_out = float('inf')
        for d_, lo_, hi_, p_ in ((du, b.xmin, b.xmax, u0), (dv, b.ymin, b.ymax, v0)):
            if d_ > 1e-3:
                t_out = min(t_out, (hi_ - p_) / d_)
            elif d_ < -1e-3:
                t_out = min(t_out, (lo_ - p_) / d_)
        return t_out - self.config.robot_length / 2 - 0.15

    def box_move_edge(self, robot, phi, dist):
        """None if a straight move of dist m at body angle phi sweeps no measured step edge
        (the box-centre move's check), else why not. No fresh step-edge map: not clear."""
        m = self.step_edges
        if m is None or time.monotonic() - self.step_edges_t > 5.0:
            return 'no step-edge map'
        info = m.info
        grid = (info.origin.position.x, info.origin.position.y, info.resolution,
                info.width, info.height, np.asarray(m.data, dtype=np.int8))
        return edge_check_move(grid, robot, self.config.robot_length / 2 + 0.05, 0.20, phi,
                               dist)

    def may_turn_on(self, robot):
        """Turn in small steps on any terrain cell but the stairs (caven 2026-11-11: triangles
        and blocks are turn cells too, only stairs and curtain are not). 4x6b round 47: dogs
        parked on their first terrain cell refusing turns. Shares in_turn_cell's turn budget."""
        under = self.track_under(robot)
        if under is not None and under[0].type in NO_TURN_TYPES:
            return False
        # (no run-wide turn budget: caven 2026-11-21)
        # (no height limit: caven 2026-11-21, a tall terrain cell or one on the course base
        # stood more than 13 cm over the start floor and could not turn at all)
        return under is not None or self.raised()

    def in_turn_cell(self):
        """Is the dog where step_off_terrain found a wall across the end of the cell it is on
        (a terrain cell in a turn)? Turns there are allowed in small steps (no run-wide budget since
        caven 2026-11-21)."""
        at = getattr(self, 'turn_cell_at', None)
        now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if at is None or now is None or math.hypot(now[0] - at[0], now[1] - at[1]) >= 0.3:
            return False
        # (no 13 cm height limit any more, caven 2026-11-21: it stopped turns on tall terrain
        # and on terrain over the course base; the stairs are kept off by NO_TURN_TYPES)
        return True

    def walk_through(self, bounds, robot, state):
        """Walk straight at the nearest unreached goal (a frontier, or one Nav2 had no plan to)
        whose straight line is clear of walls on the SLAM map, in explore_walk_gait. Turns only
        as far as needed, on the floor before it sets off. True if it walked."""
        gait = self.get_parameter('explore_walk_gait').value
        if not gait or self.map is None or \
                len(state['walked']) >= self.get_parameter('explore_walk_max').value:
            return False
        grid = Grid.from_msg(self.map)
        # (x, y, how far past it to go): frontiers and goals Nav2 had no plan to, and low things
        # the costmap blocks where the SLAM map is free (cells never typed: walk over them)
        goals = [(*f.goal, 0.0) for f in find_frontiers(grid) if f.goal is not None]
        goals += [(*g, 0.0) for g in state['no_plan_seen']]
        if self.costmap is not None:
            goals += [(*b.centroid, 0.8) for b in phantom_walls(
                grid, Grid.from_msg(self.costmap), bounds, []) if
                not self.on_known_obstacle(*b.centroid, margin=0.2, min_depth=1.1)]
        # not back where the dog has already been (it walked back over crossed cells to an
        # old goal, tight grid round 8)
        been = [v[:2] for v in self.views]
        goals = [g for g in goals if bounds.inside(g[0], g[1], 0.2)
                 and not near_any(g[:2], state['walked'], 0.6) and not near_any(g[:2], been, 0.7)]
        goals.sort(key=lambda g: math.hypot(g[0] - robot[0], g[1] - robot[1]))
        half = 0.33
        why = []
        stuck = state.setdefault('stuck_dirs', [])
        blocked = []
        for gx, gy, past in goals[:10]:
            d = math.hypot(gx - robot[0], gy - robot[1])
            if d < 0.5:
                why.append(f'({gx:.1f},{gy:.1f}) here')
                continue
            yaw = math.atan2(gy - robot[1], gx - robot[0])
            cells = getattr(self, 'cells', None)
            if cells is not None:
                # along the grid only, never on a slant across it (Rithika 2026-11-21: other
                # groups' dogs cut diagonally at a goal to the side, past an obstacle in
                # front, and clipped inner corners). A goal off the cell axes is left to the
                # cell walk, which goes cell by cell with 90 deg turns
                a0 = cells.bounds.start[2]
                k = round((yaw - a0) / (math.pi / 2))
                ax_yaw = a0 + k * math.pi / 2
                e = math.atan2(math.sin(yaw - ax_yaw), math.cos(yaw - ax_yaw))
                if abs(e) > math.radians(15) and d * abs(math.sin(e)) > 0.3:
                    why.append(f'({gx:.1f},{gy:.1f}) off the grid axes')
                    continue
                yaw = ax_yaw
                d = d * abs(math.cos(e))
                gx, gy = robot[0] + d * math.cos(yaw), robot[1] + d * math.sin(yaw)
                if d < 0.5:
                    why.append(f'({gx:.1f},{gy:.1f}) here along the axis')
                    continue
            if any(math.hypot(sx - robot[0], sy - robot[1]) < 0.3 and
                   abs(math.atan2(math.sin(yaw - syaw), math.cos(yaw - syaw))) < math.radians(30)
                   for sx, sy, syaw in stuck):
                why.append(f'({gx:.1f},{gy:.1f}) stuck that way')
                continue
            free = free_distance(grid, robot[0], robot[1], yaw, skip=0.35,
                                 max_range=d + past + 1.0, half_width=0.22)
            dist = min(d + past, free - half - 0.15)
            if dist < 0.5:
                # not in a straight line: round the walls on the SLAM map, crossing the cells
                # on the way (challenge course: Nav2 has no plan through terrain cells)
                if grid_route(grid, robot[:2], (gx, gy)):
                    state['walked'].append((gx, gy))
                    self.log(f'explore: no plan to ({gx:.1f},{gy:.1f}); taking the route '
                             'on the SLAM map')
                    self.route_walk(gx, gy, 'explore', max_legs=6)
                    return True
                why.append(f'({gx:.1f},{gy:.1f}) wall {free:.2f} m')
                blocked.append((gx, gy, yaw, free))
                continue
            if BOX_TILES and self.leaning_steep(10.0):
                # leaning 10+ deg (up on a tile): not a blind 0.9 m walk at a far goal, which
                # leaves the tile over its edge into whatever is next. E tr173_rz12 t2: at
                # tilt 17 in (4, 0), "walking 0.90 m straight at it" into (3, 0), stalled at
                # 0.64 m at tilt 29 / roll 20 against a wall, frozen to the end
                why.append(f'({gx:.1f},{gy:.1f}) leaning 10+ deg')
                continue
            if BOX_TILES and getattr(self, 'cells', None) is not None:
                # a stairs-like or tall track in a cell on the way: not a blind straight walk
                # at it in the walking gait, the look and crossing flow takes it. Real dog 25
                # Nov troughs run 2: the cell "stairs-like: a look first", then "walking 1.20 m
                # straight at it in rug_general" onto the ribs, hind legs caught in a gap
                here_c = self.cells.of(robot[0], robot[1])
                on_way = None
                for k_ in range(1, 11):
                    c_k = self.cells.of(robot[0] + k_ / 10.0 * dist * math.cos(yaw),
                                        robot[1] + k_ / 10.0 * dist * math.sin(yaw))
                    if c_k is not None and c_k != here_c:
                        on_way = self.stairs_like_in(c_k)
                        if on_way is not None:
                            break
                if on_way is not None:
                    why.append(f'({gx:.1f},{gy:.1f}) {on_way.type} {on_way.id} on the way')
                    continue
            state['walked'].append((gx, gy))
            self.log(f'explore: no plan to ({gx:.1f},{gy:.1f}); walking {dist:.2f} m straight '
                     f'at it in {gait} (the SLAM map is clear that way)')
            self.set_state('EXPLORE:WALK')
            if self.face_to_walk(gx, gy, 5.0, 1.5) is None:
                # still facing elsewhere (on a cell it won't turn on): walking now goes
                # straight into whatever it faces (round 5 seed 3: 7 wall hits, 1 deg turned)
                self.log(f'explore: could not turn towards ({gx:.1f},{gy:.1f})')
                stuck.append((robot[0], robot[1], yaw))
                return True
            if BOX_TILES and self.leaning_steep(10.0):
                # the turn left it leaning (a foot on the stairs or a tile): no blind
                # walk from there. B real_700r17: tilt 28, z +0.16 after the turn, the 1.02 m
                # walk in rug_general, fell at a 28 cm edge
                self.log(f'explore: leaning 10+ deg after the turn: no blind walk to '
                         f'({gx:.1f},{gy:.1f})')
                stuck.append((robot[0], robot[1], yaw))
                return True
            if (self.walk_straight(dist, gait) or 0.0) < 0.05:
                stuck.append((robot[0], robot[1], yaw))
                self.back_off(0.25)
            return True
        backs = state.setdefault('curtain_backs', [])
        if blocked and not self.done_curtain() and not near_any(robot[:2], backs, 0.4):
            # unknown space right behind a "wall" under 0.7 m ahead, with the curtain still to
            # do: from that close the sensors see only the gap under a cloth, never the cloth
            # (3x6 round 17 seed 105: stood 0.1 m from the curtain to the end). Face it, step
            # back to about a metre and look.
            gx, gy, yaw, free = min(blocked, key=lambda b: b[3])
            if free < 0.7:
                backs.append(tuple(robot[:2]))
                self.log(f'explore: a wall {free:.2f} m ahead with unknown space behind: '
                         'stepping back to look at it from a metre')
                self.set_state('EXPLORE:LOOK_BACK')
                self.face(gx, gy, min_deg=15.0)
                self.back_off(max(0.2, 1.0 - free))
                self.sleep(3.0)
                return True
        self.log(f'explore: nothing to walk to ({len(goals)} goals): {why}')
        return False

    def track_ahead(self, robot, reach=1.6):
        """The nearest confirmed, typed, uncrossed track with its entry up to `reach` m in front
        and roughly facing the same way, or None."""
        if self.obstacles is None:
            return None
        c, s = math.cos(robot[2]), math.sin(robot[2])
        best = None
        for o in self.obstacles.obstacles:
            if o.crossed or not o.confirmed or o.type == 'unknown':
                continue
            x, y, yaw = pose_xyyaw(o.entry_pose)
            along, lateral = c * (x - robot[0]) + s * (y - robot[1]), \
                -s * (x - robot[0]) + c * (y - robot[1])
            off = abs(math.atan2(math.sin(yaw - robot[2]), math.cos(yaw - robot[2])))
            if 0.0 < along < reach and abs(lateral) < 0.5 and off < math.radians(50) and \
                    (best is None or along < best[0]):
                best = (along, o)
        return None if best is None else best[1]

    def walkable(self, o):
        """A confirmed track Nav2 walks over by itself (nav_through_types). Not a step up (a
        ~20 cm box tile): the crossing manager crosses it in the step-up gait at STEPUP_SPEED.
        The walk-over went on in explore_walk_gait at walk speed and fell at the 19-20 cm edge
        of the first box tile in both 3x5_real trials (285bbf4, t1b/t2b)."""
        if is_step_up(getattr(o, 'entry_step_height', 0.0), o.type):
            return False
        return o.confirmed and o.type in self.nav_through

    def free_over_terrain(self, g, x, y, yaw, skip=0.35, max_range=4.0, half_width=0.15):
        """free_distance, with occupied map cells on an uncrossed terrain track counted as
        floor: the start pocket's blocks show as obstacles on the SLAM map, so the straight
        walk at the cell past them found under 0.8 m clear and was never taken (550 r429 G b,
        r430 G b walked north into the room instead)."""
        c, s = math.cos(yaw), math.sin(yaw)
        H, W = g.data.shape
        terrain = [t for t in (self.obstacles.obstacles if self.obstacles else [])
                   if not t.crossed and t.depth >= 0.05 and
                   (t.type.startswith('terrain') or t.type == 'course_step')]
        d = skip
        while d <= max_range:
            for off in (-half_width, 0.0, half_width):
                px, py = x + d * c - off * s, y + d * s + off * c
                i, j = g.cell(px, py)
                if 0 <= i < H and 0 <= j < W and g.data[i, j] >= OCC_MIN and \
                        not any(self.point_on_track(t, px, py, 0.1) for t in terrain):
                    return d
            d += g.res * 0.5
        return max_range

    def point_on_track(self, t, x, y, margin):
        tx, ty, tyaw = pose_xyyaw(t.entry_pose)
        tt = self.config.type_by_name(t.type)
        d = tt.extent(t.depth) if tt is not None else t.depth
        u = math.cos(tyaw) * (x - tx) + math.sin(tyaw) * (y - ty)
        v = -math.sin(tyaw) * (x - tx) + math.cos(tyaw) * (y - ty)
        return -margin < u < d + margin and abs(v) < t.face_width / 2 + margin

    def on_other_track(self, x, y, oid, margin=0.15):
        """Is (x, y) on a track other than oid (not crossed, any type, typed or not)?"""
        for t in (self.obstacles.obstacles if self.obstacles else []):
            if t.id == oid or t.crossed or t.depth < 0.05:
                continue
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            tt = self.config.type_by_name(t.type)
            d = tt.extent(t.depth) if tt is not None else t.depth
            u = math.cos(tyaw) * (x - tx) + math.sin(tyaw) * (y - ty)
            v = -math.sin(tyaw) * (x - tx) + math.cos(tyaw) * (y - ty)
            if -margin < u < d + margin and abs(v) < t.face_width / 2 + margin:
                return True
        return False

    def gateway_cell_first(self, t, robot):
        """A walk (frontier target) to the middle of the cell holding gateway t's stand-off
        spot when the dog is in another cell 1.5 m+ from it, once per track and cell; else
        None. 556 r445 G b: "crossing terrain_cell 40 into (3,2)" from (2,0), 2 m off, "no
        direct way" to the pre-stage, then the way west to the stairs marked blocked."""
        cells = getattr(self, 'cells', None)
        if cells is None:
            return None
        sx, sy = t[2][1], t[2][2]
        if math.hypot(sx - robot[0], sy - robot[1]) <= 1.5:
            return None
        ac, cur = cells.of(sx, sy), cells.of(robot[0], robot[1])
        if ac is None or ac == cur:
            return None
        seen = self.__dict__.setdefault('cw_gate_approach', set())
        if (t[2][0].id, ac) in seen:
            return None
        (ax, ay), _ = cell_centre(cells, ac)
        if self.plan_path(ax, ay) is None:
            return None
        seen.add((t[2][0].id, ac))
        self.log(f'walk: {t[2][0].type} {t[2][0].id}: into cell {ac} by its stand-off spot '
                 'first')
        return (0.0, 'frontier', SimpleNamespace(
            goal=(ax, ay), centroid=(ax, ay), size=1.0,
            facing=math.atan2(ay - robot[1], ax - robot[0])))

    def onto_cell_line(self, x, y, ax):
        """(x, y) moved sideways onto the middle line of its row of cells along map yaw ax
        (a multiple of 90 deg), inside the course. 550 r428 G b: terrain_cell 4 east of the
        start read at (0.72,0.23) yaw -28, 1.6 m deep; squared about its middle it still ran
        along y = -0.15, outside the course, and every walk over it was refused."""
        cells = getattr(self, 'cells', None)
        if cells is None:
            return x, y
        b = cells.bounds
        sx, sy, syaw = b.start
        co, si = math.cos(syaw), math.sin(syaw)
        u, v = b.local(x, y)
        if abs(math.cos(ax - syaw)) > 0.7:      # along the course's u axis: fix v
            j = min(max(int(math.floor((v - b.ymin) / cells.cell)), 0), cells.nj - 1)
            v = b.ymin + (j + 0.5) * cells.cell
        else:
            i = min(max(int(math.floor((u - b.xmin) / cells.cell)), 0), cells.ni - 1)
            u = b.xmin + (i + 0.5) * cells.cell
        return sx + co * u - si * v, sy + si * u + co * v

    def walk_over(self, o, state=None):
        """Nav2 to a spot just past the far edge of walkable track o, heading along it. True if
        it got there; the track is then marked crossed, as the crossing manager would."""
        x, y, yaw = pose_xyyaw(o.entry_pose)
        t = self.config.type_by_name(o.type)
        depth = t.extent(o.depth) if t is not None else o.depth
        ax = round(yaw / (math.pi / 2)) * (math.pi / 2)
        off = abs(math.atan2(math.sin(yaw - ax), math.cos(yaw - ax)))
        if o.type not in ('stairs', 'curtain', 'unknown') and \
                math.radians(5) <= off <= math.radians(40):
            # (from 5 deg: 547 r504 G b's terrain_cell 27 at yaw 99, 1.96 m deep, read "far
            # side outside the course" and the right route north stayed refused to the end)
            # square to the grid about its middle, as the crossing manager does: 550's
            # blocks at yaw -22 to -37 gave "its far side is outside the course"
            # (the entry kept along the axis, as the crossing manager does since r428)
            h = 0.5 * max(float(o.depth), 0.0)
            mx, my = x + h * math.cos(yaw), y + h * math.sin(yaw)
            a = math.cos(ax) * (x - mx) + math.sin(ax) * (y - my)
            mx, my = self.onto_cell_line(mx, my, ax)
            x, y, yaw = mx + a * math.cos(ax), my + a * math.sin(ax), ax
            depth *= math.cos(off)
        c, s_ = math.cos(yaw), math.sin(yaw)
        past = None
        # not outside the course: the floor past the outer wall shows free over the 55 cm walls
        # (4x6b round 48: goals at (3.6,-0.5), (4.3,1.4), (4.0,4.7) on a 4 x 6 m course, each an
        # 18 s timeout). A free-line check on the SLAM map instead hit the cells' own boards
        # (round 50: "a wall 0.38 m in" on most cells, then 60 s crossings)
        def inside(px, py):
            return self.bounds is None or self.bounds.inside(px, py, 0.4)
        for extra in (0.55, 0.40, 0.30):
            gx, gy = x + (depth + extra) * c, y + (depth + extra) * s_
            # not on the next obstacle: the collision monitor stops the dog at anything raised
            # it hasn't been told is passable, and the walk times out short of the goal (4x6
            # round 47 seed 504: "failed to make progress" at the next cell in a row)
            # and clear on the costmap Nav2 plans on: a goal 0.29 m from the outer wall had no
            # plan (round 56 seed 506, most walk-overs "3 Nav2 recoveries")
            if inside(gx, gy) and self.known_free(gx, gy, r=0.1) and \
                    self.goal_clear(gx, gy) and not self.on_other_track(gx, gy, o.id):
                past = (gx, gy)
                break
        if past is None:            # a wall or another cell right behind it: its far half
            cell = self.cells.cell if getattr(self, 'cells', None) else 1.02
            # (no "try it as the curtain" suspects: caven 2026-11-21)
            far = max(depth / 2, depth - 0.25)
            past = (x + far * c, y + far * s_)
            mid = (x + 0.5 * cell * c, y + 0.5 * cell * s_)
            if self.bounds is not None and not self.bounds.inside(*past, 0.2) and \
                    off <= math.radians(40) and self.bounds.inside(*mid, 0.2):
                # a terrain cell in a turn of the route, crossed towards the outer wall: a full
                # cell in, the way on is to a side (caven 2026-11-11: terrain in the 90 deg turns
                # too). Onto its middle, where the walk turns in 30 deg steps and goes on. 558's
                # rubble in (3,0), the only way to (4,0) and the stairs, was "outside the
                # course" in every run (r459 G b), 6 runs stopped there
                self.log(f'walk over {o.type} {o.id}: a turn cell at the outer wall: onto its '
                         'middle')
                past = mid
            if self.bounds is not None and not self.bounds.inside(*past, 0.2):
                # a track seen side-on points out of the course (round 58 seed 507: a goal at
                # (4.7,0.2) on a 4 m wide course): no walk-over, the crossing manager lines up. Only
                # clearly outside: 0.4 m in refused a cell along the outer wall (round 59)
                self.log(f'walk over {o.type} {o.id}: its far side is outside the course')
                self.__dict__.setdefault('side_on', set()).add(o.id)
                return False
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if robot is not None and self.track_under(robot) is None and not self.raised():
            # turn on the floor first: MPPI won't turn the 66 x 40 cm footprint in a 1 m cell
            # beside an unconfirmed cell, and Nav2 spent its 25 s in recoveries (4x6b round 47
            # seed 504, "Optimizer fail to compute path" at once, every walk-over)
            mx, my = x + depth / 2 * c, y + depth / 2 * s_
            self.face(mx, my, min_deg=30.0, dwell=0.3)
            robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
        d = math.hypot(past[0] - robot[0], past[1] - robot[1]) if robot else 2.0
        self.set_state(f'EXPLORE:WALK_OVER:{o.type}')
        if self.plan_path(*past) is None:
            # no Nav2 plan over it: straight to the crossing manager. Nav2 tries ended in "3
            # recoveries, no way there" after 10-35 s each (4x6b_boards round 138 seed 512,
            # caven 2026-11-12: cross those cells rather than hand them to Nav2)
            self.log(f'walk over {o.type} {o.id}: no Nav2 plan to ({past[0]:.1f},'
                     f'{past[1]:.1f}): crossing it instead')
            ok = False
        else:
            self.log(f'walking over {o.type} {o.id} with Nav2 to ({past[0]:.1f},{past[1]:.1f})')
            ok = self.goto(past[0], past[1], math.degrees(yaw), timeout=min(18.0, 10.0 + 5.0 * d))
            # Nav2 "arrives" still moving: stand still before anyone switches gait (a route walk
            # set its gait right after, "gait switch while moving"). The turn-step pause, not
            # 0.6 s: off a terrain cell onto floor height the dog needs to settle (caven
            # 2026-11-21, the real dog flipped there)
            self.stop()
            self.sleep(self.get_parameter('terrain_turn_pause').value)
        if not ok:
            # Nav2 timed out but the dog got over it anyway: past its far edge on the crossing
            # line. 541 r290 laptop logged "new cell" 4 s into an 18 s walk-over timeout, then
            # spent 60 s lining up and crossing the same cell again
            now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if now is not None:
                along = c * (now[0] - x) + s_ * (now[1] - y)
                lat = -s_ * (now[0] - x) + c * (now[1] - y)
                # (just past it, not anywhere further on the line: 549 r461 E "crossed"
                # course_step 2 by the start from 4.26 m past it)
                if depth + 0.15 < along < depth + 1.0 and abs(lat) < 0.5 and \
                        self.track_under(now) is None:
                    self.log(f'walk over {o.type} {o.id}: Nav2 stopped, but the dog is '
                             f'{along - depth:.2f} m past its far edge: crossed')
                    ok = True
        if not ok:
            ok = self.walk_over_straight(o, past)
        if ok:
            self.crossed_pub.publish(UInt32(data=int(o.id)))
            if state is not None:
                state['crossed'].add(o.id)
        self.log(f'walk over {o.type} {o.id}: {ok}')
        return ok

    def walk_over_straight(self, o, past):
        """Nav2 didn't get over walkable track o: walk straight at past in explore_walk_gait
        when the dog faces it within 10 deg from off the track or along it, and the SLAM map is
        clear that far. True if it ended up there (within 0.3 m)."""
        gait = self.get_parameter('explore_walk_gait').value
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if not gait or self.map is None or robot is None:
            return False
        dx, dy = past[0] - robot[0], past[1] - robot[1]
        dist = math.hypot(dx, dy)
        err = math.atan2(dy, dx) - robot[2]
        err = abs(math.atan2(math.sin(err), math.cos(err)))
        if 0.2 <= dist <= 3.0 and math.radians(10) < err < math.radians(100):
            # turn to it first (face() keeps to small steps on a terrain cell): 541's start
            # cell is half under the stones' footprint, Nav2 has no plan from inside it
            # ("Starting point in lethal space") and the dog, facing 40-60 deg off, never
            # walked over them (r282 F, 62 planner refusals, curtain never reached)
            self.face(past[0], past[1], min_deg=5.0, dwell=0.3)
            robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
            dx, dy = past[0] - robot[0], past[1] - robot[1]
            dist = math.hypot(dx, dy)
            err = math.atan2(dy, dx) - robot[2]
            err = abs(math.atan2(math.sin(err), math.cos(err)))
        # 10 deg, not 20, and a wider strip: 1.42 m at up to 20 deg off ended in the wall beside
        # the cell (4x6b round 68 seed 501)
        if dist < 0.2 or dist > 3.0 or err > math.radians(10):
            return False
        free = free_distance(Grid.from_msg(self.map), robot[0], robot[1], robot[2], skip=0.35,
                             max_range=dist + 0.6, half_width=0.26)
        walk = min(dist, free - self.config.robot_length / 2 - 0.10)
        if walk < dist - 0.3:
            return False
        # only over floor SLAM has seen: unknown counts as clear above, and a wall across a
        # turn cell's far side that the map didn't show yet took the straight walk 1.44 m into
        # it, twice at the same spot (4x6b rounds 68-69 seed 501)
        g = Grid.from_msg(self.map)
        c, s_ = math.cos(robot[2]), math.sin(robot[2])
        H, W = g.data.shape
        unseen = 0
        for k in range(int((walk + self.config.robot_length / 2) / 0.1) + 1):
            i, j = g.cell(robot[0] + 0.1 * k * c, robot[1] + 0.1 * k * s_)
            if not (0 <= i < H and 0 <= j < W) or g.data[i, j] < 0:
                unseen += 1
        if unseen > 1:
            self.log(f'walk over {o.type} {o.id}: Nav2 didn\'t, and {unseen * 0.1:.1f} m of the '
                     'straight line is unseen: not walking it blind')
            return False
        self.log(f'walk over {o.type} {o.id}: Nav2 didn\'t, walking {walk:.2f} m straight')
        self.set_state(f'EXPLORE:WALK_OVER_STRAIGHT:{o.type}')
        self.walk_straight(walk, gait, ignore={o.id})
        now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        return now is not None and math.hypot(past[0] - now[0], past[1] - now[1]) < 0.3 + \
            (dist - walk)

    def stairs_cross_back(self, robot):
        """caven 26 Nov card "Yes, one crossing back": the stairs done, the exit row swept with
        no way to the final cell from this side: cross the stairs back ONCE, as the stairs (the
        crossing manager's stairs plan, from the far-side track the detector made of them), the
        stairs credit kept. B tr1184 / E tr1165 t2 crossed them away from the final cell. True
        if it crossed."""
        if getattr(self, 'stairs_recrossed', False) or robot is None or self.obstacles is None \
                or not self.done_type('stairs') or (self.time_left() or 0.0) < 60.0 or \
                os.environ.get('LITE3_STAIRS_RECROSS', 'true').lower() in ('0', 'false', 'no'):
            return False
        if self.raised() or self.up_on_box() or self.leaning_steep(10.0):
            # not from up on a tile: F tr1259 t1 on the blocks in (3,2) beside the final cell,
            # "crossing the stairs back once", then "on a box tile, no Nav2 leg". Off it first
            # (the once is kept for later)
            return False
        self.stairs_recrossed = True
        cands = [o for o in self.obstacles.obstacles
                 if getattr(o, 'confirmed', False) and self.on_crossed_stairs(o) and
                 (o.type in ('stairs', 'unknown', 'course_step') or self.stairs_shaped(o)) and
                 self.track_in_course(o) and self.faces_back_over_stairs(o)]
        if not cands:
            self.log('exit: no way to the final cell from this side, and no far-side track of the '
                     'crossed stairs to cross back over')
            return False
        o = min(cands, key=lambda t: math.hypot(pose_xyyaw(t.entry_pose)[0] - robot[0],
                                                pose_xyyaw(t.entry_pose)[1] - robot[1]))
        self.log(f'exit: no way to the final cell from this side: crossing the stairs back once '
                 f'({o.type} {o.id}, caven 26 Nov), {self.time_left():.0f} s left')
        self.stairs_recross_now = True
        try:
            ok = self.cross_track(o)
        finally:
            self.stairs_recross_now = False
        self.log(f'exit: stairs crossed back: {"yes" if ok else "no"}')
        return bool(ok)

    def faces_back_over_stairs(self, o):
        """A cross-back candidate: rail-high (0.55 m+) or typed stairs, facing back the way the
        credited crossing went (entry yaw within 45 deg of its reverse). H tr1400 crossed
        "back" over unknown 10, the cabinets 1 m from stairs 24, not the stairs."""
        sp = getattr(self, 'stairs_credit_pose', None)
        h = float(getattr(o, 'max_height', 0.0) or 0.0)
        if o.type != 'stairs' and h < 0.55:
            return False
        if sp is None:
            return True
        yaw = pose_xyyaw(o.entry_pose)[2]
        d = math.atan2(math.sin(yaw - sp[2] - math.pi), math.cos(yaw - sp[2] - math.pi))
        return abs(d) < math.radians(45.0)

    def on_crossed_stairs(self, o):
        """A track (not crossed itself) within 0.6 m of the entry of the track the stairs
        credit went to: those stairs again under a new id."""
        sx = getattr(self, 'stairs_credit_xy', None)
        if sx is None or o is None or getattr(o, 'crossed', False) or \
                o.id in getattr(self, 'crossed_ids', set()):
            return False
        x, y = pose_xyyaw(o.entry_pose)[:2]
        # 1.2 m for a step-like track (the flight's own steps or landing re-tracked: L tr217
        # t2 crossed course_step 24 at the stairs' foot after the credit and froze at tilt 17
        # to the end), 0.6 m for anything else
        step_like = o.type in ('stairs', 'course_step', 'unknown') or self.stairs_shaped(o)
        reach = 1.2 if step_like else 0.6
        if math.hypot(x - sx[0], y - sx[1]) < reach:
            return True
        sp = getattr(self, 'stairs_credit_pose', None)
        if step_like and sp is not None:
            # or within 0.8 m of the crossed flight's footprint (entry to far end): G tr569 t2
            # crossed stairs 21, then "course_step 25: stairs-shaped (h 0.62): crossing it as
            # the stairs" from the far end, back on the wrong side, frozen at tilt 12
            c, s_ = math.cos(sp[2]), math.sin(sp[2])
            a = c * (x - sp[0]) + s_ * (y - sp[1])
            b = -s_ * (x - sp[0]) + c * (y - sp[1])
            da = max(0.0, -a, a - sp[3])
            return math.hypot(da, max(0.0, abs(b) - 0.5)) < 0.8
        if sp is not None:
            # any other label too, facing back the way the stairs were crossed (120+ deg off)
            # with its entry within 0.7 m of the flight's footprint: the stairs from their far
            # end. H tr742 t2 crossed them as course_step 20 into (4, 2), then "terrain_triangles
            # 15: stairs-shaped (h 0.66, face 0.99): crossing it as the stairs" back into (4, 0).
            # (A tile past the stairs faces the same way: not caught)
            oyaw = pose_xyyaw(o.entry_pose)[2]
            dyaw = math.atan2(math.sin(oyaw - sp[2]), math.cos(oyaw - sp[2]))
            if abs(dyaw) > math.radians(120.0):
                c, s_ = math.cos(sp[2]), math.sin(sp[2])
                a = c * (x - sp[0]) + s_ * (y - sp[1])
                b = -s_ * (x - sp[0]) + c * (y - sp[1])
                da = max(0.0, -a, a - sp[3])
                return math.hypot(da, max(0.0, abs(b) - 0.5)) < 0.7
        return False

    def curtain_in_tile(self, o):
        """The confirmed terrain track whose footprint holds a curtain track's entry point
        more than 0.3 m in from its entry face, else None. A curtain hangs
        between cells, at a tile's edge at most (trial 1's real one sits on the blocks entry):
        one deep inside a tile is the tile. E tr374 t1: curtain 9 at (0.26,3.18), 0.76 m
        into trial 1's blocks at the exit corner, crossed with ~25 s left."""
        if o is None or not str(o.type).startswith('curtain') or self.obstacles is None:
            return None
        x, y = pose_xyyaw(o.entry_pose)[:2]
        for t in self.obstacles.obstacles:
            if t.id == o.id or not t.confirmed or not str(t.type).startswith('terrain'):
                continue
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            c, s_ = math.cos(tyaw), math.sin(tyaw)
            a = c * (x - tx) + s_ * (y - ty)
            b = -s_ * (x - tx) + c * (y - ty)
            w = max(t.face_width, t.entry_width) / 2
            # (0.3 m past the entry face, 0.10 m short of the far edge, 0.05 m in from the
            # sides: curtain 9 was 0.76 m past the blocks' entry and 0.39 m off its centre
            # line, half width 0.46)
            if 0.3 < a < max(t.depth, 0.3) - 0.1 and abs(b) < w - 0.05:
                return t
        return None

    def mark_passed_over(self, o, start, end):
        """After a curtain crossing: a confirmed terrain or course-step track (never the
        stairs) whose footprint the straight line from start to end ran along, with the dog
        ending past its far edge, was crossed too. H tr513 t2: the trial 2 curtain hangs on
        the pipe tile; course_step 20 stayed uncrossed after curtain 1 went through at 87 s,
        and the explore gateway took the dog back over the pipe at 122 s (frozen to the end)."""
        if start is None or end is None or self.obstacles is None:
            return
        seg = math.hypot(end[0] - start[0], end[1] - start[1])
        if seg < 0.5:
            return
        # kept for tracks first seen later (D tr514 t2: the pipe tracked from the far side as
        # course_step 29 after curtain 1's +0.22 m crossing, then revisited, tilt 32)
        self.__dict__.setdefault('curtain_passes', []).append((start, end, o.id, o.type))
        for t in self.obstacles.obstacles:
            self.passed_over_by(t, start, end, o.id, o.type)

    def passed_over_by(self, t, start, end, oid, otype):
        """Track t lies on the straight curtain crossing start -> end (mark_passed_over): mark
        it crossed too. True if it is (or already was) marked."""
        po = self.__dict__.setdefault('passed_over_ids', set())
        if t.id in po:
            return True
        tile_like = str(t.type).startswith('terrain') or t.type == 'course_step' or \
            (t.type == 'unknown' and float(getattr(t, 'max_height', 0.0)) < 0.42 and
             not self.stairs_shaped(t))
        # (an unknown too, under stairs height: the detector has no pipe type. G tr526 t2's
        # pipe was unknown 20, tracked from the far side after curtain 1)
        if t.id == oid or t.crossed or t.id in getattr(self, 'crossed_ids', set()) or \
                not t.confirmed or not tile_like:
            return False
        tx, ty, tyaw = pose_xyyaw(t.entry_pose)
        c, s_ = math.cos(tyaw), math.sin(tyaw)

        def ab(px, py):
            return (c * (px - tx) + s_ * (py - ty), -s_ * (px - tx) + c * (py - ty))
        a0, b0 = ab(start[0], start[1])
        a1, b1 = ab(end[0], end[1])
        depth = max(t.depth, 0.3)
        w = max(t.face_width, t.entry_width) / 2
        # along its axis either way (travel within 30 deg of the track's yaw, or of its
        # reverse: D tr514 t2's pipe was tracked from the far side, yaw -93 against the
        # curtain crossing's +88), from before one face to past the other, inside its width
        cosd = math.cos(math.atan2(end[1] - start[1], end[0] - start[0]) - tyaw)
        lim = math.cos(math.radians(30))
        fwd = cosd > lim and a0 < 0.15 and a1 > depth and abs(b1) < w
        rev = cosd < -lim and a0 > depth - 0.15 and a1 < 0.0 and abs(b1) < w
        # or its middle on the path walked, whatever its fitted yaw (G tr526 t2: triangles 15
        # fitted at yaw -139 on the pipe tile curtain 1 had crossed)
        mx, my = tx + depth / 2 * c, ty + depth / 2 * s_
        seg = math.hypot(end[0] - start[0], end[1] - start[1])
        ux, uy = (end[0] - start[0]) / seg, (end[1] - start[1]) / seg
        along_m = ux * (mx - start[0]) + uy * (my - start[1])
        lat_m = -uy * (mx - start[0]) + ux * (my - start[1])
        on_path = 0.2 < along_m < seg - 0.1 and abs(lat_m) < 0.4
        if fwd or rev or on_path:
            po.add(t.id)
            self.log(f'{t.type} {t.id}: passed over on the {otype} {oid} crossing: '
                     'crossed too')
            return True
        return False

    def passed_over_any(self, t):
        """Track t (maybe first seen after it) lies on an earlier curtain crossing."""
        if t.id in getattr(self, 'passed_over_ids', ()):
            return True
        return any(self.passed_over_by(t, st, en, oid, oty)
                   for st, en, oid, oty in getattr(self, 'curtain_passes', ()))

    def cross_track(self, o):
        """Cross track o with the crossing manager. True if crossed."""
        if not self.track_in_course(o):
            # outside the outer wall (a curtain seen through a gap, E real_718d): not on any
            # route through the course
            self.log(f'route: {o.type} {o.id} is outside the course: not crossing it')
            return False
        if self.on_crossed_stairs(o) and not getattr(self, 'stairs_recross_now', False):
            # a new track on the stairs already crossed: A tr203 t2 crossed the real stairs as
            # course_step 16, they came back as '21:unknown?' 0.3 m off, and it went back
            # over them in rug_general (569d967: never back over the stairs once crossed)
            self.log(f'route: {o.type} {o.id} is on the stairs crossed before: not crossing it')
            return False
        if self.curtain_in_tile(o) is not None:
            t_ = self.curtain_in_tile(o)
            self.log(f'route: {o.type} {o.id} lies inside {t_.type} {t_.id}: not a curtain, '
                     'not crossing it')
            return False
        if MissionRunner.stairs_too_tall(self, o):
            self.log(f'route: stairs {o.id} is {o.max_height:.2f} m tall, over {STAIRS_MAX_H:.2f}: a wall, '
                     'not crossing it')
            return False
        if getattr(self, 'no_rise_fails', {}).get(o.id, 0) >= 2:
            # two terrain crossings with no rise already: a wall, not a tile (K tr255_b14 t1:
            # triangles 8, route and last-resort crossings into the start cell's wall, 8 hits)
            self.log(f'route: {o.type} {o.id}: two crossings with no rise before: not again')
            return False
        if self.walkable(o) and self.walk_over(o):
            return True
        self.log(f'route: crossing {o.type} {o.id}')
        self.set_state(f'ROUTE:CROSS:{o.type}')
        g = CrossObstacle.Goal()
        g.obstacle_id = o.id
        g.obstacle_type = o.type
        MissionRunner.junction_note(self, o)
        lbl = getattr(self, 'route_label', None)
        self.cross_from = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        r = self.run_action(self.cross, g, 'cross_obstacle',
                            self.cross_time('stairs' if lbl in ('line-up', 'curtain', 'exit',
                                                                'exit row') else o.type))
        ok = r is not None and r.result.success
        self.log(f'route: cross {o.type} {o.id}: {ok} '
                 f'{r.result.message if r is not None else "no result"}')
        if ok:
            self.note_crossed(o, r.result.message)
        msg_ = r.result.message if r is not None else 'no result'
        if not ok and (r is None or 'stalled' in msg_ or 'needs a person' in msg_) and \
                str(o.type).startswith('terrain'):
            # the explore loop's no-rise count, for route and last-resort crossings too
            cf_ = self.cross_from
            at_ = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            rz_ = getattr(self, 'cross_rise', None)
            if cf_ is not None and at_ is not None and (rz_ is None or rz_ < 0.03) and \
                    math.hypot(at_[0] - cf_[0], at_[1] - cf_[1]) < 0.5:
                nr_ = self.__dict__.setdefault('no_rise_fails', {})
                nr_[o.id] = nr_.get(o.id, 0) + \
                    (2 if r is not None and 'a wall, not a tile' in r.result.message else 1)
                self.publish_written_off()
                if nr_[o.id] >= 2:
                    self.log(f'route: {o.type} {o.id}: two crossings with no rise and no way '
                             'in: a wall, not a tile, not again')
                    self.gave_up = getattr(self, 'gave_up', set()) | {o.id}
                    tot = self.__dict__.setdefault('gave_up_total', {})
                    tot[o.id] = max(tot.get(o.id, 0), 2)
        if not ok and r is not None and 'on a box tile: no Nav2 leg' in r.result.message:
            # (the last-resort crossings too: A real_710i "route: cross curtain 2 ... on a box
            # tile" every time, nothing moved it off)
            if not self.off_box_towards(o) and not self.align_on_box(o):
                self.off_box_back()
        if not ok and r is not None and 'onto that tile first' in r.result.message:
            self.onto_lineup_tile(o)
        if not ok and r is not None and NEEDS_PERSON in r.result.message and \
                not self.carry_on_after_stall(o, r.result.message):
            raise NeedsOperator(r.result.message)
        return ok

    def note_crossed(self, o, msg=''):
        """Remember the type of a track crossed: /obstacles says so only on its next message,
        and a crossed track can be re-detected under a new id (4x6b round 70 seed 503: stairs
        and curtain done, yet "looking at unknown 27" until the reserve sent it out at 65 s)."""
        self.__dict__.setdefault('crossed_types', set())
        self.__dict__.setdefault('crossed_ids', set()).add(o.id)
        self.__dict__.setdefault('crossed_order', []).append(o)
        self.last_cross = (o.id, time.monotonic())
        done_as = re.search(r'\((\w+)\)\s*$', msg or '')
        end_pose = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) \
            if getattr(self, 'tf_buffer', None) is not None else None
        start_pose = getattr(self, 'cross_from', None)
        now = next((t for t in (self.obstacles.obstacles if self.obstacles else [])
                    if t.id == o.id), None)
        tall = max(getattr(o, 'max_height', 0.0), getattr(now, 'max_height', 0.0) or 0.0) > 0.5
        # Off since r210: of four curtain tracks crossed "as terrain_cell" since r201, three
        # were the real curtain (540 r206, 542 r210 sent back for it; 540 r210 saved only by
        # the height check) and one the cell in front (540 r201). Kept for the log line only.
        if False and o.type == 'curtain' and done_as and done_as.group(1) != 'curtain' and not tall:
            # (a track over 0.5 m high was the cloth itself, whatever its end label: 540
            # crossed its real curtain 1 "as terrain_cell" and went back for it, r206)
            # the curtain track crossed as something else: 540 "cross curtain 2: True crossed
            # obstacle 2 (terrain_cell)" took the cell in front for the curtain and never went
            # back for it (r195, r198, r201)
            self.log(f'curtain {o.id} crossed as {done_as.group(1)}: the curtain is not done')
        elif o.type == 'stairs' and done_as and done_as.group(1) not in ('stairs', 'curtain'):
            # the crossing manager already reports a stairs track planned as the stairs and
            # relabelled on the way as "(stairs)": anything else was not the stairs. 544 took
            # its triangles cell for the stairs and looked for the exit with the real stairs
            # still to do (r212)
            self.log(f'stairs {o.id} crossed as {done_as.group(1)}: the stairs are not done')
        else:
            self.crossed_types.add(o.type)
            if o.type == 'stairs':
                self.stairs_credit_xy = pose_xyyaw(o.entry_pose)[:2]
                self.stairs_credit_pose = (*pose_xyyaw(o.entry_pose), max(float(o.depth), 0.95))
                self.stairs_credit_id = o.id
        if 'curtain' not in self.crossed_types and self.walked_through_curtain():
            self.crossed_types.add('curtain')
        if str(o.type).startswith('curtain'):
            self.mark_passed_over(o, start_pose, end_pose)
        if msg:
            # the crossing manager's own type at the end ("crossed obstacle 11 (stairs)"):
            # the stairs picked as triangles and relabelled course_step afterwards left the
            # mission without its exit, 163 s left (4x6c round 110 seed 510)
            m = re.search(r'\((stairs|curtain)\)', msg)
            if m:
                self.crossed_types.add(m.group(1))
        rise = getattr(self, 'cross_rise', None)
        if rise is not None:
            self.log(f'{o.type} {o.id}: body rose {rise:+.2f} m over the start floor on that crossing')
            if rise >= 0.12:
                # never backed onto again (stairs_free_behind)
                self.__dict__.setdefault('high_crossed', set()).add(o.id)
            if rise < float(os.environ.get('LITE3_FLAT_PHANTOM_RISE', '0.06')) and \
                    o.type not in ('stairs', 'curtain', 'curtain?'):
                # flat floor: no tile there, a phantom (caven's arena B run 26 Nov: the start
                # cell's own front edge, terrain_cell 10, "crossed" +0.04, then "boxed in past
                # terrain_cell 10: walking back over it"). Never a cell again, never walked
                # back over
                self.log(f'{o.type} {o.id}: rose under 6 cm: flat floor, not a tile (phantom)')
                self.__dict__.setdefault('flat_crossed', set()).add(o.id)
                self.__dict__.setdefault('not_cells', set()).add(o.id)
        # (not off a terrain cell's own height with typed stairs tracked elsewhere: 558 r452 G
        # a rose 0.11 m on terrain_triangles 31 next to stairs 35 and left them uncrossed; the
        # real flights read +0.15 m)
        other = o.type != 'stairs' and any(
            t.type == 'stairs' and t.id != o.id and not t.crossed and
            getattr(t, 'confirmed', False)
            for t in (self.obstacles.obstacles if getattr(self, 'obstacles', None) else []))
        # under LITE3_BOX_TILES only a track typed stairs or course_step: a 20 cm box tile
        # reads +0.16-0.20 m, the same as the stairs (3x5_real tr1: terrain_cell 1, triangles
        # 5 and curtain 1 onto the pipe box all "climbed ... the stairs are done")
        # (course_step only on a stairs-shaped track with a stairs-high rise: E real_719d's
        # troughs box crossed as "course_step 5" rose 0.20 m and read "the stairs are done")
        # (nor a course step while a confirmed stairs track is still uncrossed elsewhere: A
        # tr203 t2's course_step 16 "climbed 0.15 m: the stairs are done" at t141, the real
        # stairs 21 crossed only later, and the dog walked out of a wrong gap in between)
        # (not the stairs when the crossing manager says it crossed something else: A tr212
        # t2, "cross stairs 21: True crossed obstacle 27 (terrain_triangles)", +0.22 m, read
        # "the stairs are done", the real stairs never crossed)
        # (a course step too: I tr289 t2, "cross course_step 27: True crossed obstacle 27
        # (terrain_triangles)", +0.15 m, read "the stairs are done", stairs never crossed)
        # ('unknown' is no other type: G tr623 t2, "cross course_step 21: True crossed obstacle
        # 21 (unknown)", stairs-shaped, H-Step, +0.15 m, no credit, then the curtain recross 12
        # times from the final cell)
        other_done = o.type in ('stairs', 'course_step') and done_as is not None and \
            done_as.group(1) not in ('stairs', 'course_step', 'unknown') and \
            'stairs-shaped' not in (msg or '')
        ox_, oy_ = pose_xyyaw(o.entry_pose)[:2]
        # an unknown track beside a stairs-typed one, climbed like the stairs (0.12-0.17 m;
        # a 20 cm box reads 0.16-0.20): the stairs under another track. H tr227 t2: the real
        # stairs tracked as unknown 15, crossed +0.13 m (scorer: stairs yes), no credit, and
        # stairs 10/12/16 chased to the end
        unk_stairs = o.type == 'unknown' and rise is not None and 0.12 <= rise < 0.17 and \
            any(t.type == 'stairs' and t.id != o.id and
                math.hypot(pose_xyyaw(t.entry_pose)[0] - ox_,
                           pose_xyyaw(t.entry_pose)[1] - oy_) < 0.8
                for t in (self.obstacles.obstacles if getattr(self, 'obstacles', None) else []))
        # (no "remembered maybe-stairs track elsewhere" veto: C tr225 t2, H tr268 t2, G tr296
        # t2, G tr315 t2 all crossed the real stairs at (1.6,4.7) +0.13-0.15 m with the same
        # 22 cm box edge at (1.1,3.4) remembered; the scorer's "stairs no" in tr225/tr268 was
        # the stairs crossing put on the pipe's line-up spot, not a missed crossing)
        # crossed as "a stairs crossing" (the stairs-shaped unknown gateway): stairs for the
        # credit, whatever the track's type by the end. H tr1205 t2: unknown 19 h 0.62 w 0.81
        # crossed +0.13 m (scorer: stairs yes), its votes flipped to triangles meanwhile, no
        # credit, no final stop, then back onto the stairs and stuck
        gw_stairs = o.id in self.__dict__.get('unknown_stairs_logged', ())
        box_ok = (not BOX_TILES or o.type == 'stairs' or unk_stairs or gw_stairs or \
            (o.type == 'course_step' and rise is not None and rise < 0.17 and not other and
             self.stairs_shaped_crossing(o, now))) and not other_done
        # o as planned, not the track now: E real_717j's course_step 19 re-fit its entry to
        # the top step (4.43 from ~3.4) during the climb, and the dog 0.18 m past that read
        # "did not end across"; or 0.6 m+ along the axis from where the crossing began
        across = self.ended_across(o, end_pose, start_pose)
        if not across and rise is not None and 'stairs' not in self.crossed_types:
            self.log(f'{o.type} {o.id}: rose {rise:+.2f} m but did not end across it along its '
                     f'axis: no stairs credit')
        if BOX_TILES and not box_ok and not other and not other_done and \
                rise is not None and 0.12 <= rise < 0.17 and \
                across and 'stairs' not in self.crossed_types and \
                self.stairs_shaped_crossing(o, now):
            # (0.12 m+, was 0.10: G tr720 t2 "terrain_cell 11: rose +0.10 m on a stairs-wide
            # face": the scorer said stairs no, and the false credit then refused routes over
            # triangles 25 as "the stairs crossed before")
            # the real stairs crossed under another label: 3x5_real sp1 D n_711 (triangles 19,
            # crossed "(course_step)", h 0.63 w 0.82, +0.15 m) and D s_711 (triangles 18, h 0.62
            # w 0.80, +0.15 m), both "no exit gap seen and the stairs not found: exploring on"
            # to the end. Stairs read +0.12-0.15 m, a 20 cm box +0.19-0.20, so only a rise
            # under 0.17 m on a stairs-wide face with handrail-high sides counts
            self.log(f'{o.type} {o.id}: rose {rise:+.2f} m on a stairs-wide face with '
                     f'rail-high sides: the stairs are done')
            self.crossed_types.add('stairs')
            self.stairs_credit_xy = pose_xyyaw(o.entry_pose)[:2]
            self.stairs_credit_pose = (*pose_xyyaw(o.entry_pose), max(float(o.depth), 0.95))
            self.stairs_credit_id = o.id
        if box_ok and rise is not None and (across or o.type == 'stairs' or gw_stairs) and \
                rise >= (0.12 if unk_stairs or gw_stairs else
                         0.13 if other or o.type.startswith('terrain') else
                         0.12 if BOX_TILES and o.type == 'course_step' else STAIRS_CLIMB) and \
                'stairs' not in self.crossed_types:
            # climbed like the stairs, whatever the label: 542 r253 J crossed its real stairs
            # as course_step 27 (the scorer counted them) and went looking for the stairs
            # again with 44 s left; 542 r249 B the same as terrain_cell 58
            # (a course step under LITE3_BOX_TILES 0.12 m+: the real stairs read +0.12-0.15, the
            # pipe tile's 10 cm platform +0.10. B real_702r8: "course_step 11: climbed 0.10 m:
            # the stairs are done" with the real stairs never tracked)
            self.log(f'{o.type} {o.id}: climbed {rise:.2f} m on that crossing: the stairs are done')
            self.crossed_types.add('stairs')
            self.stairs_credit_xy = pose_xyyaw(o.entry_pose)[:2]
            self.stairs_credit_pose = (*pose_xyyaw(o.entry_pose), max(float(o.depth), 0.95))
            self.stairs_credit_id = o.id
        # only where the pose z is live (an earlier crossing rose 3 cm or more): a robot whose
        # z never moves must not undo its real stairs
        z_live = getattr(self, 'z_live', False)
        # (1.5 cm: a pose whose z never moves reads exactly 0. 549 r355 A crossed false
        # stairs 23 at +0.00 m with only flat crossings before, z not yet "live", and headed
        # out without the real stairs)
        if rise is not None and rise >= 0.015:
            self.z_live = True
        # (0.08, not 0.06: real stairs crossings rise 0.12-0.15 m (62 of r360-r373), once
        # +0.10 (546 r372 G, over time on them); 546 r371 I crossed the floor platform at
        # (2.55,4.59) as stairs 35, "done", with the real ones never found)
        if z_live and rise is not None and rise < 0.08 and 'stairs' in self.crossed_types and \
                not hasattr(self, 'stairs_t') and \
                (o.type == 'stairs' or (msg and '(stairs)' in msg)):
            # "crossed" as the stairs without climbing: not the stairs. 541 r292 G crossed
            # triangles typed stairs 15 (body +0.00 m), headed for the exit with 134 s left
            # and the real stairs never found; real crossings rise 0.15 m
            if o.type == 'stairs' and getattr(self, 'big_jump_seen', False) and \
                    msg and 'crossed' in msg:
                # after a real localisation jump the pose z can't be trusted: 559 r529 C
                # crossed its typed stairs 5 (the scorer counted them) 107 s after a 0.53 m
                # jump, read +0.02 m, undid them and explored the last 33 s instead of the exit
                self.log(f'{o.type} {o.id}: body rose only {rise:+.2f} m, but the map jumped '
                         'earlier (pose z not trusted): the stairs stay done')
            else:
                self.log(f'{o.type} {o.id}: crossed as the stairs but the body rose only '
                         f'{rise:+.2f} m: the stairs are not done')
                self.crossed_types.discard('stairs')
        share_ = float(getattr(now or o, 'type_share', 0.0) or 0.0)
        if BOX_TILES and z_live and rise is not None and rise < 0.12 and share_ < 0.05 and \
                'stairs' in self.crossed_types and not hasattr(self, 'stairs_t') and \
                o.type == 'stairs' and not getattr(self, 'big_jump_seen', False):
            # typed stairs on shape alone (under 5% stairs votes) and a tile's rise, not a
            # flight's (0.12-0.15): not the stairs. B real_702r9: the troughs typed stairs 11
            # {unknown 38, course_step 1} h 0.76, "crossed" at +0.10, the real stairs never tried
            self.log(f'{o.type} {o.id}: {share_:.0%} stairs votes and the body rose only '
                     f'{rise:+.2f} m: the stairs are not done')
            self.crossed_types.discard('stairs')
        if 'stairs' in self.crossed_types and not hasattr(self, 'stairs_t') and \
                'stairs' in (o.type, done_as.group(1) if done_as else ''):
            # a weak stairs track crossed while a much stronger one waits elsewhere: that one
            # is the stairs. A real_715b on 2ace585: stairs 44 (11 looks, h 0.51, the box tile
            # behind the curtain) crossed at +0.16 m, "curtain and stairs done", the real
            # stairs 35 (94 looks, 79 stairs votes) never tried, out of time on the exit
            ox, oy, _ = pose_xyyaw(o.entry_pose)
            n_o = max(int(getattr(now or o, 'observations', 0) or 0), 1)
            strong = [t for t in (self.obstacles.obstacles if self.obstacles else [])
                      if t.type == 'stairs' and t.id != o.id and not t.crossed and t.confirmed
                      and int(t.observations) >= max(30, 3 * n_o) and
                      # (stairs by its votes, not only its label: J tr866 real_703's stairs 1
                      # {unknown 94, stairs 13} on the triangles outranked the real stairs
                      # crossed as stairs 25, the dog walked back and stuck. A real_715b's real
                      # stairs had 79 of 94)
                      float(getattr(t, 'type_share', 0.0) or 0.0) >= 0.5 and
                      math.hypot(pose_xyyaw(t.entry_pose)[0] - ox,
                                 pose_xyyaw(t.entry_pose)[1] - oy) > 1.0]
            if strong:
                self.log(f'{o.type} {o.id} crossed ({n_o} looks), but stairs {strong[0].id} '
                         f'({strong[0].observations} looks) is still to cross: the stairs are '
                         'not done')
                self.crossed_types.discard('stairs')
        if 'stairs' in self.crossed_types and not hasattr(self, 'stairs_t'):
            self.stairs_t = time.monotonic()

    def walk_stairs_credit(self, start, why):
        """caven 2026-11-26 card (Yes, same test as crossings): a square-on walk that climbed
        a stairs-shaped track (rise 0.12-0.17 m, face 0.6-1.0 m, sides 0.55 m+) and ended level
        past it along its axis counts the stairs done. H tr951 / tr952 t2 walked over the real
        stairs into the final cell, no credit, explored on and rolled 16 on them."""
        if self.done_type('stairs') or self.obstacles is None or not getattr(self, 'z_live', False):
            return
        rise = getattr(self, 'walk_peak_rise', None)
        if rise is None or not 0.12 <= rise < 0.17:
            return
        end = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if end is None or self.leaning_steep(6.0) or self.raised():
            return              # not ended level on the floor past it
        for o in self.obstacles.obstacles:
            if o.type in ('curtain',) or not self.stairs_shaped_crossing(o):
                continue
            if not self.ended_across(o, end, start):
                continue
            ox, oy, oyaw = pose_xyyaw(o.entry_pose)
            # the walk went over it: its entry between the start and the end along the walk
            c_, s_ = math.cos(start[2]), math.sin(start[2])
            a_ = c_ * (ox - start[0]) + s_ * (oy - start[1])
            d_ = c_ * (end[0] - start[0]) + s_ * (end[1] - start[1])
            if not -0.2 <= a_ <= d_:
                continue
            self.log(f'explore: {why}: the walk rose {rise:+.2f} m over stairs-shaped {o.type} '
                     f'{o.id} and ended level past it: the stairs are done (caven 26 Nov card)')
            self.__dict__.setdefault('crossed_types', set()).add('stairs')
            self.stairs_credit_xy = (ox, oy)
            self.stairs_credit_pose = (ox, oy, oyaw, max(float(o.depth), 0.95))
            self.stairs_credit_id = o.id
            self.stairs_t = time.monotonic()
            return

    def ended_across(self, o, end, start=None):
        """Did the dog end the crossing past the track's face along its crossing axis, not
        beside it? E tr43 t2: the real stairs crossed as terrain_cell 17 rose +0.15 m, but the
        dog went up and sideways into cell (4,1); the scorer counted no stairs and the mission
        headed out with 262 s spare. Unknown end pose: True (as before)."""
        if end is None or o is None:
            return True
        if getattr(o, 'entry_pose', None) is None:
            return True
        # (the mission's Obstacle has entry_pose, not x/y/yaw: d72fea8 crashed explore after
        # every crossing, E real_708f)
        ox, oy, oyaw = pose_xyyaw(o.entry_pose)
        ex, ey, _ = end
        c, s = math.cos(oyaw), math.sin(oyaw)
        dx, dy = ex - ox, ey - oy
        along = dx * c + dy * s
        side = abs(-dx * s + dy * c)
        w = float(getattr(o, 'face_width', 0.0) or 0.0)
        if along >= 0.3 and side <= max(w, 0.6) / 2 + 0.4:
            return True
        if start is not None:
            sx, sy = ex - start[0], ey - start[1]
            moved = sx * c + sy * s
            drift = abs(-sx * s + sy * c)
            return moved >= 0.6 and drift <= max(0.5, 0.5 * moved)
        return False

    def stairs_shaped_crossing(self, o, now=None):
        """A crossed track that looks like the stairs whatever its label: face 0.6-1.0 m wide,
        sides 0.55 m to handrail height (RAIL_MAX) over the floor, not a blocks field, and no
        confirmed curtain within 0.75 m (its posts read rail-high too)."""
        from .obstacle_types import RAIL_MAX
        h = max(float(getattr(o, 'max_height', 0.0) or 0.0),
                float(getattr(now, 'max_height', 0.0) or 0.0) if now is not None else 0.0)
        w = float(getattr(now or o, 'face_width', 0.0) or 0.0)
        # (0.50 m with an 18 cm+ step: caven 2026-11-25 card "Yes, 0.50 m"; H tr539 t2's
        # real stairs read h 0.54, step 0.19, typed triangles)
        step_ = float(getattr(now or o, 'entry_step_height', 0.0) or 0.0)
        h_min = 0.50 if step_ >= 0.18 else 0.55
        if o.type == 'terrain_blocks' or not (h_min <= h <= RAIL_MAX) or not (0.6 <= w <= 1.0):
            return False
        if step_ > (0.25 if h >= 0.75 else STAIRS_SHAPED_MAX_STEP):
            # (up to 25 cm when 0.75 m+ tall: caven 2026-11-26 card "Yes, over 22 cm ok if
            # 0.75 m+ tall"; the real stairs read step 0.23 h 0.86 on the dog, no tile is that tall)
            # a first step over 22 cm is no stairs (caven 2026-11-25 card "Yes, not over 22
            # cm"; B tr608 t2: troughs/pipe at step 0.24 h 0.60 crossed in H-Step, fell)
            return False
        ox, oy, _ = pose_xyyaw(o.entry_pose)
        for t in (self.obstacles.obstacles if getattr(self, 'obstacles', None) else []):
            if t.type == 'curtain' and t.confirmed and t.id != o.id:
                cx, cy, _ = pose_xyyaw(t.entry_pose)
                if math.hypot(cx - ox, cy - oy) < 0.75:
                    return False
        return True

    def stairs_long_done(self, after=60.0):
        """The stairs crossed over a minute ago: the outline look has had its chance. 540
        r258 A crossed its stairs at 127 s next to the final cell and looked along the outline
        for 150 s without heading out."""
        return self.done_type('stairs') and \
            time.monotonic() - getattr(self, 'stairs_t', time.monotonic()) > after

    def last_resort_cross(self, robot, state):
        """Nothing left to explore, no exit seen, time to spare: cross the nearest typed track
        not crossed yet, a given-up one too if that's all there is (3x6 round 11: explore
        ended at 122 s and 178 s with a terrain cell 0.9 m ahead never crossed). True if it
        crossed one."""
        if self.obstacles is None:
            return False
        tried = state.setdefault('last_resort', set())
        todo = [o for o in self.obstacles.obstacles
                if not o.crossed and o.confirmed and o.type != 'unknown'
                and o.id not in state['crossed'] and o.id not in tried and
                o.id not in getattr(self, 'no_rise_fails', {}) and
                self.track_in_course(o)]
        # (not a track whose crossing already stalled or timed out with no rise: K tr255 t1
        # tried triangles 8, stalled at 0.23 m into a wall, again as a last resort twice)
        # (not a track outside the outer wall: E real_718d tried "curtain 7" at (1.22,-1.34),
        # 1.3 m outside the course, 5 times, "Nav2 could not reach the pre-stage pose")
        if not todo:
            return False
        fresh = [o for o in todo if o.id not in state['blocked']]
        o = min(fresh or todo, key=lambda o: math.hypot(o.entry_pose.position.x - robot[0],
                                                        o.entry_pose.position.y - robot[1]))
        tried.add(o.id)
        self.log(f'explore: nothing else to do: trying {o.type} {o.id} as a last resort')
        ok = self.cross_track(o)
        if ok:
            state['crossed'].add(o.id)
            state['blocked'].discard(o.id)
            state['no_plan'].clear()
            state['failed_goals'].clear()
        return ok

    def carry_on_after_stall(self, o, msg):
        """Stopped part-way over a terrain cell with the mission clock running: no one comes
        to help in time (round 3, seed 3 waited 200 s at 1.29 of 2.18 m on a chain of cells).
        Walk off its end if that is clear, mark it failed and go on. Stairs still wait for a
        person: part-way up a flight is no place to turn round on its own."""
        if not self.time_limit or o is None:
            return False
        if o.type == 'stairs' and self.raised():
            m = re.search(r'([0-9.]+) m onto the obstacle', msg)
            went_in = float(m.group(1)) if m else None
            if went_in is None or went_in > 0.5:
                return False
            # just over the crossing manager's own 0.35 m back-out: front feet on the first
            # step at most. Back out straight along the line it came in on; waiting for a
            # person ended 541 r297 H's mission at 130 s, 0.38 m onto a false stairs
            self.get_logger().warn(f'{o.type} {o.id}: {msg}; only {went_in:.2f} m on and the '
                                   'clock is running: backing out straight')
            self.back_off(went_in + 0.1)
            return True
        # 'stairs' with the body still level is a platform or cell read as stairs (round 8
        # seed 9 waited 200 s for a person 0.62 m onto one)
        self.get_logger().warn(f'{o.type} {o.id}: {msg}; the clock is running, carrying on')
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if robot is not None:
            try:
                self.step_off_terrain(robot)
            except Exception as e:          # noqa: BLE001 - best effort, the explore loop goes on
                self.get_logger().warn(f'step off after the stall: {e}')
        return True

    def grid_without(self, ids, robot):
        """The SLAM map with the cells of tracks ids marked walls (about a metre deep from
        their face), so a route goes round a crossing that failed. Not one the dog stands in."""
        g = Grid.from_msg(self.map)
        if not ids or not self.obstacles:
            return g
        H, W = g.data.shape
        for o in self.obstacles.obstacles:
            if o.id not in ids:
                continue
            x, y, yaw = pose_xyyaw(o.entry_pose)
            c, s_ = math.cos(yaw), math.sin(yaw)
            hw = max(0.45, getattr(o, 'face_width', 1.0) / 2)
            rx, ry = robot[0] - x, robot[1] - y
            if -0.1 <= rx * c + ry * s_ <= 1.0 and abs(-rx * s_ + ry * c) <= hw:
                continue
            n = int(1.0 / g.res) + 1
            m = int(2 * hw / g.res) + 1
            for i in range(n):
                for j in range(m):
                    a, b = i * g.res, -hw + j * g.res
                    r, cc = g.cell(x + a * c - b * s_, y + a * s_ + b * c)
                    if 0 <= r < H and 0 <= cc < W:
                        g.data[r, cc] = 100
        return g

    def route_walk(self, gx, gy, label, max_legs=14, tol=0.4, stop_if=None, out_ok=None):
        """Get to (gx, gy) where Nav2 has no plan: A* on the SLAM map (explore.grid_route),
        then leg by leg: face the next waypoint (on a floor cell), walk straight at it in
        explore_walk_gait, and cross a typed track that stops the walk with the crossing
        manager. Re-plans after every leg. True when within tol of the goal."""
        # a terrain cell crossed on the way to a line-up spot or out of the arena gets the
        # stairs/curtain budget, not the terrain's (30 s with the exit reserve): 540 r582 E,
        # the route to curtain 1's line-up over blocks 42, cancelled at 30 s
        prev = getattr(self, 'route_label', None)
        self.route_label = label
        try:
            return self._route_walk(gx, gy, label, max_legs, tol, stop_if, out_ok)
        finally:
            self.route_label = prev

    def _route_walk(self, gx, gy, label, max_legs=14, tol=0.4, stop_if=None, out_ok=None):
        gait = self.get_parameter('explore_walk_gait').value or 'rug_h_step'
        # not the ones explore gave up on (round 9 seed 3 took the stairs it had just timed
        # out on twice, again, from a route)
        # nor ones a route crossing already failed on, on any route this run: 543's exit route
        # went through the blocks cell it had just timed out on, twice, 125 s (r214). The route
        # goes round them all (549's route walked back onto the cell explore gave up on, r215)
        route_failed = self.__dict__.setdefault('route_failed', set())
        failed_cross = set(getattr(self, 'gave_up', ())) | route_failed
        stalls = 0
        for _ in range(max_legs):
            self.check_pause()
            if stop_if is not None and stop_if():
                return False
            robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if robot is None or self.map is None:
                # said out loud: 542 r262 B logged nothing for its last 108 s after a cancel
                self.get_logger().warn(
                    f'waiting: {"no robot pose (map -> base TF)" if robot is None else "no map"}',
                    throttle_duration_sec=10.0)
                self.sleep(0.5)
                continue
            if math.hypot(gx - robot[0], gy - robot[1]) < tol:
                return True
            o = self.track_ahead(robot, reach=0.9)
            if o is not None and o.id not in failed_cross:
                was_c = self.done_curtain()
                if not self.cross_track(o):
                    failed_cross.add(o.id)
                    route_failed.add(o.id)
                elif not was_c and self.done_curtain():
                    # the route crossed the curtain itself: the line-up walk is over. 550 r502
                    # A crossed curtain 12 on its line-up route at 143 s, walked on to the
                    # line-up spot now behind it and tried to cross back, 30 s lost
                    self.log(f'{label}: crossed the curtain on the way: stopping this route')
                    if getattr(self, 'curtain_xy', None) is None and \
                            getattr(o, 'entry_pose', None) is not None:
                        # where it is, for the plan's curtain row: 558 r498 H b crossed on its
                        # line-up route and logged "its row None", so nothing kept it from
                        # planning back behind the cloth
                        cx, cy, cyaw = pose_xyyaw(o.entry_pose)
                        cd = min(max(float(getattr(o, 'depth', 0.0) or 0.0), 0.0), 1.3)
                        self.curtain_xy = (cx, cy)
                        self.curtain_yaw = cyaw
                        self.curtain_far = (cx + cd * math.cos(cyaw), cy + cd * math.sin(cyaw))
                    return False
                continue
            route = grid_route(self.grid_without(failed_cross, robot), robot[:2], (gx, gy))
            if not route and failed_cross:
                # the only way is through it: one more go rather than none
                route = grid_route(Grid.from_msg(self.map), robot[:2], (gx, gy))
            if not route:
                self.log(f'{label}: no route on the SLAM map to ({gx:.1f},{gy:.1f})')
                return False
            if self.bounds is not None and self.bounds.inside(gx, gy, 0.0):
                # a goal inside: not round the outside of the arena. A tr185 t2 stood outside
                # by the exit gap, and its exit-row route to (0.5,0.5) went down the outside
                # of the west wall to the start (5 collisions, stopped at (-0.7,0.2)). Points
                # outside near the dog are its way back in.
                far_out = [p for p in route
                           if not self.bounds.inside(p[0], p[1], -0.5) and
                           math.hypot(p[0] - robot[0], p[1] - robot[1]) > 1.5]
                if far_out:
                    self.log(f'{label}: the route to ({gx:.1f},{gy:.1f}) runs outside the '
                             f'arena at ({far_out[0][0]:.1f},{far_out[0][1]:.1f}): not taken')
                    return False
                if out_ok is not None:
                    # outside points only right by the gap it came out through: H tr394 t2's
                    # route back in ran 1.2 m along the outside of the wall and walked into its
                    # outer face
                    stray = [p for p in route if not self.bounds.inside(p[0], p[1], 0.0) and
                             math.hypot(p[0] - out_ok[0], p[1] - out_ok[1]) > out_ok[2]]
                    if stray:
                        self.log(f'{label}: the route runs outside the arena at '
                                 f'({stray[0][0]:.1f},{stray[0][1]:.1f}), away from the gap: '
                                 'not taken')
                        return False
            wx, wy = route[0]
            if math.hypot(wx - robot[0], wy - robot[1]) < 0.2 and len(route) > 1:
                wx, wy = route[1]
            d = math.hypot(wx - robot[0], wy - robot[1])
            # short legs, stopped short of anything the SLAM map shows on the line (a 4.6 m
            # leg through unknown space hit 12 walls, challenge round 3 seed 6)
            yaw_w = math.atan2(wy - robot[1], wx - robot[0])
            free = free_distance(Grid.from_msg(self.map), robot[0], robot[1], yaw_w, skip=0.35,
                                 max_range=d + 0.5, half_width=0.22)
            d = min(d, 1.2, free - 0.48)
            if d < 0.2:
                self.log(f'{label}: the next leg is blocked {free:.2f} m ahead')
                return False
            dead = getattr(self, 'stalled_legs', [])
            if any(math.hypot(robot[0] - a, robot[1] - b) < 0.3 and
                   math.hypot(wx - c, wy - e) < 0.3 and time.monotonic() - t_ < 120.0
                   for a, b, c, e, t_ in dead):
                # this leg stalled from here before: into a wall the map doesn't show. 521
                # walked it 7 times, a collision each (fresh check, round 144). For 2 min
                # only: local trial 1 on afbae0b, one "could not turn" banned the leg into the
                # stairs line-up cell for the last 660 s ("stalled from here before" x11)
                self.log(f'{label}: the leg to ({wx:.1f},{wy:.1f}) stalled from here before')
                return False
            self.log(f'{label}: leg of {d:.2f} m to ({wx:.1f},{wy:.1f}), {len(route)} left '
                     f'on the route to ({gx:.1f},{gy:.1f})')
            self.set_state('ROUTE')
            # leaning on a tile: level off first (a straight walk on, or a stepped turn away
            # from a wall), not a turn refused at 12+ deg every leg. 3x5_real trial 2 on
            # 6e419b0: "could not turn towards the route here" at (2.4,3.5) to the end
            if not self.level_first(label):
                return False
            robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
            cells = getattr(self, 'cells', None)
            if BOX_TILES and cells is not None and self.on_box_tile():
                # on a box tile: off it square into the next cell towards the leg, never a
                # turned leg off its edge at a slant. E real_707f: the curtain line-up route
                # over the blocks box, legs to (2.4,1.0) then (2.2,0.8), fell at 34 deg
                here, goal = cells.of(robot[0], robot[1]), cells.of(wx, wy)
                if goal is None or goal == here:
                    goal = cells.of(gx, gy)
                # (None outside the course grid: A tr52 t2's exit-row legs aimed past the
                # outline and crashed the mission here, TypeError)
                di, dj = (goal[0] - here[0], goal[1] - here[1]) \
                    if goal is not None and here is not None else (0, 0)
                if (di, dj) != (0, 0):
                    n = (here[0] + (1 if di > 0 else -1), here[1]) if abs(di) >= abs(dj) \
                        else (here[0], here[1] + (1 if dj > 0 else -1))
                    (ncx, ncy), _ = cell_centre(cells, n)
                    if not BOX_TO_BOX and self.track_under((ncx, ncy, robot[2])) is not None:
                        # not box to box (caven's open question): B real_707i's line-up route
                        # walked from the (0,1) box onto the (0,0) box at 268 s and froze at
                        # tilt 19 from 309 s to the end
                        self.log(f'{label}: on a box tile, and cell {n} has a tile too: not '
                                 'box to box')
                        return False
                    self.log(f'{label}: on a box tile: a square-on walk into cell {n}, not a '
                             f'turned leg off it')
                    if not self.enter_cell_square(n, robot, f'{label} off a box'):
                        return False
                    continue
            over = self.tile_on_leg(robot, math.atan2(wy - robot[1], wx - robot[0]), d) \
                if BOX_TILES else None
            if over is not None and over.type != 'stairs' and BOX_TO_BOX and cells is not None:
                # the route goes over a tile: onto it square on into its cell (0.10 m/s, the
                # box gait), then on from there as from any tile (caven 2026-11-23: tile moves
                # are allowed). Trial 1: the stairs line-up cell is reached only over the
                # troughs tile and off its open side; "runs over ... not walking it" left the
                # stairs untried
                here_c = cells.of(robot[0], robot[1])
                hd = math.atan2(wy - robot[1], wx - robot[0])
                ax_ = round(hd / (math.pi / 2)) * (math.pi / 2)
                n_c = cells.of(robot[0] + 1.02 * math.cos(ax_), robot[1] + 1.02 * math.sin(ax_)) \
                    if here_c is not None else None
                if n_c is not None and n_c != here_c and \
                        abs(n_c[0] - here_c[0]) + abs(n_c[1] - here_c[1]) == 1:
                    tried = self.__dict__.setdefault('route_tile_tries', {})
                    if tried.get(n_c, 0) < 2:
                        tried[n_c] = tried.get(n_c, 0) + 1
                        self.log(f'{label}: the leg to ({wx:.1f},{wy:.1f}) runs over {over.type} '
                                 f'{over.id}: a square-on walk into its cell {n_c}')
                        if self.enter_cell_square(n_c, robot, f'{label} onto a tile'):
                            continue
                        return False
            pe_ = self.pitch_edge_on_leg(robot, math.atan2(wy - robot[1], wx - robot[0]), d) \
                if BOX_TILES else None
            if over is None and pe_ is not None:
                self.log(f'{label}: the leg to ({wx:.1f},{wy:.1f}) runs past an edge it pitched '
                         f'up on at ({pe_[0]:.2f},{pe_[1]:.2f}): not walking it')
                return False
            if over is not None:
                # a route leg is a plain walk in the walk gait: not over a tile (C12), crossed
                # or not. D tr65 t1: the curtain line-up route's 1.20 m leg ran over the
                # triangles/blocks tile 1 (crossed earlier, so track_ahead let it be) in
                # H-Step and fell at 38 deg
                self.log(f'{label}: the leg to ({wx:.1f},{wy:.1f}) runs over {over.type} '
                         f'{over.id}: not walking it')
                return False
            now = self.face_to_walk(wx, wy, 8.0, 0.5, force=label == 'exit')
            uw = self.__dict__.setdefault('route_unwall_spots', [])
            if now is None and not self.raised() and not getattr(self, '_route_unwall', False) \
                    and sum(math.hypot(q[0] - robot[0], q[1] - robot[1]) < 0.3
                            for q in uw) < 2:
                uw.append((robot[0], robot[1]))
                # the turn refused by a wall beside it: a side step off the wall (towards the
                # side with more room, edge-guarded), then the turn again, once per leg. H
                # (a2f88b7) t1: the exit leg to the right gap (0.1,5.1) from (0.2,3.5) by the
                # west wall, "could not turn towards the route", stuck there 150 s+ to the end
                self.log(f'{label}: could not turn here: a side step off the wall, then again')
                self._route_unwall = True
                try:
                    self.side_step(robot, 0.3)
                    robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
                    now = self.face_to_walk(wx, wy, 8.0, 0.5, force=label == 'exit')
                finally:
                    self._route_unwall = False
            if now is None:
                self.log(f'{label}: could not turn towards the route here')
                # not this leg from here again: E tr39 t2 tried the leg to (2.1,4.6) from the
                # stairs-foot corner 5 times, each turn a collision, "could not turn"
                self.__dict__.setdefault('stalled_legs', []).append(
                    (robot[0], robot[1], wx, wy, time.monotonic()))
                return False
            before = now
            he_ = math.atan2(wy - now[1], wx - now[0]) - now[2]
            if abs(math.atan2(math.sin(he_), math.cos(he_))) > math.radians(8.0) and \
                    self.map is not None:
                # facing up to 35 deg off the leg (a turn refused, "both ways sweep a wall"):
                # the walk goes along the nose, so the map must be clear that way, not just
                # along the leg. H tr370 t2: "leg of 0.82 m" after "not turning -30 deg",
                # vx +0.20 into the wall, 4 times
                free_n = free_distance(Grid.from_msg(self.map), now[0], now[1], now[2],
                                       skip=0.35, max_range=d + 0.5, half_width=0.22)
                if free_n - 0.48 < 0.2:
                    self.log(f'{label}: {math.degrees(he_):+.0f} deg off the leg and the map '
                             f'blocked {free_n:.2f} m along the nose: no walk')
                    self.__dict__.setdefault('stalled_legs', []).append(
                        (now[0], now[1], wx, wy, time.monotonic()))
                    return False
                d = min(d, free_n - 0.48)
            # a copy: typed_ahead adds the track that stops the walk to its ignore set
            self.walk_straight(d, gait, ignore=set(failed_cross) | (
                self.edge_tracks() if label == 'exit' else set()))
            after = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or before
            moved = math.hypot(after[0] - before[0], after[1] - before[1])
            if 0.05 <= moved < 0.5 * d:
                # stalled part way and backed off to where it started: the same leg again.
                # 543's exit walked 0.20 of 0.28 m into the blocks cell edge 10 times, a
                # collision each (r217, and on dc3e3a4 9 times)
                self.__dict__.setdefault('stalled_legs', []).append(
                    (before[0], before[1], wx, wy, time.monotonic()))
            if moved < 0.05:
                stalls += 1
                self.__dict__.setdefault('stalled_legs', []).append(
                    (before[0], before[1], wx, wy, time.monotonic()))
                # stopped by a typed track that track_ahead doesn't line up with (met from
                # the side): cross it the proper way once, else give the route up (3x6 round
                # 11: the same leg stopped 8 times in front of the stairs)
                # the track itself (typed_ahead gives a log line: 'str' has no attribute 'id'
                # killed the mission node, 4x5 round 22 local seed 309)
                o = self.typed_track_ahead(after, set(failed_cross))
                if o is not None and o.id not in failed_cross:
                    if not self.cross_track(o):
                        failed_cross.add(o.id)
                    continue
                if stalls >= 2 or self.track_ahead(after, reach=0.9) is None:
                    self.log(f'{label}: no progress on the leg')
                    return False
        return False

    def on_simple_seen(self, msg):
        if int(msg.cmd_code) in set(int(v) for v in self.config.gaits.values()):
            self.last_gait_code = int(msg.cmd_code)

    def walk_straight(self, dist, gait, ignore=None, speed=None, stall_s=None, push=None,
                      pitch_stop=None):
        """Drive dist m straight ahead on TF in `gait`, holding the heading. Stops on no
        progress for 6 s, or at a typed obstacle the detector finds just ahead (explore then
        crosses it the proper way)."""
        on_stairs = False
        just_crossed = False
        walk_stalled_ = False
        box_walk_ = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if box_walk_ is not None and not MUSTDO_FIRST and sum(
                1 for h in getattr(self, 'box_walk_stalls', [])
                if time.monotonic() - h[3] < 300.0 and
                math.hypot(h[0] - box_walk_[0], h[1] - box_walk_[1]) < 0.3 and
                abs(math.atan2(math.sin(h[2] - box_walk_[2]), math.cos(h[2] - box_walk_[2]))) <
                math.radians(20.0)) >= 2:
            # two straight walks from here this way went under 0.10 m in 5 min: a wall that
            # way. L tr1558: 23 collisions at one spot from exit legs and back-offs. (Before:
            # off a box only, D tr1523 x58)
            self.get_logger().info('walk: two walks from here this way stalled already: not '
                                   'this way', throttle_duration_sec=5.0)
            return 0.0
        if BOX_TILES:
            rw0 = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            tu0 = self.track_under(rw0) if rw0 is not None else None
            on_stairs = tu0 is not None and tu0[0].type == 'stairs'
            if tu0 is not None and not on_stairs and self.on_just_crossed(tu0):
                # still on the track the last crossing just went over: walking off its end
                # finishes that committed move, whatever it was typed. E tr90 t2: the real
                # stairs typed course_step 7, crossed, then 100 s at their end at tilt 25-28,
                # "steeper than a ramp face: no walk" x54. Only the tilt cuts are skipped:
                # the step-up gait and speed still apply
                just_crossed = True
        if BOX_TILES and gait not in ('stairs', 'ai', 'flat') and self.on_box_tile() and \
                not on_stairs:
            # (not on the stairs: the flight itself reads 25-30 deg, and the 18 deg box cut
            # refused every walk off its end, E tr73 t2 stood there 90 s, "steeper than a ramp
            # face: no walk" x37)
            # on a box tile: the walk off it is a step down, in the step-up gait at its speed
            # after a pause. 3x5_real trial 2 (f25cf78): onto the blocks box in rug_general, then
            # the curtain line-up leg went on in rug_h_step and fell stepping off its 16 cm edge
            zt_w = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
            if getattr(self, '_frozen_walk', False) or just_crossed:
                zt_w = None     # caven's one frozen walk on / off the end of the track just
                # crossed: the tilt cuts below don't apply
            if zt_w is not None and zt_w[1] >= math.radians(18.0):
                # steeper than any ramp face: half over a box edge, no walk from here (the
                # level_first rule, for every caller). D real_719h's exit walk set off at
                # tilt 30.2 and fell at 31 deg 4 s later
                self.log(f'walk: on a box tile at tilt {math.degrees(zt_w[1]):.0f} deg, steeper '
                         'than a ramp face: no walk')
                return 0.0
            rw = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if zt_w is not None and zt_w[1] >= math.radians(10.0) and rw is not None and \
                    self.raised() and self.track_under(rw) is None and \
                    not (getattr(self, '_walk_on_ok', False) and
                         (lookup_nose_pitch(self.tf_buffer, self.frame, self.robot_frame)
                          or 0.0) <= math.radians(-5.0)):
                # (the walk on mid step DOWN, nose down 5+ deg, goes ahead: finishing the step
                # off the box. Nose up or level stays refused: E real_700m / A real_700j fell)
                # raised and leaning 10+ deg with no tracked ramp under it: half over a box
                # edge (the blind-walk rule, for every caller). E real_719n: "no plan to
                # (0.5,2.6); walking 0.93 m straight" at tilt 15.9 fell at 32 deg; A real_700j
                # and E real_700m the same from 13 deg
                self.log(f'walk: raised and leaning {math.degrees(zt_w[1]):.0f} deg on an '
                         'untracked cell: no walk')
                return 0.0
            box_gait = step_up_gait(gait, BOX_STEP, 'terrain')
            if box_gait != gait or (speed or 1.0) > STEPUP_SPEED:
                self.log(f'walk: on a box tile: off it in {box_gait} at {STEPUP_SPEED:.2f} m/s')
                self.stop()
                self.sleep(self.get_parameter('terrain_turn_pause').value)
            gait = box_gait
            speed = min(speed or STEPUP_SPEED, STEPUP_SPEED)
            stall_s = max(stall_s or 0.0, 12.0)
            committed = self.leaning_steep()
        else:
            committed = False
        if gait in self.config.gaits and \
                self.config.gaits[gait] != getattr(self, 'last_gait_code', None):
            # standing still first: 547 r281 and r290 E failed only on "gait switch to
            # rug_h_step while moving", the exit walk's switch right after a face() turn
            self.stop()
            self.sleep(0.6)
            cmds.wait_for_subscriber(self.simple_pub, 5.0, self.get_logger(), self)
            self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, self.config.gaits[gait]))
            self.sleep(1.5)
        start = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if start is None:
            return
        bumps = self.__dict__.setdefault('walk_bumps', [])
        n_b = sum(1 for bx_, by_, bh_, bt_ in bumps
                  if time.monotonic() - bt_ < 300.0 and
                  math.hypot(start[0] - bx_, start[1] - by_) < 0.3 and
                  abs(math.atan2(math.sin(start[2] - bh_), math.cos(start[2] - bh_))) <
                  math.radians(30.0))
        if n_b >= 2:
            # bumped twice already this way from here: not a third push (D tr451 t2: 19
            # collisions at one spot, the same square-on / middle-of walks into the stairs side)
            self.log(f'walk: stalled twice this way from here within 5 min: not again')
            return 0.0
        speed = speed or self.get_parameter('explore_walk_speed').value
        c, s = math.cos(start[2]), math.sin(start[2])
        best, best_t = 0.0, time.monotonic()
        t_end = time.monotonic() + dist / speed * 3 + 10
        if BOX_TILES and speed <= STEPUP_SPEED + 1e-6 and (stall_s or 0.0) >= 12.0:
            t_end += 60.0       # a box climb: up to 46 s on the real dog (troughs, teleop 22 Nov)
        ignore = set(ignore or ())
        # set off up on a box: a stop for a track ahead waits until the body is level again
        # (caven: never stop straddling an edge). E tr286/tr311 t2: "line-up off a box", then
        # "walk stopped at 0.72 m: terrain_cell 8 0.63 m ahead" half over the tile's far edge,
        # tilt 20-22, frozen to the end
        started_up = BOX_TILES and self.up_on_box()
        defer_at = None
        defer_tilt = None
        fz0 = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame) \
            if getattr(self, '_frozen_walk', False) else None
        self.walk_peak_rise = None      # highest level-body rise over the start floor
        while time.monotonic() < t_end:
            self.check_pause()
            cur = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if cur is None:
                self.sleep(0.05)
                continue
            zpk = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
            if zpk is not None and self.floor_z is not None and zpk[1] < math.radians(15.0):
                dz_ = zpk[0] - self.floor_z
                if self.walk_peak_rise is None or dz_ > self.walk_peak_rise:
                    self.walk_peak_rise = dz_
            if fz0 is not None:
                fz = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
                if fz is not None and (fz[1] >= math.radians(24.0) or
                                       fz[1] >= fz0[1] + math.radians(4.0)):
                    # the frozen walk on is to get level: tilting more means it is going up a
                    # face, not off an edge. Stop and hold. D tr331 t1 (and tr214 t1): frozen at
                    # tilt 20 on the triangles, "one slow 0.40 m walk on", tilt 24, fell at 32
                    self.log(f'walk: frozen walk on tilting more ({math.degrees(fz0[1]):.0f} -> '
                             f'{math.degrees(fz[1]):.0f} deg): stopping and holding')
                    break
            along = c * (cur[0] - start[0]) + s * (cur[1] - start[1])
            lateral = -s * (cur[0] - start[0]) + c * (cur[1] - start[1])
            if along >= dist:
                break
            if pitch_stop is not None and along < pitch_stop[0]:
                pu_ = lookup_nose_pitch(self.tf_buffer, self.frame, self.robot_frame)
                if pu_ is not None and pu_ >= math.radians(pitch_stop[1]):
                    # caven 2026-11-25 card "Yes, stop and step back": the front feet pitched
                    # up onto an edge in the first part of a plain-floor walk
                    self.log(f'explore: walk pitched up {math.degrees(pu_):.0f} deg at '
                             f'{along:.2f} m: stopping (an edge the map did not show)')
                    self.pitch_stopped = max(along, 0.0)
                    # where the front feet met it: an edge the map does not show, kept for the
                    # side steps (G tr449 t2: stepped back, then a stuck side step went onto it)
                    hl_ = self.config.robot_length / 2
                    self.__dict__.setdefault('pitch_edges', []).append(
                        (cur[0] + hl_ * math.cos(cur[2]), cur[1] + hl_ * math.sin(cur[2]),
                         time.monotonic()))
                    break
            if along > best + (0.02 if stall_s else 0.03):
                best, best_t = along, time.monotonic()
            # never got going: up against a wall the SLAM map didn't show beside the dog (each
            # 3 s pushing is another collision; round 4 seed 3 had 11)
            # (3.5 s once moving, was 6: 547 r350 laptop, 19 collisions in 3 runs, most on
            # "stuck here twice, no plan" straight walks pushing a wall)
            if time.monotonic() - best_t > (stall_s or (2.5 if best < 0.05 else 3.5)):
                zt_p = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame) \
                    if push else None
                st_c_ = self.cells.of(*self.cells.bounds.start[:2]) \
                    if getattr(self, 'cells', None) is not None else None
                in_start_ = st_c_ is not None and self.cells.of(cur[0], cur[1]) == st_c_
                if push and best >= 0.05 and zt_p is not None and not in_start_ and \
                        math.radians(5.0) <= zt_p[1] < math.radians(18.0):
                    # (never from the start cell: no tile starts there. Real dog 26 Nov 17:40,
                    # pitched up against the start/kitchen wall, pushed at 0.30 m/s)
                    # stalled climbing onto a box (pitched up, not at a wall): one push at
                    # `push` m/s for up to 20 s, as the crossings do (caven 2026-11-23, "push
                    # faster for up to 20 s"; the real dog crossed the pipe with ~15 s of full
                    # joystick). E tr114 t1: "into cell (1, 1) square on" onto the troughs from
                    # the dead end stalled part way three times, then frozen 445 s
                    self.log(f'explore: walk stalled at {along:.2f} of {dist:.2f} m climbing '
                             f'(tilt {math.degrees(zt_p[1]):.0f} deg): one push at {push:.2f} '
                             'm/s for up to 20 s')
                    speed, stall_s, push = push, 20.0, None
                    best_t = time.monotonic()
                    t_end = max(t_end, time.monotonic() + 25.0)
                    continue
                self.log(f'explore: walk stalled at {along:.2f} of {dist:.2f} m')
                walk_stalled_ = True
                if best < 0.10:
                    bumps.append((start[0], start[1], start[2], time.monotonic()))
                break
            # (not while straddling a box edge, leaning 12+ deg at the start: that walk is the
            # committed move off it. 3x5_real D tr14 t2 sat tilted 25 deg on the blocks box by
            # the exit from 479 s to the end, every walk "stopped at 0.00 m: terrain_blocks 11
            # 0.69 m ahead", no turn or side step allowed there)
            o = None if committed else self.typed_ahead(cur, ignore)
            m_ = re.search(r'([0-9.]+) m ahead', o) if isinstance(o, str) else None
            ahead_ = float(m_.group(1)) if m_ else 9.0
            rising = False
            if defer_at is not None and defer_tilt is not None and o is None:
                # past a deferred stop: the tilt rising 3+ deg instead of falling is onto the
                # next tile, not off this one. Stop
                zt_d = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
                # (or past 20 deg from under it: B tr1597 / F tr1621 tipped half off an edge at
                # 22-24 deg on this walk)
                if zt_d is not None and (zt_d[1] >= defer_tilt + math.radians(3.0) or
                                         zt_d[1] >= math.radians(20.0) > defer_tilt):
                    o = (f'tilt rising ({math.degrees(defer_tilt):.0f} -> '
                         f'{math.degrees(zt_d[1]):.0f} deg) past the deferred stop')
                    rising = True
            if o is not None and not rising and started_up and self.leaning_steep(6.0) and \
                    ahead_ >= 0.5 and (defer_at is None or along - defer_at < 0.40) and \
                    (defer_at is not None or self.map is None or
                     free_distance(Grid.from_msg(self.map), cur[0], cur[1], cur[2], skip=0.35,
                                   max_range=1.0, half_width=0.22) - 0.48 >= 0.15):
                # (and the map clear 0.15 m+ along the nose: H tr377 t2, "on until level
                # first" at tilt 28 walked straight into the wall)
                # still on the edge: on until level, 0.40 m more at most. Not with the next
                # tile under 0.5 m ahead (K tr339 t1: triangles 3 0.35 m ahead, on onto it,
                # tilt 22.6, frozen half over terrain_cell 4's edge to the end)
                if defer_at is None:
                    defer_at = along
                    zt_0 = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
                    defer_tilt = zt_0[1] if zt_0 is not None else None
                    self.log(f'explore: {o} at {along:.2f} m, but stepping off a box (leaning '
                             '6+ deg): on until level first')
                o = None
            if o is not None and not rising and started_up and isinstance(o, str):
                # up on a box: a track ahead no higher than what the dog stands on is the way
                # down (this tile's own far edge, a step down), not a climb. Real dog 25 Nov
                # troughs box run: on top, "walk stopped at 0.05 m: course_step 11 0.88 m
                # ahead" looped until the operator took over
                mi_ = re.match(r'(\S+) (\d+) ', o)
                tr_ = None
                if mi_ and self.obstacles is not None:
                    tr_ = next((t for t in self.obstacles.obstacles
                                if str(t.id) == mi_.group(2)), None)
                zt_u = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
                if tr_ is not None and tr_.type != 'stairs' and zt_u is not None and \
                        self.floor_z is not None:
                    up_ = zt_u[0] - self.floor_z
                    if up_ >= 0.06 and float(getattr(tr_, 'max_height', 9.0)) <= up_ + 0.05:
                        self.get_logger().info(
                            f'explore: {o}, but up {up_:+.2f} m and it is {tr_.max_height:.2f} '
                            'm high: the way down, not a stop', throttle_duration_sec=5.0)
                        ignore.add(tr_.id)
                        o = None
            if o is not None and not rising and BOX_TILES and m_ is not None and \
                    ahead_ > (dist - along) + self.config.robot_length / 2 + 0.10:
                # the track is past where this walk ends, nose and 0.10 m to spare: no stop
                # short of the end (that stop is the one that straddles an edge). F tr545 t1:
                # "walk stopped at 1.07 m: terrain_triangles 12 0.90 m ahead" 0.29 m short of
                # the end of the walk back over the troughs, rolled 21 on their far edge
                o = None
            if o is not None:
                self.log(f'explore: walk stopped at {along:.2f} m: {o}')
                break
            t = Twist()
            t.linear.x = speed if dist - along > 0.1 else max(0.04, speed * (dist - along) / 0.1)
            t.linear.y = max(-0.1, min(0.1, -1.0 * lateral))
            err = math.atan2(math.sin(start[2] - cur[2]), math.cos(start[2] - cur[2]))
            t.angular.z = max(-0.3, min(0.3, 1.5 * err))
            self.cmd_pub.publish(t)
            time.sleep(0.05)
        self.stop()
        self.sleep(1.0)
        if box_walk_ is not None and best < 0.10 and walk_stalled_ and dist >= 0.15:
            self.__dict__.setdefault('box_walk_stalls', []).append(
                (box_walk_[0], box_walk_[1], box_walk_[2], time.monotonic()))
        return best

    def level_first(self, why, deg=None):
        """Under LITE3_BOX_TILES: leaning 10+ deg (14 on a tracked terrain tile's ramp face) before
        a goal or turn -> tile_recover (the one stuck-on-a-tile rule). Up on a box and level
        before a goto: walk off it straight first. False if still leaning after it."""
        if not BOX_TILES or getattr(self, '_leveling', False):
            return True
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        under = self.track_under(robot) if robot is not None else None
        if deg is None:
            deg = 14.0 if under is not None and under[0].type.startswith('terrain') else 10.0
        if not self.leaning_steep(deg):
            if why == 'goto' and robot is not None and self.raised():
                # up on a box, level: walk off it straight first where the way on is clear,
                # not a Nav2 leg off its edge at a slant (3x5_real A tr16 t1 fell at 38 deg)
                self._leveling = True
                try:
                    self.step_off_terrain(robot)
                finally:
                    self._leveling = False
            return True
        self._leveling = True
        try:
            self.tile_recover(robot, why)
        finally:
            self._leveling = False
        if self.leaning_steep(deg):
            self.log(f'{why}: still leaning {deg:.0f}+ deg: not setting off from here')
            self.sleep(1.0)
            return False
        return True

    def junction_note(self, o):
        """Before a terrain crossing: when the tile's cell is a junction (3+ open sides, not
        looked from yet), tell the crossing manager (/mission/junction_look) the headings of up
        to 3 open sides not stood in; it looks around on the tile top after the H-Step ->
        General switch, then goes on (caven 26 Nov; real dog full7: triangles 25 crossed in one
        go, the workshop and kitchen never looked at)."""
        try:
            if not JUNCTION_LOOK or not BOX_TILES or getattr(self, 'cells', None) is None or \
                    self.obstacle_kind(o) != 'terrain' or self.leaning_steep(8.0):
                return      # (not when leaning: E tr1263 t2 noted one at 23 deg)
            lt = self.time_left()
            if lt is not None and lt <= 120.0:      # (the exit reserve ~60 s + 60 s)
                return
            cells = self.cells
            ex, ey, eyaw = pose_xyyaw(o.entry_pose)
            d = 0.5 * max(float(o.depth), 0.3)
            c = cells.of(ex + d * math.cos(eyaw), ey + d * math.sin(eyaw))
            done = self.__dict__.setdefault('junction_looked', set())
            if c is None or c in done:
                return
            open_ = [n for n in cells.neighbours(c) if self.cell_open_to(c, n)]
            if len(open_) < 3:
                return
            sides = [n for n in open_ if n not in cells.first]
            if not sides:
                return
            (cx, cy), _ = cell_centre(cells, c)

            def ang(n):
                (nx, ny), _ = cell_centre(cells, n)
                e = math.atan2(ny - cy, nx - cx) - eyaw
                return math.atan2(math.sin(e), math.cos(e))
            sides = sorted(sorted(sides, key=lambda n: abs(ang(n)))[:3], key=ang)
            if abs(ang(sides[-1])) < abs(ang(sides[0])):
                sides.reverse()
            yaws = [math.atan2(cell_centre(cells, n)[0][1] - cy, cell_centre(cells, n)[0][0] - cx)
                    for n in sides]
            done.add(c)
            pub = getattr(self, 'junction_pub', None)
            if pub is None:
                pub = self.junction_pub = self.create_publisher(String, '/mission/junction_look', 10)
            pub.publish(String(data=json.dumps({'id': int(o.id), 'yaws': yaws,
                                                'cell': list(c)})))
            self.log(f'junction tile {c}: look-around {len(sides)} steps on {o.type} {o.id} '
                     f'(open {open_}, facing {sides})')
            time.sleep(0.2)
        except Exception as e:      # noqa: BLE001 - a look, never a reason not to cross
            self.log(f'junction note failed: {e!r}')

    def junction_look(self, robot, left, reserve):
        """caven 26 Nov 11:10Z: "if the terrain tile is in a junction, it should look around
        instead. to fill the map and spot any unseen stuff. it should not prioritise going
        straight off." Up and level (under 8 deg) on a terrain tile with 3+ open sides, once a
        cell: stepped turns (30 deg max, the usual settle and tilt guards) to face each open
        side not stood in yet, ~4 s each for the LiDAR and a VLM frame (a room photo when the
        scene node runs). Not on a pass-through tile (2 open sides), not leaning, not with
        under 60 s over the reserve. LITE3_JUNCTION_LOOK=false turns it off. True if it
        looked."""
        if not JUNCTION_LOOK or not BOX_TILES or robot is None or \
                getattr(self, 'cells', None) is None or getattr(self, '_leveling', False):
            return False
        cells = self.cells
        cur = cells.of(robot[0], robot[1])
        done = self.__dict__.setdefault('junction_looked', set())
        if cur is None or cur in done or not (self.raised() or self.up_on_box()) or \
                self.terrain_in_cell(cells, cur) is None or self.leaning_steep(8.0) or \
                (left is not None and left <= reserve + 60.0):
            return False
        open_ = [n for n in cells.neighbours(cur) if self.cell_open_to(cur, n)]
        if len(open_) < 3:
            return False
        done.add(cur)
        sides = [n for n in open_ if n not in cells.first] or open_
        (cx, cy), _ = cell_centre(cells, cur)

        def ang(n):
            (nx, ny), _ = cell_centre(cells, n)
            e = math.atan2(ny - cy, nx - cx) - robot[2]
            return math.atan2(math.sin(e), math.cos(e))
        # the 3 nearest the heading, then in one sweep (right to left or back) from the nearer end
        sides = sorted(sorted(sides, key=lambda n: abs(ang(n)))[:3], key=ang)
        if abs(ang(sides[-1])) < abs(ang(sides[0])):
            sides.reverse()
        self.log(f'junction tile {cur}: look-around {len(sides)} steps (open {open_}, '
                 f'facing {sides})')
        self.set_state('EXPLORE:JUNCTION_LOOK')
        step = math.radians(self.get_parameter('terrain_turn_max_deg').value)
        self._leveling = True       # (no tile_recover / walk-off from inside the look)
        try:
            for n in sides:
                r_ = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
                (nx, ny), _ = cell_centre(cells, n)
                e = math.atan2(ny - r_[1], nx - r_[0]) - r_[2]
                e = math.atan2(math.sin(e), math.cos(e))
                if abs(e) > math.radians(10.0):
                    self.stepped_turn(r_, e, step, 5.0)
                self.stop()
                if self.leaning_steep(10.0):
                    self.log(f'junction tile {cur}: leaning 10+ deg: look-around stopped')
                    break
                if getattr(self, 'scene_look_pub', None) is not None:
                    self.sleep(0.5)
                    self.scene_look(f'junction {cur} towards {n}', wait=4.0)
                else:
                    self.sleep(3.5)
        finally:
            self._leveling = False
        return True

    def tile_recover(self, robot, why):
        """The one stuck-on-a-tile rule (caven 2026-11-25 card "All five cuts"; it replaces the
        frozen walk on, the 10 deg frozen turns, the box-centre move, the roll side step, the
        back-off until level, the ribs and gap walk-ons and the grid square-up). Leaning or
        frozen on or beside a tile: settle 2 s in the box gait, then one straight move at the
        step-up speed until level (under 8 deg) or 0.45 m: forward if the map is clear and no
        stairs hint or course outline is ahead, else backward if C15's measured-edge guard
        allows it, at any roll (caven 2026-11-26). Two tries per spot (0.3 m); after that the dog waits for the operator (the HANDOVER alarm).
        True if it moved."""
        if robot is None or self.map is None or not BOX_TILES:
            return False
        if (self.raised() or self.leaning_steep(6.0)) and \
                time.monotonic() - getattr(self, 'cross_done_t', -1e9) <= 120.0 and \
                getattr(self, 'curtain_xy', None) is not None:
            # just past the crossed curtain, up on its tile: back out the way it came first
            # (caven 26 Nov 21:15Z card). F tr1638 t1: the slow walk on went first, the tilt
            # rose 15 -> 24 and nothing could start after
            # (before the two-tries count, its own once a spot: F tr1639 t1 hit "tried twice"
            # 5 s after the crossing)
            self.box_gait_if_raised('tile recover')
            cb_ = self.curtain_backout(robot, why)
            if cb_ is not None:
                return cb_
        tries = [h for h in getattr(self, 'recover_tries', [])
                 if math.hypot(h[0] - robot[0], h[1] - robot[1]) < 0.3]
        if len(tries) >= 2:
            self.get_logger().info(f'{why}: tile_recover tried twice at this spot already: '
                                   'waiting for the operator (HANDOVER)',
                                   throttle_duration_sec=10.0)
            return False
        if self.leaning_steep(15.0) and not self.leaning_steep(25.0) and \
                getattr(self, 'cells', None) is not None:
            # leaning 15-25 deg: the one slow walk straight ahead into the next cell first
            # (caven 26 Nov 14:37Z card; 8 trial-1 sims froze on the blocks at 15-24 deg a cell
            # short of the final cell)
            n_ = self.cells.of(robot[0] + self.cells.cell * math.cos(robot[2]),
                               robot[1] + self.cells.cell * math.sin(robot[2]))
            if n_ is not None and n_ != self.cells.of(robot[0], robot[1]) and \
                    n_ not in self.room_cells() and \
                    MissionRunner.lean_walk_ahead(self, n_, robot, why):
                return True
            here_ = self.cells.of(robot[0], robot[1])
            if here_ is not None and here_ not in self.room_cells() and \
                    MissionRunner.lean_walk_ahead(self, here_, robot, why, own=True):
                # (or deeper into the cell it is just inside, its middle straight ahead: K tr1449
                # t1, 0.11 m into the final cell on the blocks edge at 21 deg to the end)
                return True
        # (at any roll: caven 2026-11-26 card "Yes, at any roll"; 13 of 59 sims froze at roll
        # 12+ with no move. The tilt-rise stop and the edge guard still apply)
        self.recover_tries = getattr(self, 'recover_tries', []) + [(robot[0], robot[1])]
        self.box_gait_if_raised('tile recover')
        self.stop()
        self.sleep(2.0)
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
        g = Grid.from_msg(self.map)
        half = self.config.robot_length / 2
        fwd = free_distance(g, robot[0], robot[1], robot[2], skip=0.2, max_range=1.0,
                            half_width=0.2) - half - 0.08
        fwd = min(0.45, fwd, self.outline_room(robot))
        if fwd >= 0.10:
            sh_ = self.stairs_hint_ahead(robot, 1.0)
            if sh_ is not None:
                self.log(f'{why}: {sh_}: no walk on')
                fwd = 0.0
            elif self.move_blocked(robot, robot[2]):
                fwd = 0.0
        if fwd >= 0.10:
            return self._move_till_level(robot, fwd, 1.0, why)
        np_ = lookup_nose_pitch(self.tf_buffer, self.frame, self.robot_frame) or 0.0
        if np_ <= math.radians(-15.0):
            # front legs already down off the far edge (nose down 15+ deg): a short slow walk on
            # takes the hind legs off too, in a narrower strip than the walk-on check (the wall
            # beside). Real dog 26 Nov full6 296-310 s: nose down 17-26 deg, the back-off up
            # onto the tile stopped at 30 deg tilt, then "no recovery move" and the hand-back
            fwd2 = min(0.35, self.outline_room(robot),
                       free_distance(g, robot[0], robot[1], robot[2], skip=0.2, max_range=1.0,
                                     half_width=0.12) - half - 0.03)
            if fwd2 >= 0.10 and self.stairs_hint_ahead(robot, 1.0) is None:
                self.log(f'{why}: nose down {-math.degrees(np_):.0f} deg, front legs off: '
                         f'{fwd2:.2f} m slowly on to bring the hind legs off')
                return self._move_till_level(robot, fwd2, 1.0, why)
        back = min(0.45, self.stairs_free_behind(robot, 0.45),
                   min(free_distance(g, robot[0] - off * math.sin(robot[2] + math.pi),
                                     robot[1] + off * math.cos(robot[2] + math.pi),
                                     robot[2] + math.pi, skip=half, max_range=1.0,
                                     half_width=0.05)
                       for off in (-0.15, -0.05, 0.05, 0.15)) - half - 0.03)
        if back >= 0.10:
            w = self.edge_guard(robot, 'back', frozen=back) or self.tile_edge_behind(robot, back)
            if w is None and self.move_blocked(robot, robot[2] + math.pi):
                w = 'a move back from here went nowhere before'
            if w is None:
                return self._move_till_level(robot, back, -1.0, why)
            spots_ = self.__dict__.setdefault('edge_backoff_spots', [])
            if EDGE_BACKOFF and w.startswith('a step edge') and \
                    (self.raised() or self.up_on_box()) and \
                    not any(math.hypot(a - robot[0], b - robot[1]) < 0.3 for a, b in spots_):
                # caven 2026-11-26 card "Yes, same back-off there": no way on ahead, the measured
                # edge behind is the tile's own: one slow back-off over it, once a spot, until
                # off. B tr1025b t1: behind curtain 4, "no recovery move" to the end
                spots_.append((robot[0], robot[1]))
                self.log(f'{why}: no way on ahead, back over the tile\'s own edge ({w}): one '
                         'slow back-off (caven 26 Nov card)')
                return self._move_till_level(robot, back, -1.0, why, until='off')
            self.log(f'{why}: no way on ahead and {w}: no recovery move')
        else:
            cb_ = self.curtain_backout(robot, why)
            if cb_ is not None:
                return cb_
            self.log(f'{why}: no room ahead ({max(fwd, 0.0):.2f} m) or behind '
                     f'({max(back, 0.0):.2f} m): no recovery move')
        return False

    def curtain_backout(self, robot, why):
        """caven 26 Nov 21:15Z card "Back out through the cloth": on a tile just past the
        crossed curtain (within 120 s of a crossing, 1.6 m of the cloth, facing away from it
        along its axis) with no room ahead or behind on the map (the cloth reads as a wall):
        one slow back-off the way it came, through the cloth, until off the tile, at most
        0.35 m past the cloth. Once a spot (tile_recover's tries). None if it does not
        apply. F tr1603/tr1604, L tr1634, D tr1616: frozen on trial 1's blocks past curtain 5."""
        if any(math.hypot(a - robot[0], b - robot[1]) < 0.3
               for a, b in self.__dict__.get('curtain_backout_spots', [])):
            return None
        if not CURTAIN_BACKOUT or getattr(self, 'curtain_xy', None) is None or \
                getattr(self, 'curtain_yaw', None) is None:
            return None
        if time.monotonic() - getattr(self, 'cross_done_t', -1e9) > 120.0:
            return None
        cx, cy = self.curtain_xy
        c, s_ = math.cos(robot[2]), math.sin(robot[2])
        al_ = c * (cx - robot[0]) + s_ * (cy - robot[1])     # the cloth along the nose (< 0: behind)
        lt_ = -s_ * (cx - robot[0]) + c * (cy - robot[1])
        if not -1.6 <= al_ <= -0.1 or abs(lt_) > 0.5 or \
                abs(math.cos(robot[2] - self.curtain_yaw)) < 0.8:
            return None
        d_ = min(-al_ + 0.35, 1.2)
        self.__dict__.setdefault('curtain_backout_spots', []).append((robot[0], robot[1]))
        self.log(f'{why}: no room either way, the crossed curtain {-al_:.2f} m behind: one slow '
                 f'back-off through it, {d_:.2f} m at most (caven 26 Nov card)')
        return self._move_till_level(robot, d_, -1.0, why, until='off')

    def tile_walk_off(self, robot, err):
        """Up on a tile top with a turn over 30 deg wanted: no turn there (caven 2026-11-26
        card). One straight walk off: forward (step_off_terrain: along the tile, the map clear
        past its end), else straight back if the measured-edge guard allows it, then the turn
        happens on the floor. Neither, or tried at this spot (0.3 m) in the last minute: None,
        and face() goes on with its stepped turns on the tile (no freeze)."""
        why = f'on a tile top, {math.degrees(err):.0f} deg to turn'
        now_t = time.monotonic()
        spots = [h for h in getattr(self, 'walk_off_spots', []) if now_t - h[2] < 60.0]
        self.walk_off_spots = spots
        if any(math.hypot(h[0] - robot[0], h[1] - robot[1]) < 0.3 and
               (len(h) < 4 or abs(math.atan2(math.sin(h[3] - robot[2]),
                                             math.cos(h[3] - robot[2]))) < math.radians(25.0))
               for h in spots):
            # (per heading: after a turn step the way straight off is a new one. E tr1359 /
            # L tr1363r t1: one refused try in the first second, then "tried here already"
            # for 60+ s while the stepped turns changed the heading)
            self.get_logger().info(f'{why}: walk off tried here already: stepped turns',
                                   throttle_duration_sec=5.0)
            return None
        if MissionRunner.junction_look(self, robot, self.time_left(), 0.0):
            return None             # looked around in 30 deg steps: face() goes on the same way
        self.walk_off_spots.append((robot[0], robot[1], now_t, robot[2]))
        self.log(f'{why}: no turn on the tile, walking straight off first')
        if abs(err) >= math.radians(150.0) and self.map is not None and TURN_BACKOFF and \
                (self.raised() or self.up_on_box()):
            # ~180 deg: the way it wants is behind. One slow straight back-off down the tile's
            # own edge, the map clear behind, once a spot, the tilt-rise stop (caven 26 Nov
            # 15:08Z card; fullB1: five 175-180 deg stepped turns on tile tops at tilt 8-9)
            g0 = Grid.from_msg(self.map)
            h0 = self.config.robot_length / 2
            bk = min(free_distance(g0, robot[0] - off * math.sin(robot[2] + math.pi),
                                   robot[1] + off * math.cos(robot[2] + math.pi),
                                   robot[2] + math.pi, skip=h0, max_range=1.2, half_width=0.05)
                     for off in (-0.15, -0.05, 0.05, 0.15)) - h0 - 0.03
            bk = min(0.8, bk, self.stairs_free_behind(robot, 0.8))
            wb = None if bk >= 0.15 else f'only {max(bk, 0.0):.2f} m clear behind'
            if wb is None and self.move_blocked(robot, robot[2] + math.pi):
                wb = 'a move back from here went nowhere before'
            if wb is None:
                self.log(f'{why}: the way is behind: one slow back-off off the tile '
                         f'({bk:.2f} m at most, caven 26 Nov card)')
                self.box_gait_if_raised('walk off back (180)')
                self.stop()
                self.sleep(self.get_parameter('terrain_turn_pause').value)
                return self._move_till_level(robot, bk, -1.0, why, until='off')
            self.log(f'{why}: the way is behind, but {wb}: walking straight off ahead instead')
        if self.step_off_terrain(robot):
            return True
        now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
        if not (self.raised() or self.up_on_box()) or self.map is None:
            return True
        if (lookup_nose_pitch(self.tf_buffer, self.frame, self.robot_frame) or 0.0) <= \
                math.radians(-15.0):
            # the walk off stopped with the front legs down (full6 294 s, nose down 17): no
            # back-off up onto the tile (it stopped at 30 deg tilt); the recovery move, which
            # walks on from here
            self.tile_recover(now, why)
            return True
        g = Grid.from_msg(self.map)
        half = self.config.robot_length / 2
        if SIDE_WALK_OFF and math.radians(60) <= abs(err) <= math.radians(120) and \
                not self.leaning_steep(12.0):
            # caven 2026-11-26 card "Yes, slow sideways walk off": the next cell 90 deg to the
            # side, no straight way off: one slow sideways walk that way, the map clear, in the
            # box gait, until off (trial 1: on the blocks under the curtain, the wall ahead,
            # the final cell beside, 9 sims stuck)
            sg_ = 1.0 if err > 0 else -1.0
            yaw_s = now[2] + sg_ * math.pi / 2
            free_s = min(free_distance(g, now[0] + off * math.cos(now[2]),
                                       now[1] + off * math.sin(now[2]), yaw_s, skip=0.15,
                                       max_range=1.2, half_width=0.05)
                         for off in (-half + 0.05, 0.0, half - 0.05))
            d_s = min(0.6, free_s - 0.20 - 0.10)
            if d_s >= 0.30:
                self.box_gait_if_raised('sideways walk off')
                self.stop()
                self.sleep(self.get_parameter('terrain_turn_pause').value)
                return self._move_till_level(now, d_s, sg_, why, until='off', side=True)
            self.log(f'{why}: sideways off: only {max(free_s, 0.0):.2f} m clear that side')
        behind = min(free_distance(g, now[0] - off * math.sin(now[2] + math.pi),
                                   now[1] + off * math.cos(now[2] + math.pi), now[2] + math.pi,
                                   skip=half, max_range=1.2, half_width=0.05)
                     for off in (-0.15, -0.05, 0.05, 0.15)) - half - 0.03
        d = min(0.8, behind, self.stairs_free_behind(now, 0.8))
        if d >= 0.15:
            w = self.edge_guard(now, 'back', frozen=d)
            if w is None and self.move_blocked(now, now[2] + math.pi):
                w = 'a move back from here went nowhere before'
            if w is not None and EDGE_BACKOFF and w.startswith('a step edge') and \
                    (self.raised() or self.up_on_box()):
                # caven 2026-11-26 card "Yes, slow back-off over the edge": up on a tile with the
                # walk ahead refused, the measured edge behind is the tile's own edge, the way
                # down: one slow straight back-off over it in the box gait, until off (K tr976b,
                # tr912, tr942 t1: on the blocks after the curtain to the end, a cell short of
                # the final cell). Once a spot (walk_off_spots), the tilt-rise stop still applies
                self.log(f'{why}: no straight way off ahead, back over the tile\'s own edge '
                         f'({w}): one slow back-off (caven 26 Nov card)')
                w = None
            if w is None and not TURN_BACKOFF:
                # (sims: no slow back-off off a tile, caven 26 Nov 16:20Z card "Off in sims
                # only"; K tr1425 at 96 deg went tilt 2 -> 22 in 1 s, stuck to the end)
                w = 'no back-off off a tile in sims (LITE3_TURN_BACKOFF off)'
            if w is None:
                self.box_gait_if_raised('walk off back')
                self.stop()
                self.sleep(self.get_parameter('terrain_turn_pause').value)
                return self._move_till_level(now, d, -1.0, why, until='off')
            self.log(f'{why}: no straight way off ahead, and back: {w}: stepped turns')
        else:
            self.log(f'{why}: no straight way off ahead, and {max(d, 0.0):.2f} m behind: '
                     'stepped turns')
        return None

    def _move_till_level(self, robot, dist, sgn, why, until='level', side=False):
        """tile_recover's move: straight on (sgn +1) or back (-1) at the step-up speed in the
        box gait, stopping when level (under 8 deg) after 5 cm, after dist m, when stalled 2 s,
        or when the tilt rises 8 deg over the start (a foot onto something)."""
        if sgn > 0 and not side:
            # never a walk on onto the stairs (or a 0.60 m+ track) ahead, from any side
            sh_ = self.stairs_hint_ahead(robot, dist + 0.3)
            if sh_ is not None:
                self.log(f'{why}: {sh_}: no walk on')
                return False
        zt0 = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
        tilt0 = zt0[1] if zt0 is not None else 0.0
        heading = robot[2] if sgn > 0 else robot[2] + math.pi
        if side:
            heading = robot[2] + sgn * math.pi / 2
        self.log(f'{why}: one slow {"sideways walk " + ("left" if sgn > 0 else "right") if side else "walk on" if sgn > 0 else "back-off"} (tilt '
                 f'{math.degrees(tilt0):.0f} deg) until {"level" if until == "level" else "off the tile"}, '
                 f'up to {dist:.2f} m')
        speed = SIDE_WALK_SPEED if side else STEPUP_SPEED
        t = Twist()
        if side:
            t.linear.y = sgn * speed
        else:
            t.linear.x = sgn * speed
        t_end = time.monotonic() + dist / speed
        t0 = time.monotonic()
        moved = 0.0
        while time.monotonic() < t_end:
            self.check_pause()
            self.cmd_pub.publish(t)
            time.sleep(0.05)
            now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if now is not None:
                moved = math.hypot(now[0] - robot[0], now[1] - robot[1])
            zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
            if until == 'level' and zt is not None and zt[1] < math.radians(8.0) and \
                    moved > 0.05:
                break
            if until == 'off' and zt is not None and self.floor_z is not None and \
                    zt[0] - self.floor_z < 0.06 and zt[1] < math.radians(8.0) and moved > 0.10:
                break           # down on the floor
            if zt is not None and zt[1] > tilt0 + math.radians(8.0) and (
                    until != 'off' or moved >= OFF_TILT_MIN_M or zt[1] > math.radians(30.0)):
                # (a walk off the tile's edge: the tilt rises as the hind feet drop, so not
                # before OFF_TILT_MIN_M, 30 deg at most. R153 sims: the 180 deg back-off stopped
                # at 0.16-0.25 m on a 12-22 deg rise, half over the edge, 0 of 4 got off)
                self.log(f'{why}: tilt rose to {math.degrees(zt[1]):.0f} deg: stopping')
                break
            if time.monotonic() - t0 > 2.0 and moved < 0.03:
                break
        self.stop()
        if moved < 0.03:
            self.blind_blocked = getattr(self, 'blind_blocked', []) + \
                [(time.monotonic(), robot[0], robot[1], heading)]
        zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
        self.log(f'{why}: moved {moved:.2f} m, tilt now '
                 f'{"?" if zt is None else f"{math.degrees(zt[1]):.0f}"} deg')
        self.sleep(1.0)
        return moved >= 0.03

    def stuck_watch(self, p):
        """Any stop at one spot (within 0.3 m) for STUCK_HANDOVER_S while the mission runs,
        level or leaning: HANDOVER on /mission/state, again every 30 s. Detect only, like the
        60 s leaning one (caven 2026-11-24 card), which stays as it is."""
        if STUCK_HANDOVER_S <= 0 or getattr(self, 'cells', None) is None or \
                getattr(self, 'done', False):
            self.stuck_since = None
            return
        now = time.monotonic()
        ss = getattr(self, 'stuck_since', None)
        if str(getattr(self, 'cur_state', '')).startswith('EXPLORE:ROOM') and \
                now - getattr(self, 'cur_state_t', now) < 90.0:
            # standing still on purpose for room photos (and the walk to the photo spot): not
            # stuck. Real dog 26 Nov full run: HANDOVER 60 s at (3.05,-1.86), 30 s of it photos
            self.stuck_since = None
            return
        if ss is None or math.hypot(p[0] - ss[1], p[1] - ss[2]) > 0.3:
            self.stuck_since = (now, p[0], p[1])
            return
        if now - ss[0] < STUCK_HANDOVER_S or now - getattr(self, 'handover_t', -1e9) < 30.0:
            return
        self.handover_t = now
        msg = (f'HANDOVER: stuck {now - ss[0]:.0f} s at ({p[0]:.2f},{p[1]:.2f}), every move '
               'refused: take over (teleop), get it loose, r to hand back')
        self.get_logger().error(msg)
        self.set_state(msg)

    def step_walked(self, t_step, p_step):
        """Did the step that started at t_step / p_step walk: 10 s+ and 0.5 m+ moved (unknown
        pose: time only). E tr89 t2 on 5eddbf8: frozen on the pipe tile, every exit retry took
        10 s standing still ("committed, trying the exit again" every 10 s to the end)."""
        if time.monotonic() - t_step < 10.0:
            return False
        now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if p_step is None or now is None:
            return True
        return math.hypot(now[0] - p_step[0], now[1] - p_step[1]) >= 0.5

    def on_just_crossed(self, under):
        """Is `under` (track_under's result) the track the last crossing went over, within
        120 s of it?"""
        lc = getattr(self, 'last_cross', None)
        return under is not None and lc is not None and lc[0] == under[0].id and \
            time.monotonic() - lc[1] < 120.0

    def tile_turn_step(self, robot, err, step, level_ok=False):
        """Under LITE3_BOX_TILES, on a tracked tile (not the stairs) with a wall inside the
        coarse turning circle: one stepped turn (30, else 20 or 10 deg) towards err, with the settle
        pauses, if the body's swept rectangle stays off the map's walls all the way round. On a box the back-off and side step that used to move it off the wall
        are refused (C15), so without this it froze: 3x5_real local trial on f8d7cd9 ended on
        terrain_triangles 6, "with a wall N m off: not turning here" x5, "not backing off: a
        step edge" x24, "not side-stepping: a step edge" 6/6. At most 270 deg at one spot.
        True if it turned."""
        under = self.track_under(robot)

        def on_stairs_body(o):
            # the robot over the stairs' (or course step's) body, 0.2-0.3 m to spare: not just
            # within 1.5 m of its entry. E tr361 t1: level on the terrain_cell 22 box top at
            # (0.26,1.53), z +0.19, 178 deg off its way off; a phantom stairs 13 (the blocks)
            # 1.45 m away blocked every stepped turn, HANDOVER 272-665 s
            ox, oy, oyaw = pose_xyyaw(o.entry_pose)
            a = math.cos(oyaw) * (robot[0] - ox) + math.sin(oyaw) * (robot[1] - oy)
            b = -math.sin(oyaw) * (robot[0] - ox) + math.cos(oyaw) * (robot[1] - oy)
            w = max(o.face_width, o.entry_width, 0.9) / 2
            return -0.3 < a < max(o.depth, 0.6) + 0.3 and abs(b) < w + 0.2
        if under is None and self.up_on_box() and not any(
                o.type in ('stairs', 'course_step') and on_stairs_body(o)
                for o in (self.obstacles.obstacles if self.obstacles else [])):
            # measured up on a box (z 0.08+) with no tile tracked under it, nowhere near the
            # stairs: the same stepped turn (C15: what it stands on is measured, not labelled).
            # A tr312 t1: through curtain 5 onto the untracked blocks top at (0.6,3.5), z +0.17
            # tilt 9, west wall 0.28 m off: "with a wall 0.28 m off: not turning here", 88 deg
            # off the exit cell (4, 2) to the north, 6 min there to the end
            label = 'an untracked box top'
        elif under is None and level_ok and not self.raised() and not self.leaning_steep(6.0):
            # level floor, no tile under it (back_over_last's turn to face the tile it came
            # over): the same swept-checked stepped turn. Without this it returned False on
            # floor and the walk back never ran: F tr366 t1 "walking back over it" x2 in trial
            # 1's pocket, no move, stuck level 337 s to the end
            label = 'level floor'
        elif under is None or under[0].type in NO_TURN_TYPES:
            return False
        else:
            label = f'{under[0].type} {under[0].id}'
        if self.leaning_steep():
            return False
        spot = getattr(self, 'tile_turn_spot', None)
        if spot is None or math.hypot(robot[0] - spot[0], robot[1] - spot[1]) > 0.3:
            spot = self.tile_turn_spot = [robot[0], robot[1], 0.0]
        if spot[2] >= 270.0:
            return False
        sg0 = 1.0 if err >= 0 else -1.0
        if any(math.hypot(robot[0] - bx_, robot[1] - by_) < 0.15 and sg0 == bs_
               for bx_, by_, bs_ in getattr(self, 'tile_turn_blocked', [])):
            # this way round went nowhere from here before: a wall the map doesn't show. F
            # tr328 t1: "a -10 deg stepped turn, clear of the walls on the map" at (1.66,0.41)
            # on the triangles, a collision each, 5 times
            return False
        g = Grid.from_msg(self.map)
        half = self.config.robot_length / 2
        # 30 deg, else a smaller step that clears (a corner swings out less: 0.32 m to the side
        # at 30 deg, 0.28 at 20, 0.24 at 10)
        sg = 1.0 if err >= 0 else -1.0
        for deg in (math.degrees(step), 20.0, 10.0):
            part = sg * min(math.radians(deg), abs(err))
            if turn_sweep_clear(g, robot[0], robot[1], robot[2], part, half, 0.19):
                break
        else:
            return False
        self.box_gait_if_raised('tile turn')
        self.stop()
        self.sleep(self.get_parameter('terrain_turn_pause').value)
        self.log(f'on {label} by a wall: a {math.degrees(part):.0f} deg '
                 'stepped turn, clear of the walls on the map')
        self.turn(part)
        self.sleep(self.get_parameter('terrain_turn_pause').value)
        spot[2] += abs(math.degrees(part))
        after = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if after is not None:
            dyaw = math.atan2(math.sin(after[2] - robot[2]), math.cos(after[2] - robot[2]))
            if abs(dyaw) < 0.5 * abs(part):
                self.tile_turn_blocked = getattr(self, 'tile_turn_blocked', []) + \
                    [(robot[0], robot[1], sg)]
                self.log(f'the {math.degrees(part):.0f} deg turn went {math.degrees(dyaw):.0f} '
                         'deg: something the map does not show, not that way round here again')
        return True

    def leaning_steep(self, deg=12.0):
        zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
        return zt is not None and zt[1] > math.radians(deg)

    def up_on_box(self, min_dz=0.08):
        """Measured up on something: the body min_dz or more over the start floor (a 20 cm box
        reads +0.15-0.20 in the sim; the real FAST-LIO z often less, so this only adds)."""
        zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
        if zt is None or getattr(self, 'floor_z', None) is None:
            return False
        return zt[0] - self.floor_z >= min_dz

    def crossed_tile_under(self, robot):
        """A confirmed terrain track the dog crossed (so a real tile, not a phantom) with the
        body's centre on its footprint, or None. Written-off tracks never count."""
        nr_ = getattr(self, 'no_rise_fails', {})
        done = getattr(self, 'crossed_ids', set())
        for t in (self.obstacles.obstacles if self.obstacles else []):
            if not t.confirmed or not str(t.type).startswith('terrain') or \
                    nr_.get(t.id, 0) >= 2 or not (t.crossed or t.id in done):
                continue
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            c, s_ = math.cos(tyaw), math.sin(tyaw)
            a = c * (robot[0] - tx) + s_ * (robot[1] - ty)
            b = -s_ * (robot[0] - tx) + c * (robot[1] - ty)
            if 0.05 < a < max(t.depth, 0.3) - 0.05 and abs(b) < t.face_width / 2:
                return t
        return None

    def box_goto(self, x, y):
        """goto while measured up on a box (C12: a tile is never walked over with Nav2): into
        an adjacent cell by a square-on walk in the step-up gait, nothing else. 3x5_real B
        real_719: past the curtain onto the box behind it (z +0.17, tilt 7), a Nav2 frontier
        goal took the box edge at a slant ("a height change: settling", still leaning 12+), the
        walk on after it fell at 32 deg. False if it didn't get into the goal's cell."""
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        cells = getattr(self, 'cells', None)
        zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
        dz = zt[0] - self.floor_z if zt is not None else float('nan')
        if robot is None or cells is None or getattr(self, 'in_box_goto', False):
            self.log(f'goto: up on a box (z {dz:+.2f} m): no Nav2 leg from here')
            return False
        here, n = cells.of(robot[0], robot[1]), cells.of(x, y)
        if n == here or abs(n[0] - here[0]) + abs(n[1] - here[1]) != 1:
            self.log(f'goto: up on a box (z {dz:+.2f} m): no Nav2 leg from here to '
                     f'({x:.1f},{y:.1f}); only a square-on walk into a cell next to it')
            return False
        self.log(f'goto: up on a box (z {dz:+.2f} m): a square-on walk into cell {n}, not Nav2')
        self.in_box_goto = True
        try:
            self.enter_cell_square(n, robot, 'goto up on a box')
        finally:
            self.in_box_goto = False
        now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        return now is not None and cells.of(now[0], now[1]) == n

    def onto_lineup_tile(self, o):
        """The crossing manager found o's line-up spot on the next tile (tiles back to back,
        caven 2026-11-23: tile to tile must work) and handed it back: a square-on walk in the
        box gait one cell towards that spot (enter_cell_square), so the next try lines up from
        the tile top. B tr95 t1: three line-up spots on a neighbouring tile, Nav2 "could not
        reach the pre-stage pose" each time. Twice per track."""
        cells = getattr(self, 'cells', None)
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        tries = self.__dict__.setdefault('onto_lineup_tries', {})
        if cells is None or robot is None or tries.get(o.id, 0) >= 2:
            return False
        tries[o.id] = tries.get(o.id, 0) + 1
        ex, ey, eyaw = pose_xyyaw(o.entry_pose)
        px, py = ex - 0.6 * math.cos(eyaw), ey - 0.6 * math.sin(eyaw)
        here, goal = cells.of(robot[0], robot[1]), cells.of(px, py)
        if here is None or goal is None or goal == here:
            return False
        di, dj = goal[0] - here[0], goal[1] - here[1]
        n = (here[0] + (1 if di > 0 else -1), here[1]) if abs(di) >= abs(dj) \
            else (here[0], here[1] + (1 if dj > 0 else -1))
        self.log(f'{o.type} {o.id}: its line-up spot is on a tile: a square-on walk into cell '
                 f'{n}, towards ({px:.1f},{py:.1f})')
        return self.enter_cell_square(n, robot, f'{o.type} {o.id} line-up on a tile')

    def off_box_towards(self, o):
        """The crossing manager refused a Nav2 leg to o's pre-stage pose from a box tile
        (it hands that back to the mission): walk off the box square, one cell towards the
        pre-stage spot, in the step-up gait (enter_cell_square). Before, nothing did, and the
        same refusal came again: sp1 s_719 gave up the curtain 9 times, 8 of them "on a box
        tile", -110 pts; D real_704 lost its typed real stairs the same way. Twice per track."""
        cells = getattr(self, 'cells', None)
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        tries = self.__dict__.setdefault('off_box_tries', {})
        if cells is None or robot is None or tries.get(o.id, 0) >= 2:
            return False
        tries[o.id] = tries.get(o.id, 0) + 1
        ex, ey, eyaw = pose_xyyaw(o.entry_pose)
        px, py = ex - 0.6 * math.cos(eyaw), ey - 0.6 * math.sin(eyaw)
        here, goal = cells.of(robot[0], robot[1]), cells.of(px, py)
        if here is None or goal is None:
            return False
        di, dj = goal[0] - here[0], goal[1] - here[1]
        if (di, dj) == (0, 0):
            return False
        cand = []
        if di:
            cand.append((abs(di), (here[0] + (1 if di > 0 else -1), here[1])))
        if dj:
            cand.append((abs(dj), (here[0], here[1] + (1 if dj > 0 else -1))))
        cand = [c_ for _, c_ in sorted(cand, key=lambda t: -t[0])]
        rooms = self.room_cells()
        # never into a room cell, and the open side first on a diagonal: F tr575 t1, off
        # triangles 25 towards (1.5,0.6) diagonally, "into cell (0, 2)" = trial 1's workshop
        # room, nose down at its back wall, tilt 22, frozen to the end
        ok_ = [c_ for c_ in cand if c_ not in rooms and self.cell_open_to(here, c_)]
        if not ok_:
            ok_ = [c_ for c_ in cand if c_ not in rooms]
        if not ok_:
            self.log(f'{o.type} {o.id}: no Nav2 leg off the box, and the way towards its '
                     'pre-stage spot is a room: not walking off that way')
            return False
        n = ok_[0]
        self.log(f'{o.type} {o.id}: no Nav2 leg off the box: a square-on walk into cell {n}, '
                 f'towards its pre-stage spot ({px:.1f},{py:.1f})')
        # leaning on the box (E real_707: tilt 14, "leaning 10+ deg: no square-on walk", ten
        # refusals): level off first (straight on where clear, a ramp-face turn, or the one
        # slow back-off), then the square-on walk from wherever that left it
        if self.leaning_steep(10.0) and not self.level_first(f'off the box towards {o.type} {o.id}', deg=10.0):
            return False
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
        box = here
        here = cells.of(robot[0], robot[1])
        if n == here:
            return True         # levelling off already took it there
        went = self.enter_cell_square(n, robot, f'off the box towards {o.type} {o.id}')
        if went and box is not None:
            # counts as a walk back off that box (no third climb onto it: D real_716l walked
            # off box (0,2) twice this way and climbed it again, then fell)
            obt = self.__dict__.setdefault('off_box_back_tries', {})
            obt[box] = obt.get(box, 0) + 1
        return went

    def off_box_back(self):
        """On a box tile with every crossing refused there and off_box_towards spent: a
        square-on walk back into a visited neighbour cell with no tile in it (the way it
        came, most recent first), so the next try starts on the floor. A real_710i sat on a
        box from 68 s to the end, unknown 7 and curtain 2 refused "on a box tile" 26 times.
        Twice per box cell; never onto another tile."""
        cells = getattr(self, 'cells', None)
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if cells is None or robot is None or not self.on_box_tile():
            return False
        here = cells.of(robot[0], robot[1])
        tries = self.__dict__.setdefault('off_box_back_tries', {})
        if here is None or tries.get(here, 0) >= 2:
            return False
        tries[here] = tries.get(here, 0) + 1
        opts, tiles = [], []
        for n in ((here[0] - 1, here[1]), (here[0] + 1, here[1]),
                  (here[0], here[1] - 1), (here[0], here[1] + 1)):
            if n not in cells.first:
                continue
            (cx, cy), _ = cell_centre(cells, n)
            if self.track_under((cx, cy, robot[2])) is not None:
                tiles.append((-cells.last.get(n, -1), n))
                continue
            opts.append((-cells.last.get(n, -1), n))
        if not opts and BOX_TO_BOX and tiles:
            # only visited tiles beside it (tiles back to back): back onto the one it came
            # from, square on (caven 2026-11-23: tile to tile must work). B tr97 t1: on the
            # (2, 1) box from 80 s to the end, "no visited floor cell beside it", (1, 1) a tile
            opts = tiles
        if not opts:
            self.log(f'explore: on a box tile in {here}: no visited floor cell beside it')
            return False
        n = min(opts)[1]
        self.log(f'explore: on a box tile in {here}, every crossing refused here: a square-on '
                 f'walk back into {"tile" if opts is tiles else "floor"} cell {n}')
        if self.leaning_steep(10.0) and not self.level_first(f'off the box back into {n}', deg=10.0):
            return False
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
        if cells.of(robot[0], robot[1]) == n:
            return True
        return self.enter_cell_square(n, robot, f'off the box back into {n}')

    def align_on_box(self, o):
        """The curtain's line-up spot is on the box tile the dog already stands on (the
        crossing manager refuses a Nav2 leg from a box, and off_box_towards has no cell to walk
        to): get onto its axis on the box top in stepped 30 deg turns and a short square walk,
        then face it, so the next try is "already in line, no Nav2". E real_714: the curtain at
        the far edge of the troughs box by the start, "on a box tile: no Nav2 leg" then "Nav2
        could not reach the pre-stage pose" x7, ~300 s lost. Twice per track."""
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        tries = self.__dict__.setdefault('align_box_tries', {})
        gait = self.get_parameter('explore_walk_gait').value
        if o.type != 'curtain' or robot is None or not gait or tries.get(o.id, 0) >= 2:
            return False
        ex, ey, eyaw = pose_xyyaw(o.entry_pose)
        c, s_ = math.cos(eyaw), math.sin(eyaw)
        along = c * (ex - robot[0]) + s_ * (ey - robot[1])
        lat = -s_ * (ex - robot[0]) + c * (ey - robot[1])
        if not 0.15 <= along <= 1.4 or abs(lat) > 0.6:
            return False
        tries[o.id] = tries.get(o.id, 0) + 1
        if self.leaning_steep(10.0) and not self.level_first(f'line-up on the box for {o.id}', deg=10.0):
            return False
        step = math.radians(30.0)
        self.log(f'curtain {o.id}: line-up spot on this box tile ({along:.2f} m out, '
                 f'{lat:+.2f} m off its axis): onto the axis on the box top, stepped turns')
        if abs(lat) > 0.2:
            robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
            head = eyaw + math.copysign(math.pi / 2, lat)
            err = math.atan2(math.sin(head - robot[2]), math.cos(head - robot[2]))
            if not self.stepped_turn(robot, err, step, 5.0):
                return False
            self.walk_straight(abs(lat), gait, speed=STEPUP_SPEED, stall_s=12.0,
                               ignore={o.id})
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
        err = math.atan2(math.sin(eyaw - robot[2]), math.cos(eyaw - robot[2]))
        self.stepped_turn(robot, err, step, 5.0)
        self.stop()
        return True

    def stairs_hint_ahead(self, robot, reach):
        """A stairs track, or one remembered as maybe the stairs, uncrossed, with its entry
        0-reach m ahead along the heading and within 0.6 m of that line: a log phrase, or None."""
        if self.obstacles is None:
            return None
        from .obstacle_types import RAIL_MAX
        hints = getattr(self, 'hint_ids', set()) | getattr(self, 'ever_stairs', set())
        c, s_ = math.cos(robot[2]), math.sin(robot[2])
        for t in self.obstacles.obstacles:
            h_ = float(getattr(t, 'max_height', 0.0) or 0.0)
            w_ = float(getattr(t, 'face_width', 0.0) or 0.0)
            # (or rail-high, 0.60 m+, at a stairs width, whatever its label: no tile is that
            # tall (triangles rim ~10, ledge ~20 cm). B tr263, H tr268, C tr272 t2: the real
            # stairs typed triangles, h 0.60-0.67, a walk on took the dog up them)
            tall = 0.60 <= h_ <= RAIL_MAX and 0.6 <= w_ <= 1.1
            # (a remembered stairs hint only 0.50 m+ tall: K tr1483 t1, the real triangles
            # (terrain_cell 1, once a stairs glimpse) "maybe the stairs ... no walk on", no
            # recovery move left at tilt 23)
            hint_ = t.id in hints and h_ >= 0.50
            if t.crossed or not (t.type == 'stairs' or hint_ or tall):
                continue
            tx, ty, tyaw_ = pose_xyyaw(t.entry_pose)
            if tall or t.type == 'stairs':
                # the walk's end on its footprint, whatever the side: a walk onto the stairs'
                # end from the side went up to tilt 25-28 and froze (H tr1341/1342, B tr1302,
                # E tr1289, K tr1312)
                ex_, ey_ = robot[0] + reach * c, robot[1] + reach * s_
                ct_, st_ = math.cos(tyaw_), math.sin(tyaw_)
                al_ = ct_ * (ex_ - tx) + st_ * (ey_ - ty)
                ac_ = -st_ * (ex_ - tx) + ct_ * (ey_ - ty)
                if -0.1 <= al_ <= max(float(t.depth), 0.5) + 0.1 and \
                        abs(ac_) <= max(w_, 0.6) / 2 + 0.1:
                    return f'maybe the stairs ({t.type} {t.id}) under the way on'
            if t.type != 'stairs' and \
                    abs(math.atan2(math.sin(tyaw_ - robot[2]), math.cos(tyaw_ - robot[2]))) > \
                    math.radians(50.0):
                # untyped: only a face the dog walks into (stairs are climbed head on). H
                # tr317 t2: at curtain 1's line-up, terrain_cell 12 (trial 2's troughs, yaw
                # -180, h 0.67-0.83 with the curtain posts) beside the way north read "maybe
                # the stairs 0.75 m ahead" and refused the walk on for ~120 s
                continue
            along = c * (tx - robot[0]) + s_ * (ty - robot[1])
            lat = -s_ * (tx - robot[0]) + c * (ty - robot[1])
            # (not typed stairs: only where the body's path, 0.20 m either side, overlaps the
            # track's own face. H tr294_b14 / tr288 t2: at curtain 1's line-up on the blocks
            # tile, remembered terrain_cell 6 (w 0.57) 0.57 m to the side refused the walk on
            # that used to clear the lean; stranded the whole run)
            lat_max = 0.6 if t.type == 'stairs' else min(0.6, max(w_, 0.3) / 2 + 0.20)
            if -0.2 <= along <= reach and abs(lat) <= lat_max:
                return f'maybe the stairs ({t.type} {t.id}) {max(along, 0.0):.2f} m ahead'
        return None

    def on_box_tile(self):
        """raised(), or on a tracked tile's footprint: a flat-topped box with odom z sunk reads
        level and not raised (3x5_real trial 1, every run: backed off the triangles box in
        H-Step with no box check)."""
        if self.raised():
            return True
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if robot is None or self.track_under(robot) is None:
            return False
        # the label alone doesn't make it a box (C15: measured, never keyed off a tile's
        # label): level, not raised and no step edge the LiDAR measured within 0.6 m of the
        # body is floor. D tr171 t1: a false tile track over trial 1's (2,1) pocket held a
        # level dog "on a box tile" 460 s, every leg a refused square-on walk. No step-edge
        # map: still a box
        return self.step_edge_near(robot, 0.6) is not False

    def step_edge_near(self, robot, r):
        """True if the step-edge map has an EDGE within r m of the body's footprint (half a body
        length either way along the heading), False if none, None with no fresh map."""
        m = self.step_edges
        if m is None or time.monotonic() - self.step_edges_t > 5.0:
            return None
        info = m.info
        res = info.resolution
        data = np.asarray(m.data, dtype=np.int16).reshape(info.height, info.width)
        hl = self.config.robot_length / 2
        c, s_ = math.cos(robot[2]), math.sin(robot[2])
        for k in (-1.0, -0.5, 0.0, 0.5, 1.0):
            x, y = robot[0] + k * hl * c, robot[1] + k * hl * s_
            rr = int(math.ceil(r / res))
            i = int((x - info.origin.position.x) / res)
            j = int((y - info.origin.position.y) / res)
            win = data[max(0, j - rr):max(0, j + rr + 1), max(0, i - rr):max(0, i + rr + 1)]
            if win.size and np.any(win == 100):
                return True
        return False

    def box_gait_if_raised(self, why):
        """Under LITE3_BOX_TILES, on a box tile: switch to the step-up gait standing still
        before moving (never H-Step off a 20 cm edge). True if it switched."""
        if not BOX_TILES:
            return False
        if not self.on_box_tile():
            return False
        box_gait = step_up_gait('rug_h_step', BOX_STEP, 'terrain')
        code = self.config.gaits.get(box_gait)
        if code is None or code == getattr(self, 'last_gait_code', None):
            return False
        self.log(f'{why}: on a box tile: {box_gait} first')
        self.stop()
        self.sleep(self.get_parameter('terrain_turn_pause').value)
        self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, code))
        self.last_gait_code = code
        self.sleep(1.5)
        return True

    def track_walk_out(self, p):
        """Remember where the dog itself walked out of the outline: a gap it walked through
        is the exit for sure, whatever the map says. 3x5_real tr13 B t2: out through the
        final cell's gap while exploring, then round the outside of the left wall (truth x
        -1.0), and the exit step rejected every way out as "wall missing from the map", its
        own pose being outside."""
        b = getattr(self, 'bounds', None)
        if b is None:
            return
        if b.inside(p[0], p[1], 0.2):
            self.last_inside_xy = (p[0], p[1])
            return
        last = getattr(self, 'last_inside_xy', None)
        if last is None or b.inside(p[0], p[1], -0.3):
            return
        self.last_inside_xy = None
        if math.hypot(p[0] - last[0], p[1] - last[1]) > 1.5:
            return                      # a pose jump, not a walk
        n = b.outward(p[0], p[1])
        # the outline point between the last pose inside and this one, on the side it left by
        u0, v0 = b.local(*last)
        sx, sy, syaw = b.start
        co, si = math.cos(syaw), math.sin(syaw)
        lu, lv = co * n[0] + si * n[1], -si * n[0] + co * n[1]
        if abs(lu) >= abs(lv):
            u0 = b.xmax if lu > 0 else b.xmin
        else:
            v0 = b.ymax if lv > 0 else b.ymin
        g = (sx + co * u0 - si * v0, sy + si * u0 + co * v0, n[0], n[1])
        if co * n[0] + si * n[1] <= 0.7:
            # a side wall: pose alone is not enough. A tr390 t1 (trial 1, blocks tile against
            # the full west wall): pose ran ~1 m west of truth, "walked out of the arena at
            # (0.00,3.54)", then "stopped in the final cell at (-0.6,3.6)" one cell short.
            # Not beside a tracked tile (as 111812e), and the map clear outward of the dog
            if self.tile_by_point(g[0], g[1]) is not None:
                self.log(f'pose left the outline at ({g[0]:.2f},{g[1]:.2f}) beside a tracked '
                         f'tile on a side wall: not taken as a way out')
                return
            if self.map is not None:
                fd = free_distance(Grid.from_msg(self.map), p[0], p[1],
                                   math.atan2(n[1], n[0]), skip=0.0, max_range=1.0)
                if fd < 0.6:
                    self.log(f'pose left the outline at ({g[0]:.2f},{g[1]:.2f}) on a side '
                             f'wall but the map is blocked {fd:.2f} m outward: not a way out')
                    return
        self.walked_gap = g
        self.log(f'walked out of the arena at ({g[0]:.2f},{g[1]:.2f}), out ({n[0]:.1f},'
                 f'{n[1]:.1f}): that gap is a way out')

    def on_step_edges(self, m):
        self.step_edges = m
        self.step_edges_t = time.monotonic()

    def edge_guard(self, robot, direction, frozen=None, behind=0.10, side=0.0):
        """None if a back-off ('back') or side step (+1 left, -1 right) is safe from box edges,
        else why not (caven 2026-11-22, real box_one test: "backing off 0.30 m" took the dog
        backwards off the box, then "side-stepping 0.30 m right"). Measured, never from a
        tile's label (it can be wrong) or odom z alone (+0.019 m read on top of a 20 cm box):
        raised, a step edge the LiDAR measured within 0.5 m behind, beside or under the body,
        or the floor that way never seen (the Mid-360 is blind to low things near the dog)."""
        if not self.edge_guard_on:
            return None
        if lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame) is None:
            # no tilt reading: "raised" and "leaning" read False then, and a side step went
            # at tilt 24 rolled 21 and fell at 34 deg (B real_707r5, a TF-heavy run)
            return 'no tilt reading (TF)'
        if frozen is None and self.raised():
            return 'raised (maybe on a box tile)'
        m = self.step_edges
        if m is None or time.monotonic() - self.step_edges_t > 5.0:
            return 'no step-edge map from the detector'
        info = m.info
        grid = (info.origin.position.x, info.origin.position.y, info.resolution,
                info.width, info.height, np.asarray(m.data, dtype=np.int8))
        b = getattr(self, 'bounds', None)
        inside = None
        if b is not None:
            # floor seen through a gap in the outer wall is no floor to step onto (caven
            # 2026-11-22): outside the outline counts as never seen here, and only here
            def inside(X, Y, b=b):
                co, si = math.cos(b.start[2]), math.sin(b.start[2])
                dx, dy = X - b.start[0], Y - b.start[1]
                u, v = co * dx + si * dy, -si * dx + co * dy
                return (u >= b.xmin) & (u <= b.xmax) & (v >= b.ymin) & (v <= b.ymax)
        if frozen is not None:
            # the one exception (caven 2026-11-22): frozen on a tile, a back-off of `frozen` m
            # whose way back is clear of measured edges, raised or not
            # (the body's own half width, 0.20 with the legs, not the guard's padded 0.25: an
            # edge marked 0.24-0.26 m beside it froze local trial 1 on 432c81e. Marked cells
            # are the near side of a step, so the step itself is at least that far out)
            # (side 0: the footprint itself. tr24 D t2 on fc56b9f, tilted 25 deg at the exit,
            # "a step edge in the way back (-0.00 along, -0.22 beside)" ~60 times)
            return edge_check_back(grid, robot, self.config.robot_length / 2, 0.20, frozen,
                                   behind=behind, side=side, inside=inside,
                                   walked=list(getattr(self, 'walk_trail', [])))
        walled = None
        if self.map is not None:
            g = Grid.from_msg(self.map)

            def walled(x, y, g=g):
                # a wall on the SLAM map between the dog and the edge: the edge is beyond it.
                # 3x5_real trial 1 E tr66/tr89/tr90 t1: wedged in the corner of cell (1,2),
                # every back-off and side step refused for the stairs' edge 0.55 m off, on the
                # far side of the cell wall, 400 s and 12 collisions
                d = math.hypot(x - robot[0], y - robot[1])
                if d < 0.15:
                    return False
                yaw = math.atan2(y - robot[1], x - robot[0])
                return free_distance(g, robot[0], robot[1], yaw, skip=0.0, max_range=d,
                                     half_width=0.0) < d - 0.05
        # (a side step here is on level floor, raised() refused above: only edges on the
        # stepping side count, caven 2026-11-24 card)
        return edge_check(grid, robot, self.config.robot_length / 2, 0.25, direction,
                          inside=inside, walled=walled,
                          walked=list(getattr(self, 'walk_trail', [])),
                          stepping_only=direction != 'back')

    def publish_written_off(self):
        """The ids of tracks with 2+ no-rise crossings, latched on /mission/written_off."""
        ids = sorted(int(k) for k, c in getattr(self, 'no_rise_fails', {}).items() if c >= 2)
        if ids != getattr(self, 'written_off_sent', None):
            self.written_off_sent = ids
            self.written_off_pub.publish(String(data=json.dumps(ids)))

    def stairs_free_behind(self, robot, dist):
        """How far (up to dist) the dog can back up before its tail reaches a stairs track.
        The platform counts as at least 0.5 m deep from its entry (tracks read 0.3 m)."""
        if self.obstacles is None:
            return dist
        half = self.config.robot_length / 2
        bx, by = -math.cos(robot[2]), -math.sin(robot[2])
        best = dist
        high = getattr(self, 'high_crossed', set())
        for t in self.obstacles.obstacles:
            if t.type != 'stairs' and t.id not in high:
                continue
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            c, s_ = math.cos(tyaw), math.sin(tyaw)
            deep = max(t.depth, 0.5)      # the platform is 0.50 m deep (sdf_world)
            if t.id in high:
                # a track crossed with a stairs-high rise, whatever its label: the real stairs
                # typed triangles in H tr268 t2 (+0.15 m), then "backing off 0.50 m" took the dog
                # back onto its top step, tilt 18, frozen to the end. The flight is ~0.95 m deep
                deep = max(deep, 0.95)
            wide = max(t.face_width, t.entry_width) / 2 + 0.15

            def inside(d, offs=(-0.20, 0.0, 0.20), m=0.20):
                # the tail's two corners too, not only its middle, and 0.20 m round the track
                # (the map sat ~0.1 m off truth there): H tr326 t2, off the crossed stairs 21
                # at (1.65,4.69), "backing off 0.50 m" with the tail's middle outside the old
                # 0.10 m margin, a hind foot onto the bottom step at tilt 18, stranded to the end
                for off in offs:
                    px = robot[0] + bx * (d + half) - by * off
                    py = robot[1] + by * (d + half) + bx * off
                    along = c * (px - tx) + s_ * (py - ty)
                    lat = -s_ * (px - tx) + c * (py - ty)
                    if -m < along < deep + m and abs(lat) < wide:
                        return True
                return False
            if inside(0.0, (0.0,), 0.10):
                continue        # the tail is on it already: not this check's business
            # the first 5 cm step that reaches it, if any within best (a float sum short of
            # best by 1e-17 read every stairs track as "behind": E real_719c, 2 m away)
            k = 1
            while k * 0.05 <= best + 1e-6:
                if inside(k * 0.05):
                    best = min(best, (k - 1) * 0.05)
                    break
                k += 1
        return best

    def tile_beside(self, robot, sg, d):
        """Why a side step of d m (sg +1 left, -1 right) would put the stepping side's feet
        (+-0.30 m along, the flank 0.20 m out) onto a tracked tile they are not on now, else
        None. E tr346 t2: level-floor back-offs and a 0.11 m side step by the trial-2 stairs
        (ruled out as a cell), then on the stairs edge at tilt 18-25 to the end."""
        if self.obstacles is None:
            return None
        c, s_ = math.cos(robot[2]), math.sin(robot[2])
        lx, ly = -s_ * sg, c * sg
        for t in self.obstacles.obstacles:
            if t.type.startswith('curtain') or t.id in getattr(self, 'not_cells', ()):
                continue
            if t.type == 'unknown' and float(t.depth) <= 0.12 and \
                    float(getattr(t, 'max_height', 0.0)) < 0.40:
                continue        # a wall's foot
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            ct, st = math.cos(tyaw), math.sin(tyaw)
            depth = max(t.depth, 0.3)
            w = max(t.face_width, t.entry_width) / 2

            def on(px, py):
                a = ct * (px - tx) + st * (py - ty)
                b = -st * (px - tx) + ct * (py - ty)
                return -0.05 < a < depth + 0.05 and abs(b) < w + 0.05
            for al in (-0.30, 0.0, 0.30):
                x0 = robot[0] + c * al + lx * 0.20
                y0 = robot[1] + s_ * al + ly * 0.20
                if not on(x0, y0) and on(x0 + lx * d, y0 + ly * d):
                    return f'the feet that side would step onto {t.type} {t.id}'
        return None

    def tile_edge_behind(self, robot, dist):
        """Why a straight back-up of dist m would take one hind corner (tail, +-0.20 m) across a
        tracked tile's edge without the other, or the tail onto another tile, else None. C tr207/tr225/tr292/tr333 t1: the
        frozen-tile 0.15 m back-off half on terrain_cell 11 by the triangles, "move stopped after
        0.02 m: tilt 21 deg", rolled 21 to the end; the step-edge map had no edge there."""
        if self.obstacles is None:
            return None
        half = self.config.robot_length / 2
        bx, by = -math.cos(robot[2]), -math.sin(robot[2])
        for t in self.obstacles.obstacles:
            if t.type.startswith('curtain') or t.id in getattr(self, 'not_cells', ()):
                continue
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            c, s_ = math.cos(tyaw), math.sin(tyaw)
            depth = max(t.depth, 0.3)
            w = max(t.face_width, t.entry_width) / 2

            def on(d, off):
                px = robot[0] + bx * (d + half) - by * off
                py = robot[1] + by * (d + half) + bx * off
                a = c * (px - tx) + s_ * (py - ty)
                b = -s_ * (px - tx) + c * (py - ty)
                return -0.05 < a < depth + 0.05 and abs(b) < w + 0.05
            crossed = [on(0.0, off) != on(dist, off) for off in (-0.20, 0.20)]
            if crossed[0] != crossed[1]:
                # one hind corner over the edge and not the other: the roll that froze them
                return f'one hind corner would cross the edge of {t.type} {t.id} at a slant'
            if all(crossed) and not on(0.0, 0.20):
                return f'the tail would back onto {t.type} {t.id}'
            if not any(crossed) and on(0.0, -0.20) and on(0.0, 0.20) and \
                    self.leaning_steep(10.0):
                # leaning 10+ with both hind corners on the tile before and after: the back-off
                # walks the hind feet over the tile's inside (ribs, ramps), never off it. F
                # tr359 t1 inside the troughs, A tr357 t2 on the triangles: "move stopped after
                # 0.02-0.10 m: tilt 21 (a foot onto something)"
                return f'the hind feet would stay on {t.type} {t.id} (backing over its inside)'
            # (both corners off its edge together: a square step off, the back-off caven chose)
        return None

    def pitch_step_back(self, p0, why):
        """After a plain-floor walk stopped pitched up (caven 2026-11-25 card "Yes, stop and
        step back", an exception to never stopping astride an edge): one straight step back
        at STEPUP_SPEED, as far as it came plus 5 cm (0.35 m at most), on the floor it just
        walked over (the map checked behind). H tr411 / tr400 t2: a plain plan step climbed
        trial 2's untracked stairs edge, tilt 17, frozen."""
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if robot is None:
            return
        dist = min(0.65, math.hypot(robot[0] - p0[0], robot[1] - p0[1]) + 0.05)
        if self.map is not None:
            half = self.config.robot_length / 2
            g_ = Grid.from_msg(self.map)
            hb = robot[2] + math.pi
            behind = min(free_distance(g_, robot[0] - off * math.sin(hb),
                                       robot[1] + off * math.cos(hb), hb, skip=half,
                                       max_range=dist + half + 0.1, half_width=0.05)
                         for off in (-0.15, -0.05, 0.05, 0.15))
            dist = min(dist, behind - half - 0.03)
        if dist < 0.05:
            self.log(f'{why}: pitched up, but no room to step back')
            return
        self.log(f'{why}: pitched up at the start of the walk: one {dist:.2f} m step back')
        self.stop()
        self.sleep(0.5)
        t = Twist()
        t.linear.x = -STEPUP_SPEED
        self.timed_move(t, dist, STEPUP_SPEED, robot, robot[2] + math.pi)
        self.stop()
        self.sleep(self.get_parameter('terrain_turn_pause').value)

    def back_off(self, dist, speed=0.1):
        """Step straight back dist m if the SLAM map is clear behind: pressed against a wall
        the dog can neither turn nor walk on (round 5 seed 3: pinned 0.3 m from the top wall,
        every scan and walk another collision). Moving out of a touch is always allowed."""
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if robot is None:
            return
        if self.map is not None:
            # from the tail on: the cell it just came over may show its own boards in the
            # strip beside the body
            half = self.config.robot_length / 2
            # rays every 5 cm across the body (+-0.20 m), not 3 rays 0.15 m apart: K tr231 t1
            # backed 0.30 m into a wall end at (1.75,2.40) the 3 rays missed, twice
            g_ = Grid.from_msg(self.map)
            hb = robot[2] + math.pi
            behind = min(free_distance(g_, robot[0] - off * math.sin(hb),
                                       robot[1] + off * math.cos(hb), hb, skip=half,
                                       max_range=dist + half + 0.1, half_width=0.05)
                         for off in (-0.15, -0.05, 0.05, 0.15))
            dist = min(dist, behind - half - 0.03)
        b_ = getattr(self, 'bounds', None)
        if b_ is not None and b_.inside(robot[0], robot[1], 0.0):
            # nor the tail past the course outline less 0.12 m, wall on the map or not: the
            # wall right behind the start is in the LiDAR's body-crop blind spot. L tr572,
            # J538, E552, G537 t1: "level floor ...: a 0.10 m back-off" from the start pose
            # (tail 0.16 m off the south wall), collision at (1.54,0.38) in most trial-1 runs
            half = self.config.robot_length / 2
            hb = robot[2] + math.pi
            cb, sb = math.cos(hb), math.sin(hb)
            d_ok = dist
            while d_ok > 0.0:
                if all(b_.inside(robot[0] + cb * (d_ok + half) - sb * off,
                                 robot[1] + sb * (d_ok + half) + cb * off, 0.12)
                       for off in (-0.15, 0.15)):
                    break
                d_ok -= 0.02
            if d_ok < dist - 1e-6:
                self.log(f'back-off {dist:.2f} m cut to {max(d_ok, 0.0):.2f} m: the course '
                         'outline behind')
                dist = max(d_ok, 0.0)
        stairs_d = self.stairs_free_behind(robot, dist)
        if stairs_d < dist:
            # never backwards onto the stairs: local trial 2 on 5b33de6 backed 0.40 m off the
            # final cell's wall onto the foot of the stairs it had come down (tracked 0.30 m
            # deep, the platform 0.5 m), tilt 25, frozen there for the last 255 s
            if stairs_d < 0.08:
                self.log('not backing off: the stairs (or a tile it rose 12+ cm on) behind')
                return
            self.log(f'backing off only {stairs_d:.2f} m: the stairs behind')
            dist = stairs_d
        if dist < 0.08:
            self.log(f'no room to back off ({dist:.2f} m behind): a side step instead, if allowed')
            self.side_step(robot, 0.15, speed)     # (not while leaning 12+ deg)
            return
        why = self.edge_guard(robot, 'back')
        if why is None and BOX_TILES:
            # nor back onto a tracked tile from level floor: H tr481 t2 crossed the pipe
            # (course_step 24), and 26 s later the get-loose "backing off 0.40 m" went back
            # onto it, tilt 22, z +0.20, frozen to the end (no measured edge behind)
            why = self.tile_edge_behind(robot, dist)
        level_back = False
        if why is not None and not self.raised():
            # level floor (caven 2026-11-24 card: "Yes, tail stays 15+ cm short"): a short
            # back-off, up to 0.30 m, when the nearest measured edge behind stays 15 cm+ past
            # where the tail stops. E tr202/tr206 t1: wedged level in trial 1's pocket with the
            # tile edge behind, every back-off refused, Nav2 "no valid path" from the wall
            for d_ in (0.30, 0.25, 0.20, 0.15, 0.10):
                if d_ > dist + 1e-6:
                    continue
                # (and 20 cm clear either side of the legs, 0.40 m from the centre line: C
                # tr207 t1 backed 0.30 m with an edge 0.61 m beside, put a hind foot on the side
                # tile, rolled 21 and froze for the rest of the run)
                if self.edge_guard(robot, 'back', frozen=d_, behind=0.15, side=0.20) is None \
                        and self.tile_edge_behind(robot, d_ + 0.10) is None:
                    # (and the hind corners clear of tracked tiles, 0.10 m to spare: G tr338
                    # t1, "level floor ...: a 0.20 m back-off" onto terrain_cell 1, tilt 25
                    # roll 22, frozen to the end)
                    self.log(f'level floor ({why}): a {d_:.2f} m back-off, the tail stopping '
                             '15+ cm short of the nearest edge behind')
                    dist, why = d_, None
                    level_back = True
                    break
        if why is not None:
            self.log(f'not backing off: {why}')
            return
        # (3x5_real trial 1 on e507619: backed off the troughs box in rug_h_step and fell at
        # its 20 cm edge)
        self.box_gait_if_raised('back off')
        speed = STEPUP_SPEED if BOX_TILES else speed
        heading = robot[2] + math.pi
        if self.move_blocked(robot, heading):
            self.log('not backing off: a back-off from here went nowhere before')
            return
        if BOX_TILES and not level_back:
            # every back-off, the get-loose 0.40 m one too: a hind corner over a tracked tile's
            # edge at a slant, or the tail onto another tile. H tr343 t2: "backing off 0.40
            # m" to get loose at (2.5,3.6), "move stopped after 0.23 m: tilt 22", rolled 20 to
            # the end (the level-floor one checked this already, with 0.10 m to spare)
            te = self.tile_edge_behind(robot, dist)
            pe_ = self.pitch_edge_on_leg(robot, robot[2] + math.pi, dist, margin=0.25)
            if te is None and pe_ is not None:
                # an edge the dog pitched up on earlier, behind it now: L tr486 t2 stepped back
                # from trial 2's stairs side, then a 0.30 m back-off by the exit put a foot on
                # something behind, tilt 12, frozen to the end
                te = f'an edge it pitched up on at ({pe_[0]:.2f},{pe_[1]:.2f}) behind'
            if te is not None:
                self.log(f'not backing off {dist:.2f} m: {te}')
                return
        self.log(f'backing off {dist:.2f} m from what stopped the walk')
        t = Twist()
        t.linear.x = -speed
        # (the tilt stop on every back-off, the frozen one too: C grid G t2 backed 0.15 m
        # "frozen on a tile" at tilt 12 and ended at tilt 38, z +0.135)
        self.timed_move(t, dist, speed, robot, heading, max_tilt=self.tilt_cap())

    def move_blocked(self, robot, heading):
        """A blind back-off or side step this way from within 0.3 m went nowhere in the last
        120 s (a wall the map does not show)."""
        now = time.monotonic()
        self.blind_blocked = [b for b in getattr(self, 'blind_blocked', []) if now - b[0] < 120.0]
        return any(math.hypot(b[1] - robot[0], b[2] - robot[1]) < 0.3 and
                   abs(math.atan2(math.sin(b[3] - heading), math.cos(b[3] - heading))) <
                   math.radians(45) for b in self.blind_blocked)

    def tilt_cap(self):
        """6 deg, or 4 deg over the tilt now if that is more: a move on level floor that
        tilts past it has put a foot onto something."""
        zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
        return max(math.radians(6.0), (zt[1] if zt is not None else 0.0) + math.radians(4.0))

    def timed_move(self, t, dist, speed, robot, heading, max_tilt=None):
        """Publish t for dist / speed s, but stop once 2 s pass with under 3 cm of progress
        (pushing a wall: E tr35 t1, 8 of 17 collisions on blind back-offs and side steps
        into walls the map did not show), and remember that way as blocked here."""
        t_end = time.monotonic() + dist / speed
        t0 = time.monotonic()
        moved = 0.0
        while time.monotonic() < t_end:
            self.check_pause()
            self.cmd_pub.publish(t)
            time.sleep(0.05)
            now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if now is not None:
                moved = math.hypot(now[0] - robot[0], now[1] - robot[1])
            if time.monotonic() - t0 > 2.0 and moved < 0.03:
                break
            if max_tilt is not None:
                zt_ = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
                if zt_ is not None and zt_[1] > max_tilt:
                    # a foot onto something the edge map didn't show: stop there
                    self.stop()
                    self.log(f'move stopped after {moved:.2f} m: tilt '
                             f'{math.degrees(zt_[1]):.0f} deg (a foot onto something)')
                    # not on that way from here, nor from where it stopped, however far it got:
                    # F tr378 t1 on the troughs, a 0.10 m back-off stopped at 0.09 m (tilt 12),
                    # then the frozen 0.15 m back-off the same way from there, tilt 21 to the end
                    end_ = now if now is not None else robot
                    self.blind_blocked = getattr(self, 'blind_blocked', []) + \
                        [(time.monotonic(), robot[0], robot[1], heading),
                         (time.monotonic(), end_[0], end_[1], heading)]
                    break
        self.stop()
        if moved < 0.4 * dist:
            self.blind_blocked = getattr(self, 'blind_blocked', []) + \
                [(time.monotonic(), robot[0], robot[1], heading)]
            self.log(f'blind move went {moved:.2f} of {dist:.2f} m: not that way from here again')
        self.sleep(0.5)

    def flank_room(self, g, robot, sgn):
        """Free room off the dog's left (sgn +1) or right (-1) flank on the SLAM map, over
        its whole length: rays every 0.1 m from tail to nose (0.35 m each way). The 3 rays at
        -0.25/0/+0.25 missed a wall corner by the nose: E real_717r10, 5 left side steps into
        the wall at (2.70,1.16), 6 collisions."""
        heading = robot[2] + sgn * math.pi / 2
        c, s_ = math.cos(robot[2]), math.sin(robot[2])
        return min(free_distance(g, robot[0] + a * c, robot[1] + a * s_, heading, skip=0.1,
                                 max_range=1.0, half_width=0.05)
                   for a in (-0.35, -0.25, -0.15, -0.05, 0.05, 0.15, 0.25, 0.35))

    def side_step(self, robot, dist, speed=0.1):
        """Step sideways towards the side with more room on the SLAM map: wedged in a corner
        with no room behind either (round 6 seed 6: ended its run there)."""
        if self.map is None:
            return
        g = Grid.from_msg(self.map)
        room = {sgn: self.flank_room(g, robot, sgn) for sgn in (1, -1)}
        sgn = max(room, key=room.get)
        last = getattr(self, 'last_side_step', None)
        if last is not None and math.hypot(robot[0] - last[0], robot[1] - last[1]) < 0.3 and \
                last[2] == sgn and room[-sgn] - 0.17 - 0.05 >= 0.05:
            # pinned in the same spot again after a step this way: the other way this time.
            # 552 r565 G side-stepped right 5 times from the start pocket, "pinned here" 3-5
            # times, and never left it
            sgn = -sgn
        cells = getattr(self, 'cells', None)
        c_ = cells.of(robot[0], robot[1]) if cells is not None else None
        if c_ is not None:
            # towards the cell's middle, as far as it (up to 0.35 m): from there a turn clears
            # the walls. A tr161 t1: level in trial 1's (2,1) pocket, wall 0.35 m ahead and the
            # box behind, side steps 0.15 m left/right in turn 31 times, "not turning 178 deg:
            # both ways sweep a wall", 450 s. caven: stay central (24 Nov proposal)
            (mx, my), _ = cell_centre(cells, c_)
            lat = -math.sin(robot[2]) * (mx - robot[0]) + math.cos(robot[2]) * (my - robot[1])
            if abs(lat) > 0.08:
                s_c = 1 if lat > 0 else -1
                if room[s_c] - 0.17 - 0.05 >= 0.05:
                    sgn = s_c
                    if not (BOX_TILES and self.on_box_tile()):
                        dist = max(dist, min(abs(lat), 0.35))   # (on a tile: the usual size)
        if self.leaning_steep():
            # leaning 12+ deg (likely the stairs, maybe untyped): a side step there rolled the
            # dog over even in rug_general (3x5_real tr9 T2: 18 deg on the stairs, "side-stepping
            # 0.30 m to the right", fell at a 38 deg slope). Straight back only
            self.log('leaning 12+ deg: no side step at this lean (one rolled the dog over)')
            return
        dist0 = dist
        for k, sg in enumerate((sgn, -sgn)):
            # the chosen side, else the other one: E tr173_rz12 t1 had the left side (the cell
            # middle) "went nowhere before" 26 times by a wall in the start area and never tried
            # the open right side again, 350 s to the end
            d = min(dist if k == 0 else min(dist0, 0.15), room[sg] - 0.17 - 0.05)
            side = "left" if sg > 0 else "right"
            if d < 0.05:
                # (say so: D tr485 t1 logged only the right side's refusal 50 times)
                self.get_logger().info(f'not side-stepping {side}: {room[sg]:.2f} m of room on '
                                       'the map that side', throttle_duration_sec=10.0)
                continue
            why = self.edge_guard(robot, sg)
            if why is None and BOX_TILES:
                why = self.tile_beside(robot, sg, d)
            if why is not None:
                self.log(f'not side-stepping {side}: {why}')
                continue
            heading = robot[2] + sg * math.pi / 2
            if self.move_blocked(robot, heading):
                self.log(f'not side-stepping {side}: a step that way from here went nowhere '
                         'before')
                continue
            # (not towards the stairs, maybe-stairs included: H tr466 t2 side-stepped 0.28 m
            # left at (2.5,4.7) onto the stairs' side, tilt 12, "stairs 24 seen" a second
            # later, frozen to the end)
            st_ = self.stairs_on_leg(robot, heading, d + 0.25)
            cells_ = getattr(self, 'cells', None)
            if st_ is None and cells_ is not None:
                fx_ = robot[0] + (d + 0.45) * math.cos(heading)
                fy_ = robot[1] + (d + 0.45) * math.sin(heading)
                c_ = cells_.of(fx_, fy_)
                if c_ is not None and c_ != cells_.of(robot[0], robot[1]):
                    st_ = self.stairs_like_in(c_)
            if st_ is not None:
                self.log(f'not side-stepping {side}: towards {st_.type} {st_.id} '
                         '(maybe the stairs)')
                continue
            pe_ = None
            hl_ = self.config.robot_length / 2
            for ex_, ey_, t_e in getattr(self, 'pitch_edges', []):
                if time.monotonic() - t_e < 240.0 and \
                        math.hypot(ex_ - robot[0], ey_ - robot[1]) < 1.2:
                    # pitched up on an edge the map doesn't show, within 1.2 m in the last 4
                    # min: how far it runs to the sides is unknown, so no side step here at all.
                    # L tr467 t2: pitched up at 0.49 m, stepped back 0.53 m (edge 0.86 m ahead,
                    # clear of the body box below), stuck side step 0.30 m left onto the
                    # stairs' side, tilt 12.4, frozen
                    pe_ = (ex_, ey_)
                    break
                # the body after the step (its rectangle, 0.25 m half width with the legs)
                cx_ = robot[0] + d * math.cos(heading)
                cy_ = robot[1] + d * math.sin(heading)
                a_ = math.cos(robot[2]) * (ex_ - cx_) + math.sin(robot[2]) * (ey_ - cy_)
                b_ = -math.sin(robot[2]) * (ex_ - cx_) + math.cos(robot[2]) * (ey_ - cy_)
                # (0.35 m round it: the edge runs on either side of the one point the feet met)
                if abs(a_) < hl_ + 0.35 and abs(b_) < 0.25 + 0.35:
                    pe_ = (ex_, ey_)
                    break
            if pe_ is not None:
                self.log(f'not side-stepping {side}: an edge it pitched up on at '
                         f'({pe_[0]:.2f},{pe_[1]:.2f}) that way')
                continue
            sgn = sg
            break
        else:
            return
        self.last_side_step = (robot[0], robot[1], sgn)
        self.box_gait_if_raised('side step')
        speed = STEPUP_SPEED if BOX_TILES else speed
        self.log(f'side-stepping {d:.2f} m to the {"left" if sgn > 0 else "right"}')
        t = Twist()
        t.linear.y = sgn * speed
        # on level floor: stop if the step tilts the dog (a foot onto a tile the edge map
        # missed). C tr225 t1: a 0.30 m route-unwall side step right, then "raised: z +0.025,
        # tilt 12.4" with no stop
        self.timed_move(t, d, speed, robot, heading,
                        max_tilt=None if self.raised() else self.tilt_cap())

    def start_weak_track(self, o, robot):
        """In the start cell, a track seen in 2 clouds or fewer (or not confirmed) is no reason
        to stop a walk or a Nav2 leg. Real dog 26 Nov full5: terrain_cell? 6 (x1-2, h 0.47) and
        unknown 9 (x1-2) on the start cell's front edge stopped every step out of it."""
        cells = getattr(self, 'cells', None)
        if cells is None or robot is None:
            return False
        if cells.of(robot[0], robot[1]) != cells.of(*cells.bounds.start[:2]):
            return False
        return not getattr(o, 'confirmed', False) or int(getattr(o, 'observations', 0) or 0) <= 2

    def typed_ahead(self, robot, ignore):
        """A confirmed, typed, uncrossed track with its entry within guard_ahead in front, as
        a log line (adds it to ignore)."""
        o = self.typed_track_ahead(robot, ignore)
        if o is None:
            return None
        ignore.add(o.id)
        c, s = math.cos(robot[2]), math.sin(robot[2])
        along = c * (o.entry_pose.position.x - robot[0]) + s * (o.entry_pose.position.y - robot[1])
        return f'{o.type} {o.id} {along:.2f} m ahead'

    def typed_track_ahead(self, robot, ignore):
        """The track typed_ahead means, or None."""
        if self.obstacles is None:
            return None
        ahead = self.get_parameter('guard_ahead').value
        c, s = math.cos(robot[2]), math.sin(robot[2])
        for o in self.obstacles.obstacles:
            if o.crossed or not o.confirmed or o.type == 'unknown' or o.id in ignore or \
                    self.walkable(o) or o.id in getattr(self, 'no_guard', ()) or \
                    o.id in getattr(self, 'stairs_curtain_ids', ()) or \
                    MissionRunner.start_weak_track(self, o, robot):
                continue
            dx = o.entry_pose.position.x - robot[0]
            dy = o.entry_pose.position.y - robot[1]
            along, lateral = c * dx + s * dy, -s * dx + c * dy
            if 0.3 < along < ahead and abs(lateral) < 0.5:
                return o
        return None

    def start_look(self, open_m=0.8, wait=8.0):
        """Look round the start cell (4 x 90 deg) if 2+ of the 4 directions are open on the map
        for open_m; with one way on, the camera will see it walking there anyway."""
        end = time.monotonic() + wait
        while self.map is None and time.monotonic() < end:
            self.sleep(0.5)
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if self.map is None or robot is None:
            return
        g = Grid.from_msg(self.map)
        dirs = [robot[2] + k * math.pi / 2 for k in range(4)]
        open_ = [free_distance(g, robot[0], robot[1], a, skip=0.35, half_width=0.2) >= open_m
                 for a in dirs]
        n = sum(open_)
        if n >= 2:
            self.log(f'start: {n} ways open: looking round once')
            self.look_around(self.get_parameter('explore_look_dwell').value)
        else:
            self.log(f'start: {n} way(s) open: no look round')

    def stairs_seen(self):
        """A stairs track (sure or not) or a remembered glimpse not yet crossed."""
        gave_up = getattr(self, 'gave_up', set())
        for o in (self.obstacles.obstacles if self.obstacles else []):
            if o.type == 'stairs' and not o.crossed and o.id not in gave_up:
                return True
        return False        # glimpses are looked at anyway; a false one stopped every scan

    def prestage_suspect(self, oid):
        """Line-up spots of three different obstacles out of reach in a row within 90 s:
        the map or the pose is off (a jump), not the cells. Clear the costmap and look round
        once so SLAM can match again, then carry on. 546 r226 G spent 80 s on 9 unreachable
        line-up spots in a row after 5 pose jumps. Returns True when it did that."""
        now = time.monotonic()
        fails = [(t, i) for t, i in getattr(self, 'prestage_fails', []) if now - t < 90.0]
        fails.append((now, oid))
        self.prestage_fails = fails
        if len({i for _, i in fails}) < 3 or now - getattr(self, 'prestage_reset_t', -1e9) < 60.0:
            return False
        left = self.time_left()
        if left is not None and left < 40.0:
            return False
        self.prestage_reset_t = now
        self.prestage_fails = []
        self.log(f'explore: {len(fails)} line-up spots out of reach in a row: the map is '
                 f'probably off, clearing the costmap and looking round')
        self.clear_global_costmap()
        self.stall_spots = []
        self.look_around(self.get_parameter('explore_look_dwell').value)
        return True

    def unpin_if_stuck(self, robot):
        """Not 0.3 m from one spot in 45 s of exploring (a crossing chain left the dog in a
        corner against the wall): back off 0.4 m and side-step, at most once a minute. 545 r229
        D and r235 D sat at (0.28,4.7) for 200 s, 9-11 collisions, with no "no progress" stop
        to trigger the pinned escape."""
        if robot is None:
            return
        now = time.monotonic()
        wide = getattr(self, 'pin_wide', None)
        if wide is None or math.hypot(robot[0] - wide[0], robot[1] - wide[1]) > 0.8:
            self.pin_wide = (robot[0], robot[1], now)
        elif now - wide[2] > self.pin_wide_limit(wide) and \
                now - getattr(self, 'unpin_t', -1e9) > 40.0:
            # 45 s: 541 sat 65-84 s within 0.8 m of its post-curtain junction in most r285-r287
            # runs (looks at leads, a look round), the stairs two cells on never seen
            # 60 s, not 75: get-loose stalls of 35-70 s in most r257-r268 J fails
            # milling about in one corner, never 0.3 m still for long but never 0.8 m away
            # either: 549 r254 J spent ~200 s round (0.5,1.0) on goals with no plan, 5
            # collisions, before a get-loose fired at 158 s
            self.unpin_t = now
            self.unpin_xy = (wide[0], wide[1])
            self.pin_wide = None
            self.pin_anchor = None
            self.log(f'explore: within 0.8 m of ({wide[0]:.1f},{wide[1]:.1f}) for '
                     f'{now - wide[2]:.0f} s: walking to a new cell')
            self.back_off(0.3)
            here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
            self.clear_global_costmap()
            if not self.walk_to_new_cell(here):
                self.side_step(here, 0.3)
            return
        anchor = getattr(self, 'pin_anchor', None)
        if anchor is None or math.hypot(robot[0] - anchor[0], robot[1] - anchor[1]) > 0.3:
            self.pin_anchor = (robot[0], robot[1], now)
            return
        prev = getattr(self, 'unpin_xy', None)
        # back at a spot it was pinned at before: 25 s, not 45 (542 r244 G lost 130 s at
        # its curtain exit before the second get-loose)
        again = prev is not None and math.hypot(prev[0] - anchor[0], prev[1] - anchor[1]) < 1.0
        # 28 s, not 35: it is only checked between explore steps, so stalls ran 40-70 s
        # (543 r268 J 71 s just past its curtain, 547 r268 J 38 s and 41 s)
        if now - anchor[2] < (25.0 if again else 28.0) or \
                now - getattr(self, 'unpin_t', -1e9) < (40.0 if again else 60.0):
            return
        self.unpin_t = now
        self.unpin_xy = (anchor[0], anchor[1])
        ups_ = self.__dict__.setdefault('unpin_spots', [])
        n_here = sum(1 for u in ups_ if math.hypot(u[0] - anchor[0], u[1] - anchor[1]) < 0.5)
        if n_here >= 2:
            # twice here already: a third back-off and side-step drives into the same wall
            # (J real_709 R159: 13 collisions at (2.72,1.57), one every ~30 s)
            self.get_logger().info(f'explore: pinned at ({anchor[0]:.1f},{anchor[1]:.1f}) '
                                   'again: back-off and side-step tried twice here already',
                                   throttle_duration_sec=30.0)
            return
        ups_.append((anchor[0], anchor[1]))
        self.log(f'explore: within 0.3 m of ({anchor[0]:.1f},{anchor[1]:.1f}) for '
                 f'{now - anchor[2]:.0f} s: backing off and side-stepping to get loose')
        self.back_off(0.4)
        here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
        self.clear_global_costmap()
        if prev is not None and math.hypot(prev[0] - anchor[0], prev[1] - anchor[1]) < 1.0 \
                and self.walk_to_new_cell(here):
            self.pin_anchor = None
            return
        self.side_step(here, 0.3)
        self.pin_anchor = None

    def pin_wide_limit(self, wide):
        """How long milling within 0.8 m may last before the walk to a new cell: 45 s, but
        20 s in the start pocket before the curtain. 552/550 (notes/sim_worker/
        start_corner_552_550.md): every other mover refused there (terrain behind, leaning,
        a wall at the nose) and only this walk ever got the dog out, at 46-259 s or never."""
        b = getattr(self, 'bounds', None)
        if b is not None and not self.done_curtain() and \
                math.hypot(wide[0] - b.start[0], wide[1] - b.start[1]) < 1.6:
            return 20.0
        return 45.0

    def crossed_tile_cell(self, n):
        """Visited cell n holds a tile (terrain or course-step track, never the stairs) the
        dog already crossed: the stuck-twice walk never goes back onto it (caven card 25 Nov).
        L tr501 t2: "stuck here twice: into cell (3, 0) square on from (4, 0)" walked back onto
        the crossed pipe tile, climbed a 19 cm edge and reached tilt 33."""
        cells = getattr(self, 'cells', None)
        if not BOX_TILES or cells is None or n not in cells.first or self.obstacles is None:
            return False
        done = getattr(self, 'crossed_ids', set()) | getattr(self, 'passed_over_ids', set())
        (cx, cy), _ = cell_centre(cells, n)
        for t in self.obstacles.obstacles:
            if not (t.crossed or t.id in done) or t.type == 'stairs' or \
                    not (str(t.type).startswith('terrain') or t.type == 'course_step') or \
                    max(float(t.face_width), float(t.depth)) > 1.3:
                continue        # (more than a cell is no tile: L tr1511 course_step 23 w 2.80)
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            mid = max(t.depth, 0.3) / 2
            mx, my = tx + mid * math.cos(tyaw), ty + mid * math.sin(tyaw)
            c_, s_ = math.cos(tyaw), math.sin(tyaw)
            a = c_ * (cx - tx) + s_ * (cy - ty)
            b = -s_ * (cx - tx) + c_ * (cy - ty)
            if cells.of(mx, my) == n or (0.0 < a < max(t.depth, 0.3) and
                                         abs(b) < max(t.face_width, t.entry_width) / 2):
                if getattr(self, 'crossed_tile_logged', None) != (n, t.id):
                    self.crossed_tile_logged = (n, t.id)
                    self.log(f'explore: stuck here twice: not back into cell {n}, '
                             f'{t.type} {t.id} there was crossed already')
                return True
        return False

    def walk_to_new_cell(self, robot):
        """Stuck a second time in the same spot: walk to the middle of a neighbouring cell
        the dog has never stood in (one Nav2 has a plan to), so the explore loop starts from
        new ground. 542 and 549 r237 G circled within 0.5 m of the curtain exit for 100-140 s
        after it, looks at unknowns timing out, and the side step left 542 pinned again."""
        cells = getattr(self, 'cells', None)
        c = cells.of(robot[0], robot[1]) if cells is not None else None
        if c is None:
            return False
        options = []
        # not a cell with the curtain in it: 549 walked at its curtain cell (1.5,1.5) from the
        # start corner twice, and the cloth stopped it each time (r271 J, ~230 s there)
        curt = [pose_xyyaw(t.entry_pose)[:2] for t in
                (self.obstacles.obstacles if self.obstacles else [])
                if t.type == 'curtain' and not t.crossed] if not self.done_curtain() else []
        # the stairs tracked and the curtain done: the cell nearest their line-up spot first.
        # 541 r307 I had its stairs at 225 s and this walk took it a cell away south
        sxy = None
        if self.done_curtain() and not self.done_type('stairs') and self.obstacles:
            for t in self.obstacles.obstacles:
                if t.type == 'stairs' and not t.crossed:
                    ex, ey, eyaw = pose_xyyaw(t.entry_pose)
                    sxy = (ex - 0.85 * math.cos(eyaw), ey - 0.85 * math.sin(eyaw))
                    break
        rooms_n = self.room_cells()
        for n in cells.neighbours(c):
            (x, y), _ = cell_centre(cells, n)
            if near_any((x, y), curt, 0.6 * cells.cell) or n in rooms_n:
                continue        # (never a room: real dog full8 walked into room (2, 2) here)
            if self.crossed_tile_cell(n):
                continue
            if not self.cell_open_to(c, n):
                # a wall on the map between: 559 r419 H walked at (0,2) through the sealed
                # y=2.04 wall from (0,1) here twice
                continue
            if n in getattr(self, 'new_cell_failed', set()):
                # a walk there failed before: 544 r272 J walked at cell (4,3) three times and
                # was pinned on the west wall each time, 10 collisions
                continue
            path = self.plan_path(x, y)
            if path:
                # never stood in first, then the one left longest ago: 549 r240 H had every
                # neighbour visited, got no walk and was pinned at (1.7,2.6) three times
                ds = round(math.hypot(x - sxy[0], y - sxy[1]), 1) if sxy else 0.0
                # before the curtain, not back towards the start: 552 r439 G walked from
                # (0,1)/(0,0) back to (0,2) at 118 s and 156 s, after 80-110 s getting out
                back = False
                if not self.done_curtain() and n in cells.first and \
                        getattr(self, 'bounds', None) is not None:
                    st = self.bounds.start
                    (ccx, ccy), _ = cell_centre(cells, c)
                    back = math.hypot(x - st[0], y - st[1]) < \
                        math.hypot(ccx - st[0], ccy - st[1]) - 0.3
                options.append((ds, n in cells.first, back, cells.last.get(n, -1), len(path),
                                x, y, n))
        # in the start pocket, a neighbour Nav2 already gave up on gets the straight walk
        # first: 550 r425-r427 G, when (0,2) was "blocked that way" by Nav2 before the 20 s
        # timer, this walk went north into the room at (1,3) and the dog was out at 72-118 s;
        # with (0,2) not yet blocked the straight walk east had it out by 31-35 s
        pocket, best = [], None
        if options and self.pin_wide_limit(robot) < 45.0:
            # or one this walk's own Nav2 goal failed on: 550 r428 G b, the 31 s walk at (0,2)
            # went through Nav2 (3 recoveries) and at 113 s the timer went north to the room
            nav_failed = getattr(self, 'cw_nav_failed', set()) | \
                getattr(self, 'new_cell_failed', set())
            # not into a seen room cell, a dead end: 552 r438 G b walked straight at the
            # bathroom (1,2) twice from the gravel cell, out of the corner only at 175 s
            rooms = self.room_cells()
            pocket = [n for n in cells.neighbours(c) if n in nav_failed and
                      n not in rooms and self.cell_open_to(c, n) and
                      not near_any(cell_centre(cells, n)[0], curt, 0.6 * cells.cell)]
        if not options or pocket:
            # no plan to any of them: walk straight at the neighbour cell with the most clear
            # floor on the map. 549 r245 G was pinned at (1.8,2.4) three times, every
            # neighbour unplannable, and side-stepped back into the same spot for 240 s
            gait = self.get_parameter('explore_walk_gait').value
            if self.map is None or not gait:
                return False
            grid = Grid.from_msg(self.map)
            best = None
            for n in (pocket or cells.neighbours(c)):
                if self.crossed_tile_cell(n) or n in rooms_n:
                    continue
                if n in getattr(self, 'straight_failed', set()):
                    # a straight walk at it stalled before: 543 r280 J walked 1.47 m at cell
                    # (4,3) four times from the same spot, into the wall at (1.0,3.25), 11
                    # collisions
                    continue
                (x, y), _ = cell_centre(cells, n)
                d = math.hypot(x - robot[0], y - robot[1])
                yaw = math.atan2(y - robot[1], x - robot[0])
                free = (self.free_over_terrain if pocket else free_distance)(
                    grid, robot[0], robot[1], yaw, skip=0.35, max_range=d + 0.3,
                    half_width=0.22)
                walk = min(free - 0.3, d)
                if walk > 0.5 and (best is None or walk > best[0]):
                    best = (walk, x, y, n)
            if best is None and not options:
                return False
        if best is not None and (not options or pocket):
            walk, x, y, n = best
            if BOX_TILES and getattr(self, 'cells', None) is not None:
                # under LITE3_BOX_TILES never a straight walk from wherever the dog stands into
                # a cell that may hold a box: square on from a neighbour's middle, or not at
                # all. Local trial 1 on d91e2db: "Nav2 failed there: walking 1.05 m straight
                # towards cell (2, 1)" onto the blocks tile at a slant, fell stepping off it
                if self.enter_cell_square(n, robot, 'stuck here twice'):
                    return True
                self.__dict__.setdefault('straight_failed', set()).add(n)
                return False
            self.log(f'explore: stuck here twice, {"Nav2 failed there" if pocket else "no plan"}: '
                     f'walking {walk:.2f} m straight towards cell {n}')
            self.face(x, y, min_deg=5.0, dwell=0.5)
            self.walk_straight(walk, gait, ignore=None)
            here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if here is None or math.hypot(here[0] - robot[0], here[1] - robot[1]) < 0.5 * walk:
                self.__dict__.setdefault('straight_failed', set()).add(n)
            return True
        _, new, _, _, _, x, y, n = min(options)
        if BOX_TILES and getattr(self, 'cells', None) is not None and \
                self.enter_cell_square(n, robot, 'stuck here twice'):
            # (Nav2 chose a slanted way onto the box past the first triangles tile and rolled
            # the dog 38 deg, every 3x5_real trial-1 run, A tr3 t1)
            here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if here is None or self.cells.of(here[0], here[1]) != n:
                self.__dict__.setdefault('new_cell_failed', set()).add(n)
            return True
        if BOX_TILES and self.leaning_steep(10.0):
            # leaning on a box: no Nav2 leg into a new cell from here either. 3x5_real A
            # real_716: "no square-on walk into (0, 2)" (leaning 18 deg), then this Nav2 leg,
            # then "still leaning 12+ deg on a box edge", a walk on, a fall at 32 deg
            self.log(f'explore: stuck here twice, leaning 10+ deg: levelling off, not a Nav2 '
                     f'leg into cell {n}')
            self.level_first('stuck')
            return True
        self.log(f'explore: stuck here twice: walking to {"cell" if new else "new cell"} {n} '
                 f'at ({x:.1f},{y:.1f})')
        if not self.goto(x, y, math.degrees(math.atan2(y - robot[1], x - robot[0])),
                         timeout=25.0):
            self.__dict__.setdefault('new_cell_failed', set()).add(n)
            here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
            self.back_over_last(here)
        return True

    def stairs_like_in(self, n):
        """An uncrossed track in or entering cell n that may be the stairs (typed stairs or
        course_step, rail-high, or stairs-shaped, or remembered as maybe the stairs), or None."""
        hints = getattr(self, 'hint_ids', set()) | getattr(self, 'ever_stairs', set())
        wall_ = getattr(self, 'cell_wall_skips', set())
        stairs_done = self.done_type('stairs')
        for o in (self.obstacles.obstacles if self.obstacles else []):
            if o.crossed:
                continue
            ex, ey, eyaw = pose_xyyaw(o.entry_pose)
            # dropped as "crosses into the outer wall" but 0.36 m+ tall, stairs not done: maybe
            # the stairs' side, fitted facing the wall (the trial-2 stairs side reads h
            # 0.36-0.43 that way). Its body is behind the entry, on the course side. 5 of 7
            # trial-2 fails on 30d2a10/7dadff0 walked onto it from (4, 0) (G449 D451 J454
            # G462 D464)
            wall_tall = o.id in wall_ and not stairs_done and \
                float(getattr(o, 'max_height', 0.0)) >= 0.36
            if self.cells.of(ex, ey) != n and \
                    self.cells.of(ex + 0.3 * math.cos(eyaw), ey + 0.3 * math.sin(eyaw)) != n and \
                    not (wall_tall and self.cells.of(ex - 0.5 * math.cos(eyaw),
                                                     ey - 0.5 * math.sin(eyaw)) == n):
                continue
            if wall_tall:
                return o
            # (or remembered as maybe the stairs: G tr398 t2, "remembering unknown? 16 at
            # (1.1,4.2) as maybe the stairs", then "square-on into (4,1) from (4,0) (maybe a
            # box tile)" climbed the stairs' first step, tilt 25)
            # (never for its height alone when typed curtain: the cloth is ~0.9 m tall. B tr567
            # t2: "cell (2,0) has curtain 1 (stairs-like)" blocked the way on to the curtain;
            # the dog turned on the blocks instead and froze at tilt 17)
            if o.type in ('stairs', 'course_step') or o.id in hints or \
                    (float(getattr(o, 'max_height', 0.0)) >= 0.5 and o.type != 'curtain') or \
                    (o.type == 'unknown' and (self.stairs_shaped(o) or
                                              float(getattr(o, 'max_height', 0.0)) >= 0.42)):
                # (an unknown 0.42 m+ tall too: A tr327 t2, the trial-2 stairs seen from the
                # exit end as unknown 15, h 0.45, "plan step (4, 0) -> (4, 1): square to the
                # grid" walked onto them, tilt 18, frozen to the end)
                return o
        return None

    def lean_walk_ahead(self, n, robot, why, own=False):
        """caven 26 Nov 12:03Z card "Yes, once, straight ahead": leaning 10-15 deg on a tile
        with cell n straight ahead (within 20 deg) and n the final cell or not visited yet: one
        slow walk straight into it (step-up speed, box gait, until off, the tilt-rise stop),
        once a spot (0.3 m). 8 trial-1 sims (K tr1178/1193/1225/1246, G tr1213, F tr1228, L
        tr1216/1237) jammed on the blocks past the curtain at 12-14 deg, a cell short of the
        final cell. True if it walked."""
        if not BOX_TILES or self.map is None or not (self.raised() or self.up_on_box() or
                                                     self.track_under(robot) is not None):
            return False
        cells = self.cells
        if n in cells.first and not self.outer_wall_open_at(n) and not own:
            return False
        (nx, ny), _ = cell_centre(cells, n)
        e = math.atan2(ny - robot[1], nx - robot[0]) - robot[2]
        if abs(math.atan2(math.sin(e), math.cos(e))) > math.radians(20.0):
            self.get_logger().info(
                f'{why}: lean walk ahead: {n} is '
                f'{math.degrees(abs(math.atan2(math.sin(e), math.cos(e)))):.0f} deg off the '
                'heading (straight ahead only)', throttle_duration_sec=10.0)
            return False
        spots = self.__dict__.setdefault('lean_walk_spots', [])
        if any(math.hypot(a - robot[0], b - robot[1]) < 0.3 for a, b in spots):
            return False
        here_ = cells.of(robot[0], robot[1])
        if here_ is not None and here_ != n and self.edge_walled(here_, n):
            return False
        g = Grid.from_msg(self.map)
        free = free_distance(g, robot[0], robot[1], robot[2], skip=0.2, max_range=1.2,
                             half_width=0.2) - self.config.robot_length / 2 - 0.08
        d = min(0.8, math.hypot(nx - robot[0], ny - robot[1]), free, self.outline_room(robot))
        if d < 0.15:
            return False
        sl_ = self.stairs_like_in(n) if not self.done_type('stairs') else None
        tu_ = self.track_under(robot)
        if sl_ is not None and (
                (tu_ is not None and tu_[0].id == sl_.id) or
                (sl_.type != 'stairs' and float(getattr(sl_, 'max_height', 0.0) or 0.0) < 0.55)):
            # (not the tile the dog leans on, nor a low 'maybe': K tr1654 t1, half on trial 1's
            # triangles at tilt 18-21, its only way off refused as 'maybe the stairs', frozen)
            sl_ = None
        if not self.done_type('stairs') and (
                self.stairs_on_leg(robot, robot[2], d) is not None or sl_ is not None):
            # not onto the stairs (the crossing does those): K tr1612 t2, stairs lead (4, 1),
            # "one slow walk in" x3 up them to tilt 28
            self.get_logger().info(f'{why}: lean walk ahead: the stairs (or maybe) on the way '
                                   f'into {n}: no walk in', throttle_duration_sec=10.0)
            return False
        spots.append((robot[0], robot[1]))
        self.log(f'explore: {why}: leaning 10-25 deg, {n} straight ahead: one slow walk in '
                 f'({d:.2f} m, caven 26 Nov cards 12:03Z / 14:37Z)')
        self.box_gait_if_raised('lean walk ahead')
        self._move_till_level(robot, d, 1.0, why, until='off')
        return True

    def enter_cell_square(self, n, robot, why, wall_risky_ok=False):
        """Under LITE3_BOX_TILES: into cell n from the middle of a visited neighbour open to it,
        square on, straight in at STEPUP_SPEED (it may be a ~20 cm box). True if it went."""
        cells = self.cells
        if n in self.room_cells() or n in getattr(self, 'explore_room_cells', set()):
            # never into a room (L tr1323 t1: off a box towards the workshop room (0, 2), froze
            # there to the end)
            self.log(f'explore: {why}: {n} is a room cell: not walking into it')
            return False
        if self.leaning_steep(10.0) and not self.leaning_steep(25.0) and robot is not None and \
                MissionRunner.lean_walk_ahead(self, n, robot, why):
            return True
        if self.leaning_steep(10.0):
            # raised and tilted on a box: a square-on walk from there fell at 32 deg
            # (3x5_real trial 1 on e31bed8, "raised: z +0.125, tilt 12.4" just before). The
            # walk off / level-out comes first
            self.log(f'explore: {why}: leaning 10+ deg: no square-on walk into {n} from here')
            return False
        if getattr(self, 'off_box_back_tries', {}).get(n, 0) >= \
                (3 if getattr(self, 'off_box_last_resort', False) else 2):
            # walked back off that box twice already, every crossing refused up there: not
            # onto it a third time. B real_707i climbed the (0,0) box again at 268 s and froze
            # at tilt 19 from 309 s to the end (-25)
            self.log(f'explore: {why}: cell {n} is a box the dog had to walk back off twice: '
                     'not onto it again')
            return False
        here_ = cells.of(robot[0], robot[1]) if robot is not None else None
        if here_ is not None and self.edge_walled(here_, n):
            self.log(f'explore: {why}: a wall on the map between {here_} and {n}: no square-on '
                     'walk through it')
            return False
        if n in self.room_cells():
            # never into a room (caven 2026-11-21): F tr575 t1 walked off the triangles into
            # trial 1's workshop room and froze nose down at its back wall
            self.log(f'explore: {why}: cell {n} is a room: not walking in')
            return False
        (x, y), _ = cell_centre(cells, n)
        gait = self.get_parameter('explore_walk_gait').value
        if self.obstacles is not None and any(
                o.crossed and (o.type == 'stairs' or
                               o.id == getattr(self, 'stairs_credit_id', None)) and
                cells.of(*pose_xyyaw(o.entry_pose)[:2]) == n
                for o in self.obstacles.obstacles):
            # (the track that got the stairs credit too, whatever its label: L tr677 t2 crossed
            # the stairs as course_step 21 into the final cell, "climbed 0.15 m: the stairs are
            # done", then a plan step walked back onto them from the far end and over to (4, 0)
            # with 398 s left; the exit then refused them and it stopped in the wrong cell)
            # crossed stairs there: never a plain square-on walk onto them (E real_701r9 froze
            # on the steps at tilt 17 for 340 s walking back (4, 0) -> (3, 0))
            self.log(f'explore: {why}: cell {n} holds the crossed stairs: no plain walk in')
            return False
        risky = self.stairs_like_in(n)
        if risky is not None and wall_risky_ok and \
                risky.id in (getattr(self, 'cell_wall_skips', set()) |
                             getattr(self, 'stairs_wall_skips', set())) and \
                float(getattr(risky, 'max_height', 0.0) or 0.0) < \
                (0.60 if self.done_type('stairs') else 0.36):
            # (0.36 m+ with the stairs not done: maybe the stairs' side, 101319e. E tr497 t2:
            # "triangles 19 ruled out as fitted into the outer wall: square on in anyway"
            # into (4, 1), pitched 9, tilt 18, then frozen leaning 11 by stairs 36)
            # looked at already, and ruled out as a crossing (it "crosses / climbs into the
            # outer wall", a tile fitted onto the side wall) and not rail-high: nothing else
            # will ever cross this cell, so the square-on box-gait walk goes in. Real dog 25
            # Nov troughs: "still there after the look: a square-on walk in" x8 refused, 40 s
            self.log(f'explore: {why}: {risky.type} {risky.id} in {n} was ruled out as fitted '
                     'into the outer wall: square on in anyway, in the box gait')
            risky = None
        if risky is not None and n in getattr(self, 'square_looked', set()) \
                and float(getattr(risky, 'max_height', 0.0) or 0.0) < 0.48 and \
                float(getattr(risky, 'depth', 1.0) or 0.0) >= 0.15 and \
                risky.type not in ('stairs', 'course_step'):
            # (0.15 m+ deep: a 5 cm deep "box face" on the cell edge is a wall's foot. K tr766
            # t1: "unknown 13 in (0, 0) looked at, h 0.23" at (1.98,0.78) d 0.05, square on
            # into the wall, pinned there, 15 collisions)
            # looked at, still untyped, not rail-high, and square to the walk in (entry yaw
            # within 20 deg of the axis from the dog's cell): head on in the box gait, as any
            # tile (the side-on walk that rolled 38 deg, E tr15 t2, stays refused). Real dog 25
            # Nov blocks: "unknown 1 (stairs-like)" across (1,0)-(2,0), "no square-on way",
            # "NOT done", two operator retries
            here_c = cells.of(robot[0], robot[1])
            if here_c is not None and abs(here_c[0] - n[0]) + abs(here_c[1] - n[1]) == 1:
                (hx_, hy_), _ = cell_centre(cells, here_c)
                (nx_, ny_), _ = cell_centre(cells, n)
                ax_ = math.atan2(ny_ - hy_, nx_ - hx_)
                ry_ = pose_xyyaw(risky.entry_pose)[2]
                if abs(math.atan2(math.sin(ry_ - ax_), math.cos(ry_ - ax_))) <= \
                        math.radians(20.0):
                    self.log(f'explore: {why}: {risky.type} {risky.id} in {n} looked at, '
                             f'h {float(risky.max_height):.2f}, square to the way in: square on '
                             'in the box gait')
                    risky = None
        sq_t = self.__dict__.setdefault('square_stuck_t', {})
        if n in getattr(self, 'square_stuck', {}) and n not in sq_t:
            sq_t[n] = time.monotonic()
        if getattr(self, 'square_stuck', {}).get(n, 0) >= 3 and \
                time.monotonic() - sq_t.get(n, 0.0) > 120.0 and \
                self.__dict__.setdefault('square_stuck_resets', {}).get(n, 0) < 2:
            # not for good: (1, 1) back over the troughs is the only way out of trial 1's
            # dead end (2, 1); E tr142 t1 rerun refused it "failed three times already" x14
            # and never left. Two minutes on, three more tries (twice per cell)
            self.square_stuck_resets[n] = self.square_stuck_resets.get(n, 0) + 1
            self.square_stuck[n] = 0
            sq_t.pop(n, None)
            self.log(f'explore: {why}: square-on walks into {n} failed 2+ min ago: trying again')
        if getattr(self, 'square_stuck', {}).get(n, 0) >= 3:
            self.log(f'explore: {why}: square-on walks into {n} failed three times already')
            return False
        looked = self.__dict__.setdefault('square_looked', set())
        cap = None
        if risky is not None and n in looked:
            # looked at once and still not typed: not walked blind (it may be the stairs).
            # Except as a last resort off a box top: stuck 90 s+ within 0.3 m on a box, the
            # nose already square on to n, then only far enough to get the body off the box.
            # K tr332 t1: on the triangles top at (0.44,1.56), z +0.18 tilt 8, turns and the
            # back-off refused, the only way ahead "has unknown 2 (stairs-like)", 500 s idle
            ss_ = getattr(self, 'stuck_since', None)
            (cx_, cy_), _ = cell_centre(cells, n)
            e_ = math.atan2(cy_ - robot[1], cx_ - robot[0]) - robot[2]
            # (not into a rail-high track: that is the stairs' body. K tr915 t2's last resort
            # into unknown 20, h 0.84 step 0.24, tipped to 27 on the stairs)
            if BOX_TILES and self.on_box_tile() and ss_ is not None and \
                    float(getattr(risky, 'max_height', 0.0) or 0.0) < 0.64 and \
                    time.monotonic() - ss_[0] >= 90.0 and \
                    math.hypot(robot[0] - ss_[1], robot[1] - ss_[2]) < 0.3 and \
                    abs(math.atan2(math.sin(e_), math.cos(e_))) <= math.radians(15.0) and \
                    not getattr(self, 'risky_box_exit', set()) & {(n, round(robot[0], 1),
                                                                   round(robot[1], 1))}:
                self.risky_box_exit = getattr(self, 'risky_box_exit', set()) | \
                    {(n, round(robot[0], 1), round(robot[1], 1))}
                cap = 0.85
                self.log(f'explore: {why}: stuck 90 s+ on a box, facing {n} with '
                         f'{risky.type} {risky.id} in it: one {cap:.2f} m walk off the box '
                         'that way (last resort)')
                risky = None
            else:
                return False
        skipped_nb = []
        for nb in ((n[0] - 1, n[1]), (n[0] + 1, n[1]), (n[0], n[1] - 1), (n[0], n[1] + 1)):
            if (nb, n) in getattr(self, 'square_nogo', set()):
                skipped_nb.append(f'{nb} walled (a walk from it never got going twice)')
                continue
            if nb not in cells.first or not self.cell_open_to(nb, n):
                skipped_nb.append(f'{nb} {"unvisited" if nb not in cells.first else "walled"}')
                continue
            if self.tile_dead_end(n, nb):
                skipped_nb.append(f'{nb} (a tile dead end that way: caven 25 Nov)')
                continue
            (bx, by), _ = cell_centre(cells, nb)
            back_ = self.stairs_on_leg((bx, by, 0.0), math.atan2(y - by, x - bx),
                                       math.hypot(x - bx, y - by), crossed_only=True)
            if back_ is not None:
                # not back over the stairs once crossed (569d967), the unvisited-cell walk too:
                # E tr463 t2 crossed stairs 21 into (4, 2), picked "into cell (4, 1) square on
                # from (4, 2)", and its "to the middle of (4, 2) first" Nav2 leg drove back onto
                # the steps, tilt 27.5
                skipped_nb.append(f'{nb} back over crossed {back_.type} {back_.id}')
                continue
            near = math.hypot(robot[0] - bx, robot[1] - by) <= 0.25
            if not near and BOX_TILES and cells.of(robot[0], robot[1]) == nb and \
                    (self.track_under(robot) is not None or self.on_box_tile()):
                # (on_box_tile too: E tr115 t1 read "on a box tile in (2, 1)" with no track
                # under it, and the walk back into (1, 1) returned at once, every time)
                # on a tile in nb itself: Nav2 never plans to the tile's middle (B tr97 t1, "no
                # way to the middle of (2, 1) ... three times"). From here, within 0.3 m of the
                # nb -> n axis: a square-on walk along that axis
                ax_, ay_ = (x - bx), (y - by)
                L = math.hypot(ax_, ay_) or 1.0
                off_ = -ay_ / L * (robot[0] - bx) + ax_ / L * (robot[1] - by)
                if abs(off_) <= 0.3:
                    near = True
                elif abs(off_) <= 0.65 and not self.leaning_steep(10.0):
                    # off the axis on the box, but the nose already points across to it (within
                    # 30 deg): walk straight on along the box top onto the axis, then square on
                    # from there. A tr148 t1: "on a box, (1, 1) -> (1, 0) not from here" x31,
                    # never offered the way east, wedged in the (2, 1) dead end
                    to_ax = math.atan2(-ax_ / L * math.copysign(1.0, off_),
                                       ay_ / L * math.copysign(1.0, off_))
                    dev = abs(math.atan2(math.sin(to_ax - robot[2]), math.cos(to_ax - robot[2])))
                    if dev <= math.radians(30.0):
                        d_ = abs(off_) / max(math.cos(dev), 0.5)
                        self.log(f'explore: {why}: on a box {abs(off_):.2f} m off the {nb} -> {n} '
                                 f'axis, the nose towards it: walking {d_:.2f} m on along the '
                                 'box first')
                        self.walk_straight(d_, self.get_parameter('explore_walk_gait').value,
                                           speed=STEPUP_SPEED, stall_s=12.0)
                        robot = lookup_xyyaw(self.tf_buffer, self.frame,
                                             self.robot_frame) or robot
                        off_ = -ay_ / L * (robot[0] - bx) + ax_ / L * (robot[1] - by)
                        near = abs(off_) <= 0.3 and cells.of(robot[0], robot[1]) == nb
            if not near and BOX_TILES and self.on_box_tile():
                self.log(f'explore: {why}: on a box, {nb} -> {n} not from here: no Nav2 leg '
                         'across the box top')
                # never a Nav2 leg across a box top to the middle of nb (C12): E real_719r2,
                # "off the box towards triangles 13" -> Nav2 to the middle of (1, 2) on the
                # box, no progress 12 s, tilt 19.9, a fall at 32 deg a second later
                continue
            if not near and BOX_TILES and self.raised():
                # tilted on a tile (troughs ribs: no measured edge, so not "on a box"): no Nav2
                # leg to nb's middle, it turns as it goes. F tr471 t1: tilt 11-12 on trial 1's
                # troughs, "into cell (1, 0) square on from (1, 1)", Nav2 turned 39 deg in 2 s
                # with no pause, rolled 21, frozen (caven: turns on terrain 30 deg at most)
                skipped_nb.append(f'{nb} (raised: no Nav2 leg to its middle)')
                continue
            if not near and self.plan_path(bx, by) is None:
                continue
            yaw = math.degrees(math.atan2(y - by, x - bx))
            if risky is not None:
                # a stairs-like or rail-high track there: a blind square-on walk into the
                # stairs from the side rolled the dog 38 deg (3x5_real E tr15 t2, "maybe a box
                # tile" into the untyped stairs cell). Look from the neighbour so the detector
                # can type it; never walk in blind
                looked.add(n)
                self.log(f'explore: {why}: cell {n} has {risky.type} {risky.id} (stairs-like): '
                         f'a look from {nb}, not walking in blind')
                if not near:
                    self.goto(bx, by, yaw, timeout=30.0)
                self.face(x, y, min_deg=5.0, dwell=3.0, look=True)
                return True
            self.log(f'explore: {why}: into cell {n} square on from {nb} (maybe a box tile)')
            t_goto = time.monotonic()
            if not near and not self.goto(bx, by, yaw, timeout=30.0):
                if time.monotonic() - t_goto < 1.0:
                    # refused at once, nothing tried (leaning on a tile: no Nav2 leg). Not a
                    # failed walk: real dog 25 Nov box_one 034051 counted three of these in
                    # 0.4 s ("leaning 11 deg on a tile: no Nav2 leg") and gave up on (2, 0)
                    skipped_nb.append(f'{nb} (no Nav2 leg from here now)')
                    continue
                # it moved (or backed off a box edge): pick again, but not forever. 3x5_real D
                # real_710: "into cell (0, 0) square on from (1, 0)", Nav2 "no way there" or
                # "no progress", every ~14 s from 52 s to the end
                fails = self.__dict__.setdefault('square_stuck', {})
                fails[n] = fails.get(n, 0) + 1
                if any(wt_ >= t_goto for _, _, _, wt_ in getattr(self, 'wall_cancels', [])):
                    # stopped pressing a wall: twice is enough. G tr462 t2 wedged between the
                    # stairs' end and a wall, three tries into (4, 1), a collision each
                    fails[n] = max(fails[n], 2)
                if fails[n] >= 3:
                    self.log(f'explore: {why}: no way to the middle of {nb} for a square-on walk '
                             f'into {n} three times: not again')
                    return False
                return True
            e0 = math.atan2(y - robot[1], x - robot[0]) - robot[2]
            off0 = abs(math.degrees(math.atan2(math.sin(e0), math.cos(e0))))
            self.face(x, y, min_deg=5.0, dwell=0.5)
            now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
            e_ = math.atan2(y - now[1], x - now[0]) - now[2]
            off = abs(math.degrees(math.atan2(math.sin(e_), math.cos(e_))))
            cen = self.__dict__.setdefault('square_centred', set())
            if off > 20.0 and (nb, n) not in cen and math.hypot(now[0] - bx, now[1] - by) > 0.05 \
                    and self.track_under(now) is None and not self.raised() and \
                    not (BOX_TILES and self.terrain_in_cell(cells, nb) is not None):
                # (not under LITE3_BOX_TILES with a tile tracked in nb: A real_704r10M, "to the
                # middle of (0, 1) first" by Nav2 walked onto the troughs ribs at x 1.53,
                # raised 7 s later, frozen at tilt 21 to the end)
                # the turn swept a wall from off the middle: on floor, to the exact middle of
                # nb first (Nav2, short), then the turn again. A tr172 t1: "not turning 177 deg:
                # both ways sweep a wall" in (0, 1), 0.1-0.2 m off its middle, 29 times, never
                # into (1, 1), HANDOVER
                cen.add((nb, n))
                self.log(f'explore: {why}: {off:.0f} deg off cell {n} and the turn swept a wall: '
                         f'to the middle of {nb} first')
                self.goto(bx, by, yaw, timeout=15.0)
                self.face(x, y, min_deg=5.0, dwell=0.5)
                now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
                e_ = math.atan2(y - now[1], x - now[0]) - now[2]
                off = abs(math.degrees(math.atan2(math.sin(e_), math.cos(e_))))
            if off > 20.0:
                # face() may refuse the turn (on a tile, a wall in the turning circle): the
                # straight walk goes where the nose points, not into n. E tr142 t1, on the
                # triangles tile in (2, 2) facing north: "into cell (1, 2) square on from
                # (2, 2)" (south) walked north at curtain 31, again and again to the end
                # a stepped turn on a box top (30 deg a go) that got 10+ deg closer is not a
                # failed walk: A tr312 t1 hit "failed three times already" in 2 s that way
                if off > off0 - 10.0:
                    fails = self.__dict__.setdefault('square_stuck', {})
                    fails[n] = fails.get(n, 0) + 1
                self.log(f'explore: {why}: still {off:.0f} deg off cell {n} after the turn: '
                         'no square-on walk that way')
                return False
            # the tiles in cell n are what this walk steps onto, square on in the step-up gait
            # (C12): not a reason to stop it. 3x5_real D real_706c: "into cell (1, 0) square
            # on", "walk stopped at 0.00 m: terrain_cell 19 0.68 m ahead", 30+ times to the end
            ignore = {o.id for o in (self.obstacles.obstacles if self.obstacles else [])
                      if not o.crossed and o.type not in ('stairs', 'course_step') and
                      cells.of(*pose_xyyaw(o.entry_pose)[:2]) in (n, nb) and
                      abs(pose_xyyaw(o.entry_pose)[0] - x) + abs(pose_xyyaw(o.entry_pose)[1] - y)
                      <= 1.0}
            # nor the tile the dog stands on: walking off it is the way off, not a walk over
            # it (E851 t1: level on the triangles top, "runs over terrain_cell 5 (tracked from
            # another cell)" x3 for its own tile, then every other move refused, 480 s)
            under_ = self.track_under(now)
            if under_ is not None:
                ignore.add(under_[0].id)
            over_ = self.tile_on_leg(now, now[2], math.hypot(x - now[0], y - now[1])) \
                if BOX_TILES else None
            own_ = over_ is not None and over_.crossed and over_.type != 'stairs' and \
                over_.id not in getattr(self, 'ever_stairs', set()) and \
                over_.id != getattr(self, 'stairs_credit_id', None) and \
                (self.raised() or self.on_box_tile())
            if own_:
                # and the dog on (or within 0.3 m of) its footprint: its own tile, not another
                tx_, ty_, tyaw_ = pose_xyyaw(over_.entry_pose)
                a_ = math.cos(tyaw_) * (now[0] - tx_) + math.sin(tyaw_) * (now[1] - ty_)
                b_ = -math.sin(tyaw_) * (now[0] - tx_) + math.cos(tyaw_) * (now[1] - ty_)
                w2_ = max(float(over_.face_width), float(over_.entry_width)) / 2
                own_ = -0.3 < a_ < max(float(over_.depth), 0.3) + 0.3 and abs(b_) < w2_ + 0.3
            if over_ is not None and over_.id not in ignore and not own_ and \
                    float(getattr(over_, 'max_height', 0.0)) >= 0.30:
                # (not a crossed tile while up on a box: the one it stands on, walking off it
                # (track_under misses it when the pose sits off the footprint). F tr935 / G
                # tr902 t1 on trial 1's triangles in (1, 2): "runs over terrain_triangles 5
                # (tracked from another cell)" was its own tile, stuck to the end)
                # the walk runs over a tile tracked from another cell (its entry not in n or
                # nb, so not one this walk steps onto): E tr346 t2, the trial-2 stairs tracked
                # as triangles 18 from (2.1,5.0) and ruled out as a cell, then "into cell (4, 1)
                # square on from (4, 0)" walked onto them, tilt 18, frozen to the end
                fails = self.__dict__.setdefault('square_stuck', {})
                fails[n] = fails.get(n, 0) + 1
                self.log(f'explore: {why}: the square-on walk into {n} runs over {over_.type} '
                         f'{over_.id} (tracked from another cell): not walking it')
                return False
            if not self.dead_end_look_ok(n, nb, why):
                return False
            walk_d = min(math.hypot(x - now[0], y - now[1]), cap or 9.0)
            if off > 8.0 and self.map is not None:
                # 8-20 deg off (a turn refused, "both ways sweep a wall"): the walk goes along
                # the nose, so the map must be clear that way. H tr377 t2: "into cell (1,0)
                # square on from (2,0)" after "not turning -18 deg", into the wall twice
                free_n = free_distance(Grid.from_msg(self.map), now[0], now[1], now[2],
                                       skip=0.35, max_range=walk_d + 0.5, half_width=0.22)
                if free_n - 0.48 < 0.2:
                    fails = self.__dict__.setdefault('square_stuck', {})
                    fails[n] = fails.get(n, 0) + 1
                    self.log(f'explore: {why}: {off:.0f} deg off cell {n} and the map blocked '
                             f'{free_n:.2f} m along the nose: no square-on walk')
                    return False
                walk_d = min(walk_d, free_n - 0.48)
            st_leg = None if self.done_type('stairs') else \
                self.stairs_on_leg(now, now[2], walk_d + 0.2)
            if st_leg is not None and not MissionRunner.stairs_too_tall(self, st_leg):
                # the walk runs over a known stairs track: the stairs crossing does that (AI),
                # never a box-gait square-on walk. E tr1582 t2: stairs 18 known, "into cell
                # (4, 1) square on (maybe a box tile)" climbed to tilt 27.5
                self.log(f'explore: {why}: the walk into {n} runs over {st_leg.type} '
                         f'{st_leg.id} (the stairs): no square-on walk, the crossing does that')
                fails = self.__dict__.setdefault('square_stuck', {})
                fails[n] = max(fails.get(n, 0), 3)
                return False
            w_start = now
            self.pitch_stopped = None
            # (nose up 25 deg+, not 20: the blocks read 20-22 on the first climb (H1607): steeper than any box tile's edge, the untracked stairs. L tr1578,
            # H tr1579: "into cell (4, 1) square on (maybe a box tile)" up the stairs body to
            # tilt 27-28, frozen)
            went = self.walk_straight(walk_d, gait,
                                      speed=STEPUP_SPEED, stall_s=12.0, ignore=ignore,
                                      push=STALL_PUSH if BOX_TILES and STALL_PUSH > 0 else None,
                                      pitch_stop=(walk_d + 0.1, SQUARE_PITCH_STOP)
                                      if SQUARE_PITCH_STOP > 0 else None)
            self.walk_stairs_credit(w_start, why)
            if self.pitch_stopped is not None:
                self.pitch_stopped = None
                self.__dict__.setdefault('square_nogo', set()).add((nb, n))
                self.log(f'explore: {why}: nose up 25+ deg walking into {n}: steeper than a box '
                         'tile (maybe the stairs): back off, not this way again')
                self.pitch_step_back(w_start, why=f'square-on walk into {n}')
                return True
            if went is not None and went < 0.05:
                # never got going: not "it went" again and again from the same spot
                fails = self.__dict__.setdefault('square_stuck', {})
                fails[n] = max(fails.get(n, 0) + 1, 2)      # twice at 0 m is enough
                if not self.raised() and not self.up_on_box():
                    # from level floor, 0 m twice: a wall between nb and n the map doesn't
                    # show, for good (not reset after 2 min). B tr594 t1: "into cell (0, 0)
                    # square on from (0, 1)", stalled at 0.00 into the start cell's wall, the
                    # 2-min reset brought it back 33 times, 24 collisions
                    ng = self.__dict__.setdefault('square_nogo_n', {})
                    ng[(nb, n)] = ng.get((nb, n), 0) + 1
                    if ng[(nb, n)] >= 2:
                        self.__dict__.setdefault('square_nogo', set()).add((nb, n))
                if fails[n] >= 3:
                    self.log(f'explore: {why}: square-on walk into {n} never got going twice: '
                             'not again')
                    return False
            elif went is not None and went < 0.5 * math.hypot(x - now[0], y - now[1]):
                # stalled part way (a wall or rail the map doesn't show) and backed off: E tr102
                # t1 "walk stalled at 0.15 of 1.05 m" into (1, 1) six times from the same spot,
                # a collision each, ~100 s. Three stalls and not that cell this way again
                fails = self.__dict__.setdefault('square_stuck', {})
                fails[n] = fails.get(n, 0) + 1
                if fails[n] >= 3:
                    self.log(f'explore: {why}: square-on walk into {n} stalled part way three '
                             'times: not again')
                    return False
            return True
        if skipped_nb:
            # (say why: H tr460 t2 "a square-on walk into cell (2, 0)" returned with no line,
            # up on a box to the end)
            self.get_logger().info(f'explore: {why}: no square-on way into {n}: ' +
                                   ', '.join(skipped_nb), throttle_duration_sec=5.0)
        return False

    def dead_end_look_ok(self, n, nb, why, raised_only=True):
        """caven 25 Nov card 'Yes, photo and VLM first': before a square-on walk into a dead-end
        cell holding a raised track (it reads as a box tile), a photo to the VLM from where the
        dog stands, lined up on it. In only if the answer is no room (rooms sit only in dead
        ends). Real dog 25 Nov flat_rooms: Room 1's furniture at its entrance read as
        'unknown 14 ... h 0.48', walked on square in the box gait, the room decided after.
        No answer: not in this time; after two unanswered looks, in."""
        if getattr(self, 'scene_look_pub', None) is None or self.obstacles is None:
            return True
        cells = self.cells
        if raised_only and not any(not o.crossed and o.type not in ('stairs', 'course_step') and
                   cells.of(*pose_xyyaw(o.entry_pose)[:2]) == n
                   for o in self.obstacles.obstacles):
            return True
        others = [m for m in cells.neighbours(n) if m != nb]
        if any(self.cell_open_to(n, m) for m in others):
            return True             # not a dead end
        if n in getattr(self, 'dead_end_clear', set()):
            return True
        looks = self.__dict__.setdefault('dead_end_looks', {})
        looks[n] = looks.get(n, 0) + 1
        if looks[n] > 3:
            # (never in without a "no room": caven, never walk into rooms. Real dog full8)
            self.log(f'explore: {why}: dead end {n}: three looks with no answer: left unvisited')
            return False
        ans = self.scene_look(f'dead end {n} before walking in', wait=12.0)
        if ans is None or ans.get('brain') == 'none' or ans.get('error'):
            self.log(f'explore: {why}: dead end {n}: no VLM answer: not walking in now')
            return False
        st_ = str(ans.get('scene_type') or 'none').strip().lower()
        if st_ not in ('', 'none', 'null', 'corridor', 'empty'):
            self.__dict__.setdefault('look_room_cells', set()).add(n)
            self.log(f'explore: {why}: dead end {n}: the VLM says {st_}: a room, not walking in')
            return False
        self.__dict__.setdefault('dead_end_clear', set()).add(n)
        self.log(f'explore: {why}: dead end {n}: the VLM says no room: walking in')
        return True

    def walk_to_unvisited(self, robot):
        """Walk to the nearest cell the dog has never stood in that Nav2 plans to. True if
        it set off."""
        cells = getattr(self, 'cells', None)
        if cells is None:
            return False
        options = []
        rooms_u = self.room_cells()
        for i in range(cells.ni):
            for j in range(cells.nj):
                if (i, j) in cells.first or (i, j) in rooms_u:
                    continue        # (never a room: caven, never walk into rooms)
                (x, y), _ = cell_centre(cells, (i, j))
                options.append((math.hypot(x - robot[0], y - robot[1]), x, y, (i, j)))
        leads = []
        if not self.done_type('stairs') and self.obstacles is not None:
            # the stairs not crossed: an unvisited cell next to a stairs or unknown track first,
            # nearest or not. E tr142 t1 walked the west cells while (1, 0), the only way to
            # its stairs/unknown tracks in the east, stayed unvisited until the end
            for o in self.obstacles.obstacles:
                if o.type not in ('stairs', 'unknown') or o.crossed:
                    continue
                ox, oy, oyaw = pose_xyyaw(o.entry_pose)
                half = max(0.0, o.depth) / 2
                leads.append((ox + half * math.cos(oyaw), oy + half * math.sin(oyaw)))
        if leads:
            near = [opt for opt in options
                    if min(math.hypot(opt[1] - lx, opt[2] - ly) for lx, ly in leads) < 1.6]
            if near:
                self.log('explore: unvisited cells by a stairs/unknown track first: '
                         + ', '.join(str(opt[3]) for opt in sorted(near)))
                options = [(d - 3.0, x, y, n) if (d, x, y, n) in near else (d, x, y, n)
                           for d, x, y, n in options]
        if BOX_TILES:
            # never let Nav2 pick the way into a cell nobody has typed: it may be a ~20 cm box,
            # and a Nav2 path onto its edge at a slant rolled the dog 34 deg (3x5_real B tr6 t2)
            for _, x, y, n in sorted(options)[:4]:
                if BLOCKED_MARK and n in getattr(self, 'cw_wall_hit', set()) and \
                        self.terrain_in_cell(cells, n) is None:
                    # marked blocked (no Nav2 way in, no tracked tile): no blind square-on walk
                    # in here either (caven 26 Nov card). G tr1008 t2 walked into blocked (4,1)
                    # this way, onto the real stairs at tilt 28; G tr1009 t1 into (0,2)
                    self.log(f'explore: nothing left on the map: {n} is blocked from this '
                             'side, no blind walk in')
                    continue
                if self.enter_cell_square(n, robot, 'nothing left on the map: walking to an '
                                          'unvisited cell'):
                    return True
            # two committed moves through a visited cell next to both: square on into it, then
            # square on off its far side. Trial 1: (1, 0), the only way on, is reached from the
            # (2, 1) dead end only back over the troughs tile (1, 1) and off its east side; E
            # tr131 t1 (12th trial-1 fail in a row) never planned that
            here = cells.of(robot[0], robot[1])
            two = self.__dict__.setdefault('two_step_tries', {})
            for _, x, y, n in sorted(options)[:4]:
                if here is None:
                    break
                for nb in ((n[0] - 1, n[1]), (n[0] + 1, n[1]), (n[0], n[1] - 1),
                           (n[0], n[1] + 1)):
                    if nb not in cells.first or nb == here or \
                            abs(nb[0] - here[0]) + abs(nb[1] - here[1]) != 1 or \
                            two.get((here, n), 0) >= 2:
                        continue
                    if not self.cell_open_to(here, nb) or not self.cell_open_to(nb, n):
                        continue
                    two[(here, n)] = two.get((here, n), 0) + 1
                    self.log(f'explore: nothing left on the map: to unvisited cell {n} by way of '
                             f'{nb}, square on into each')
                    if not self.enter_cell_square(nb, robot, f'by way of {nb} to {n}'):
                        continue
                    now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
                    if cells.of(now[0], now[1]) != nb:
                        return True         # it moved: pick again from there
                    self.enter_cell_square(n, now, f'on from {nb} into {n}')
                    return True
        for _, x, y, n in sorted(options)[:4]:
            if BOX_TILES and (n in getattr(self, 'no_square_cells', set()) or
                              self.terrain_in_cell(cells, n) is not None):
                # a tile there, or refused for a square-on walk: never a Nav2 goal into it. H
                # tr227 t1: Nav2 to (1, 1), the troughs cell, rolled 21 and froze to the end
                continue
            pp_ = self.plan_path(x, y)
            if pp_ and self.bounds is not None and \
                    any(not self.bounds.inside(px_, py_, -0.3) for px_, py_ in pp_):
                # never round the outside: H tr1650 t2, from the final cell to (1, 1) by Nav2,
                # out through its open top and round the arena
                self.log(f'explore: unvisited cell {n}: the Nav2 plan leaves the course: not that')
                continue
            if pp_:
                self.log(f'explore: nothing left on the map: walking to '
                         f'unvisited cell {n} at ({x:.1f},{y:.1f})')
                self.goto(x, y, math.degrees(math.atan2(y - robot[1], x - robot[0])),
                          timeout=30.0)
                return True
        if not getattr(self, 'off_box_last_resort', False) and \
                any(v >= 2 for v in getattr(self, 'off_box_back_tries', {}).values()):
            # the only ways on are boxes walked back off twice: one more try at each rather
            # than locked in. F tr208 t1: (0,1) and (1,1) refused that way, trial 1's start
            # pocket has no floor way out, "no way to any of 12 unvisited cells" from 538 s
            self.off_box_last_resort = True
            self.log('explore: no way on but boxes walked back off twice: one more try at each')
            return True
        if not self.raised() and not self.leaning_steep(6.0) and self.back_over_last(robot):
            # boxed in, level, just past the tile it came in over: back over it, the way it
            # came. Trial 1's (1.0-2.0, 2.0-3.1) pocket is a dead end reached only over the
            # troughs; I tr260, L tr265, A tr253, K tr231/239/255, D tr230, I tr237 t1 all sat
            # there level with "no way to any unvisited cell" to the end
            return True
        self.log(f'explore: no way to any of {len(options)} unvisited cells from here (no Nav2 '
                 'plan, no square-on way)')
        return False

    def back_over_last(self, robot):
        """Boxed in just past a terrain cell: walk back over it in H-Step, once per cell.
        549 r257 A crossed terrain_cell 1 out of its start cell into a cell whose only other
        ways were a room and walls, and spent 190 s there on goals with no plan: Nav2 doesn't
        plan back over a cell. True if it walked."""
        done = self.__dict__.setdefault('backed_over', set())
        order = list(getattr(self, 'crossed_order', []))
        sc0 = getattr(self, 'stairs_credit_xy', None)
        for i_ in range(len(order) - 1, -1, -1):
            ex_, ey_, _ = pose_xyyaw(order[i_].entry_pose)
            if order[i_].type == 'stairs' or \
                    (sc0 is not None and math.hypot(ex_ - sc0[0], ey_ - sc0[1]) < 0.6):
                # the stairs crossed: only tiles crossed after them, never one from before
                # (that way leads back round past the stairs, 569d967). E tr568 t2: in (4,0)
                # after the stairs at 318 s, "boxed in beside terrain_triangles 15" (crossed
                # at 150 s) took it round the stairs' far end, and every exit leg after that
                # ran over the stairs
                order = order[i_ + 1:]
                break
        for o in reversed(order):
            if o.id in done or o.type in ('stairs', 'curtain') or \
                    o.id in getattr(self, 'flat_crossed', set()):
                continue        # (a flat "crossing": nothing there to walk back over)
            x, y, yaw = pose_xyyaw(o.entry_pose)
            sc_ = getattr(self, 'stairs_credit_xy', None)
            if sc_ is not None and math.hypot(x - sc_[0], y - sc_[1]) < 0.6:
                # the track the stairs credit went to (a course_step or other type that
                # "climbed ...: the stairs are done"): never back over the stairs (569d967).
                # G tr372 t2: back over course_step 15, the real stairs, stuck at tilt 17
                continue
            ux, uy = math.cos(yaw), math.sin(yaw)
            along = (robot[0] - x) * ux + (robot[1] - y) * uy
            lateral = -(robot[0] - x) * uy + (robot[1] - y) * ux
            if not (0.2 < along < max(o.depth, 0.45) + 1.3) or abs(lateral) > 0.6:
                # one cell off the way it came out: to the floor spot past the tile's far end
                # first (level floor, Nav2), then back over. G tr284 t1: over triangles 4 into
                # (1,2), then on into (0,2), level and boxed in 1.0 m beside the tile's line
                # for the last 300 s, this walk never tried
                ox = x + ux * (max(o.depth, 0.45) + 0.5)
                oy = y + uy * (max(o.depth, 0.45) + 0.5)
                if o.id in self.__dict__.setdefault('back_over_tried', set()) or \
                        math.hypot(robot[0] - ox, robot[1] - oy) > 1.6 or \
                        self.raised() or self.leaning_steep(6.0):
                    return False  # not just past the last one: nothing to walk back over
                self.back_over_tried.add(o.id)
                self.log(f'explore: boxed in beside {o.type} {o.id}: to ({ox:.1f},{oy:.1f}) '
                         'past its far end first, then back over it')
                self.goto(ox, oy, math.degrees(yaw + math.pi), timeout=20.0)
                here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                if here is None:
                    return False
                robot = here
                along = (robot[0] - x) * ux + (robot[1] - y) * uy
                lateral = -(robot[0] - x) * uy + (robot[1] - y) * ux
                if not (0.2 < along < max(o.depth, 0.45) + 1.3) or abs(lateral) > 0.6 or \
                        self.raised() or self.leaning_steep(6.0):
                    self.log(f'explore: not past {o.type} {o.id}\'s far end after that leg: '
                             'no walk back over')
                    return True
            self.log(f'explore: boxed in past {o.type} {o.id}: walking back over it')
            self.set_state(f'EXPLORE:BACK_OVER:{o.type}')
            self.face(x, y, min_deg=5.0, dwell=0.5, force=True)
            here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
            want = math.atan2(y - here[1], x - here[0])
            err = abs(math.atan2(math.sin(want - here[2]), math.cos(want - here[2])))
            level_ = not self.raised() and not self.leaning_steep(6.0)
            if err > math.radians(15.0) and BOX_TILES and self.map is not None and \
                    (level_ or not self.leaning_steep(12.0)):
                # (leaning under 12 deg too, the turns only (tile_turn_step's own limits, as on
                # a box top): F tr342 t1, back in the start pocket at tilt 10-14 past
                # terrain_cell 23, "still 55 deg off facing it" on all 3 tries)
                # level floor, the one big turn refused for a wall in its sweep: the stepped
                # 30/20/10 deg turns (each sweep checked), and if none clears, 0.20 m on away
                # from the tile for room first. F tr329 t1 (and A tr302/tr327 t1): boxed in
                # level at (1.43,2.65) past terrain_cell 8, "not turning -72 deg, both ways
                # sweep a wall" on all 3 tries, 300 s+ to the end
                for k in range(8):
                    e2 = math.atan2(math.sin(want - here[2]), math.cos(want - here[2]))
                    if abs(e2) <= math.radians(15.0):
                        break
                    if not self.tile_turn_step(here, e2, math.radians(30.0), level_ok=level_):
                        if k == 0 and level_ and \
                                o.id not in getattr(self, 'back_over_room', set()):
                            free = free_distance(Grid.from_msg(self.map), here[0], here[1],
                                                 here[2], skip=0.0, max_range=1.0,
                                                 half_width=0.22)
                            if free - self.config.robot_length / 2 >= 0.35:
                                self.back_over_room = getattr(self, 'back_over_room', set()) | {o.id}
                                self.log(f'explore: back over {o.type} {o.id}: no stepped turn '
                                         'clears here: 0.20 m on away from it for room first')
                                self.walk_straight(0.20, 'rug_general', speed=STEPUP_SPEED)
                                here = lookup_xyyaw(self.tf_buffer, self.frame,
                                                    self.robot_frame) or here
                                want = math.atan2(y - here[1], x - here[0])
                                continue
                        break
                    here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or here
                    want = math.atan2(y - here[1], x - here[0])
                err = abs(math.atan2(math.sin(want - here[2]), math.cos(want - here[2])))
            if err > math.radians(15.0):
                # the turn to face it was refused (walls, a tile under it): no walk off its
                # line. L tr285 t1: "not turning -80 deg", then "walked 0.23 of 1.68 m" 80 deg
                # off, used up the once-per-tile back-over. Up to 3 tries, other moves between
                tries = self.__dict__.setdefault('back_over_tries', {})
                tries[o.id] = tries.get(o.id, 0) + 1
                if tries[o.id] >= 3:
                    done.add(o.id)
                self.log(f'explore: back over {o.type} {o.id}: still {math.degrees(err):.0f} '
                         f'deg off facing it: no walk (try {tries[o.id]} of 3)')
                return False
            done.add(o.id)
            robot = here
            along = (robot[0] - x) * ux + (robot[1] - y) * uy
            if BOX_TILES:
                # a box tile: square on (the face just done), rugged General at the box speed,
                # one committed move over it (caven 22-24 Nov box rules)
                went = self.walk_straight(along + 0.6, 'rug_general', speed=STEPUP_SPEED,
                                          ignore={o.id}) or 0.0
            else:
                went = self.walk_straight(along + 0.6, 'rug_h_step', ignore={o.id}) or 0.0
            self.log(f'explore: back over {o.type} {o.id}: walked {went:.2f} of '
                     f'{along + 0.6:.2f} m')
            self.clear_global_costmap()
            return True
        return False

    def look_around(self, dwell, steps=4):
        """One full turn on the spot in `steps` steps (90 deg by default), dwell s at each:
        the camera sees every side of the start cell before the first goal."""
        zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
        here0 = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if here0 is not None and self.recent_tilt_here(here0) > math.radians(7):
            # tilted 7+ deg in this cell in the last 15 s (the instant reading can be level
            # mid-rib): E tr560 t1 looked round at tilt 12.4 on the start box, rolled 21
            self.log('look round: tilted in this cell just now, not turning here')
            return
        if (zt is not None and zt[1] > math.radians(7)) or self.raised():
            # a full turn on a cell: 518 (4x6c round 107) was left 21 deg over on the triangles
            # by a cancelled crossing, and the look round on the re-explore start was a fall
            self.log('look round: on a raised or tilted cell, not turning here')
            return
        # the same spot again inside 60 s: the last look already saw it. E tr202 t1 looked
        # round in trial 1's pocket every 10-30 s, 28 hits turning into its walls
        here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        last = getattr(self, 'look_last', None)
        if here is not None and last is not None and time.monotonic() - last[2] < 60.0 \
                and math.hypot(here[0] - last[0], here[1] - last[1]) < 0.3:
            self.log('look round: looked round here under 60 s ago, not again')
            return
        if here is not None and any(math.hypot(here[0] - q[0], here[1] - q[1]) < 0.4
                                    for q in getattr(self, 'look_hit_spots', ())):
            # a look round here already turned into something: never again at this spot. D
            # tr550 t1: ~25 look rounds at (1.66,0.38), the tail at a wall the map lacked, 27
            # collisions
            self.log('look round: a turn here hit something before: no look round here')
            return
        if here is not None:
            self.look_last = (here[0], here[1], time.monotonic())
        sign = 1.0
        for i in range(steps):
            self.sleep(dwell)
            if i == steps - 1:
                # every side seen: the turn back to the first heading showed nothing new and
                # cost ~6 s (541 r307 J: the junction look took 26 s at ~16 deg/s)
                break
            zt = lookup_z_tilt(self.tf_buffer, self.frame, self.robot_frame)
            here_s = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if (zt is not None and zt[1] > math.radians(7)) or self.raised() or \
                    (here_s is not None and self.recent_tilt_here(here_s, secs=5.0) >
                     math.radians(7)):
                # every step, not only before the first: F tr516 t1 started level enough
                # beside a tile, then spun 280 deg at ~17 deg/s leaning 12-21 deg
                self.log('look round: raised or tilted now, no more turning')
                return
            step = 2 * math.pi / steps
            # each step's body sweep checked on the SLAM map like the wall-look turns
            # (8e91dca, 7e92820): the other way round if this one sweeps a wall, no more
            # look round if both do. E tr202 t1: 28 hits turning in place in trial 1's pocket
            robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if self.map is not None and robot is not None:
                g = Grid.from_msg(self.map)
                half = self.config.robot_length / 2
                if not turn_sweep_clear(g, robot[0], robot[1], robot[2], sign * step, half, 0.19):
                    if turn_sweep_clear(g, robot[0], robot[1], robot[2], -sign * step, half,
                                        0.19):
                        sign = -sign
                        self.log('look round: this way sweeps a wall, the other way round')
                    else:
                        self.log('look round: both ways sweep a wall here: no look round')
                        break
            if self.turn(sign * step) < 0.3 * step:
                # pinned against a wall: 541 and 546 spent 52-58 s at (2.0,0.6) turning on the
                # spot by the curtain cell, a collision each time (r192-r211)
                self.log('look round: not turning (against something?): stopping it')
                if here is not None:
                    self.look_hit_spots = getattr(self, 'look_hit_spots', []) + [here[:2]]
                # and off whatever it is against: 547 r260 I stayed pinned at the curtain's
                # far side 64 s after this, 3 collisions, until a get-loose (also r255, r258)
                self.back_off(0.3)
                self.clear_global_costmap()
                break

    def inspect_unknown(self, type_name, skip=None):
        """Drive up to each obstacle whose type isn't known yet (seen from too far away) and
        look at it from inspect_standoff, nearest first. Ids in skip are left out, and the ones
        looked at are added to it."""
        if self.obstacles is None:
            return False
        skip = set() if skip is None else skip
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or (0.0, 0.0, 0.0)
        todo = sorted((o for o in self.obstacles.obstacles
                       if o.type == 'unknown' and not o.crossed and o.id not in skip),
                      key=lambda o: math.hypot(o.entry_pose.position.x - robot[0],
                                               o.entry_pose.position.y - robot[1]))
        for o in todo:
            skip.add(o.id)
            x, y, yaw = pose_xyyaw(o.entry_pose)
            d = self.inspect_standoff
            self.log(f'inspecting unknown obstacle {o.id} from {d:.1f} m')
            self.goto(x - d * math.cos(yaw), y - d * math.sin(yaw), math.degrees(yaw))
            end = time.monotonic() + 3.0
            while time.monotonic() < end:
                self.check_pause()
                if self.have_obstacle(type_name):
                    return True
                time.sleep(0.1)
        return self.have_obstacle(type_name)

    def explore_viewpoints(self, o, robot):
        """Four places to look at an unexplored cluster from, one off each side, facing its
        centre, nearest to the robot first (but never the side we already looked from)."""
        cx, cy, yaw = pose_xyyaw(o.entry_pose)
        pts = []
        for k in range(4):
            a = yaw + k * math.pi / 2
            half = (o.depth if k % 2 == 0 else o.face_width) / 2
            d = half + self.explore_clearance
            x, y = cx + d * math.cos(a), cy + d * math.sin(a)
            pts.append((x, y, math.degrees(a + math.pi)))
        seen_from = math.atan2(robot[1] - cy, robot[0] - cx)

        def key(p):
            a = math.atan2(p[1] - cy, p[0] - cx)
            same_side = abs(math.atan2(math.sin(a - seen_from), math.cos(a - seen_from))) < math.pi / 4
            return (same_side, math.hypot(p[0] - robot[0], p[1] - robot[1]))
        return sorted(pts, key=key)

    def explore_unexplored(self, type_name):
        """Walk round raised clusters that had no usable entry (e.g. the terrain box seen
        side-on: just its tall wall) and look at them from their other sides, nearest first.
        Stops as soon as an obstacle of the wanted type is confirmed."""
        if self.unexplored is None:
            return False
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or (0.0, 0.0, 0.0)
        todo = sorted((o for o in self.unexplored.obstacles
                       if o.confirmed and o.id not in self.explored_ids),
                      key=lambda o: math.hypot(o.entry_pose.position.x - robot[0],
                                               o.entry_pose.position.y - robot[1]))
        for o in todo[:self.explore_max]:
            self.explored_ids.add(o.id)
            self.log(f'exploring round cluster {o.id} at ({o.entry_pose.position.x:.2f},'
                     f'{o.entry_pose.position.y:.2f}), {o.depth:.1f} x {o.face_width:.1f} m')
            for x, y, yaw_deg in self.explore_viewpoints(o, robot):
                self.check_pause()
                # an arena or course wall is a cluster too, and the far side of it can't be
                # reached: ask the planner first instead of waiting for goto to time out
                if self.plan_length(x, y) is None:
                    continue
                if not self.goto(x, y, yaw_deg, timeout=min(self.goto_timeout, 30.0)):
                    continue
                end = time.monotonic() + self.search_dwell + 1.0
                while time.monotonic() < end:
                    self.check_pause()
                    if self.have_obstacle(type_name):
                        return True
                    time.sleep(0.1)
                robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
        return self.have_obstacle(type_name)

    def search_frontiers(self, type_name, budget):
        """Go to the edges of the mapped area (nearest reachable first) and look, until an
        obstacle of the type is confirmed or budget s are up. For an obstacle out of sensor range
        that the spin and the walk round nearby clusters can't find."""
        start = time.monotonic()
        visited, no_plan, inspected = [], [], set()
        while time.monotonic() - start < budget:
            self.check_pause()
            if self.have_obstacle(type_name):
                return True
            robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if robot is None or self.map is None:
                # said out loud: 542 r262 B logged nothing for its last 108 s after a cancel
                self.get_logger().warn(
                    f'waiting: {"no robot pose (map -> base TF)" if robot is None else "no map"}',
                    throttle_duration_sec=10.0)
                self.sleep(0.5)
                continue
            fronts = [f for f in find_frontiers(Grid.from_msg(self.map),
                                                self.get_parameter('frontier_clearance').value,
                                                self.get_parameter('frontier_min_size').value)
                      if f.goal is not None and not near_any(f.goal, visited, 0.7)
                      and not near_any(f.goal, no_plan, 0.5) and self.goal_clear(*f.goal)]
            if not fronts:
                self.log('frontier search: nothing left to look at')
                break
            fronts.sort(key=lambda f: math.hypot(f.goal[0] - robot[0], f.goal[1] - robot[1])
                        - 0.5 * min(f.size, 2.0))
            target = None
            for f in fronts[:4]:
                if self.plan_length(*f.goal) is not None:
                    target = f
                    break
                no_plan.append(f.goal)
            if target is None:
                continue
            visited.append(target.goal)
            self.log(f'frontier search for {type_name}: ({target.centroid[0]:.1f},'
                     f'{target.centroid[1]:.1f}), {target.size:.1f} m')
            self.goto(target.goal[0], target.goal[1], math.degrees(target.facing),
                      timeout=self.get_parameter('frontier_timeout').value)
            end = time.monotonic() + self.search_dwell + 1.0
            while time.monotonic() < end:
                self.check_pause()
                if self.have_obstacle(type_name):
                    return True
                time.sleep(0.1)
            # something seen from too far to tell what it is: go and look
            if self.inspect_unknown(type_name, inspected):
                return True
        return self.have_obstacle(type_name)

    # ---------------------------------------------------------------- steps
    def do_goto(self, arg):
        if isinstance(arg, dict):
            return self.goto(*arg['pose'], timeout=float(arg.get('timeout', self.goto_timeout)))
        return self.goto(*arg)

    def do_cross(self, spec):
        type_name = spec.get('type', '')
        timeout = float(spec.get('timeout', 60.0))
        if type_name and not self.have_obstacle(type_name):
            self.log(f'looking for {type_name}')
            self.set_state(f'SEARCH:{type_name}')
            found = False
            for wp in spec.get('search_waypoints', []):
                self.goto(*wp)
                if self.have_obstacle(type_name):
                    found = True
                    break
            if not found and spec.get('search_spin', True):
                found = self.spin_search(type_name, timeout)
            if not found and spec.get('inspect_unknown', True):
                found = self.inspect_unknown(type_name)
            if not found and spec.get('explore', True):
                found = self.explore_unexplored(type_name)
            if not found and spec.get('frontiers', True):
                found = self.search_frontiers(type_name,
                                              float(spec.get('frontier_search_time', 240.0)))
            if not found and not self.have_obstacle(type_name):
                self.get_logger().error(f'no {type_name} found')
                return False
        self.set_state(f'CROSS:{type_name}')
        g = CrossObstacle.Goal()
        g.obstacle_type = type_name
        r = self.run_action(self.cross, g, 'cross_obstacle',
                            float(spec.get('cross_timeout', self.cross_timeout)))
        if r is None:
            return False
        self.log(f'cross result: {r.result.success} {r.result.message}')
        if not r.result.success and self.override.engaged:
            raise Paused()
        if not r.result.success and NEEDS_PERSON in r.result.message:
            raise NeedsOperator(r.result.message)
        return r.result.success

    # ---------------------------------------------------------------- exploration
    def plan_path(self, x, y):
        """Nav2's global plan from here to (x, y) as [(x, y)], None if there is none. A straight
        line without a planner."""
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        self.plan_why = None
        if robot is None:
            self.plan_why = 'no robot pose'
            return None
        if self.planner is None or not self.planner.wait_for_server(timeout_sec=1.0):
            return [(robot[0], robot[1]), (x, y)]
        g = ComputePathToPose.Goal()
        g.goal = make_pose_stamped(self.frame, self.get_clock().now().to_msg(), x, y, 0.0)
        g.use_start = False
        # the dog standing on a lethal costmap cell (a wall it brushed, a ghost) fails every
        # plan with "Starting point in lethal space": 549 r589 J dropped all 20 exits as
        # "no plan" with the final cell 1 m away, and on the retry 76 s later found all 20.
        # Plan from the nearest free cell then, the dog's own spot first in the path
        start = self.free_start(robot[0], robot[1])
        if start is not None:
            g.use_start = True
            g.start = make_pose_stamped(self.frame, g.goal.header.stamp, *start, robot[2])
        handle = self.wait_future(self.planner.send_goal_async(g), 5.0)
        if handle is None or not handle.accepted:
            self.plan_why = 'planner did not take the goal' if handle else 'planner no reply in 5 s'
            return None
        r = self.wait_future(handle.get_result_async(), 5.0)
        if r is None or r.status != GoalStatus.STATUS_SUCCEEDED:
            self.plan_why = ('no result in 5 s' if r is None else f'planner status {r.status}') + \
                f', goal cost {MissionRunner.cost_txt(self, x, y)}' + \
                (f', start moved to ({start[0]:.2f},{start[1]:.2f})' if start is not None else
                 f', start cost {MissionRunner.cost_txt(self, robot[0], robot[1])}')
            return None
        poses = [(p.pose.position.x, p.pose.position.y) for p in r.result.path.poses]
        if not poses:
            self.plan_why = 'empty path'

        if poses and start is not None:
            poses.insert(0, (robot[0], robot[1]))
        return poses or None

    def cost_txt(self, x, y):
        """The global costmap's cost at (x, y) for a log: a number, 'unknown' or 'off the map'."""
        m = getattr(self, 'costmap', None)
        if m is None or m.info.resolution <= 0:
            return 'no costmap'
        res, w, h = m.info.resolution, m.info.width, m.info.height
        cx = int((x - m.info.origin.position.x) / res)
        cy = int((y - m.info.origin.position.y) / res)
        if not (0 <= cx < w and 0 <= cy < h):
            return 'off the map'
        v = m.data[cy * w + cx]
        return 'unknown' if v < 0 else ('lethal' if v >= 99 else str(v))

    def free_start(self, x, y, reach=0.5):
        """None if (x, y) is not lethal on the global costmap (or there is none); else the
        nearest cell within reach m that is below inscribed cost, or None if there is none."""
        m = self.costmap
        if m is None or m.info.resolution <= 0:
            return None
        res, w, h = m.info.resolution, m.info.width, m.info.height
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        cx, cy = int((x - ox) / res), int((y - oy) / res)
        if not (0 <= cx < w and 0 <= cy < h) or m.data[cy * w + cx] < 100:
            return None
        r = int(math.ceil(reach / res))
        best = None
        for j in range(max(0, cy - r), min(h, cy + r + 1)):
            for i in range(max(0, cx - r), min(w, cx + r + 1)):
                d2 = (i - cx) ** 2 + (j - cy) ** 2
                if d2 > r * r or not (0 <= m.data[j * w + i] < 99):
                    continue
                if best is None or d2 < best[0]:
                    best = (d2, i, j)
        if best is None:
            return None
        return ox + (best[1] + 0.5) * res, oy + (best[2] + 0.5) * res

    def first_leg(self, x, y, ahead=0.8):
        """Where Nav2's plan to (x, y) is ahead m along (the goal itself without a plan): the
        way the dog sets off, which is what the camera has to see first."""
        path = self.plan_path(x, y)
        if not path:
            return x, y
        walked = 0.0
        for a, b in zip(path, path[1:]):
            walked += math.hypot(b[0] - a[0], b[1] - a[1])
            if walked >= ahead:
                return b
        return path[-1]

    def known_free(self, x, y, r=0.15):
        """Is (x, y) free floor SLAM has seen (unknown or a wall within r m is not)? True when
        there is no map yet."""
        if self.map is None:
            return True
        g = Grid.from_msg(self.map)
        i, j = g.cell(x, y)
        k = max(1, int(round(r / g.res)))
        if i - k < 0 or j - k < 0 or i + k >= g.data.shape[0] or j + k >= g.data.shape[1]:
            return False
        # unknown floor in the LiDAR's blind zone round the dog counts (FLOOR_BLIND_R)
        rb = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        return bool(seen_free(g, i, j, k, rb[:2] if rb is not None else None))

    def in_sight(self, vx, vy, x, y, near=0.3):
        """Is no wall on the SLAM map between (vx, vy) and (x, y), up to near m short of it?
        True when there is no map yet."""
        if self.map is None:
            return True
        g = Grid.from_msg(self.map)
        d = math.hypot(x - vx, y - vy)
        if d <= near:
            return True
        for u in np.arange(0.15, d - near, g.res):
            i, j = g.cell(vx + (x - vx) * u / d, vy + (y - vy) * u / d)
            if 0 <= i < g.data.shape[0] and 0 <= j < g.data.shape[1] and g.data[i, j] >= OCC_MIN:
                return False
        return True

    def look_spot(self, x, y, yaw, dists, avoid=()):
        """A free spot to look at (x, y) from, facing it: dists back along yaw first, then
        from 45 and 90 deg either side, with no wall in between. (vx, vy, facing) or None.
        Straight back along the track's entry is often behind a wall: the course's lowered
        curtain was looked at from the next cell, through the wall, and never typed (4x6c
        round 128)."""
        for da in (0.0, 0.785, -0.785, 1.571, -1.571):
            a = yaw + da
            for d0 in dists:
                cx, cy = x - d0 * math.cos(a), y - d0 * math.sin(a)
                if any(math.hypot(cx - ax, cy - ay) < 0.4 for ax, ay in avoid):
                    continue
                if getattr(self, 'bounds', None) is not None and \
                        not self.bounds.inside(cx, cy, -0.3):
                    # never look from outside the arena: 549 r550 E looked at unknown 30 from
                    # (0.9,7.3), 1.2 m past the exit wall, walked out through the final cell's
                    # gap and started a crossing outside (scorer FAIL)
                    continue
                if self.known_free(cx, cy) and self.goal_clear(cx, cy) and \
                        self.in_sight(cx, cy, x, y):
                    return cx, cy, a
        return None

    def lead_near_edge(self, o):
        """A lead within 0.3 m of an edge of its cell: what it glimpsed is as likely in the
        cell across that edge. 541's real stairs show as unknowns at (1.6,3.9), 0.2 m south of
        their cell, and the side look from (1.8,3.0) saw only the wall (r294 H)."""
        cells = getattr(self, 'cells', None)
        if cells is None:
            return False
        x, y, _ = pose_xyyaw(o.entry_pose)
        c = cells.of(x, y)
        if c is None:
            return False
        (cx, cy), _ = cell_centre(cells, c)
        b = getattr(self, 'bounds', None)
        if b is not None:
            u, v = b.local(x, y)
            cu, cv = b.local(cx, cy)
        else:
            u, v, cu, cv = x, y, cx, cy
        return max(abs(u - cu), abs(v - cv)) > 0.5 * cells.cell - 0.3

    def cell_look_spot(self, x, y, robot):
        """A look at the cell a lead at (x, y) is in from the middle of a neighbouring cell
        with an open side to it: (vx, vy, facing) nearest the dog, or None. Also the cell
        across the cell edge nearest the lead (tracks sit up to half a cell off)."""
        cells = self.cells
        c = cells.of(x, y)
        if c is None:
            return None
        (cx, cy), _ = cell_centre(cells, c)
        targets = [c]
        # the neighbour across the nearest edge
        near = min(cells.neighbours(c), default=None,
                   key=lambda n: math.hypot(cell_centre(cells, n)[0][0] - x,
                                            cell_centre(cells, n)[0][1] - y))
        if near is not None:
            targets.append(near)
        best = None
        for t in targets:
            (tx, ty), _ = cell_centre(cells, t)
            for n in cells.neighbours(t):
                if n in targets:
                    continue
                (nx, ny), _ = cell_centre(cells, n)
                if not (self.known_free(nx, ny) and self.goal_clear(nx, ny) and
                        self.in_sight(nx, ny, tx, ty)):
                    continue
                d = math.hypot(nx - robot[0], ny - robot[1])
                if best is None or d < best[0]:
                    best = (d, nx, ny, math.atan2(ty - ny, tx - nx))
        if best is None and near is not None:
            # no seen neighbour: the cell beside the one across the edge that SLAM has never
            # seen at all. 541's stairs cell (1,4) has walls on three sides; its open side
            # faces (0,4), unseen until the dog stands there, and every look came from behind
            # the wall below (r296-r297, 9 runs). Nav2 plans through unknown space
            (tx, ty), _ = cell_centre(cells, near)
            for n in cells.neighbours(near):
                if n in targets:
                    continue
                (nx, ny), _ = cell_centre(cells, n)
                if self.map_unknown(nx, ny):
                    d = math.hypot(nx - robot[0], ny - robot[1])
                    if best is None or d < best[0]:
                        best = (d, nx, ny, math.atan2(ty - ny, tx - nx))
        return best[1:] if best is not None else None

    def map_unknown(self, x, y, r=0.2):
        """Has SLAM seen nothing at all within r m of (x, y)? False when there is no map."""
        if self.map is None:
            return False
        g = Grid.from_msg(self.map)
        i, j = g.cell(x, y)
        k = max(1, int(round(r / g.res)))
        if i - k < 0 or j - k < 0 or i + k >= g.data.shape[0] or j + k >= g.data.shape[1]:
            return False
        return bool(np.all(g.data[i - k:i + k + 1, j - k:j + k + 1] < 0))

    def goal_clear(self, x, y):
        """Is the global costmap free round (x, y)? True when there is no costmap yet."""
        m = self.costmap
        if m is None or m.info.resolution <= 0:
            return True
        res, w, h = m.info.resolution, m.info.width, m.info.height
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        r = int(math.ceil(self.get_parameter('goal_clear_radius').value / res))
        cx, cy = int((x - ox) / res), int((y - oy) / res)
        limit = self.get_parameter('goal_max_cost').value
        for j in range(max(0, cy - r), min(h, cy + r + 1)):
            for i in range(max(0, cx - r), min(w, cx + r + 1)):
                if (i - cx) ** 2 + (j - cy) ** 2 > r * r:
                    continue
                if m.data[j * w + i] > limit:
                    return False
        return True

    def plan_length(self, x, y, bounds=None):
        """Length of the plan to (x, y), or None if there is none (or it leaves the arena)."""
        poses = self.plan_path(x, y)
        if poses is None:
            return None
        if bounds is not None and not path_inside(poses, bounds):
            return None
        return path_length(poses)

    def cross_time(self, otype=None):
        """Timeout for one crossing: cross_timeout, or on the clock at most
        clock_cross_max s and never past the time kept back for the walk out (round 2: one
        cell's Nav2 retries ate the last 200 s of challenge course 4). The stairs and the
        curtain get the full clock_cross_max while the clock has it: every way out climbs the
        stairs, and 30 s cut both stairs tries in square-up 1-2 cm off (4x6b round 67 seed 504)."""
        left = self.time_left()
        if left is None:
            return self.cross_timeout
        cap = self.get_parameter('clock_cross_max').value
        if otype == 'curtain':
            # +20 s: its line-up and VLM check take 40-50 s before the walk through, and 60 s
            # fired just as the check said yes (548 r269 I, a second 30 s try after)
            cap += 20.0
        if BOX_TILES and (otype == 'curtain' or str(otype or '').startswith('terrain')):
            # a box tile: the real dog took up to 46 s to climb onto the troughs box (teleop,
            # 22 Nov), ~68 s for the whole crossing at 0.10 m/s; 60 s cut it short
            cap += 60.0
        if otype in ('stairs', 'curtain'):
            return max(30.0, min(self.cross_timeout, cap, left - 5.0))
        keep = self.exit_reserve(self._clock_state) if self.exits else 0.0
        return max(30.0, min(self.cross_timeout, cap, left - keep))

    def time_left(self):
        """Seconds left of the mission's time limit, or None without one."""
        if not self.time_limit or self.mission_t0 is None:
            return None
        t0s, now_s = getattr(self, 'mission_t0_sim', None), self.sim_now()
        if t0s is not None and now_s is not None:
            # sim time in the sim: a loaded worker (E tr374 t1, load 6.2) ran the wall clock
            # ahead of sim time, "time up" at 458 s of a 720 s run
            return float(self.time_limit) - (now_s - t0s)
        return float(self.time_limit) - (time.monotonic() - self.mission_t0)

    def sim_now(self):
        """Sim time in seconds when use_sim_time is set and the clock runs, else None (the
        real dog: wall time)."""
        try:
            if not self.get_parameter('use_sim_time').value:
                return None
            ns = self.get_clock().now().nanoseconds
        except Exception:
            return None
        return ns * 1e-9 if ns > 0 else None

    def exit_due(self, state):
        """A reason to cut an explore leg short when it is time to head for a seen exit,
        else None (4x6b round 61 seed 504: a 60 s frontier leg, then "11 s left, 103 s
        needed")."""
        left = self.time_left()
        if left is None or not self.exits or getattr(self, 'reexplore_exits', None) is not None:
            return None
        # not a walk into a far-row cell (the exit row): 550 r488 A walked (4,3) -> (5,3), the
        # final cell, with 110 s left; five cuts in 5 s counted as tries and marked it blocked
        # (notes/sim_worker/exit_550.md)
        cm = getattr(self, 'cells', None)
        tgt = getattr(self, 'cw_target', None)
        if cm is not None and tgt is not None and self.far_wall_only() and \
                time.monotonic() - getattr(self, 'cw_target_t', -1e9) < 40.0:
            top = max((cm.ahead((i, j)) for i in range(cm.ni) for j in range(cm.nj)),
                      default=0)
            if cm.ahead(tgt) >= top:
                return None
        # the reserve the explore loop last planned: no planner call from inside a goal wait
        if 'reserve' in state and left < state['reserve'] + 30.0:
            if not self.done_type('stairs') and not self.stairs_to_do(state) and \
                    not self.exit_gap_seen():
                # nothing to head for: the explore loop explores on anyway, so cutting legs
                # only turned 518 round between frontiers 18-37 s at a time (round 141)
                return None
            if not self.done_type('stairs') and left > 45.0 and \
                    not getattr(self, '_planned_gap', (0.0, True))[1]:
                # the explore loop found no Nav2 plan out through a seen gap and explores on
                # (last check, no planner call from here): 548's legs were cut 4 times for
                # an exit it wasn't taking (r220)
                return None
            if self.stairs_to_do(state) and left > 45.0:
                # exit and stairs seen, over 45 s left: the explore loop goes for the stairs
                # (caven 2026-11-14), so don't cut its legs. 548 was cut twice on its way
                # (r221 E)
                return None
            if self.stairs_to_do(state) and not self.exit_gap_seen():
                # the explore loop is crossing the stairs first (no gap seen, caven
                # 2026-11-12): cutting its legs for an exit it won't take stopped 548's walks
                # three times (r189)
                return None
            if self.done_type('stairs') and not self.exit_gap_seen() and left > 40.0:
                # stairs crossed, no gap seen: the explore loop looks along the outline
                # first (r191 548)
                return None
            return 'time to head for the exit'
        return None

    def stairs_fallback(self, robot, state):
        """The confirmed stairs that stairs_to_do counts but the target list dropped (entry
        just outside the outline, a filter): a gateway target straight from the track. 548
        r228 E said "stairs first" three times with its stairs 0.8 m away and walked to
        frontiers instead, the stairs never tried."""
        out = []
        gave = getattr(self, 'gave_up', set())
        standoff = self.get_parameter('gateway_standoff').value
        for o in (self.obstacles.obstacles if self.obstacles else []):
            if o.type != 'stairs' or not o.confirmed or o.crossed or \
                    o.id in state['blocked'] or o.id in gave or o.id in state['crossed'] or \
                    not self.track_in_course(o):
                continue
            x, y, yaw = pose_xyyaw(o.entry_pose)
            sx, sy = x - standoff * math.cos(yaw), y - standoff * math.sin(yaw)
            out.append((math.hypot(sx - robot[0], sy - robot[1]), 'gateway', (o, sx, sy)))
        if out:
            out.sort(key=lambda t: t[0])
            o = out[0][2][0]
            self.get_logger().info(f'explore: stairs {o.id} not in the target list: going for '
                                   'it anyway (stairs first)', throttle_duration_sec=20.0)
        return out

    def stairs_to_do(self, state):
        """A confirmed stairs track, not crossed, not given up on: the must-do the way out
        usually climbs."""
        if self.done_type('stairs') or self.obstacles is None:
            return False
        gave = getattr(self, 'gave_up', set())
        cells = getattr(self, 'cells', None)

        def far_enough(o):
            # not in the start row or the next: the stairs sit near the end. 541 r344 F b
            # went "stairs first, whatever the time" for a stairs track at (1.6,0.4) by the
            # start with the curtain never crossed, stalled on it and ran out
            if cells is None:
                return True
            # (no "not in the first two rows" any more, caven 2026-11-21: the stairs can be
            # anywhere; curtain first is what orders them)
            # and past the curtain once it is crossed: 547 r349 J a took a trough at
            # (3.6,2.2), beside the curtain row, for "stairs first, whatever the time", 90 s
            if self.done_curtain():
                return self.past_curtain(o)
            # the curtain not crossed yet, and the track further along the course than a seen
            # curtain: the curtain is the way there. 556 r488 B: hurdles at (2.7,3.0), behind
            # curtain 5, typed stairs; "stairs first" from 197 s chased it with 6 pre-stage
            # failures and the curtain was never crossed
            a = cells.along(*pose_xyyaw(o.entry_pose)[:2])
            for c in self.obstacles.obstacles:
                if c.type != 'curtain' or c.crossed or not c.confirmed:
                    continue
                ac = cells.along(*pose_xyyaw(c.entry_pose)[:2])
                if a is not None and ac is not None and a > ac + 0.3:
                    return False
            return True
        # seen 5+ times: 546 r464 D went "whatever the time" at 224 s for track 33, typed
        # stairs on 1 vote of 4 (later terrain_triangles, 17 votes), 55 s on a false stairs
        # and typed stairs on a fair share of its votes: 556 r486 B crossed track 48, triangles
        # typed stairs on 5 of 79 votes (62 unknown), "whatever the time" from 238 s to the end
        return any(o.type == 'stairs' and o.confirmed and not o.crossed and
                   int(getattr(o, 'observations', 5)) >= 5 and
                   not 0.0 < float(getattr(o, 'type_share', 0.0)) < 0.2 and
                   o.id not in state['blocked'] and o.id not in gave and
                   o.id not in state['crossed'] and self.track_in_course(o) and far_enough(o)
                   and not self.platform_edge(o)
                   for o in self.obstacles.obstacles)

    def track_in_course(self, o, margin=0.3):
        """The track's entry is inside the outer wall (within margin m): 548 r261 F went
        "stairs first" for a stairs track at (4.65,3.4), 0.6 m outside the 4.08 m east wall."""
        if self.bounds is None:
            return True
        x, y, _ = pose_xyyaw(o.entry_pose)
        return self.bounds.inside(x, y, -margin) and not self.stairs_in_wall(o) and \
            not self.tile_in_wall(o)

    def tile_in_wall(self, o):
        """A shallow 'tile' (under 0.35 m deep) facing into the outer wall with its far face
        at the outline: the wall's own face, not a tile (no real tile fits there; one crossed
        toward a wall starts ~1 m off it). H tr574 t2: 'route: crossing terrain_triangles 17'
        at trial 2's west wall in the final cell, two wall hits, ~230 s lost; same track in
        H539, K562, H571, L557."""
        b = getattr(self, 'bounds', None)
        if b is None or o.type in ('stairs', 'curtain') or o.depth >= 0.35:
            return False
        x, y, yaw = pose_xyyaw(o.entry_pose)
        if b.inside(x, y, 0.6):
            return False
        ux, uy = b.outward(x, y)
        if math.cos(yaw) * ux + math.sin(yaw) * uy <= 0.7:
            return False
        fx, fy = x + math.cos(yaw) * o.depth, y + math.sin(yaw) * o.depth
        return not b.inside(fx, fy, 0.15)

    def stairs_in_wall(self, o, bounds=None):
        """A stairs track at the outer wall that climbs into it: the wall's 10 cm base read as a
        step. 540 r288 A crossed "stairs 7" at (0.06,2.31), yaw -179, depth 0.09 m, for its last
        66 s (two tries, Nav2 never got near the line-up spot) with the real stairs 2 m away.
        0.6 m, not 0.25: no stairs fit between an entry 0.48 m from the wall and the wall (542
        r356/r358 I: "stairs 4" at (0.48,2.67) yaw 160, the platform edge by the west wall, went
        "stairs next" after the curtain three times, its line-up spot never reached, 50-95 s)."""
        b = bounds or getattr(self, 'bounds', None)
        if b is None or o.type != 'stairs':
            return False
        x, y, yaw = pose_xyyaw(o.entry_pose)
        if b.inside(x, y, 0.6):
            return False
        ux, uy = b.outward(x, y)
        # more than 45 deg into it, not 60: 552 r437 F a ruled out the real flight (entry
        # (2.8,5.61) yaw 180, along the north wall) seen first as "stairs? 28" at (2.48,6.01)
        # yaw 145-150 from the side, and found no other stairs
        return math.cos(yaw) * ux + math.sin(yaw) * uy > 0.7

    def near_exit_reserve(self, robot, reserve):
        """The reserve, or less beside a seen way out: within 2.5 m of one, 1.5x the straight
        line at exit_speed + 30 s. r313 C: 543 and 544 headed out with 140 s left ("112 s
        needed") and stood in the final cell 10-18 s later, missions 0-1 of 5 (caven
        2026-11-15: give the rooms near the exit a chance)."""
        d = min((math.hypot(x - robot[0], y - robot[1]) for x, y in self.exits), default=None)
        # 3.5 m, not 2.5: 549 r364 A, stairs crossed 2 cells from the exit, read the full
        # reserve, headed out with 138 s left and 0/9 scans and stopped in the final cell 11 s
        # later (the exit points lie past the outline, ~2.6 m off from there)
        if d is None or d > 3.5:
            return reserve
        return min(reserve, 1.5 * d / self.exit_walk_speed() + 30.0)

    def exit_reserve(self, state):
        """Seconds to keep back for the walk out: the plan to the nearest exit seen so far at
        exit_speed, plus exit_margin. Re-planned every 10 s. 0 while no exit is known (the
        exit has to be found first)."""
        now = time.monotonic()
        if not self.exits:
            return 0.0
        if now - state.get('reserve_t', -1e9) < 10.0:
            return state['reserve']
        here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or self.start_pose
        # the 4 nearest the dog, not the first 4 seen: 542 r359 H (both runs) read "100 s
        # needed" off exits seen early on the far side, headed out with 96 s left and stood in
        # the final cell 9-15 s later, 0/9 objectives
        near = sorted(self.exits, key=lambda e: math.hypot(e[0] - here[0], e[1] - here[1]))[:4]
        plans = [p for p in (self.plan_path(x, y) for x, y in near) if p is not None]
        # the ways out through a gap whose floor the LiDAR has seen, when there are any: t1
        # D 619 and B 603 (d11c976) read "132 s needed" off false ways out by the start (wall
        # never seen, refused by the exit step), headed out with 44 and 16 s left and walked
        # away from the real exit, one cell from the dog in 619
        if plans and self.map is not None and self.bounds is not None:
            grid = Grid.from_msg(self.map)
            seen = [p for p in plans if crosses_through_gap(p, self.bounds, grid)]
            plans = seen or plans
        lens = [path_length(p) for p in plans]
        speed = self.exit_walk_speed()
        # without a plan: 1.5x the straight line from where the dog is now. From the start it
        # read 86 s for a 20 s walk from row 5 (4x6c round 103 seed 516)
        L = min(lens) if lens else min(math.hypot(x - here[0], y - here[1])
                                       for x, y in near) * 1.5
        walk = L / speed
        cells = getattr(self, 'cells', None)
        if self.get_parameter('exit_by_cells').value and cells is not None:
            # on by default (caven 2026-11-22): the walk out priced per cell as the planner
            # prices a visited cell, when that is slower than the walk speed says. Centre to
            # centre with a turn per cell, sets r641-642 headed out with "29 s left, 31 s
            # needed" and timed out on 14-cell exits
            per = max(1.0, float(self.get_parameter('cell_new_s').value) -
                      float(self.get_parameter('cell_stop_s').value or 0.0))
            walk = max(walk, math.ceil(L / cells.cell) * per)
        if BOX_TILES and self.obstacles is not None:
            # box tiles on the way out cost a step-up crossing each (real climbs 11-46 s, 22
            # Nov), not a walk: D 714c / 710d / 712d crossed the real stairs and timed out on
            # the exit wall short of the final cell, "18 s left, 36 s needed". 15 s per tile
            # near the route (the plan, else the straight line), at most 3
            if lens:
                pts = [(q[0], q[1]) for q in plans[lens.index(min(lens))]]
            else:
                ex, ey = min(near, key=lambda e: math.hypot(e[0] - here[0], e[1] - here[1]))
                pts = [(here[0] + k / 10.0 * (ex - here[0]), here[1] + k / 10.0 * (ey - here[1]))
                       for k in range(11)]
            tiles = set()
            mids = []
            for t in self.obstacles.obstacles:
                if str(t.type).startswith('terrain') or t.type == 'course_step':
                    tx, ty, tyaw = pose_xyyaw(t.entry_pose)
                    h = max(t.depth, 0.3) / 2
                    mids.append((t.id, tx + h * math.cos(tyaw), ty + h * math.sin(tyaw)))
            for x, y in pts[::4] + pts[-1:]:
                for tid, mx, my in mids:
                    if math.hypot(mx - x, my - y) < 0.6:
                        tiles.add(tid)
            walk += 15.0 * min(len(tiles), 3)
        state['reserve'] = walk + self.get_parameter('exit_margin').value
        state['reserve_planned'] = bool(lens)
        state['reserve_t'] = now
        return state['reserve']

    def on_obstacles(self, m):
        self.obstacles = m
        seen = self.__dict__.setdefault('track_seen', {})
        now = time.monotonic()
        cws_ = getattr(self, 'curtain_was_stairs', set())
        for o in m.obstacles:
            seen.setdefault(o.id, now)
            if o.id in cws_ and o.type != 'stairs':
                o.type = 'stairs'       # a "curtain" that did not give way (H tr1457)
            if o.id == getattr(self, 'stairs_credit_id', None):
                # walked over as the stairs (the climb credit): the stairs, crossed. D tr1645 t2
                # crossed terrain_cell 16 again 9 s after its credit, in rug_general (scorer:
                # stairs not in the stairs gait)
                o.type = 'stairs'
                o.crossed = True
            if MissionRunner.tall_stairs(o) and o.type != 'stairs':
                # caven 26 Nov card "Yes" (b7ced1c): 0.75 m+ tall with a first step of 25 cm
                # or less on a 0.6-1.0 m face is the stairs, whatever the votes. Real dog 26 Nov
                # full7: the stairs typed terrain_triangles 33 (h 0.87, step 0.24, w 0.87),
                # never crossed. No tile stands 0.75 m tall
                lg_ = self.__dict__.setdefault('tall_stairs_logged', set())
                if o.id not in lg_:
                    lg_.add(o.id)
                    self.get_logger().info(f'{o.type} {o.id} is {TALL_STAIRS_H:.2f} m+ tall with a '
                                           f'{o.entry_step_height:.2f} m first step: the stairs')
                o.type = 'stairs'
        try:
            MissionRunner.mark_stairs_curtains(self, m.obstacles)
        except Exception as e:          # never let this break the subscription
            self.get_logger().warn(f'stairs curtains: {e}', throttle_duration_sec=30.0)
        # note stairs glimpses on every update, not only when the explore step plans: 511's
        # three on-target tracks lived 6 s while it walked to a terrain cell and were gone by
        # the next plan (round 167). (On the full list: the furniture filter below spares them)
        try:
            self.stairs_hints(None)
        except Exception as e:          # never let the hint memory break the subscription
            self.get_logger().warn(f'stairs_hints: {e!r}')

    @staticmethod
    def tall_stairs(o):
        """0.75 m+ tall (to RAIL_MAX), first step 0.25 m or less, face 0.6-1.0 m, a tile-like
        or untyped track: the stairs (caven 26 Nov, b7ced1c)."""
        from .obstacle_types import RAIL_MAX
        ty_ = str(getattr(o, 'type', ''))
        if not (ty_ in ('course_step', 'unknown', 'stairs?') or ty_.startswith('terrain')):
            return False
        h = float(getattr(o, 'max_height', 0.0) or 0.0)
        st = float(getattr(o, 'entry_step_height', 0.0) or 0.0)
        w = float(getattr(o, 'face_width', 0.0) or 0.0)
        # (a first step of 0.10 m+: the real stairs read 0.13-0.24; E tr1263 t2's phantom
        # terrain_cell 16 past the curtain read 0.06)
        # (0.70, was 0.75: real dog full8, the stairs as terrain_triangles 44 h 0.74; they read
        # 0.74-0.87 across runs. STAIRS_CHECK still confirms at the line-up)
        # (d 0.10+: G tr1623 t2 took the (3,0)/(3,1) wall face, d 0.06-0.07 h 0.63-0.79, as
        # the stairs, ~200 s and 5 collisions)
        return TALL_STAIRS_H <= h <= RAIL_MAX and TALL_STAIRS_STEP_MIN <= st <= 0.25 and \
            0.6 <= w <= 1.0 and float(getattr(o, 'depth', 0.0) or 0.0) >= 0.10

    def stairs_hints(self, state):
        """Stairs glimpsed once and lost: unconfirmed tracks typed stairs, or unknown with a
        stairs-high first step and top, kept after the detector drops them, so the dog goes
        and looks from in front once. The stairs sit in a walled cell and show only from its
        open side; 511's "stairs?" (0.18 m off the real ones) lived one cloud and the stairs
        were never seen again, the same on 514 with an "unknown?" (4x6b_boards rounds 147-148).
        Returns the remembered ones the detector no longer reports."""
        with self._hint_lock:
            return self._stairs_hints()

    def _stairs_hints(self):
        if self.done_type('stairs') or self.obstacles is None:
            return []
        # kept on the runner, not the explore step's state: each "exploring again" after a
        # failed exit started afresh and looked at the same two blocks cells 5 times (516 r151)
        keep = self.__dict__.setdefault('hints', {})
        ids = self.__dict__.setdefault('hint_ids', set())
        now = {o.id: o for o in self.obstacles.obstacles}
        known = [pose_xyyaw(o.entry_pose)[:2] for o in now.values()
                 if o.confirmed and o.type not in ('unknown', 'stairs')]
        # tracks ever typed stairs: 546 r273 D's real stairs read "stairs" 5 times, then
        # "unknown" 64 times, and "stairs next" went to another unknown first
        ever = self.__dict__.setdefault('ever_stairs', set())
        # (3 sightings+: L tr937 t1's track 6, the triangles box, read 'stairs?' on its first
        # frame only, and 'back over crossed terrain_cell 6' then refused the way off the box x4)
        ever.update(i for i, o in now.items()
                    if o.type == 'stairs' and int(getattr(o, 'observations', 0) or 0) >= 3)
        for o in now.values():
            if o.crossed or o.id in keep or (o.confirmed and o.type != 'unknown'):
                continue
            # a confirmed "unknown" too: 514's stairs stayed one, 67 views 0.2 m off the real
            # ones, never tried (4x6b_boards round 149)
            stairsy = (o.type == 'stairs' and not o.confirmed) or (
                o.type == 'unknown' and (o.id in ever or
                                         (o.entry_step_height >= 0.12 and o.max_height >= 0.18)))
            if not stairsy or not self.stairs_shaped(o):
                continue
            x, y, _ = pose_xyyaw(o.entry_pose)
            seen_xy = self.__dict__.setdefault('hint_xy', [])
            b = getattr(self, 'bounds', None)
            if b is not None and not b.inside(x, y, 0.1):
                continue              # outside the outer wall (course r152: x 4.1)
            if near_any((x, y), known, 0.6) or near_any((x, y), seen_xy, 0.5):
                continue
            seen_xy.append((x, y))
            keep[o.id] = o
            ids.add(o.id)
            self.__dict__.setdefault('hint_t', {})[o.id] = time.monotonic()
            self.log(f'explore: remembering {o.type}? {o.id} at ({x:.1f},{y:.1f}) as maybe the '
                     'stairs: will look from in front')
        if len(keep) > 6:
            for k in list(keep)[:-6]:
                keep.pop(k)
        return [h for k, h in keep.items() if k not in now]

    def explore_targets(self, bounds, spec, robot, state):
        """All candidate targets: [(cost_estimate, kind, data)] (see explore.py)."""
        out = []
        cross_ok = spec.get('cross', True)
        gw_bonus = float(spec.get('gateway_bonus', self.get_parameter('gateway_bonus').value))
        in_bonus = self.get_parameter('inspect_bonus').value
        standoff = self.get_parameter('gateway_standoff').value
        musts_done = self.done_type('stairs') and self.done_curtain()
        # where the stairs were: the way out is past them on these courses (stairs near the end)
        stairs_xy = [pose_xyyaw(t.entry_pose)[:2] for t in
                     (self.obstacles.obstacles if self.obstacles else [])
                     if t.type == 'stairs' and t.crossed] if musts_done else []
        room_c_ = set()
        if getattr(self, 'cells', None) is not None:
            room_c_ = set(self.room_cells())
            src_ = {c: 'scene/LiDAR room' for c in room_c_}
            for k_, it_ in list((getattr(self, 'items', None) or {}).items()):
                # (a scanned room's cell, wherever in it the room item sits)
                if str(it_.get('type', '')).startswith('room_') and k_ in self.scanned:
                    c_ = self.cells.of(it_['x'], it_['y'])
                    # (a dead end only: a panel on a wall line can fall in the cell beside)
                    if c_ is not None and c_ not in self.cells.first and sum(
                            1 for m_ in self.cells.neighbours(c_)
                            if self.edge_seen_open(c_, m_)) < 2:
                        room_c_.add(c_)
                        src_.setdefault(c_, f'scanned {it_["type"]} at ({it_["x"]:.1f},'
                                            f'{it_["y"]:.1f})')
            # never the stairs' cell: the stairs are not in a room. L tr1299 t2: Room-4's poster
            # beside the stairs made their cell a room and the stairs body was dropped (also
            # J tr1174)
            for t_ in (self.obstacles.obstacles if self.obstacles else []):
                h_t = float(getattr(t_, 'max_height', 0.0) or 0.0)
                # (an unconfirmed 'stairs?' too: K tr1387, '2:stairs? ... h 0.73' in (2,2), the
                # cell made a room)
                if (getattr(t_, 'confirmed', False) or str(t_.type).startswith('stairs')) and \
                        t_.type not in ('curtain', 'curtain?') and (
                        # (a stairs track 0.55 m+ tall, or crossed / camera-checked: E tr1570,
                        # 'stairs?' 8 h 0.35 x2 in the electrical room dropped the room)
                        (str(t_.type).startswith('stairs') and
                         (h_t >= 0.55 or MissionRunner.stairs_sized(self, t_))) or
                        MissionRunner.tall_stairs(t_) or
                        # (untyped ones 0.70 m+ only: E tr1447, the triangles at the medical
                        # room's edge read h 0.61 w 0.95, "(2,2) not a room")
                        (h_t >= 0.70 and self.stairs_shaped_crossing(t_)) or
                        # (or any track 0.70-0.95 m tall and 0.5 m+ deep: J real_711 R144, the
                        # stairs seen as triangles 7 / 20, their cells (3,2)/(4,2) made rooms)
                        (0.70 <= h_t <= 0.95 and float(getattr(t_, 'depth', 0.0) or 0.0) >= 0.5
                         and float(getattr(t_, 'face_width', 0.0) or 0.0) <= 1.2)):
                    # (a stairs-wide face only: K tr1425, terrain_triangles 21 w 2.18 h 0.67 in
                    # the kitchen (0,0), "not a room")
                    tx_, ty_, tyaw_ = pose_xyyaw(t_.entry_pose)
                    for d_ in (0.0, 0.5):
                        sc_ = self.cells.of(tx_ + d_ * math.cos(tyaw_), ty_ + d_ * math.sin(tyaw_))
                        # sticky: once seen, the stairs' cell stays out of the rooms
                        # (L tr1307: the track was dropped later and the cell became a room)
                        self.__dict__.setdefault('stairs_cells_seen', {}).setdefault(
                            sc_, f'{t_.type} {t_.id}')
            for sc_, w_ in getattr(self, 'stairs_cells_seen', {}).items():
                if sc_ in room_c_:
                    room_c_.discard(sc_)
                    src_[sc_] = f'not a room: {w_} (stairs) there'
            # (kept for the square-on walk into a cell: E tr1569 t1, the workshop (0, 2) a room
            # here by its scan, not in room_cells(), "stuck here twice: into cell (0, 2)
            # square on", tipped in its opening)
            self.explore_room_cells = set(room_c_)
            lg_r = self.__dict__.setdefault('room_c_logged', {})
            for c_, w_ in src_.items():
                if lg_r.get(c_) != w_:
                    lg_r[c_] = w_
                    self.log(f'explore: cell {c_} ' + (w_ if w_.startswith('not a room') else
                                                        f'is a room cell ({w_})'))
        for o in (self.obstacles.obstacles if self.obstacles else []) + \
                self.stairs_hints(state):
            if o.crossed or o.id in state['blocked'] or o.id in state['crossed'] or \
                    self.passed_over_any(o) or MissionRunner.stairs_too_tall(self, o) or \
                    (o.type in ('curtain', 'curtain?') and
                     o.id in getattr(self, 'stairs_curtain_ids', ())):
                continue
            x, y, yaw = pose_xyyaw(o.entry_pose)
            if not bounds.inside(x, y, -0.2):
                continue
            if room_c_ and o.type not in ('stairs', 'curtain') and not (
                    not self.done_type('stairs') and
                    float(getattr(o, 'max_height', 0.0) or 0.0) >= 0.40) and (
                    self.cells.of(x + 0.5 * math.cos(yaw), y + 0.5 * math.sin(yaw)) in room_c_):
                # never into a room (caven 21 Nov): a track whose crossing ends in a room cell
                # is the room's contents (not one 0.40 m+ tall with the stairs not done: J tr1174
                # t2, the real stairs' tracks beside Room-4's cell all dropped). H tr1131 t2: triangles 19 {unknown 76, triangles 26}
                # in the scanned bathroom, crossed into it, boxed in to the end
                lg_ = self.__dict__.setdefault('room_track_logged', set())
                if o.id not in lg_:
                    lg_.add(o.id)
                    self.log(f'explore: {o.type} {o.id} crosses into room cell '
                             f'{self.cells.of(x + 0.5 * math.cos(yaw), y + 0.5 * math.sin(yaw))}: '
                             'not a crossing')
                continue
            if o.type == 'unknown' and not bounds.inside(x, y, 0.2):   # 549 r210: (1.05,0.14)
                # an unknown on the outer wall line is the wall: 549 looked at unknown 6 at
                # (0.65,-0.07) three times from the start and never left it (r202)
                continue
            cells_ = getattr(self, 'cells', None)
            if cells_ is not None and (o.type == 'unknown' or
                                       (o.type == 'stairs' and not o.confirmed)):
                # leads in a cell already stood in and looked at twice: dropped (caven
                # 2026-11-15, set 17 541: "stairs?"/"unknown?" leads round the logs cell at
                # (2.4,3.4) looked at from 235 s to the end, the west column never tried)
                lxy = self.__dict__.setdefault('lead_xy', {})
                lxy[o.id] = (x, y)
                lc_ = cells_.of(x, y)
                if lc_ is not None and lc_ in cells_.first and self.done_curtain() and \
                        not self.done_type('stairs'):
                    lf_ = getattr(self, 'look_fail', {})
                    tried = sum(1 for i, (ax, ay) in lxy.items() if i != o.id and
                                cells_.of(ax, ay) == lc_ and
                                (i in state.get('inspected', ()) or lf_.get(i)))
                    tried += len(lf_.get(o.id, []))
                    if tried >= 2:
                        if o.id not in self.__dict__.setdefault('lead_cell_dropped', set()):
                            self.lead_cell_dropped.add(o.id)
                            self.log(f'explore: {o.type}? {o.id}: cell {lc_} visited and '
                                     f'{tried} leads there looked at already: dropped')
                        continue
            fx = state.setdefault('fail_at', {}).get(o.id)
            if fx is not None and o.type not in MUST_BONUS and self.same_cell(robot, fx):
                # failed from here already and not a must-do: not a target until the dog is
                # somewhere else. With nothing else left it tried two unknowns from the same
                # spot for the last minute instead of heading out (4x6b round 81 seed 506)
                continue
            if o.type in ('curtain', 'curtain?') and self.curtain_in_tile(o) is not None:
                ins_ = self.__dict__.setdefault('curtain_tile_skips', set())
                if o.id not in ins_:
                    ins_.add(o.id)
                    t_ = self.curtain_in_tile(o)
                    self.log(f'explore: {o.type} {o.id} lies inside {t_.type} {t_.id}: not a '
                             'curtain lead')
                continue
            if o.type in ('curtain', 'curtain?') and (
                    (not bounds.inside(x, y, 0.15) and
                     abs(math.cos(yaw) * bounds.outward(x, y)[0] +
                         math.sin(yaw) * bounds.outward(x, y)[1]) > 0.5) or
                    # or crossed into the outer wall: 552 r438 F a, curtain 5 at (0.49,0.39)
                    # yaw -158 (1 curtain vote) in the start corner, "nowhere else to go",
                    # 160 s of crossing tries that never got to the curtain check. Only when
                    # it heads at the wall: 550 r456 A's real curtain (edge column, crossed
                    # along the wall) tracked at (4.00,2.24) yaw 76, its far side 0.1 m out,
                    # was dropped and never tried
                    # (not a confirmed curtain seen 10+ times, its middle 0.4 m+ in: K tr1534/
                    # 1548, the real trial-1 curtain at (0.7,3.4) dropped by its yaw, never
                    # crossed)
                    (not (getattr(o, 'confirmed', False) and
                          int(getattr(o, 'observations', 0) or 0) >= 10 and
                          bounds.inside(x, y, 0.4)) and
                     not bounds.inside(*self.far_side(o, 0.8), 0.0) and
                     abs(math.cos(yaw) * bounds.outward(*self.far_side(o, 0.8))[0] +
                         math.sin(yaw) * bounds.outward(*self.far_side(o, 0.8))[1]) > 0.4)):
                # (crossed along the wall, it's a curtain in an edge column seen at one end:
                # 548's real curtain tracked at (3.9,2.1), 0.1 m from the wall (r203))
                # a curtain hangs between two cells, never in the outer wall: a panel on the
                # side wall read as one cost 510 105 s and a collision, with the real one
                # tracked (4x6b_boards round 141). 0.15 m, not 0.3: a curtain in an edge
                # column has its middle ~0.5 m from the wall, and 548's (41 votes, 0.2 m off
                # in a start-relative frame) fell 0.29 m in and was never tried (r178)
                skipped = self.__dict__.setdefault('curtain_wall_skips', set())
                if o.id not in skipped:
                    skipped.add(o.id)
                    self.log(f'explore: curtain {o.id} at ({x:.1f},{y:.1f}) is in the outer '
                             'wall: not a curtain to cross')
                continue
            if o.type not in ('curtain', 'stairs', 'unknown') and \
                    o.id not in getattr(self, 'curtain_suspects', set()) and \
                    not bounds.inside(*self.far_side(o, 0.5, grid=BOX_TILES), 0.0):
                # a cell crossed out of the course: the outer wall's foot. 558 r448 B
                # "crossed" terrain_cell 16 at (1.74,0.05) yaw -91 south into the wall, three
                # attempts stalled at 0.13-0.17 m, 75 s and most of 4 collisions
                skipped = self.__dict__.setdefault('cell_wall_skips', set())
                if o.id not in skipped:
                    skipped.add(o.id)
                    self.log(f'explore: {o.type} {o.id} at ({x:.1f},{y:.1f}) crosses into the '
                             'outer wall: not a cell to cross')
                ws_looks = self.__dict__.setdefault('wall_stairs_looks', {})
                if float(getattr(o, 'max_height', 0.0)) >= 0.5 and \
                        not self.done_type('stairs') and not self.stairs_seen() and \
                        ws_looks.get(o.id, 0) < 2:
                    # tall against the outer wall with no stairs found: maybe the stairs,
                    # mistyped and fitted into the wall. A look along the wall from one grid
                    # side, then the other. E tr346/tr374 t2: the trial-2 stairs (against the
                    # y 5.1 wall) dropped this way as triangles 15/18, never tracked as stairs
                    nx_, ny_ = bounds.outward(x, y)
                    a_w = math.atan2(ny_, nx_) + (math.pi / 2 if ws_looks.get(o.id, 0) == 0
                                                  else -math.pi / 2)
                    spot = self.look_spot(x, y, a_w, (1.4, 1.2, 0.9),
                                          getattr(self, 'look_fail', {}).get(o.id, []))
                    if spot is None:
                        a_w += math.pi
                        spot = self.look_spot(x, y, a_w, (1.4, 1.2, 0.9),
                                              getattr(self, 'look_fail', {}).get(o.id, []))
                    if spot is not None:
                        if o.id not in self.__dict__.setdefault('wall_stairs_ids', set()):
                            self.wall_stairs_ids.add(o.id)
                            self.log(f'explore: {o.type} {o.id} (h {o.max_height:.2f}) by the '
                                     'outer wall: maybe the stairs, a look along the wall')
                        vx, vy, fy = spot
                        out.append((math.hypot(vx - robot[0], vy - robot[1]) - in_bonus - 1.0,
                                    'inspect', (o, vx, vy, fy)))
                if float(getattr(o, 'max_height', 0.0)) < 0.30:
                    # (a wall's foot: no walk stops for it. 0.30 m+ tall stays a walk guard,
                    # only not a crossing target: E tr346 t2's triangles 18 at (2.1,5.0) "crosses
                    # into the outer wall" was the trial-2 stairs, then walked onto at tilt 25)
                    self.__dict__.setdefault('no_guard', set()).add(o.id)
                continue
            if self.stairs_in_wall(o, bounds):
                skipped = self.__dict__.setdefault('stairs_wall_skips', set())
                if o.id not in skipped:
                    skipped.add(o.id)
                    self.log(f'explore: stairs {o.id} at ({x:.1f},{y:.1f}) climb into the outer '
                             'wall: not stairs to cross')
                # nor a track to stop walks for: 542 r362 (laptop) stopped a walk "stairs 4
                # 0.85 m ahead" 75 s after ruling it out here, then "stuck here twice"
                self.__dict__.setdefault('no_guard', set()).add(o.id)
                continue
            cm_s = getattr(self, 'cells', None)
            mx = x + 0.5 * max(o.depth, 0.3) * math.cos(yaw)
            my = y + 0.5 * max(o.depth, 0.3) * math.sin(yaw)
            if o.type == 'stairs' and self.done_type('stairs'):
                # one stairs per course: 545 r229 G tried a second, false one (a platform) for
                # 64 s after crossing the real stairs
                continue
            if o.type == 'curtain' and self.done_curtain():
                # one curtain per course: another curtain track is the same one seen again from
                # the far side, or a wall (3x6 round 19 seed 104: 94 s on a second try after
                # crossing it)
                continue
            hint = o.id in getattr(self, 'hint_ids', ())
            if hint and o.type != 'stairs' and self.stairs_seen():
                # a stairs track is up: the glimpses were only leads to it. 546 had its stairs
                # tracked at 100 s and looked at five more glimpses until 249 s (r183)
                continue
            if hint and o.confirmed and o.type not in ('stairs', 'unknown') and not (
                    o.id in getattr(self, 'ever_stairs', ()) and
                    getattr(o, 'entry_step_height', 0.0) >= 0.12 and
                    self.done_curtain() and not self.done_type('stairs')):
                # (but not one once typed stairs with a stairs-high first step: 541's real
                # stairs, seen side-on, voted terrain_triangles 27:1 and the remembered
                # "stairs?" 22 was never looked at, r301 local)
                # a glimpse since typed as something else (a confirmed terrain cell): the lead
                # is settled. 542 r250 B looked at terrain_cell 32 and 8 twice each, four 20 s
                # timeouts, 80 s
                continue
            if hint and o.type == 'unknown' and not self.done_curtain():
                # an "unknown?" glimpse before the curtain: kept for later, not looked at now.
                # These were nearly all false and cost the first minute (r182 542: 60 s on
                # three; r177 541: 25 s on four); the stairs sit near the end of the course
                continue
            # a "stairs?" whose look spot Nav2 couldn't reach, past the curtain: cross it from
            # its line-up spot instead of more looks. 546 r273 I had its real stairs 23 at
            # 111 s, three unreachable look spots (95 s), then crossed it straight off at 229 s
            # (only one seen after the curtain: 541 r273 B took its false stairs? 17 from the
            # start side, 90 s with a terrain cell crossed on the way)
            ct_d = getattr(self, 'curtain_t', None)
            # (seen 3+ times: 541 r452 D / r460 D crossed a 1-vote stairs? 33 straight off,
            # three pre-stage square-ups failed, about 100 s each run on a false track)
            direct = o.type == 'stairs' and not o.confirmed and self.done_curtain() and \
                getattr(o, 'observations', 3) >= 3 and \
                len(getattr(self, 'look_fail', {}).get(o.id, [])) >= 1 and \
                ct_d is not None and \
                getattr(self, 'hint_t', {}).get(o.id, getattr(self, 'track_seen', {}).get(
                    o.id, time.monotonic())) > ct_d
            if direct and o.id not in self.__dict__.setdefault('direct_logged', set()):
                self.direct_logged.add(o.id)
                self.log(f'explore: stairs? {o.id}: look spot out of reach: crossing it from '
                         'its line-up spot instead')
            if o.confirmed and o.type == 'stairs' and hint and \
                    len(getattr(self, 'look_fail', {}).get(o.id, [])) >= 1:
                # a glimpse since confirmed as stairs whose look spot was out of reach: cross
                # it, no more looks. 542 r286 B had its real stairs 36 confirmed (98 votes) at
                # 200 s, then three unreachable looks until 279 s and ran out mid-cross
                direct = True
            if hint and o.type != 'stairs' and self.track_behind_curtain(o):
                # (behind_curtain: the one stay-past-the-curtain rule)
                # an unknown? glimpse back across the curtain: 556 r523 B walked from (2,0)
                # back to (1,0) at 256 s to look at unknown? 4 at (3.3,1.4), then stuck twice
                continue
            if not direct and (not o.confirmed or hint) and (o.type == 'stairs' or hint) and \
                    not self.done_type('stairs') and \
                    (self.__dict__.setdefault('hint_looks', {}) if hint else
                     state.setdefault('stairs_looks', {})).get(o.id, 0) < 2:   # a hint's first walk often times out (518 r154)
                # a stairs? seen a few times from afar: go and look from in front. The real
                # stairs stayed a 3-view "stairs?" and were never tried (4x6c round 112 seed
                # 512; 514 and 518 every round)
                vx, vy, fy = robot[0], robot[1], yaw
                # not from a spot Nav2 couldn't reach before: 540 tried its real stairs? 24
                # twice from (2.5,5.0), beside them, "no way there", and never came back (r204)
                avoid = getattr(self, 'look_fail', {}).get(o.id, [])
                if len(avoid) >= 3:
                    continue
                spot = self.look_spot(x, y, yaw, (1.4, 1.2, 0.9), avoid)
                if spot is not None:
                    vx, vy, fy = spot
                d = math.hypot(vx - robot[0], vy - robot[1])
                # a remembered glimpse with no stairs track anywhere is the best lead on a
                # must-do: 540 remembered its real stairs at 167 s and crossed two terrain
                # cells (gateways, same cost) before looking at 295 s (r176). Only past the
                # curtain: before it the glimpses were nearly all false and 541 spent its first
                # 25 s on four of them (r177: 2/10 with the bonus everywhere)
                # A glimpse typed "stairs?" first: 543 looked at two false "unknown?" ones and
                # crossed two cells before its real "stairs?" 6, 171 s after remembering it
                # (r179); the "unknown?" ones were nearly all false.
                # 4 m for a "stairs?": the depth-first branch and far-cell bonuses (up to ~4 m)
                # outranked 2.5, and 546 left its real "stairs?" 14 for 105 s (r190)
                # 2.5 for an "unknown?" past the curtain: 544 remembered its real stairs as
                # unknown? 30 at 91 s and never looked, exploring east with the far-cell and
                # branch bonuses ahead of it (r193)
                lead = (4.0 if o.type == 'stairs' else 2.5) \
                    if hint and self.done_curtain() and not self.stairs_seen() else 0.0
                out.append((d - in_bonus - 1.0 - lead, 'inspect',
                            (o, vx, vy, fy)))
                continue
            if not o.confirmed and not direct:
                t = self.tentative_curtain_look(o, x, y, yaw, robot, state)
                if t is not None:
                    out.append(t)
                continue
            if o.type.startswith('terrain') and self.track_behind_curtain(o):
                # (behind_curtain: the one stay-past-the-curtain rule)
                # not a terrain cell back across the curtain while the stairs are to find (the
                # frontier cells there are dropped too): 558 r522 B tried terrain_cell 10 on the
                # start side after its curtain, failed the pre-stage and stuck twice
                continue
            t = self.config.type_by_name(o.type)
            if t is not None and t.cross and cross_ok:
                # a curtain is pushed through from close in (crossing_manager.fitted_standoff)
                st = min(standoff, 0.55) if t.push_through else standoff
                if self.map is not None:
                    # nearer in when the wall behind is close (1.0 m cells, mixed course 4)
                    g = Grid.from_msg(self.map)
                    # (from the curtain's own 0.55 m: from the full standoff its spot sat on
                    # the cell behind and the real curtain waited as "last resort only" in
                    # round 57, seeds 502 and 505)
                    st = fit_standoff(g, x, y, yaw, st, min(st, 0.55),
                                      self.config.robot_length) or st
                    # nearer in still when the spot that far out isn't seen floor
                    st = free_standoff(g, x, y, yaw, st, 0.25 if t.push_through else 0.45,
                                       near=robot[:2]) or st
                sx, sy = x - st * math.cos(yaw), y - st * math.sin(yaw)
                # a curtain is never last resort: it is a must-do, pushed through from wherever
                # the dog gets in front of it (round 58 seed 505: seen, never tried)
                ra_ = math.cos(yaw) * (x - robot[0]) + math.sin(yaw) * (y - robot[1])
                rl_ = -math.sin(yaw) * (x - robot[0]) + math.cos(yaw) * (y - robot[1])
                if not t.push_through and not self.known_free(sx, sy) and \
                        0.3 <= ra_ <= 1.3 and abs(rl_) < 0.35:
                    # the line-up spot behind the dog (the start wall, unseen), but the dog
                    # already stands in front of the entry: line up from where it is. Real dog
                    # 25 Nov box_one: terrain_cell 4 at (0.52,0.00) 0.5 m ahead of the start,
                    # its 0.85 m spot past the start wall, dropped silently every pick,
                    # WAITING_OPERATOR every run
                    sx, sy = robot[0], robot[1]
                if not t.push_through and not self.known_free(sx, sy) and \
                        not bounds.inside(sx, sy, 0.25):
                    # outside the course (or closer than 0.25 m to its outer wall): a cell seen
                    # side-on from inside, pointing out through
                    # the outer wall. Not even a last resort: it looped 7 times between this and
                    # 3 Nav2 recoveries elsewhere, then 60 s on the crossing (4x6b round 76
                    # seeds 507 and 508, spots at (0.2,1.0) and (-0.1,3.0))
                    continue
                if not t.push_through and not self.known_free(sx, sy):
                    # the line-up spot is in a wall or outside the arena: the track's entry is
                    # off (blocks seen side-on put it 0.6 m out, grid seed 2). Wait for a better
                    # view instead of three 120 s Nav2 tries at a spot nobody can reach.
                    self.get_logger().info(
                        f'explore: {o.type} {o.id} line-up spot ({sx:.1f},{sy:.1f}) is not free '
                        'floor; last resort only', throttle_duration_sec=10.0)
                    # still a target, after everything else: exploring stopped with 27 of 30
                    # cells unseen behind a track whose spot was in the wall (mixed course 4).
                    # The crossing manager fits the spot to the cell or drives there itself.
                    d = math.hypot(sx - robot[0], sy - robot[1])
                    out.append((d + 5.0, 'gateway', (o, sx, sy)))
                    continue
                d = math.hypot(sx - robot[0], sy - robot[1])
                # the must-dos first (caven 2026-11-10: the stairs and the curtain, then out)
                must = MUST_BONUS.get(o.type, 0.0) if spec.get('depth_first') and \
                    not self.done_type(o.type) else 0.0
                later = 0.0
                tl = self.time_left()
                if o.type == 'stairs' and not self.done_curtain() and \
                        (tl is None or tl > 120.0):
                    # the curtain first (caven 2026-11-14): stairs seen before it wait, unless
                    # time is short
                    must, later = 0.0, 3.0
                if o.type == 'stairs' and any(
                        t2.type == 'stairs' and t2.id != o.id and not t2.crossed and
                        t2.observations >= max(2 * o.observations, 15)
                        for t2 in (self.obstacles.obstacles if self.obstacles else [])):
                    # a much better-seen stairs track elsewhere: that one first. Local trial 1
                    # on 5b33de6 tried phantom stairs 23 (x9, 3 stairs votes, h 0.43) before
                    # the real stairs 8 (x26, 23 stairs votes)
                    must, later = 0.0, later + 4.0
                if must and self.track_in_between(robot, sx, sy, o.id):
                    # something to cross first: no jumping the queue (3x6 seed 104, round 15:
                    # the curtain behind the washboard, two 60 s tries from the start cell)
                    must = 0.0
                # failed once from here (Nav2 never reached its line-up spot): explore
                # elsewhere first and come back from a new side. Straight back from the same
                # place failed the same way and cost a minute (4x6b round 77: stairs on 506
                # and 508, the curtain on 507)
                fx = state.setdefault('fail_at', {}).get(o.id)
                if fx is not None and self.same_cell(robot, fx):
                    later, must = 5.0, 0.0
                cm_d = getattr(self, 'cells', None)
                if cm_d is not None and self.obstacle_kind(o) == 'terrain':
                    # the cell the crossing ends in: the tile's own, or the one past it
                    dead_ = self.crossing_dead_end(o, cm_d.of(sx, sy))
                    if dead_ is not None:
                        ds_ = self.__dict__.setdefault('tile_dead_end_logged', set())
                        if o.id not in ds_:
                            ds_.add(o.id)
                            self.log(f'explore: {o.type} {o.id} leads into a tile dead end '
                                     f'{dead_}: not crossing it (caven 2026-11-25)')
                        continue
                out.append((d - gw_bonus - must + later, 'gateway', (o, sx, sy)))
            elif o.type == 'unknown' and cross_ok and not self.done_type('stairs') and \
                    getattr(o, 'confirmed', False) and self.stairs_shaped_crossing(o) and \
                    float(getattr(o, 'max_height', 0.0) or 0.0) >= 0.55 and \
                    not any(t.type in ('curtain', 'curtain?') and t.id != o.id and
                            math.hypot(*(a_ - b_ for a_, b_ in zip(pose_xyyaw(t.entry_pose)[:2],
                                                                     (x, y)))) < 1.2 and
                            not MissionRunner.handrail_of(self, t, x, y, yaw)
                            for t in (self.obstacles.obstacles if self.obstacles else [])) and \
                    (o.id in state['inspected'] or o.id in getattr(self, 'hint_ids', ()) or
                     o.id in getattr(self, 'ever_stairs', ())):
                # (0.55 m+, not the 0.50 m with an 18 cm step, and no curtain track of any kind
                # within 1.2 m: R112 J tr1115, unknown 14 h 0.53 w 0.78, a curtain beside blocks)
                # looked at, still untyped, but stairs-shaped (rail-high on a stairs-wide face):
                # cross it, the crossing manager takes it the stairs way (caven 25 Nov card). Real
                # dog 26 Nov full1/full2: the real stairs, unknown h 0.86 w 0.95, looked at twice
                # and never crossed
                sx, sy = x - standoff * math.cos(yaw), y - standoff * math.sin(yaw)
                d = math.hypot(sx - robot[0], sy - robot[1])
                lg_ = self.__dict__.setdefault('unknown_stairs_logged', set())
                if o.id not in lg_:
                    lg_.add(o.id)
                    self.log(f'explore: unknown {o.id} is stairs-shaped (h {o.max_height:.2f}, '
                             f'w {o.face_width:.2f}): a stairs crossing')
                out.append((d - gw_bonus, 'gateway', (o, sx, sy)))
            elif o.type == 'unknown' and o.id in state['inspected'] and cross_ok and \
                    o.depth >= 0.4 and self.config.plan('unknown', o.depth,
                                                        o.entry_step_height, 0.45):
                # looked at and still not a known type, but low enough for a gait by its step
                # height (unknown_obstacles_by_step). A last resort: everything else first
                # (grid seed 3: the blocks beside the start cell, classified only some runs)
                sx, sy = x - standoff * math.cos(yaw), y - standoff * math.sin(yaw)
                if self.known_free(sx, sy):
                    d = math.hypot(sx - robot[0], sy - robot[1])
                    out.append((d + 3.0, 'gateway', (o, sx, sy)))
            elif o.type == 'unknown' and o.depth < 0.10:
                # a 5-6 cm deep "step" at the foot of a wall (grid sims): nothing to look at
                continue
            elif o.type == 'unknown' and o.id in state['inspected'] and \
                    o.id not in state.setdefault('side_looked', set()) and \
                    o.id in getattr(self, 'look_yaw', {}) and self.done_curtain() and \
                    not self.done_type('stairs') and bounds.inside(x, y, 0.3) and \
                    not ((o.id in getattr(self, 'hint_ids', ()) or
                          o.id in getattr(self, 'ever_stairs', ())) and
                         self.lead_near_edge(o)):
                # looked at once and still untyped: once more from the side. Stairs climbed
                # east-west and seen side-on from the south never get a stairs vote: 542's
                # real stairs seen 27 times 0.1 m off with none (r258 B, r266 B), 541 and 547
                # the same every run
                a0 = self.look_yaw[o.id] + math.pi / 2
                spot = self.look_spot(x, y, a0, (1.2, 0.9, 0.7)) or \
                    self.look_spot(x, y, a0 + math.pi, (1.2, 0.9, 0.7))
                if spot is not None:
                    vx, vy, fy = spot
                    d = math.hypot(vx - robot[0], vy - robot[1])
                    out.append((d + 2.0, 'inspect', (o, vx, vy, fy)))
            elif o.type == 'unknown' and \
                    (o.id in state.get('side_looked', ()) or
                     ((o.id in state['inspected'] or getattr(self, 'look_fail', {}).get(o.id))
                      and self.lead_near_edge(o))) and \
                    o.id not in state.setdefault('cell_looked', set()) and \
                    (o.id in getattr(self, 'hint_ids', ()) or
                     o.id in getattr(self, 'ever_stairs', ())) and \
                    self.done_curtain() and not self.done_type('stairs') and \
                    getattr(self, 'cells', None) is not None and bounds.inside(x, y, 0.3):
                # looked at from in front and from the side, still untyped: once more from the
                # middle of a neighbouring cell, facing its cell. Stairs climbed east-west show
                # only a handrail from the south and the track's yaw follows that: 541's real
                # stairs (1.28,4.59) were looked at from (0.2-0.4,3.6-4.0), behind the wall
                # below them, every run (r285 local); from the middle of (0,4) they face the
                # dog. The lead sits up to half a cell off, so its cell and the one across
                # the nearest cell edge
                spot = self.cell_look_spot(x, y, robot)
                if spot is not None:
                    vx, vy, fy = spot
                    d = math.hypot(vx - robot[0], vy - robot[1])
                    out.append((d + 2.5, 'inspect', (o, vx, vy, fy)))
            elif o.type == 'unknown' and o.id not in state['inspected']:
                # 1.6 m back is often inside a wall or outside the arena in 1.2 m cells: the
                # farthest spot that is free floor on the SLAM map, else look from where it is
                vx, vy, fy = robot[0], robot[1], yaw
                spot = self.look_spot(x, y, yaw, (self.inspect_standoff, 1.2, 0.9, 0.7),
                                      getattr(self, 'look_fail', {}).get(o.id, []))
                if spot is not None:
                    vx, vy, fy = spot
                d = math.hypot(vx - robot[0], vy - robot[1])
                # on the clock, a look at an unknown is a detour behind everything else
                late = 2.0 if spec.get('depth_first') else 0.0
                # and more so after a few looks past the curtain came to nothing: 541 r293 H
                # spent 110 s on 7-8 false "unknown?" leads in the middle cells, the stairs
                # two cells north never in view
                n_unk = getattr(self, 'unknown_looks_after_curtain', 0)
                if n_unk > 3:
                    late += 1.5 * (n_unk - 3)
                out.append((d - in_bonus + late, 'inspect', (o, vx, vy, fy)))
        if self.map is not None:
            grid = Grid.from_msg(self.map)
            for f in find_frontiers(grid, self.get_parameter('frontier_clearance').value,
                                    self.get_parameter('frontier_min_size').value):
                if f.goal is None:
                    continue
                if not bounds.inside(*f.centroid, 0.1):
                    # open space well beyond the arena outline: a way out, for the exit step
                    # (do_exit checks it's reached through an opening). Frontiers in the band
                    # along the outline are wall-edge noise: neither explored nor exits.
                    if not bounds.inside(*f.centroid, -0.3) and \
                            not near_any(f.goal, self.exits, 0.5):
                        self.exits.append(f.goal)
                    continue
                cells = getattr(self, 'cells', None)
                if not bounds.inside(*f.goal, 0.1) or \
                        (cells is not None and cells.of(*f.centroid) in cells.last and
                         not bounds.inside(*f.centroid, 0.35)):
                    # open space outside the outline, or at its edge in a cell already walked,
                    # is no reason to go back (caven 2026-11-22, real box_one test: "frontier
                    # into cell (0,0), revisit; frontier at (-0.7,-0.6)", behind the start)
                    u, v = bounds.local(*f.centroid)
                    self.get_logger().info(
                        f'explore: frontier at ({f.centroid[0]:.1f},{f.centroid[1]:.1f}) '
                        f'(start frame {u:+.2f},{v:+.2f}) at or past the outline: not a target',
                        throttle_duration_sec=10.0)
                    continue
                if BOX_TILES and cells is not None:
                    fc = {cells.of(*f.goal), cells.of(*f.centroid)} - {None}
                    # (a stairs-like track there, not any lead: plain unknown? leads fenced off
                    # the middle of the course and the stairs were never reached, e31bed8)
                    nsq = getattr(self, 'no_square_cells', set()) & fc
                    if nsq and cells.of(robot[0], robot[1]) not in nsq:
                        # a cell the walk code refused ("no square-on way: not walking at it"):
                        # not by a frontier leg either. A tr203 t1: refused (1,1) at t21.6, then
                        # "frontier at (1.5,1.5)" at t21.8 drove onto its troughs
                        self.get_logger().info(
                            f'explore: frontier at ({f.centroid[0]:.1f},{f.centroid[1]:.1f}) '
                            f'in cell {sorted(nsq)[0]} (no square-on way in): not a Nav2 target',
                            throttle_duration_sec=10.0)
                        continue
                    rm_ = fc & (set(self.room_cells()) |
                                getattr(self, 'explore_room_cells', set()))
                    if rm_ and cells.of(robot[0], robot[1]) not in rm_:
                        # never into a room (caven 21 Nov), by a frontier leg either: E tr1581
                        # t1, "frontier into cell (0, 0)" walked into the kitchen
                        self.get_logger().info(
                            f'explore: frontier at ({f.centroid[0]:.1f},{f.centroid[1]:.1f}) '
                            f'in room cell {sorted(rm_)[0]}: not a target',
                            throttle_duration_sec=10.0)
                        continue
                    risky = next((c for c in fc if self.stairs_like_in(c) is not None), None)
                    if risky is not None:
                        # maybe the stairs, untyped: Nav2 doesn't block a 15 cm stair and drove
                        # the dog up them in rugged General (3x5_real trial 2 on 05bbede,
                        # "frontier at (1.5,4.6)" in the stairs cell, 4 times). Only the
                        # crossing code enters such a cell, once the track is typed
                        self.get_logger().info(
                            f'explore: frontier at ({f.centroid[0]:.1f},{f.centroid[1]:.1f}) '
                            f'in cell {risky} (a stairs-like track): not a Nav2 target',
                            throttle_duration_sec=10.0)
                        continue
                if near_any(f.goal, state['failed_goals'], 0.5) or \
                        near_any(f.goal, state.get('dead_goals', ()), 0.8) or \
                        sum(near_any(f.goal, [p], 0.5) for p in state['no_plan']) >= 3 or \
                        not self.goal_clear(*f.goal):
                    continue
                d = math.hypot(f.goal[0] - robot[0], f.goal[1] - robot[1])
                edge = 0.0
                if not bounds.inside(*f.centroid, 0.8) and \
                        (getattr(self, 'reexplore_exits', None) is not None or
                         (not self.exits and musts_done and
                          (not stairs_xy or near_any(f.centroid, stairs_xy, 2.5)))):
                    # looking for a way out after a failed exit: the outline's open edges
                    # first. Interior frontiers took the time and the gap showed up with 27 s
                    # left, or never (4x6b round 88: seeds 500 and 506 out at 300 s, 505)
                    # Also with the stairs and curtain done and no way out seen yet, near the
                    # stairs: 516 explored inward and ended 0.5 m from the exit line (4x6c
                    # round 99), then took an edge frontier 4.4 m away on the far side (r100)
                    edge = 1.5
                out.append((d - 0.5 * min(f.size, 2.0) - edge, 'frontier', f))
        cells = getattr(self, 'cells', None)
        if BOX_TILES and cells is not None:
            # a look spot inside a stairs-lead cell: looked at from where the dog is instead
            # (Nav2 drove onto the untyped stairs, 3x5_real trial 2 on 05bbede)
            for k, (cost, kind, data) in enumerate(out):
                if kind != 'inspect':
                    continue
                o, vx, vy, fy = data
                c = cells.of(vx, vy)
                if c is not None and c != cells.of(robot[0], robot[1]) and \
                        self.stairs_like_in(c) is not None:
                    ox_, oy_ = pose_xyyaw(o.entry_pose)[:2]
                    out[k] = (cost, kind, (o, robot[0], robot[1],
                                           math.atan2(oy_ - robot[1], ox_ - robot[0])))
        return sorted(self.cell_costs(out), key=lambda t: t[0])

    def target_cell(self, kind, data):
        """The cell a target leads into: a frontier's open area, the cell an obstacle's
        crossing starts into (half a metre past its entry). None for a look (inspect)."""
        cells = getattr(self, 'cells', None)
        if cells is None:
            return None
        if kind == 'frontier':
            return cells.of(*data.centroid)
        if kind == 'gateway':
            x, y, yaw = pose_xyyaw(data[0].entry_pose)
            return cells.of(x + 0.5 * math.cos(yaw), y + 0.5 * math.sin(yaw))
        return None

    def cell_costs(self, out):
        """Depth-first by cells (caven 2026-11-14): on with this branch, else back to the
        deepest junction with an untried way, never through explored cells but to get there.
        Past the curtain with the stairs still to find, cells far from the start and on the
        outline first (the stairs sit near the end). Also the commitment: the target chosen
        last time stays ahead unless another is clearly (1 m) better."""
        cells = getattr(self, 'cells', None)
        if cells is None:
            return out
        far = self.done_curtain() and not self.done_type('stairs')
        # the stairs crossed and no gap in the outline seen yet: the exit is the next thing
        # to find, along the outline (r191 548 headed "out" with no gap seen, walked into the
        # outer wall and stood 53 s)
        outline = self.done_type('stairs') and self.exits is not None and \
            not self.exit_gap_seen()
        res = []
        why = {}
        for cost, kind, data in out:
            c = self.target_cell(kind, data)
            adj, rule = cells.adjust(c)
            if kind == 'gateway' and data[0].type in MUST_BONUS and rule == 'revisit':
                adj, rule = 0.0, 'must'       # a must-do is never put off for its cell
            if far and c is not None and rule != 'revisit':
                # far along the way the dog started (the stairs sit near the end, by the exit
                # in the far wall), not just far: Manhattan distance sent 541/547 sideways
                # after the curtain and the stairs were never seen (r218)
                adj -= 0.45 * min(cells.dist(c), 6) + \
                    0.1 * min(cells.far(c), 6) + (0.5 if cells.on_outline(c) else 0.0)
            elif outline and c is not None and rule != 'revisit' and cells.on_outline(c):
                adj -= 1.0
            if self.committed(kind, data):
                adj -= 1.0
                rule += '+kept'
            why[id(data)] = (c, rule)
            res.append((cost + adj, kind, data))
        self.cell_why = why
        return res

    def committed(self, kind, data):
        """Is this the target chosen last time (stick to one until reached or failed)?"""
        k = getattr(self, 'explore_commit', None)
        if k is None or k[0] != kind:
            return False
        if kind == 'frontier':
            return math.hypot(data.goal[0] - k[1][0], data.goal[1] - k[1][1]) < 0.7
        return data[0].id == k[1]

    def on_lidar_rooms(self, m):
        try:
            self.lidar_rooms = json.loads(m.data)
        except ValueError:
            pass

    def lidar_room_cells(self):
        """Cells holding a LiDAR room (rooms.py). Never the start cell, a cell the dog has
        walked, or a curtain's cell: the cloth reads as a compact low blob too (sim 546/550
        2026-11-21, both curtains came out as "rooms")."""
        cells = getattr(self, 'cells', None)
        if cells is None or not self.get_parameter('room_photos').value in (True, 'true'):
            return set()
        curtains = [pose_xyyaw(o.entry_pose)[:2]
                    for o in (self.obstacles.obstacles if self.obstacles else [])
                    if o.type == 'curtain' or getattr(o, 'type', '') == 'curtain?']
        start = cells.of(*self.start_pose[:2]) if self.start_pose is not None else None
        out, why = set(), []
        sticky = self.__dict__.setdefault('lidar_room_sticky', set())
        for r in getattr(self, 'lidar_rooms', None) or []:
            c = cells.of(r['x'], r['y'])
            if c in sticky:
                out.add(c)          # (once a room, always: real dog full8 (0, 0) "dropped:
                continue            # walked" after the dog walked in anyway)
            if c is not None and c in cells.first and c != start and \
                    c in getattr(self, '_room_cells_last', set()):
                # a room already, walked into after (a recovery backing in): still a room.
                # E tr1553: the kitchen (0, 0) "dropped: walked" after a Nav2 backup 0.2 m in
                out.add(c)
                sticky.add(c)
                continue
            if c is None or c == start or c in cells.first:
                why.append(f'{c} ' + ('outside' if c is None else
                                      'start' if c == start else 'walked'))
                continue
            if any(cells.of(x, y) == c or math.hypot(x - r['x'], y - r['y']) < 0.8
                   for x, y in curtains):
                why.append(f'{c} curtain')
                continue
            nb = set(cells.neighbours(c))
            # a pocket, not a passage: never open on two opposite sides (the curtain's cell
            # is, and reads as a room before it is typed: 549 2026-11-21 looked into it)
            if any(self.cell_open_to(c, (c[0] + di, c[1] + dj)) and
                   self.cell_open_to(c, (c[0] - di, c[1] - dj))
                   for di, dj in ((1, 0), (0, 1))
                   if (c[0] + di, c[1] + dj) in nb and (c[0] - di, c[1] - dj) in nb):
                why.append(f'{c} passage')
                continue
            out.add(c)
            sticky.add(c)
        key = (tuple(sorted(out)), tuple(why))
        if key != getattr(self, 'room_cells_logged', None):
            # one line each time the outcome changes: which LiDAR rooms count, which don't
            self.room_cells_logged = key
            self.log(f'room cells: {sorted(out)}; dropped: {", ".join(why) or "none"}')
        return out

    def stairs_too_tall(self, o):
        """A stairs-typed track over 0.95 m tall, not crossed or camera-checked: a wall line,
        not the stairs (they read 0.65-0.87). G tr1585 t1: stairs 27 h 1.13 d 0.15 on a wall
        line, crossed into it."""
        return o.type == 'stairs' and not getattr(o, 'crossed', False) and \
            o.id not in getattr(self, 'stairs_retyped', ()) and \
            float(getattr(o, 'max_height', 0.0) or 0.0) > STAIRS_MAX_H

    def stairs_sized(self, s):
        """A stairs track that looks like the real stairs, not a phantom: crossed, confirmed by
        the camera check, or 0.60 m+ tall on a 0.5-1.2 m face. E tr1530 t1: phantom stairs 20
        hid both real curtains (33fc7e9) and un-roomed the medical room."""
        if getattr(s, 'crossed', False) or s.id in getattr(self, 'stairs_retyped', ()) or \
                s.id in getattr(self, 'curtain_was_stairs', ()):
            return True
        h_ = float(getattr(s, 'max_height', 0.0) or 0.0)
        w_ = float(getattr(s, 'face_width', 0.0) or 0.0)
        # (confirmed and no taller than the rails: E tr1530 stairs 20 was an unconfirmed
        # one-sighting 'stairs?' h 1.01 w 1.05 inside the medical room)
        # (0.95, not RAIL_MAX 0.88: the real stairs read 0.86-0.87)
        # (and 0.10 m+ deep, real stairs read 0.13+: J real_715 'stairs 3', an unknown retyped by height, d 0.05, the
        # wall edge 0.58 m from the real curtain, which it hid)
        return bool(getattr(s, 'confirmed', False)) and 0.60 <= h_ <= 0.95 and \
            0.5 <= w_ <= 1.2 and float(getattr(s, 'depth', 0.0) or 0.0) >= 0.10

    def mark_stairs_curtains(self, obs):
        """Curtain tracks on the stairs: entry within 0.6 m of a stairs-sized track's entry, on
        it, or a handrail of it. They are the stairs, not a curtain: no walk stops for them and
        they are never a crossing target. Real dog 26 Nov fullA_1804: "walk stopped at 0.00 m:
        curtain 16 0.88 m ahead" on the stairs' face kept the dog off the stairs. Worked out
        afresh on every update (a phantom stairs track that goes away frees its curtains)."""
        stairs = [s for s in obs if s.type == 'stairs' and MissionRunner.stairs_sized(self, s)]
        if not self.done_curtain():
            # the curtain still to do: only beside stairs crossed or camera-checked. B tr1546:
            # triangles 9 retyped by height absorbed the real curtain, never crossed
            stairs = [s for s in stairs if getattr(s, 'crossed', False) or
                      s.id in getattr(self, 'stairs_retyped', ()) or
                      s.id in getattr(self, 'curtain_was_stairs', ())]
        out = set()
        logged = self.__dict__.setdefault('stairs_curtain_logged', set())
        for t in obs:
            if t.type not in ('curtain', 'curtain?') or t.crossed:
                continue
            tx, ty, _ = pose_xyyaw(t.entry_pose)
            for s in stairs:
                x, y, yaw = pose_xyyaw(s.entry_pose)
                if math.hypot(tx - x, ty - y) < 0.6 or \
                        MissionRunner.handrail_of(self, t, x, y, yaw) or \
                        MissionRunner.point_on_track(self, s, tx, ty, 0.15):
                    out.add(t.id)
                    if (t.id, s.id) not in logged:
                        logged.add((t.id, s.id))
                        self.get_logger().info(
                            f'{t.type} {t.id} at ({tx:.2f},{ty:.2f}) is on stairs {s.id}: the '
                            'stairs, not a curtain (no walk stop, not a crossing)')
                    break
        self.stairs_curtain_ids = out

    def handrail_of(self, t, x, y, yaw):
        """Is curtain track t a handrail of the stairs-shaped track entered at (x, y, yaw)? Its
        face runs along the climb (yaw 65-115 deg off), within 0.65 m of the centreline, from
        0.3 m before the entry to 1.3 m past it. Real dog 26 Nov launch 18:44: the real stairs,
        unknown 43 h 0.86, never crossed: curtain tracks 16/17/27 0.43-0.51 m either side on
        the rails vetoed it (the 1.2 m no-curtain rule)."""
        tx, ty, tyaw = pose_xyyaw(t.entry_pose)
        dx, dy = tx - x, ty - y
        along = dx * math.cos(yaw) + dy * math.sin(yaw)
        side = -dx * math.sin(yaw) + dy * math.cos(yaw)
        return abs(math.cos(tyaw - yaw)) < 0.42 and abs(side) <= 0.65 and -0.3 <= along <= 1.3

    def room_photos(self, robot):
        """In the corridor cell in front of an open LiDAR room not yet looked into: to the
        cell's middle, square up facing the room, a look straight in and 30 deg to each side
        (1 s each, scanning any item square in view), back to the grid heading. Never into
        the room. True if it looked."""
        cells = self.cells
        cur = cells.of(robot[0], robot[1])
        done = self.__dict__.setdefault('room_photo_done', set())
        if cur is None:
            return False
        skip = []
        cand = set(self.lidar_room_cells())
        dead = self.scene_dead_ends(cur)
        diag = MissionRunner.scene_diag_rooms(self, cur)
        for r in sorted(cand | dead | set(diag)):
            if r in diag and r not in done:
                pass                # seen from here, diagonally across its terrain tile
            elif r in done or abs(r[0] - cur[0]) + abs(r[1] - cur[1]) != 1 or \
                    not self.cell_open_to(cur, r):
                skip.append(f'{r} ' + ('done' if r in done else 'not next to ' + str(cur)
                                       if abs(r[0] - cur[0]) + abs(r[1] - cur[1]) != 1
                                       else 'not open to ' + str(cur)))
                continue
            if self.scene_tasks_done():
                skip.append(f'{r} all five missions reported')
                continue
            done.add(r)
            (cx, cy), _ = cell_centre(cells, cur)
            (rx, ry), _ = cell_centre(cells, r)
            if r in diag:
                # facing the opening's middle, between the room and its terrain tile
                (tx_, ty_), _ = cell_centre(cells, diag[r])
                rx, ry = 0.5 * (rx + tx_), 0.5 * (ry + ty_)
            head = math.atan2(ry - cy, rx - cx)
            self.log(f'room: {"LiDAR room" if r in cand else "dead end"} in cell {r}, open to '
                     + (f'terrain tile {diag[r]}: photos diagonally' if r in diag else
                        f'{cur}: photos') + f' from the middle of {cur}')
            # a dead end or LiDAR room photographed is a room for good, whatever the VLM says
            # (caven: never into a dead end; full run 26 Nov: (4, 0) photographed, "none" on the
            # straight photo, "market objects" at +30, walked into at 373 s)
            self.__dict__.setdefault('look_room_cells', set()).add(r)
            self.set_state('EXPLORE:ROOM')
            if math.hypot(cx - robot[0], cy - robot[1]) > 0.25:
                self.goto(cx, cy, math.degrees(head), timeout=20.0)
            for off in (0.0, 30.0, -30.0):
                a = head + math.radians(off)
                self.face(cx + 2.0 * math.cos(a), cy + 2.0 * math.sin(a), min_deg=5.0,
                          dwell=1.0)
                self.sleep(1.0)
                ans = self.scene_look(f'room {r} {off:+.0f} deg', wait=12.0) \
                    if getattr(self, 'scene_look_pub', None) is not None else None
                if ans and ans.get('survivor') and \
                        ans.get('survivor_qr') not in (True, False, 'true', 'false', 'yes', 'no'):
                    # real dog 26 Nov full2: a survivor seen once, its QR never judged, M05 never
                    # sent. One more look from here before moving on (capped like the first)
                    self.log(f'room {r}: survivor in view, QR not judged: one more look')
                    self.sleep(1.0)
                    ans2 = self.scene_look(f'room {r} {off:+.0f} deg again', wait=12.0)
                    ans = ans2 or ans
                if off == 0.0 and r in dead and r not in cand and ans and \
                        ans.get('brain') != 'none' and not ans.get('error'):
                    # the straight look also answers dead_end_look_ok's question (no second stop)
                    # (no dead_end_clear from here: a photographed dead end stays a room)
                    self.__dict__.setdefault('look_room_cells', set()).add(r)
                if off == 0.0 and ans and not ans.get('error') and \
                        ans.get('brain') != 'none' and \
                        str(ans.get('scene_type') or 'none').strip().lower() not in \
                        ('', 'none', 'null', 'corridor', 'empty'):
                    # caven 2026-11-21 13:05: skip the side photos if the straight one
                    # already covers the room. 26 Nov (9 min budget): any named room in the
                    # straight answer covers it; the +-30 deg photos only when that answer names
                    # no room (none at all when it is missing or an error, below)
                    self.log(f'room {r}: the straight photo named the room '
                             f'({ans.get("scene_type")}): no side photos')
                    break
                if off == 0.0 and getattr(self, 'scene_look_pub', None) is not None and \
                        (not ans or ans.get('error')):
                    # real dog 26 Nov full6: all 9 room photos "no answer in 8 s", ~100 s lost.
                    # The VLM is not answering: no side photos either
                    self.log(f'room {r}: no answer to the straight photo: no side photos')
                    break
                for k, o in list((getattr(self, 'items', None) or {}).items()):
                    if k not in self.scanned and self.item_in_view(k):
                        self.do_scan(o)
            self.face(cx + 2.0 * math.cos(head), cy + 2.0 * math.sin(head), min_deg=10.0,
                      dwell=0.0)
            return True
        if skip and tuple(skip) != getattr(self, 'room_skip_logged', None):
            self.room_skip_logged = tuple(skip)
            self.log(f'room photos: none from {cur}: {", ".join(skip)}')
        return False

    def scene_diag_rooms(self, cur):
        """{room cell: its terrain tile}: dead-end cells diagonal to cur whose one opening is
        into a terrain tile next to cur, where the dog can't stop and turn (real dog 26 Nov
        full6: the kitchen (0,1), open only to the triangles (1,1), never photographed; the
        dog crossed (1,2) -> (1,1) -> (1,0)). Same limits as scene_dead_ends."""
        if getattr(self, 'scene_look_pub', None) is None or cur is None or self.raised():
            return {}
        cells, out = self.cells, {}
        keep = [cells.of(*pose_xyyaw(o.entry_pose)[:2])
                for o in (self.obstacles.obstacles if self.obstacles else [])
                if o.type in ('stairs', 'curtain', 'curtain?')]
        start = cells.of(*cells.bounds.start[:2])
        if self.terrain_in_cell(cells, cur) is not None:
            return {}
        for di in (-1, 1):
            for dj in (-1, 1):
                r = (cur[0] + di, cur[1] + dj)
                if not (0 <= r[0] < cells.ni and 0 <= r[1] < cells.nj) or \
                        r in cells.first or r == start or r in keep:
                    continue
                for t in ((cur[0] + di, cur[1]), (cur[0], cur[1] + dj)):
                    if self.terrain_in_cell(cells, t) is None or \
                            not self.cell_open_to(cur, t) or not self.cell_open_to(t, r):
                        continue
                    if any(self.cell_open_to(r, m) for m in cells.neighbours(r) if m != t):
                        continue
                    out[r] = t
                    break
        return out

    def scene_dead_ends(self, cur):
        """With the scene node on (real dog): cells next to cur, open to it, never stood in, walled
        on every other side as seen on the map (rooms sit only in dead ends, caven). The room
        photos look into them from cur and wait for the VLM (caven 26 Nov full2: the survivor
        was looked at but never reported, 'is stopping for longer at room scans doable?').
        Not a cell holding the stairs or the curtain."""
        if getattr(self, 'scene_look_pub', None) is None or cur is None or self.raised():
            return set()            # (not from a tile top: no extra turns up there)
        cells, out = self.cells, set()
        keep = [cells.of(*pose_xyyaw(o.entry_pose)[:2])
                for o in (self.obstacles.obstacles if self.obstacles else [])
                if o.type in ('stairs', 'curtain', 'curtain?')]
        start = cells.of(*cells.bounds.start[:2])
        for r in cells.neighbours(cur):
            if r in cells.first or r == start or r in keep or not self.cell_open_to(cur, r):
                continue
            if any(self.cell_open_to(r, m) for m in cells.neighbours(r) if m != cur):
                continue
            out.add(r)
        return out

    def room_cells(self):
        """Cells with a seen room scene well inside them (within 0.45 m of the middle), and
        the LiDAR rooms (never entered). Re-entrant safe: room_cells -> edge_seen_open ->
        cell_open_to -> room_cells (real dog 26 Nov: RecursionError on every hand-back) gets the
        last finished set."""
        if getattr(self, '_room_cells_busy', False):
            return set(getattr(self, '_room_cells_last', set()))
        self._room_cells_busy = True
        try:
            out = MissionRunner._room_cells(self)
        finally:
            self._room_cells_busy = False
        self._room_cells_last = set(out)
        return out

    def _room_cells(self):
        out = set()
        cells = getattr(self, 'cells', None)
        if cells is None:
            return out
        lr = getattr(self, 'lidar_room_cells', None)
        if lr is not None:
            out |= lr()
        sc_ = set()
        for x_, y_ in getattr(self, 'scene_room_xy', set()):
            # (walked or not: real dog 25 Nov room1_2030 decided the rooms after walking in,
            # and the walked filter dropped all of them). scene_agnes's cells are arena
            # coordinates (start cell centre, +x = start forward), not map: back to the map
            # frame first (real dog room1_2030: SLAM's map origin is not the start)
            sx, sy, syaw = getattr(self, 'start_pose_raw', None) or cells.bounds.start
            co, si = math.cos(syaw), math.sin(syaw)
            c = cells.of(sx + co * x_ - si * y_, sy + si * x_ + co * y_)
            if c is not None:
                sc_.add(c)
        # rooms sit only in dead ends (caven): a scene label on the start cell, or on a cell
        # seen open to 2+ neighbours, is the cell it was seen from, not the room. Real dog 26 Nov
        # full2: kitchen on the start cell (0,0) and the one beside it, the explorer fenced out
        st_c = cells.of(*cells.bounds.start[:2])
        # nor a cell holding the stairs' or the curtain's line-up or footprint: that is a way
        # through. Real dog 26 Nov full2: 'clinic' at [3.06, 0] (row 3 left, flat, the stairs'
        # approach cell), the real clinic one cell back; its walls read as a dead end
        way = set()
        for o in (self.obstacles.obstacles if getattr(self, 'obstacles', None) else []):
            if (o.type == 'stairs' and MissionRunner.stairs_sized(self, o)) or \
                    o.type in ('curtain', 'curtain?') or (
                    o.type == 'unknown' and o.confirmed and self.stairs_shaped_crossing(o)):
                # (full2's stairs were 'unknown 48', stairs-shaped; a stairs track stairs-sized
                # only: E tr1530 t1, phantom stairs 20 un-roomed the medical room (2, 2))
                ex_, ey_, eyaw_ = pose_xyyaw(o.entry_pose)
                # (the entry pose is on the face: 0.3 m before it, and the middle past it)
                # (and the cell past it: real_710 "dead end (1,0): not entering" on the cell
                # past the curtain)
                for k_ in (-0.3, 0.5 * max(float(o.depth), 0.3), max(float(o.depth), 0.3) + 0.5):
                    c = cells.of(ex_ + k_ * math.cos(eyaw_), ey_ + k_ * math.sin(eyaw_))
                    if c is not None:
                        way.add(c)
        sc_ = {c for c in sc_ if c != st_c and c not in way and
               sum(1 for m in cells.neighbours(c) if self.edge_seen_open(c, m)) < 2}
        if sc_ != getattr(self, 'scene_room_cells_logged', None) and hasattr(self, 'log'):
            self.scene_room_cells_logged = sc_
            self.log(f'scene room cells: {sorted(sc_)} (from {sorted(getattr(self, "scene_room_xy", set()))})')
        out |= sc_
        # dead ends the VLM called a room from their opening (dead_end_look_ok), late answers
        # included, and dead ends whose photo got no answer yet (no walk in without a "no
        # room": real dog 26 Nov full8 (0, 0), "no VLM answer: not walking in now", then in)
        try:
            MissionRunner.scene_late_answers(self)
        except Exception:
            pass
        out |= getattr(self, 'look_room_cells', set())
        out |= {c_ for c_ in getattr(self, 'dead_end_looks', {})
                if c_ not in getattr(self, 'dead_end_clear', set())}
        out |= MissionRunner.map_dead_ends(self, way | {st_c} |
                                           set(getattr(self, 'stairs_cells_seen', {})))
        for it in (getattr(self, 'items', None) or {}).values():
            if not str(it.get('type', '')).startswith('room_'):
                continue
            c = cells.of(it['x'], it['y'])
            if c is not None and math.hypot(cell_centre(cells, c)[0][0] - it['x'],
                                            cell_centre(cells, c)[0][1] - it['y']) < 0.45:
                out.add(c)
        # every room signal blocks dead ends only (caven 26 Nov 14:18Z "what if stuff is wrongly
        # identified as room?"): never a cell seen open to 2+ sides (its outline side open
        # counts: the final cell), the start cell, or the stairs' / curtain's cells. A false
        # room then only keeps the dog out of a dead end, never off a route
        keep_ = way | {st_c} | set(getattr(self, 'stairs_cells_seen', {}))
        res = set()
        eso_ = getattr(self, 'edge_seen_open', None)
        owo_ = getattr(self, 'outer_wall_open_at', None)
        for c in out:
            if c in keep_:
                continue
            opens = sum(1 for m in cells.neighbours(c) if eso_(c, m)) if eso_ else 0
            if opens >= 2 or (opens >= 1 and owo_ is not None and owo_(c)):
                continue
            res.add(c)
        return res

    def edge_seen_open(self, a, b):
        """cell_open_to(a, b), and the strip across their shared edge is all seen on the map
        (unknown is not open here)."""
        if not self.cell_open_to(a, b):
            return False
        if self.map is None:
            return True
        (ax, ay), _ = cell_centre(self.cells, a)
        (bx, by), _ = cell_centre(self.cells, b)
        d = math.hypot(bx - ax, by - ay)
        if d < 1e-6:
            return True
        ux, uy = (bx - ax) / d, (by - ay) / d
        mx, my = (ax + bx) / 2.0, (ay + by) / 2.0
        g = Grid.from_msg(self.map)
        H, W = g.data.shape
        for t in (-0.2, 0.0, 0.2):
            for off in (-0.2, 0.0, 0.2):
                i, j = g.cell(mx + t * ux - off * uy, my + t * uy + off * ux)
                if not (0 <= i < H and 0 <= j < W) or g.data[i, j] < 0:
                    return False
        return True

    def two_step_into(self, n, robot, why):
        """Into cell n by way of a visited cell nb next to both the dog's cell and n: square on
        into nb, then square on into n (two committed moves, C12). Twice per (here, n). True if
        it moved."""
        cells = getattr(self, 'cells', None)
        if cells is None or robot is None:
            return False
        here = cells.of(robot[0], robot[1])
        if here is None or n == here:
            return False
        two = self.__dict__.setdefault('two_step_tries', {})
        for nb in ((n[0] - 1, n[1]), (n[0] + 1, n[1]), (n[0], n[1] - 1), (n[0], n[1] + 1)):
            if nb not in cells.first or nb == here or \
                    abs(nb[0] - here[0]) + abs(nb[1] - here[1]) != 1 or \
                    two.get((here, n), 0) >= 2:
                continue
            if not self.cell_open_to(here, nb) or not self.cell_open_to(nb, n):
                continue
            two[(here, n)] = two.get((here, n), 0) + 1
            self.log(f'{why}: to cell {n} by way of {nb}, square on into each')
            if not self.enter_cell_square(nb, robot, f'by way of {nb} to {n}'):
                continue
            now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
            if cells.of(now[0], now[1]) != nb:
                return True
            self.enter_cell_square(n, now, f'on from {nb} into {n}')
            return True
        return False

    def start_edge_unseen(self, a, b, mx, my, ux, uy):
        """An edge of the start cell that the SLAM map has never seen counts as walled. Real dog
        26 Nov 17:40: the scan drops hits within 0.45 m (range_min), the start cell's walls stood
        0.3-0.5 m off the base and never reached the map, and the explorer took the walled
        start/kitchen edge for open, pushing into it. Half or more of the strip across the edge
        (its middle 0.8 m, 0.15 m either side) unknown = unseen."""
        cells = self.cells
        st = cells.of(*cells.bounds.start[:2])
        if st not in (a, b) or getattr(self, 'map', None) is None:
            return False
        g = Grid.from_msg(self.map)
        H, W = g.data.shape
        unk = n = 0
        for k in range(-8, 9):
            t = 0.05 * k
            for dd in (-0.15, 0.0, 0.15):
                i, j = g.cell(mx - uy * t + ux * dd, my + ux * t + uy * dd)
                n += 1
                if not (0 <= i < H and 0 <= j < W) or g.data[i, j] < 0:
                    unk += 1
        return unk >= 0.5 * n

    def cell_open_to(self, a, b):
        """No wall on the SLAM map between the middles of cells a and b (unseen counts as
        open; the curtain's cloth counts as a wall)."""
        (ax, ay), _ = cell_centre(self.cells, a)
        (bx, by), _ = cell_centre(self.cells, b)
        # across the shared edge only (0.3 m either side): walls stand on cell edges, while
        # terrain inside a cell (blocks, checker) marks the map too and made the open way
        # north on 541, (3,3) -> (4,3), read as walled (r330 F: never offered)
        d = math.hypot(bx - ax, by - ay)
        if d < 1e-6:
            return True
        # a seen room's cell is a dead end: once the dog has stood in it, the way it came in
        # is its only opening. 552's bathroom (1,2) is walled S/E/N, the walls' board joints
        # read open, and the walk tried (1,1) and (2,2) through them from inside the room for
        # 45 s each, often twice (notes/sim_worker/start_pocket_552.md)
        first = self.cells.first
        if a in first and b not in first and a in self.room_cells():
            return False
        ux, uy = (bx - ax) / d, (by - ay) / d
        mx, my = (ax + bx) / 2, (ay + by) / 2
        if MissionRunner.start_edge_unseen(self, a, b, mx, my, ux, uy):
            return False
        if self.in_sight(mx - 0.45 * ux, my - 0.45 * uy, mx + 0.3 * ux, my + 0.3 * uy,
                         near=0.0):
            return True
        # a terrain cell at the edge marks the map like a wall: 541 r337 J stood in (3,3) with
        # terrain_cell 38 0.47 m ahead and (4,3), the only way to the stairs, was never offered
        for o in (self.obstacles.obstacles if self.obstacles else []):
            if o.crossed or not (o.type.startswith('terrain') or o.type == 'course_step'):
                continue
            if o.id in getattr(self, 'not_cells', ()):
                # pushed at and found a wall foot, not a cell: 559's terrain_cell 1 at (0.5,1.9)
                # is the foot of the sealed y=2.04 wall and kept it "open" (r419 H b: 3 picks
                # of (0,2) through it, the last a 1.10 m straight walk into the wall)
                continue
            ox, oy, oyaw = pose_xyyaw(o.entry_pose)
            if math.hypot(ox - mx, oy - my) >= 0.7:
                continue
            # and it runs across this edge: 559's tilted terrain and gravel 0.5 m short of the
            # sealed y=2.04 wall opened it, and (1,2)/(0,2) were tried through that wall from
            # the south for 45-90 s (r412-r414, notes/sim_worker/stairs_pocket_559.md)
            cy, sy = math.cos(oyaw), math.sin(oyaw)
            if abs(cy * ux + sy * uy) < 0.7:
                b_ = getattr(self, 'bounds', None)
                if b_ is not None and b_.inside(ox, oy, 0.2) and \
                        not b_.inside(ox + 0.5 * cy, oy + 0.5 * sy, 0.0) and \
                        math.hypot(ox - mx, oy - my) < 0.6 and \
                        not self.wall_line_on_edge(mx, my, ux, uy):
                    # its yaw points out through the outer wall, so it was seen side-on and
                    # its real axis is unknown: 541's checker on the (2,3)/(3,3) doorway by
                    # the west wall, tracked at (0.37,2.58) yaw 178, shut the only way north
                    # (r514 D, likely r495/r500/r502/r512 too); every pass crossed it there
                    return True
                continue
            along = cy * (mx - ox) + sy * (my - oy)
            if -0.25 <= along <= max(float(o.depth), 0.0) + 0.25 and \
                    abs(-sy * (mx - ox) + cy * (my - oy)) < 0.6:
                if along > 0.5 * max(float(o.depth), 0.0) and self.wall_line_on_edge(mx, my,
                                                                                    ux, uy):
                    # its far edge with a wall along it on the map: the way on from that cell
                    # turns. 547's ramp in (3,2) opened the walled (3,2)->(4,2) and plan runs
                    # went for it (r467 F b ~20 s, r469 H b 108 s stuck at (1.4,3.0))
                    continue
                return True
        return False

    def map_dead_ends(self, keep):
        """caven 26 Nov 14:16Z: "use the lidar to tell that its a dead end, and then to not walk
        into that room". Cells never stood in with three of their four sides a wall on the SLAM
        map (inner edges by edge_walled, outline sides by the wall line at the outline): rooms
        sit only in dead ends, so never entered (photographed from the opening). Not a cell in
        keep (start, the stairs' / curtain's cells) nor one holding a 0.60 m+ track (maybe the
        stairs). A side not yet seen as wall leaves the cell to the photo check. Cached per map
        message. LITE3_MAP_DEAD_ENDS=false turns it off."""
        cells = getattr(self, 'cells', None)
        if cells is None or getattr(self, 'map', None) is None or \
                os.environ.get('LITE3_MAP_DEAD_ENDS', 'true').lower() in ('0', 'false', 'no'):
            return set()
        key = (id(self.map), len(cells.first), tuple(sorted(keep, key=str)))
        ck = getattr(self, '_map_dead_cache', None)
        if ck is not None and ck[0] == key:
            return set(ck[1])
        tall = set()
        for o in (self.obstacles.obstacles if getattr(self, 'obstacles', None) else []):
            ex_, ey_, eyaw_ = pose_xyyaw(o.entry_pose)
            if float(getattr(o, 'max_height', 0.0) or 0.0) >= 0.60 and \
                    o.type not in ('curtain', 'curtain?'):
                for k_ in (0.0, 0.5):
                    tall.add(cells.of(ex_ + k_ * math.cos(eyaw_), ey_ + k_ * math.sin(eyaw_)))
            if getattr(o, 'confirmed', False):
                # a tile's faces read as walls on the 2D map: no cell beside a confirmed track
                # is a map dead end (sim R149/150: (2,1) between the start and the stairs, a
                # floor cell among tiles, marked in E1359, L1363r, G1352)
                for k_ in (-0.5, 0.0, 0.5, max(float(o.depth), 0.3) + 0.5):
                    tall.add(cells.of(ex_ + k_ * math.cos(eyaw_), ey_ + k_ * math.sin(eyaw_)))
        syaw = cells.bounds.start[2]
        half = cells.cell / 2
        out = set()
        for i in range(cells.ni):
            for j in range(cells.nj):
                c = (i, j)
                if c in cells.first or c in keep or c in tall:
                    continue
                (cx, cy), _ = cell_centre(cells, c)
                walled = 0
                outline = False
                for k in range(4):
                    a = syaw + k * math.pi / 2
                    ox, oy = math.cos(a), math.sin(a)
                    m = cells.of(cx + cells.cell * ox, cy + cells.cell * oy)
                    if m is not None:
                        w_ = self.edge_walled(c, m)
                    else:
                        outline = True
                        w_ = any(self.wall_line_on_edge(cx + (half + d) * ox, cy + (half + d) * oy,
                                                        ox, oy) for d in (0.0, -0.1, 0.1))
                    walled += 1 if w_ else 0
                # (rooms sit on the course's edge: the real course's kitchen, workshop, clinic
                # and market, the sims' trial rooms. An inner cell's "walls" were tiles)
                if walled >= 3 and outline:
                    out.add(c)
        logged = self.__dict__.setdefault('map_dead_logged', set())
        for c in sorted(out - logged):
            logged.add(c)
            self.log(f'dead end {c}: not entering (lidar)')
        self._map_dead_cache = (key, set(out))
        return out

    def edge_walled(self, a, b):
        """A wall along the edge between neighbour cells a and b on the SLAM map, searched
        0.15 m either side of the grid's edge line (the grid can sit 0.1-0.15 m off the real
        walls when the start fit doesn't run). Real dog 26 Nov: square-on walks from (0,2) into
        the kitchen (0,1) through the wall, twice, the kitchen unit behind it tracked as
        terrain_cell 5/6."""
        cells = getattr(self, 'cells', None)
        if cells is None or a is None or b is None or \
                abs(a[0] - b[0]) + abs(a[1] - b[1]) != 1:
            return False
        (ax, ay), _ = cell_centre(cells, a)
        (bx, by), _ = cell_centre(cells, b)
        d = math.hypot(bx - ax, by - ay)
        if d < 1e-6:
            return False
        ux, uy = (bx - ax) / d, (by - ay) / d
        mx, my = (ax + bx) / 2, (ay + by) / 2
        # a tile's own face on that edge marks the map too: a track entered across this edge
        # (entry within 0.35 m of its middle, crossing along it) means a tile, not a wall
        for o in (self.obstacles.obstacles if getattr(self, 'obstacles', None) else []):
            ex, ey, eyw = pose_xyyaw(o.entry_pose)
            if math.hypot(ex - mx, ey - my) < 0.35 and \
                    abs(math.cos(eyw) * ux + math.sin(eyw) * uy) > 0.7:
                return False
        return any(self.wall_line_on_edge(mx + k * ux, my + k * uy, ux, uy)
                   for k in (0.0, -0.1, 0.1, -0.15, 0.15))

    def wall_line_on_edge(self, mx, my, ux, uy):
        """A wall along the cell edge through (mx, my) (normal (ux, uy)) on the SLAM map: 60%+
        of the points along its middle 0.8 m occupied within 0.08 m of the edge line."""
        if getattr(self, 'map', None) is None:
            return False
        g = Grid.from_msg(self.map)
        H, W = g.data.shape
        hit = n = 0
        for k in range(-8, 9):
            t = 0.05 * k
            n += 1
            for d in (-0.08, -0.04, 0.0, 0.04, 0.08):
                i, j = g.cell(mx - uy * t + ux * d, my + ux * t + uy * d)
                if 0 <= i < H and 0 <= j < W and g.data[i, j] >= OCC_MIN:
                    hit += 1
                    break
        return hit >= 0.6 * n

    def cell_walk_has_options(self, robot):
        """An unvisited, unblocked, open cell next to the dog's cell or any visited one."""
        cells = self.cells
        blocked = getattr(self, 'cw_blocked', set())
        cur = cells.of(robot[0], robot[1])
        checked = 0
        for c in ([cur] if cur is not None else []) + list(cells.last):
            for n in cells.neighbours(c):
                if n not in cells.first and (c, n) not in blocked and self.cell_open_to(c, n):
                    # and Nav2 can get there: 541's other way from the start is a blocks
                    # cell never passable from there, 25-35 s lost before the curtain
                    # anyway (r312 laptop, 2 of 3 runs)
                    (nx, ny), _ = cell_centre(cells, n)
                    if self.plan_path(nx, ny) is not None:
                        return True
                    checked += 1
                    if checked >= 6:
                        return False
        return False

    def cell_walk_pick(self, targets, robot, state, left, reserve):
        """explore_mode 'cells': the one next target, as an explore target tuple, or None to
        fall back to the usual ranking (nothing left to walk to).
        - must-dos first: a typed curtain (or a curtain to look at), then typed stairs past it
        - else the committed cell: the next unvisited cell, kept until the dog stands in it or
          two tries failed (then that cell is blocked)
        - a new one: an unvisited open neighbour of the dog's cell, furthest along the course
          first and cells with a stairs lead in or next to them before others; with none, the
          unvisited neighbour of the most recently visited cell that has one (backtracking)
        No glimpse chasing: walking into a cell and facing its walls is what types things."""
        cells = self.cells
        # must-dos
        cw = self.curtain_waiting(state)
        ct = [t for t in targets if t[1] != 'frontier' and t[2][0].id in cw]
        # the best-seen curtain first: 549 r433 E took a one-look curtain? 20 (one vote) as
        # "curtain first" and never tried the real one (18, 17 looks, curtain 10 votes)
        ct.sort(key=lambda t: (not t[2][0].confirmed, -int(t[2][0].observations)))
        if not ct and not self.done_curtain():
            ct = [t for t in targets if t[1] == 'inspect' and t[2][0].type == 'curtain' and
                  math.hypot(t[2][1] - robot[0], t[2][2] - robot[1]) < 3.0]
        if not ct and not self.done_curtain() and \
                time.monotonic() - getattr(self, 'cw_curtain_defer_t', 1e18) > 45.0:
            # the other way led round past it (r317 J 541: never crossed, no curtain points):
            # any typed curtain gateway, nearest first, once the 45 s are used up
            # (or a curtain? left for later still waiting for its look, at any distance: 546
            # r350 D looked at curtain? 4 once from 1 m, it stayed untyped, and the walk
            # spent the rest of the run in blocked start-side cells)
            sus = getattr(self, 'curtain_suspects', set())
            ct = sorted([t for t in targets if
                         (t[1] == 'gateway' and t[2][0].type == 'curtain') or
                         (t[1] == 'inspect' and t[2][0].id in sus)],
                        key=lambda t: (t[1] != 'gateway',
                                       math.hypot(t[2][1] - robot[0], t[2][2] - robot[1])))
            did = getattr(self, 'cw_curtain_defer_id', None)
            if not ct and did is not None:
                # the curtain left for later has no target any more (unconfirmed, and its look
                # already done): straight from its track. 558 r450 B: curtain 6 (5 curtain
                # votes) put off at 34 s, never a gateway or a look again, never crossed
                o = next((o for o in (self.obstacles.obstacles if self.obstacles else [])
                          if o.id == did), None)
                if o is not None and not o.crossed and o.id not in state['crossed'] and \
                        o.id not in state['blocked'] and state['cross_fail'].get(o.id, 0) < 2:
                    ox, oy, oyaw = pose_xyyaw(o.entry_pose)
                    ct = [(0.0, 'gateway', (o, ox - 0.85 * math.cos(oyaw),
                                            oy - 0.85 * math.sin(oyaw)))]
                    self.get_logger().info(f'walk: curtain {did} left for later: from its track',
                                           throttle_duration_sec=20.0)
        if ct and self.zones_hold() and self.cell_walk_has_options(robot):
            self.get_logger().info(f'walk: curtain {ct[0][2][0].id} seen: this side first '
                                   '(zones)', throttle_duration_sec=20.0)
            ct = []
        if ct and self.get_parameter('curtain_policy').value == 'last':
            # caven 2026-11-15 (sets 18-20): the curtain is a shortcut past half the course,
            # its rooms and often the way out. With another way on, take that first; the
            # curtain when the walk has nowhere left to go, or with ~90 s more than the exit
            # needs (a crossing and a check take 40-60 s)
            # (+30 s more with the stairs still to do: on 541 they sit past the curtain)
            short = left is not None and \
                left < reserve + (90.0 if self.done_type('stairs') else 120.0)
            # at most 45 s of the other way: r313 J and H spent 90-140 s in the start area's
            # dead ends (541, 545, 546) and crossed the curtain at 150-220 s
            t_def = self.__dict__.setdefault('cw_curtain_defer_t', time.monotonic())
            self.__dict__.setdefault('cw_curtain_defer_id', ct[0][2][0].id)
            # where it stood when it first left the curtain: the side it can be reached from
            self.__dict__.setdefault('cw_curtain_seen_cell', cells.of(robot[0], robot[1]))
            if time.monotonic() - t_def > 45.0:
                short = True
            if not short and self.cell_walk_has_options(robot):
                self.get_logger().info(f'walk: curtain {ct[0][2][0].id} seen: the other way '
                                       'first', throttle_duration_sec=20.0)
                ct = []
            else:
                self.log(f'walk: curtain {ct[0][2][0].id} now '
                         f'({"time" if short else "nowhere else to go"})')
                # (time: under the reserve margin, or 45 s of the other way used up)
        lineup_cell = None
        force_goal = None
        if ct:
            # its line-up spot in another cell with no Nav2 way there (often on a terrain cell
            # Nav2 treats as a wall): walk into that cell first, the way the cell walk crosses
            # terrain. r317 D 546 and r313 laptop 541: back from the other way, both curtain
            # tries "Nav2 could not reach the pre-stage pose"
            o = ct[0][2][0]
            ex, ey, eyaw = pose_xyyaw(o.entry_pose)
            # the curtain hangs in the middle of its cell: a track up to 0.4 m off its row's
            # middle line is taken on it. 552 r431-r437 (notes/sim_worker/curtain_lineup_552.md):
            # the curtain at x 3.57 tracked at x 3.31-3.35; all 21 first-time crossings started
            # on the column (x 3.5-3.8), the 5 failures from the west / south-west
            eax = round(eyaw / (math.pi / 2)) * (math.pi / 2)
            sx, sy = self.onto_cell_line(ex, ey, eax)
            if math.hypot(sx - ex, sy - ey) < 0.4:
                ex, ey = sx, sy
            lx, ly = ex - 0.85 * math.cos(eyaw), ey - 0.85 * math.sin(eyaw)
            lc, cur0 = cells.of(lx, ly), cells.of(robot[0], robot[1])
            self.curtain_lineup_cell = lc
            lt = self.__dict__.setdefault('cw_lineup_tries', {})
            # ONE line-up rule (caven 2026-11-21): square up from the cell on its axis. When
            # Nav2 plans to the line-up spot (and no crossing failed yet), the crossing goes
            # now and squares up itself. Otherwise one go into the line-up cell (the
            # planner's route there in plan mode, else a cell walk, up to 40 s); if that does
            # not get there, cross from where the dog stands. (The off-column, cell-behind,
            # walled-behind and seen-from-cell variants are gone.)
            going = lc is not None and getattr(self, 'cw_target', None) == lc and \
                time.monotonic() - getattr(self, 'cw_target_t', 0.0) < 40.0
            pf = self.__dict__.setdefault('plan_force_t', {})
            # (or 2+ cells away: real dog 26 Nov full6, from the start cell one Nav2 leg to
            # curtain 2's pre-stage (3.08,-1.14), no progress, 3 tries, 45 s lost. Cell by
            # cell to the line-up cell first)
            need = lc is not None and cur0 is not None and lc != cur0 and \
                (self.plan_path(lx, ly) is None or state['cross_fail'].get(o.id, 0) > 0 or
                 abs(lc[0] - cur0[0]) + abs(lc[1] - cur0[1]) > 1)
            # "no route" for this line-up cell in the last 30 s: not forced again yet. The
            # planner recorded it and nothing read it: local trial 1 on 5b33de6 forced (3, 1)
            # and got "no route" 56 times in 33 s, every 0.35 s
            none_t = getattr(self, 'plan_force_none', {}).get(lc)
            recent_none = none_t is not None and time.monotonic() - none_t < 30.0
            if need and not recent_none and self.get_parameter('explore_mode').value == 'plan' and \
                    abs(lc[0] - cur0[0]) + abs(lc[1] - cur0[1]) > 1 and \
                    time.monotonic() - pf.setdefault(o.id, time.monotonic()) < 40.0:
                if getattr(self, 'plan_force_goal', None) != lc:
                    self.log(f'walk: curtain {o.id}: the planner\'s route to its line-up cell '
                             f'{lc} (one go)')
                    self.cw_target = None
                force_goal = lc
                ct = []
            elif need and o.id not in pf and (lt.get(o.id, 0) < 1 or going):
                if not going:
                    lt[o.id] = lt.get(o.id, 0) + 1
                    self.log(f'walk: curtain {o.id}: no Nav2 way to its line-up spot '
                             f'({lx:.2f},{ly:.2f}): into its line-up cell {lc} first (one go)')
                lineup_cell = lc
                ct = []
            elif need and lc not in cells.first and len(cells.first) < cells.ni * cells.nj \
                    and self.plan_path(lx, ly) is None and \
                    getattr(self, 'curtain_wait_visits', {}).get(o.id) != len(cells.first):
                # its line-up cell never stood in and no Nav2 way there: the only way in may be
                # past something not crossed yet (trial 1: curtain 8's line-up cell (3, 1) is
                # reached only from (3, 2), after the stairs). Crossing from here is two failed
                # pre-stage tries, ~20 s each (D tr485 / G tr484 t1). Later, once a new cell
                # has been visited
                self.__dict__.setdefault('curtain_wait_visits', {})[o.id] = len(cells.first)
                self.log(f'walk: curtain {o.id}: line-up cell {lc} never reached and no Nav2 '
                         'way there: on with the rest, back when a new cell is visited')
                self.decision('walk', f'curtain {o.id}', 'line-up cell unreachable for now')
                ct = []
            elif need and getattr(self, 'curtain_wait_visits', {}).get(o.id) == \
                    len(cells.first) and lc not in cells.first and \
                    len(cells.first) < cells.ni * cells.nj:
                ct = []
            elif need and abs(lc[0] - cur0[0]) + abs(lc[1] - cur0[1]) > 1 and \
                    self.plan_path(lx, ly) is None:
                # 2+ cells from the line-up cell, not reached, no Nav2 way: crossing from here
                # is a pre-stage Nav2 leg that fails (F tr1260 t1 from (1,0) two rows off, L
                # tr1268, B tr1281 t1). On with the rest; back when a new cell is visited
                self.__dict__.setdefault('curtain_wait_visits', {})[o.id] = len(cells.first)
                self.log(f'walk: curtain {o.id}: line-up cell {lc} 2+ cells off, not reached and '
                         'no Nav2 way there: on with the rest, back when a new cell is visited')
                ct = []
            elif need and cur0 in self.__dict__.get('curtain_from_cells', {}).get(o.id, set()) \
                    and (self.time_left() or 1e9) > 150.0:
                # crossed "from here" before from this cell and it failed (L tr1268 t1: curtain 6
                # from (2, 1) twice, 3 Nav2 tries each, ~30 s each): once a cell
                self.get_logger().info(f'walk: curtain {o.id}: tried from cell {cur0} before: '
                                       'on with the rest', throttle_duration_sec=20.0)
                ct = []
            elif need:
                self.__dict__.setdefault('curtain_from_cells', {}).setdefault(o.id, set()).add(cur0)
                self.get_logger().info(f'walk: curtain {o.id}: line-up cell {lc} not reached '
                                       'in one go: crossing from here',
                                       throttle_duration_sec=20.0)
        self.plan_force_goal = force_goal
        if ct:
            if getattr(self, 'decided_curtain', None) != ct[0][2][0].id:
                self.decided_curtain = ct[0][2][0].id
                self.decision('walk', f'curtain {ct[0][2][0].id}', 'curtain first, cross now')
            self.get_logger().info(f'walk: curtain {ct[0][2][0].id}: curtain first',
                                   throttle_duration_sec=20.0)
            self.cw_target = None
            return ct[0]
        if lineup_cell is not None:
            if getattr(self, 'cw_target', None) != lineup_cell:
                self.cw_tries = {}
                self.cw_pick_t = self.cw_target_t = time.monotonic()
                self.cw_from = cells.of(robot[0], robot[1])
            self.cw_target = lineup_cell
        if self.done_curtain() and not self.done_type('stairs') and lineup_cell is None:
            # the stairs' line-up spot on a platform / terrain cell Nav2 can't plan onto: the
            # open floor cell straight behind it on their axis first, as for the curtain
            # (011f964). 559 r411 J b: stairs 15 found at 98 s, line-up (0.6,2.5) on the
            # platform cell "not free floor", pre-stage unreachable twice, given up
            st0 = sorted([t for t in targets if t[1] == 'gateway' and
                          t[2][0].type == 'stairs' and self.past_curtain(t[2][0])],
                         key=lambda t: -min(t[2][0].observations, 30))
            if st0:
                o = st0[0][2][0]
                ex, ey, eyaw = pose_xyyaw(o.entry_pose)
                lx, ly = ex - 0.85 * math.cos(eyaw), ey - 0.85 * math.sin(eyaw)
                bx, by = ex - 1.87 * math.cos(eyaw), ey - 1.87 * math.sin(eyaw)
                lc, bc = cells.of(lx, ly), cells.of(bx, by)
                cur0 = cells.of(robot[0], robot[1])
                slt = self.__dict__.setdefault('cw_stairs_lineup_tries', {})
                if slt.get(o.id, 0) < 1 and None not in (lc, bc, cur0) and \
                        cur0 not in (lc, bc) and self.cell_open_to(bc, lc) and \
                        self.plan_path(lx, ly) is None:
                    (bcx, bcy), _ = cell_centre(cells, bc)
                    if self.plan_path(bcx, bcy) is not None:
                        slt[o.id] = 1
                        self.log(f'walk: stairs {o.id}: no Nav2 way to its line-up spot '
                                 f'({lx:.2f},{ly:.2f}): into cell {bc} behind it first')
                        lineup_cell = bc
                        if getattr(self, 'cw_target', None) != bc:
                            self.cw_tries = {}
                            self.cw_pick_t = self.cw_target_t = time.monotonic()
                            self.cw_from = cur0
                        self.cw_target = bc
        if self.done_curtain() and not self.done_type('stairs') and lineup_cell is None:
            st = [t for t in targets if t[1] == 'gateway' and t[2][0].type == 'stairs' and
                  self.past_curtain(t[2][0]) and not self.platform_edge(t[2][0])]
            # the better-seen stairs first (up to 30 clouds, then in the usual order): 542 r362
            # (laptop) went for a 12-cloud false stairs and crossed it, with the real one
            # (39) tracked, and had no time left for it
            st.sort(key=lambda t: -min(t[2][0].observations, 30))
            if st:
                if getattr(self, 'decided_stairs', None) != st[0][2][0].id:
                    self.decided_stairs = st[0][2][0].id
                    self.decision('walk', f'stairs {st[0][2][0].id}', 'stairs next, cross now')
                self.get_logger().info(f'walk: stairs {st[0][2][0].id}: stairs next',
                                       throttle_duration_sec=20.0)
                self.cw_target = None
                return st[0]
            # a "stairs?" glimpse close by: one look at it (540 r315 A stood by its stairs? 14
            # for 190 s and never looked)
            looked = self.__dict__.setdefault('cw_stairs_looks', set())
            sl = [t for t in targets if t[1] == 'inspect' and t[2][0].type == 'stairs' and
                  t[2][0].id not in looked and self.past_curtain(t[2][0]) and
                  self.stairs_shaped(t[2][0]) and
                  math.hypot(t[2][1] - robot[0], t[2][2] - robot[1]) < 2.5]
            # (in the dog's own row too: 541 r340 J b stood in the stairs cell (4,2) with
            # unknown 20 at (1.6,4.4) beside it and walked away)
            # an untyped glimpse close by in the far half too, deepest first: 541 r334 H b
            # had unknown 42 at (1.4,4.0), 0.6 m off the real stairs, in view 4 s after the
            # curtain; the one look went to a false stairs? nearer the start and it went east
            # (no count cap: the lead look budget covers all looks past the curtain)
            ulooked = self.__dict__.setdefault('cw_unknown_looks', set())
            ul = [t for t in targets if
                  t[1] == 'inspect' and t[2][0].type == 'unknown' and
                  t[2][0].id not in looked and self.past_curtain(t[2][0]) and
                  self.stairs_shaped(t[2][0]) and
                  math.hypot(t[2][1] - robot[0], t[2][2] - robot[1]) < 2.0]
            # (no "only leads further along / in the far half": caven 2026-11-21)
            # not where a look went already under another id: 547 r346 I took three looks at
            # stairs? 36, 41 and 46, all near (3.5,4.2), ~115 s, all false
            lxy = self.__dict__.setdefault('cw_look_xy', [])
            sl = sorted([t for t in sl + ul if all(
                math.hypot(t[2][1] - x, t[2][2] - y) > 0.8 for x, y in lxy)],
                key=lambda t: (math.hypot(t[2][1] - robot[0], t[2][2] - robot[1]),
                               t[2][0].type != 'stairs'))   # nearest lead first
            if sl and len(robot) > 2 and self.raised():
                # standing on a cell (raised or leaning): not a look behind. Turns there go in
                # 30 deg steps; 556 r488 H b turned -162 and -153 deg on the washboard for
                # looks at the false stairs? 5 behind it, 80 s
                def ahead_of(t):
                    b = math.atan2(t[2][2] - robot[1], t[2][1] - robot[0])
                    return abs(math.atan2(math.sin(b - robot[2]),
                                          math.cos(b - robot[2]))) < math.radians(90.0)
                sl = [t for t in sl if ahead_of(t)]
            if sl and self.get_parameter('plan_commit').value and \
                    self.get_parameter('explore_mode').value == 'plan':
                # committed: a glimpse is looked at only on the planned route (its look spot or
                # the track in a route cell)
                route = getattr(self, 'plan_path_cells', set()) or set()

                def on_route(t):
                    ox_, oy_, _ = pose_xyyaw(t[2][0].entry_pose)
                    return cells.of(t[2][1], t[2][2]) in route or cells.of(ox_, oy_) in route
                sl = [t for t in sl if on_route(t)]
            if sl and self.lead_looks_left():
                lxy.append((sl[0][2][1], sl[0][2][2]))
                # (the lead look budget, not a count: 541 r341 I took 9 looks, ~175 s)
                looked.add(sl[0][2][0].id)
                if sl[0][2][0].type == 'unknown':
                    ulooked.add(sl[0][2][0].id)
                self.decision('walk', f'look at {sl[0][2][0].type}? {sl[0][2][0].id}',
                              f'nearest lead, {getattr(self, "lead_look_spent", 0.0):.0f} s of '
                              'the look budget used')
                self.log(f'walk: stairs? {sl[0][2][0].id} close by: one look')
                self.cw_target = None
                return sl[0]
        cur = cells.of(robot[0], robot[1])
        if cur is None:
            return None
        blocked = self.__dict__.setdefault('cw_blocked', set())
        tries = self.__dict__.setdefault('cw_tries', {})
        tgt = getattr(self, 'cw_target', None)
        if tgt is not None and tgt != cur and tgt in self.room_cells():
            # found to be a room after it was picked: never walked into (caven 2026-11-21).
            # L785 t1: "cell (0, 2) is a room: not walking in", then a plan step walked the
            # committed (0, 2) anyway, off a tile edge, tilt 22 to the end
            self.log(f'walk: cell {tgt} is a room: dropping it')
            self.cw_target = None
            tgt = None
        if tgt is not None and cur is not None and tgt != cur and tgt not in cells.first and \
                abs(tgt[0] - cur[0]) + abs(tgt[1] - cur[1]) == 1 and \
                not self.dead_end_look_ok(tgt, cur, 'walk', raised_only=False):
            # every dead end, flat too: photo and VLM from the cell before, in only on "no
            # room" (caven 25 Nov card; real dog 26 Nov walked into the clinic and the market,
            # their labels came only once inside)
            self.cw_target = None
            tgt = None
        if tgt is not None and (tgt == cur or (tgt in cells.first and tgt != lineup_cell)):
            self.log(f'walk: in cell {tgt}')
            if tgt != cur:
                # picked again and again from the same cell without moving: tr30 B t1, "cell
                # (3, 2) -> cell (3, 1)" / "in cell (3, 1)" 63 times in ~15 s each loop, up on a
                # box (no Nav2, no square-on way), to the end of the run
                now = time.monotonic()
                rep = [t for t in self.__dict__.get('cw_in_repeats', {}).get((cur, tgt), [])
                       if now - t < 30.0] + [now]
                self.__dict__.setdefault('cw_in_repeats', {})[(cur, tgt)] = rep
                if len(rep) >= 5:
                    self.log(f'walk: cell {tgt} picked {len(rep)} times in 30 s from {cur} '
                             'without moving: blocked that way')
                    blocked.add((cur, tgt))
            tgt = None
        # (the walk to the curtain's line-up cell counts its own tries: r315 I blocked it in
        # 0.1 s as a stale pick of the same cell)
        if tgt is not None and tgt != lineup_cell:
            # a try is a real attempt: 4 s or more since the pick. A step that returned at once
            # (no plan, a look first) blocked cells in under a second (r311 J: three in 0.6 s)
            now = time.monotonic()
            quick = self.__dict__.setdefault('cw_quick', {})
            jf = self.__dict__.setdefault('cw_jump_free', {})
            if now - getattr(self, 'loc_jump_t', -1e9) < 10.0 and jf.get(tgt, 0) < 3:
                # (3 a cell: 558 r492 I a logged it 20 times in 5 s, re-picking while the
                # hold-off ran)
                jf[tgt] = jf.get(tgt, 0) + 1
                # a SLAM jump in the last 10 s: the map moved under the cell grid and the try
                # read it wrong. 556 r481/r483 (notes/sim_worker/curtain_jumps_556.md): 13 jumps
                # at +-6 deg in cell (4,1) after the curtain, 3 of r483 a's 5 blocked picks in
                # the rotated windows
                self.log(f'walk: a SLAM jump {now - self.loc_jump_t:.0f} s ago: this try at '
                         f'cell {tgt} does not count')
            elif getattr(self, 'cw_from', None) not in (None, cur) and \
                    self.cw_from in cells.first and \
                    abs(cur[0] - tgt[0]) + abs(cur[1] - tgt[1]) > 1 and \
                    self.__dict__.setdefault('cw_away_free', {}).get(tgt, 0) < 3:
                # (3 such passes a cell: 552 r490 A logged it 42 times in 24 s, standing still,
                # nothing on the way to the branch cell moving it)
                self.cw_away_free[tgt] = self.cw_away_free.get(tgt, 0) + 1
                # not in its branch cell yet, nor next to it: tries count from there. 556
                # (notes/sim_worker/washboard_west_556.md): (3,2) picked from (3,1) while the
                # dog stood in (4,0)/(4,1)/(5,1) 0.7-1.6 m away; both tries went before it got to
                # the washboard edge, the only way west to the stairs (5 of 18 tries got in,
                # all from (3,1) or the washboard's own edge)
                self.log(f'walk: not at the branch cell {self.cw_from} for cell {tgt} yet: '
                         'this is not a try')
            elif now - getattr(self, 'cw_pick_t', 0.0) >= 4.0 or quick.get(tgt, 0) >= 3:
                tries[tgt] = tries.get(tgt, 0) + 1
                quick[tgt] = 0
            else:
                quick[tgt] = quick.get(tgt, 0) + 1
            self.cw_pick_t = now
            # or 45 s on one cell however many tries: r316 G spent 81 s on (1,0) in one long
            # walk that never returned
            # 25 s with a tracked low cell (terrain, course step) leading into it: cross that
            # sooner. 552 r522/r523 I: (0,2) from (0,3) took two 45 s Nav2 spells before
            # course_step 15/18 into it was crossed, 60-180 s each run
            cap = 45.0
            if tgt not in self.__dict__.get('cw_block_cross', set()) and any(
                    t[1] == 'gateway' and t[2][0].type not in ('curtain', 'stairs', 'unknown') and
                    t[2][0].id not in getattr(self, 'curtain_suspects', set()) and
                    self.target_cell('gateway', t[2]) == tgt for t in targets):
                cap = 25.0
            if now - getattr(self, 'cw_target_t', now) > cap:
                self.log(f'walk: {cap:.0f} s on cell {tgt} without getting in')
                tries[tgt] = 2
            if tries.get(tgt, 0) >= 2:
                # a tracked terrain cell leading into it: cross that once before calling the
                # way blocked. 556 r441 a / r443 G a: (3,2) "not reached from (3,1) in 2 tries"
                # by Nav2, the washboard at its edge the only way west to the stairs
                bx_ = self.__dict__.setdefault('cw_block_cross', set())
                if tgt not in bx_:
                    def into(t):
                        ex, ey, eyw = pose_xyyaw(t[2][0].entry_pose)
                        if self.bounds is not None and not self.bounds.inside(
                                ex + 0.5 * math.cos(eyw), ey + 0.5 * math.sin(eyw), 0.2):
                            return False
                        return cells.of(ex, ey) == tgt or \
                            self.target_cell('gateway', t[2]) == tgt
                    fr0_ = getattr(self, 'cw_from', None) or cur
                    if self.edge_walled(fr0_, tgt):
                        # a tall track behind a wall makes no box crossing through it (real dog
                        # 26 Nov: the kitchen unit behind the start-kitchen wall)
                        self.log(f'walk: a wall on the map between {fr0_} and {tgt}: no crossing '
                                 'through it')
                        into = (lambda t: False)  # noqa: E731
                    g = [t for t in targets if t[1] == 'gateway' and
                         t[2][0].type not in ('curtain', 'stairs') and
                         t[2][0].id not in getattr(self, 'curtain_suspects', set()) and
                         into(t)]
                    if not g:
                        # a track that stopped a walk into it (last 2 min), lying along the
                        # way in: 552 r528 I b, "navigate_to_pose stopped: terrain_cell 6 /
                        # course_step 9 0.74 m ahead" on (0,3) -> (0,2), neither pointing at
                        # (0,2) by its pose; blocked after 90 s, (0,2) at 227 s (the cells run
                        # crossed course_step 8 at 68 s)
                        gs = getattr(self, 'guard_stops', {})
                        fr_ = getattr(self, 'cw_from', None) or cur
                        if fr_ is not None:
                            (fx_, fy_), _ = cell_centre(cells, fr_)
                            (tx_, ty_), _ = cell_centre(cells, tgt)
                            way = math.atan2(ty_ - fy_, tx_ - fx_)

                            def along_way(t):
                                ex, ey, eyw = pose_xyyaw(t[2][0].entry_pose)
                                if self.edge_walled(fr_, tgt) or math.cos(eyw - way) < 0.7:
                                    return False
                                return cells.of(ex, ey) in (fr_, tgt) and (
                                    self.bounds is None or self.bounds.inside(
                                        ex + 0.5 * math.cos(way), ey + 0.5 * math.sin(way), 0.2))
                            g = [t for t in targets if t[1] == 'gateway' and
                                 t[2][0].type not in ('curtain', 'stairs') and
                                 t[2][0].id not in getattr(self, 'curtain_suspects', set()) and
                                 now - gs.get(t[2][0].id, -1e9) < 120.0 and along_way(t)]
                    if g and BOX_TILES:
                        # (no crossing into a tile dead end this way either: G tr518 t1)
                        cc_ = cells.of(robot[0], robot[1])
                        g = [t for t in g if self.obstacle_kind(t[2][0]) != 'terrain' or
                             self.crossing_dead_end(t[2][0], cc_) is None]
                    if g:
                        bx_.add(tgt)
                        g.sort(key=lambda t: math.hypot(t[2][1] - robot[0], t[2][2] - robot[1]))
                        tries[tgt] = 0
                        self.cw_pick_t = self.cw_target_t = time.monotonic()
                        first = self.gateway_cell_first(g[0], robot)
                        if first is not None:
                            # the crossing itself next pick, by the no-Nav2-way branch
                            self.__dict__.setdefault('cw_nav_failed', set()).add(tgt)
                            return first
                        self.log(f'walk: cell {tgt} not reached by Nav2 in 2 tries: crossing '
                                 f'{g[0][2][0].type} {g[0][2][0].id} into it')
                        return g[0]
                # the way in from that side only: 541's stairs cell is walled to the south and
                # open to the west (r312 H blocked it outright from the south)
                fr = getattr(self, 'cw_from', cur)
                nf_ = self.__dict__.setdefault('cw_nav_failed', set())
                if self.get_parameter('explore_mode').value == 'plan' and tgt not in nf_ and \
                        tgt not in getattr(self, 'cw_wall_hit', set()) and \
                        tgt not in getattr(self, 'cw_nav_retry', set()):
                    # the look and one straight walk before calling it blocked: 547 r507 I b
                    # blocked (3,3) from (3,2) after 2 Nav2 tries at 153 s, went 92 s west
                    # and back, then "walking 1.04 m straight at it" got in at once
                    self.__dict__.setdefault('cw_nav_retry', set()).add(tgt)
                    nf_.add(tgt)
                    tries[tgt] = 0
                    self.log(f'walk: cell {tgt} not reached by Nav2 from {fr} in 2 tries: '
                             'a look and a straight walk before calling it blocked')
                    self.cw_pick_t = self.cw_target_t = time.monotonic()
                    return 'acted'
                sq_ = self.__dict__.setdefault('cw_box_square', set())
                robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
                if BOX_TILES and (fr, tgt) not in sq_ and robot is not None and \
                        cells.of(robot[0], robot[1]) == fr and \
                        abs(tgt[0] - fr[0]) + abs(tgt[1] - fr[1]) == 1 and self.on_box_tile():
                    # on a box beside it: the 2 tries were refusals (no Nav2 leg off a box),
                    # not walks. One real square-on walk first. D tr117 t1: (1, 0) "blocked
                    # that way" from the troughs within 10 s, then frozen at tilt 23
                    sq_.add((fr, tgt))
                    tries[tgt] = 0
                    self.log(f'walk: cell {tgt} not reached from {fr} on a box: one square-on '
                             'walk before calling it blocked')
                    if self.enter_cell_square(tgt, robot, f'walk off a box into {tgt}'):
                        self.cw_pick_t = self.cw_target_t = time.monotonic()
                        return 'acted'
                self.log(f'walk: cell {tgt} not reached from {fr} in 2 tries: blocked that way')
                # Nav2 had a plan and made no progress: next time treat it as no plan (a look,
                # then one straight walk). 548 r330 E: (0,2) by Nav2 "no progress" for 225 s
                self.__dict__.setdefault('cw_nav_failed', set()).add(tgt)
                blocked.add((fr, tgt))
                tries[tgt] = 0
                tgt = None
        if tgt is None:
            lead_cells = set()
            # leads seen 5+ times and 0.13 m+ high (or typed stairs): a firmer pull. 546
            # r475 D: unknown 14 at (0.65,3.31), the real stairs seen 7 times, made (3,3) the
            # lead from 82 s to 286 s while the walk went (3,1) -> (3,0) -> (4,1); every run
            # that stepped into (2,3) right after the curtain passed (r455, r459, r467, r471)
            strong_leads = set()
            # no leads once the stairs are crossed: 548 r383 J took a 30 s side trip to (5,2)
            # and (5,3) on "stairs lead" picks after them
            if self.done_curtain() and not self.done_type('stairs'):
                live = list(self.obstacles.obstacles if self.obstacles else [])
                ids = {o.id for o in live}
                # a seen room's cell is a dead end, its props no stairs: 556 r441 H b followed
                # unknown? 40 / hint 43, kitchen props on its platform at (3.7,5.2-5.3), into
                # the north-east corner while the stairs were in the west column
                rooms = self.room_cells()
                lead_ids = {}
                # remembered stairs glimpses the detector dropped count like unknowns: r318 H
                # remembered the real one at 41 s / 72 s and no pick went near it
                hint_obs = [o for o in list(getattr(self, 'hints', {}).values()) if o.id not in ids]
                # a remembered hint now under a confirmed non-stairs track is that track: 556
                # r405/r406/r408 hints 36, 40, 34 were typed terrain_cell later, stayed leads
                known = [pose_xyyaw(t.entry_pose)[:2] for t in live
                         if t.confirmed and t.type not in ('unknown', 'stairs')]
                hint_obs = [h for h in hint_obs
                            if not near_any(pose_xyyaw(h.entry_pose)[:2], known, 0.6)]
                ever = getattr(self, 'ever_stairs', set())
                for o in live + hint_obs:
                    hint = o.id not in ids
                    if not self.stairs_shaped(o):
                        continue
                    if hint and not o.crossed and o.id in ever:
                        # a remembered glimpse already passed the stairs-like check (step 0.12+,
                        # 0.18 m+ high): counts as tall. 549 r391 G a: the real stairs remembered
                        # at 86 s in the unvisited west column were cut by the reach rule
                        o = SimpleNamespace(id=o.id, crossed=False, type='unknown',
                                            entry_pose=o.entry_pose,
                                            max_height=max(0.2, getattr(o, 'max_height', 0.0)),
                                            observations=getattr(o, 'observations', 1))
                    # a low unknown seen once is no stairs lead: 549 r391 G unknown? 21 (step
                    # 0.08, x1) and 20 (0.07, x1) sent both runs east, away from the stairs
                    if not hint and o.type == 'unknown' and \
                            getattr(o, 'max_height', 0.0) < 0.15 and \
                            getattr(o, 'observations', 2) < 2:
                        continue
                    # nor a low step however often seen: 546 r447 D unknown 13, a 0.05 m step at
                    # (1.43,2.36), made (2,1)/(2,3)/(3,2) the leads and the walk went east (the
                    # real flight's first step reads 0.13-0.16 m)
                    if not hint and o.type == 'unknown' and \
                            getattr(o, 'max_height', 0.0) < 0.15 and \
                            getattr(o, 'entry_step_height', 0.1) < 0.08:
                        continue
                    # typed stairs only now: unknown/hint leads were mostly false and walked the
                    # dog away from 541's real stairs (r314-r315 I, J: "stairs lead" picks south)
                    # Untyped ones count too when they are further along than any cell
                    # visited yet: 541's unknowns 30/32 by the real stairs (r316 J) while the
                    # walk went (3,2)->(3,1)->(3,0), away from them
                    if o.crossed or o.type not in ('stairs', 'unknown'):
                        continue
                    # one look done (or tried) and still not confirmed stairs: no lead. 547
                    # r348 F a: stairs? 7 at (2.0,4.0), no look spot, still pulled the walk
                    # to (3,1)/(2,1) while the stairs are at y 5.6
                    lk = getattr(self, 'cw_stairs_looks', set())
                    # (unless every look spot was out of reach: the look never happened. 556
                    # r489 H b saw the real stairs? 31 at (0.2,4.1) from the curtain exit, the
                    # look spot west of the washboard was out of reach, the lead went with it
                    # and the plan went north-east, never to (3,2))
                    if o.id in lk and not (o.type == 'stairs' and
                                           getattr(o, 'confirmed', False)) and \
                            not getattr(self, 'look_fail', {}).get(o.id):
                        continue
                    if not self.past_curtain(o):
                        continue
                    lc = cells.of(*pose_xyyaw(o.entry_pose)[:2])
                    if lc is None:
                        continue
                    # (no "unknown leads only beyond the furthest row reached": caven
                    # 2026-11-21, no assumption about where the stairs are)
                    tall = getattr(o, 'max_height', 0.0) >= 0.2
                    if o.type != 'stairs' and lc in cells.first:
                        # already stood in and looked at, still untyped: not the stairs. The
                        # set 17 541 video looped round the logs cell (2.4,3.4) on such leads
                        # and never tried the west column with the real stairs entry
                        # A tall one: its unvisited neighbours instead, the stairs seen side-on
                        # from the cell beside them. 546's stairs at x 0.51 read as unknown or
                        # stairs? at (1.1-1.5,3.3) from the east, and the walk went east every
                        # time (r365-r367 G, H, J)
                        if tall:
                            # within 0.3 m of an edge: only the cell across that edge. 541
                            # r484 D: unknown? 18 at (2.0,2.4), on the (2,2)/(2,1) edge, made
                            # (2,1), (2,3) and (3,2) leads, and the walk took (3,2) away from
                            # the stairs column
                            (lcx, lcy), _ = cell_centre(cells, lc)
                            ox_, oy_ = pose_xyyaw(o.entry_pose)[:2]
                            half = 0.5 * cells.cell
                            nbs = list(cells.neighbours(lc))
                            near = []
                            for n in nbs:
                                (ncx, ncy), _ = cell_centre(cells, n)
                                ex, ey = (lcx + ncx) / 2, (lcy + ncy) / 2
                                ux, uy = (ncx - lcx) / (2 * half), (ncy - lcy) / (2 * half)
                                if abs((ox_ - ex) * ux + (oy_ - ey) * uy) < 0.3:
                                    near.append(n)
                            for n in (near or nbs):
                                if n not in cells.first and n not in rooms:
                                    lead_cells.add(n)
                                    lead_ids.setdefault(n, []).append(o.id)
                        continue
                    if lc in rooms:
                        continue
                    lead_cells.add(lc)
                    lead_ids.setdefault(lc, []).append(o.id)
                    if getattr(o, 'observations', 1) >= 5 and (
                            o.type == 'stairs' or getattr(o, 'max_height', 0.0) >= 0.13):
                        strong_leads.add(lc)
                    elif getattr(self, 'look_fail', {}).get(o.id):
                        # a look that never happened (spot out of reach): still a firm lead
                        strong_leads.add(lc)
                if lead_ids:
                    self.get_logger().info(f'walk: stairs leads {dict(sorted(lead_ids.items()))}',
                                           throttle_duration_sec=20.0)
            self.cw_strong_leads = strong_leads
            self.cw_lead_cells = lead_cells
            far = self.done_curtain() and not self.done_type('stairs')
            live_obs = [o for o in (self.obstacles.obstacles if self.obstacles else [])
                        if not o.crossed]
            open_to = self.cell_open_to
            crow = self.curtain_row()

            def frontier_cells():
                """Unvisited cells next to a visited one (or the dog's), open on the map from
                it, not blocked from it: (n, from cell). The dog's own neighbours first."""
                seen = {}
                for c in [cur] + sorted(list(cells.last), key=lambda c: -cells.last[c]):
                    for n in cells.neighbours(c):
                        if n in cells.first or n in seen or (c, n) in blocked or \
                                not open_to(c, n):
                            continue
                        if self.behind_curtain(n, lead_cells):
                            # (behind_curtain: the one stay-past-the-curtain rule)
                            # not back behind the curtain while the stairs are to find: r311
                            # G walked 71 s at a start-side cell through the curtain again.
                            # By rows from the cloth's cell, not metres from its far point:
                            # 559's stairs pocket (1,2)/(0,2) sits beside the curtain cell
                            # and a deep or skewed track's far point dropped it (r411-r415)
                            continue
                        seen[n] = c
                return seen

            def options():
                """Ranked by the walk there (Nav2 plan length; no plan costs 2.5x the straight
                line + 1 m), less: 1 m for a neighbour of the dog's cell (depth-first), up to
                1.8 m near a stairs lead, 0.3-0.5 m per cell along the course. r312-r313 H:
                neighbours of the dog's cell only, 48% of picks blocked, the north-west
                (541's stairs) never picked."""
                fc = frontier_cells()
                near = sorted(fc, key=lambda n: math.hypot(
                    cell_centre(cells, n)[0][0] - robot[0],
                    cell_centre(cells, n)[0][1] - robot[1]))[:8]
                out = []
                for n in near:
                    c = fc[n]
                    (nx, ny), _ = cell_centre(cells, n)
                    L = self.plan_length(nx, ny)
                    if L is None:
                        # no Nav2 way is mostly a terrain cell Nav2 treats as a wall, and on
                        # 541 the way to the stairs is two of them (2.5x: never picked)
                        L = 1.6 * math.hypot(nx - robot[0], ny - robot[1]) + 0.8
                    dl = min((abs(n[0] - lc[0]) + abs(n[1] - lc[1]) for lc in lead_cells),
                             default=9)
                    score = L - (1.0 if c == cur else 0.0) - 0.6 * max(0, 3 - dl) - \
                        (0.5 if far else 0.3) * min(cells.dist(n), 6)
                    if any(abs(n[0] - lc[0]) + abs(n[1] - lc[1]) <= 1 for lc in strong_leads):
                        # in or beside a firm lead: 2.5 m more, so the cell beside the
                        # flight beats a neighbour one row further along (546's (2,3) lost
                        # to (3,1) by 1.3 m on the old pull)
                        score -= 2.5
                    if far:
                        # one step on: an open unvisited cell further along beyond it. 541
                        # r330 J and most fails: from (3,2) the east cell (3,1) beat the west
                        # one (3,3), whose far neighbour (4,3) is the only way to the stairs
                        a_n = cells.dist(n)
                        a2 = max((cells.dist(m) for m in cells.neighbours(n)
                                  if m not in cells.first and m != c and open_to(n, m)),
                                 default=a_n)
                        score -= 0.4 * max(0, a2 - a_n)
                        # and a step back towards the start costs: 547 r346 G went (3,1) ->
                        # (3,0) -> (2,0), back beside the curtain, before row 4 (the stairs row
                        # is 5) was ever tried from the cells it had walked. 0.6 m a row was
                        # not enough (r351 H b, same sweep): last, unless nothing else is left
                        # 3 m a row, not 10: 559's stairs pocket (1,2)/(0,2) is entered from
                        # (1,3) one row back, over blocks, and 12/12 set 28 runs never went
                        # there; forward cells still win unless they are 3 m+ further
                        score += 3.0 * max(0, cells.dist(c) - a_n)
                    if far and not any(o.type == 'stairs' for o in live_obs):
                        # stairs unseen past the curtain: the least-seen part of the course
                        # first, 0.25 m per unvisited cell within 2 (coordinator's set 17 541
                        # analysis: nearest leads round one cell, the stairs column untried)
                        score -= 0.25 * sum(
                            1 for a in range(n[0] - 2, n[0] + 3)
                            for b in range(n[1] - 2, n[1] + 3)
                            if 0 <= a < cells.ni and 0 <= b < cells.nj and
                            abs(a - n[0]) + abs(b - n[1]) <= 2 and (a, b) not in cells.first)
                    out.append((score, n, c))
                return sorted(out)
            if self.get_parameter('explore_mode').value == 'plan':
                # the whole route on the grid (docs: Navigation review and redesign)
                opts = self.plan_options(robot, cur, blocked, far, crow, lead_cells, live_obs,
                                         open_to)
            else:
                opts = options()
            rooms_w = self.room_cells()
            opts = [o_ for o_ in opts if o_[1] not in rooms_w]     # never into a room
            why = 'next'
            if opts and opts[0][2] != cur:
                why = f'back to the branch at {opts[0][2]}'
            # (no "blocked cells again" (caven 2026-11-21): a cell blocked from one side stays
            # blocked from that side; it is still tried from any other neighbouring cell)
            if not opts:
                self.cw_target = None
                return None
            tgt, self.cw_from = opts[0][1], opts[0][2]
            tries[tgt] = 0
            self.cw_pick_t = self.cw_target_t = time.monotonic()
            self.decision(f'cell {cur}', f'cell {tgt}', why)
            self.log(f'walk: cell {cur} -> cell {tgt} ({why}'
                     f'{", by a stairs lead" if any(abs(tgt[0] - lc[0]) + abs(tgt[1] - lc[1]) <= 1 for lc in lead_cells) else ", leads elsewhere" if lead_cells else ""})')
        self.cw_target = tgt
        # never the curtain on the way to a plain cell: with the curtain left for later its
        # gateway led into the target cell and was crossed at once (r311 I, both runs)
        sus = getattr(self, 'curtain_suspects', set())
        targets = [t for t in targets if t[1] == 'frontier' or
                   (t[2][0].type != 'curtain' and t[2][0].id not in sus)]
        # nor a track already refused as "its far side is outside the course" (seen side-on
        # or a turn cell): crossing it again used up the cell's tries. 547 r469 G b: (4,3) from
        # (3,3) "blocked that way" after two refusals of terrain_cell 31; the straight walk at
        # the cell, reached only at 252 s, got in
        side_on = getattr(self, 'side_on', set())
        targets = [t for t in targets if t[1] == 'frontier' or t[2][0].id not in side_on]
        if self.get_parameter('explore_mode').value == 'plan' and \
                self.get_parameter('terrain_cells').value and \
                abs(cur[0] - tgt[0]) + abs(cur[1] - tgt[1]) == 1:
            step = self.terrain_cell_step(cells, cur, tgt, robot)
            if step is not None:
                return step
        # a crossing into it if a tracked cell lies on the way, else Nav2 to its middle
        for t in targets:
            if t[1] == 'gateway' and self.target_cell('gateway', t[2]) == tgt and \
                    cells.of(t[2][1], t[2][2]) == cur:
                return t
        (tx, ty), _ = cell_centre(cells, tgt)
        for back in (0.0, 0.2, 0.35):
            d = math.hypot(tx - robot[0], ty - robot[1])
            gx = tx + (robot[0] - tx) / max(d, 1e-6) * back
            gy = ty + (robot[1] - ty) / max(d, 1e-6) * back
            if self.goal_clear(gx, gy):
                break
        if self.plan_path(gx, gy) is None or tgt in getattr(self, 'cw_nav_failed', ()):
            # no Nav2 way: the cell is usually a terrain cell Nav2 treats as a wall (r310 G:
            # 6 of 10 picks "blocked" at once, most of them crossable). Any tracked cell in it
            # or leading into it first, nearest
            def in_tgt(t):
                ex, ey, ey_ = pose_xyyaw(t[2][0].entry_pose)
                # under LITE3_BOX_TILES along the grid axis it is crossed on, 0 margin: in the
                # one-cell-wide box_one test (y +-0.51) a 0.2 m margin on the fitted yaw left
                # only |y| < 0.31, and the triangles track was no way in; the dog walked onto
                # them square on outside the crossing routine (real dog 24 Nov, -174840)
                if self.bounds is not None and not self.bounds.inside(
                        *self.far_side(t[2][0], 0.5, grid=BOX_TILES), 0.0 if BOX_TILES else 0.2):
                    # a track pointing out of the course is no way in: 548 r334/r338 E
                    # crossed terrain_cell 7 "into" (0,1) towards the outer wall and stood
                    # wedged there from 108 s to the end, 5-11 collisions
                    return False
                return cells.of(ex, ey) == tgt or self.target_cell('gateway', t[2]) == tgt
            g = [t for t in targets if t[1] == 'gateway' and in_tgt(t)]
            cur_c = cells.of(robot[0], robot[1])
            if g and BOX_TILES and self.obstacle_kind(g[0][2][0]) == 'terrain' and \
                    ((tgt not in cells.first and self.tile_dead_end(tgt, cur_c, need_tile=False))
                     or self.crossing_dead_end(g[0][2][0], cur_c) is not None):
                # caven 2026-11-25 card "Yes, skip tile dead ends", the cell walk too: F tr502
                # t1 crossed terrain_cell 22 (its entry fitted at the far end) into trial 1's
                # walled (2, 1) 11 s after explore had skipped it, boxed in to the end
                # (a floor cell: only that crossing is dropped, not the cell. E tr528 t1 marked
                # trial 1's (1, 2), the floor cell on the only way to the stairs, as walled 4
                # times off a triangles track nowhere near its gate)
                dl_ = self.__dict__.setdefault('cw_dead_logged', set())
                if (tgt, g[0][2][0].id) not in dl_:
                    dl_.add((tgt, g[0][2][0].id))
                    self.log(f'walk: cell {tgt} is a tile dead end: not crossing '
                             f'{g[0][2][0].type} {g[0][2][0].id} into it (caven 2026-11-25)')
                if self.terrain_in_cell(cells, tgt) is not None:
                    self.__dict__.setdefault('cw_wall_hit', set()).add(tgt)
                    self.cw_pick_t = time.monotonic()
                    return 'acted'
                g = []
            if g:
                g.sort(key=lambda t: math.hypot(t[2][1] - robot[0], t[2][2] - robot[1]))
                first = self.gateway_cell_first(g[0], robot)
                if first is not None:
                    return first
                self.log(f'walk: no Nav2 way into cell {tgt}: crossing '
                         f'{g[0][2][0].type} {g[0][2][0].id} into it')
                return g[0]
            # picked as a backtrack from a cell the dog is not in: that branch cell first, by
            # Nav2, and the look and straight walk from there. 556 r447 H b: (3,2) picked from
            # (3,1) while in (2,0); the look and a 0.4 m "walk" from (2,0) used both tries in
            # 15 s and blocked the only way west (the washboard, untracked) to the stairs
            fr = getattr(self, 'cw_from', None)
            ff = self.__dict__.setdefault('cw_from_first', set())
            off_axis = False
            if fr is not None and fr == cur and \
                    self.get_parameter('explore_mode').value == 'plan':
                # plan mode moves square to the grid: in the cell before it but off the line
                # between the two middles (0.25 m+), its middle first, so the look and the
                # straight walk go along the cell line, not at a slant into the edge's wall ends
                (fx, fy), _ = cell_centre(cells, fr)
                ax, ay = tx - fx, ty - fy
                al = math.hypot(ax, ay)
                if al > 1e-6:
                    off_axis = abs((robot[0] - fx) * ay - (robot[1] - fy) * ax) / al > 0.25
            # (and only a branch open to the target: 556 r481 I b went back to (0,1), walled
            # off from the curtain's line-up cell (1,1), right after leaving it for that wall)
            if fr is not None and (fr != cur or off_axis) and fr in cells.first and \
                    (fr, tgt) not in ff and self.cell_open_to(fr, tgt):
                (fx, fy), _ = cell_centre(cells, fr)
                if self.plan_path(fx, fy) is not None:
                    ff.add((fr, tgt))
                    self.log(f'walk: no Nav2 way into cell {tgt} from {cur}: to '
                             f'{"the middle of " if off_axis else "its branch cell "}{fr} first')
                    self.__dict__.setdefault('cw_cell_looked', set()).discard(tgt)
                    self.__dict__.setdefault('cw_wall_hit', set()).discard(tgt)
                    tries[tgt] = -1     # the walk there is not a try
                    self.cw_pick_t = self.cw_target_t = time.monotonic()
                    return (0.0, 'frontier', SimpleNamespace(
                        goal=(fx, fy), centroid=(tx, ty), size=1.0,
                        facing=math.atan2(ty - fy, tx - fx)))
            # not looked at yet: face it for 2 s so the camera can type a terrain cell there
            # first (541: the west column to the stairs is blocks and checker; straight walks
            # in the walking gait stalled on (2,3) and blocked it every run, r313-r314)
            looked = self.__dict__.setdefault('cw_cell_looked', set())
            if tgt not in looked:
                looked.add(tgt)
                self.log(f'walk: no Nav2 way into cell {tgt}: a look at it first')
                t_look = time.monotonic()
                self.face(tx, ty, min_deg=5.0, dwell=2.0)
                # 2 s standing even when already facing it (face() returns at once then): B
                # tr548 t2b's look took 0.1 s, then the square-on climbed the untracked stairs
                rest = 2.0 - (time.monotonic() - t_look)
                if rest > 0.0:
                    self.stop()
                    self.sleep(rest)
                self.cw_pick_t = time.monotonic()   # a look is not a failed try
                return 'acted'
            # else straight at it in the walking gait, over whatever low terrain is there
            hit = self.__dict__.setdefault('cw_wall_hit', set())
            leans = self.__dict__.setdefault('cw_lean_waits', {})
            if BOX_TILES and tgt not in hit and self.leaning_steep(10.0) and \
                    leans.get(tgt, 0) < 10:
                # (at most 10 times per cell: 3x5_real A tr27 t1 logged this 1373 times)
                leans[tgt] = leans.get(tgt, 0) + 1
                # leaning on a tile is no failed way in: level off first and pick again. Marked
                # "hit", every cell round it was dropped and explore ended with no frontier
                # left (3x5_real local trial 1 on ef47ccc: tilt 22.6 at (1.49,1.44), "no
                # square-on walk into" 4 cells, "exploration done", exit failed 6 times, stop)
                self.log(f'walk: into cell {tgt}: leaning 10+ deg, levelling off first')
                if not self.level_first('walk'):
                    # still leaning: not straight round again. E tr101 t1 ran all 10 tries for
                    # (2,1) and (1,0) within ~1 s, then marked both "blocked that way", (1,0)
                    # being the only way to the stairs line-up
                    self.sleep(2.0)
                self.cw_pick_t = time.monotonic()
                return 'acted'
            if BOX_TILES and tgt in getattr(self, 'no_square_cells', set()):
                # refused before ("no square-on way"): not a Nav2 leg into it the second time
                # round either. H tr210 t1: (1,1) refused, picked again, the Nav2 leg to
                # (1.5,1.5) drove onto its troughs and tilted 12
                self.log(f'walk: no Nav2 way into cell {tgt} and no square-on way before: '
                         'not walking at it')
                tries[tgt] = max(tries.get(tgt, 0), 2)
                return 'acted'
            if BOX_TILES and BLOCKED_MARK and tgt not in hit and \
                    self.terrain_in_cell(cells, tgt) is None:
                # no Nav2 way in and no tracked tile there to cross: that cell is blocked from
                # this side, no blind square-on walk (caven 2026-11-26 card "Yes, cell blocked
                # instead": it walked onto the stairs' side or a blocks tile and froze, H927,
                # H906, D849, B885). Another side may still reach it (B5)
                # (only the per-cell "hit" mark, not no_square_cells: a Nav2 leg or a frontier
                # from another side, or the branch-cell walk that clears "hit", may still get in)
                hit.add(tgt)
                self.log(f'walk: no Nav2 way into cell {tgt} and no tracked tile there: blocked '
                         'from this side, no blind walk in')
                tries[tgt] = max(tries.get(tgt, 0), 1)
                return 'acted'
            if BOX_TILES and tgt not in hit:
                # a tracked tile there: square on from a visited neighbour's middle (3x5_real
                # trial 1 on 03e5e3f: "walking 0.48 m straight at it", a step up onto
                # triangles 12 at a slant, fell at 38 deg)
                if self.enter_cell_square(tgt, robot, 'no Nav2 way in'):
                    self.cw_pick_t = time.monotonic()
                    return 'acted'
                hit.add(tgt)
                self.__dict__.setdefault('no_square_cells', set()).add(tgt)
                self.log(f'walk: no Nav2 way into cell {tgt} and no square-on way: not walking '
                         'at it')
                tries[tgt] = max(tries.get(tgt, 0), 1)
                return 'acted'
            gait = self.get_parameter('explore_walk_gait').value
            if gait and self.map is not None and not BOX_TILES:
                yaw = math.atan2(ty - robot[1], tx - robot[0])
                free = free_distance(Grid.from_msg(self.map), robot[0], robot[1], yaw,
                                     skip=0.35, max_range=d + 0.3, half_width=0.22)
                walk = min(free - 0.3, d)
                hit = self.__dict__.setdefault('cw_wall_hit', set())
                if walk > 0.4 and tgt not in hit:
                    self.log(f'walk: no Nav2 way into cell {tgt}: walking {walk:.2f} m '
                             'straight at it')
                    self.face(tx, ty, min_deg=5.0, dwell=0.5)
                    p0 = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
                    into = self.terrain_in_cell(cells, tgt)
                    up = into is not None and is_step_up(
                        getattr(into, 'entry_step_height', 0.0), into.type)
                    # no Nav2 way in and nothing tracked there: under LITE3_BOX_TILES a box the
                    # LiDAR can't see from this close (3x5_real trial 2: the blocks box 0.5 m
                    # from the start, never tracked, fell at its 19 cm edge in rug_h_step).
                    # Rugged General at 0.10 m/s is safe on flat floor too
                    up = up or (into is None and BOX_TILES)
                    if up:
                        # a box tile (~20 cm up): the step-up gait at STEPUP_SPEED, a long
                        # stall, a pause on the floor first. In rug_h_step at walk speed 3x5_real
                        # trial 2 fell at the blocks box's 19 cm edge (8972f2a, worker A)
                        gait = step_up_gait(gait, BOX_STEP, 'terrain') if into is None else \
                            step_up_gait(gait, into.entry_step_height, into.type)
                        what = 'maybe an unseen box tile' if into is None else \
                            f'a step up onto {into.type} {into.id} (measured ' \
                            f'{into.entry_step_height:.2f} m)'
                        self.log(f'walk: cell {tgt} is {what}: {gait} at {STEPUP_SPEED:.2f} m/s')
                        self.stop()
                        self.sleep(self.get_parameter('terrain_turn_pause').value)
                    self.walk_straight(walk, gait, ignore={into.id} if up and into else None,
                                       speed=STEPUP_SPEED if up else None,
                                       stall_s=(20.0 if into else 12.0) if up else None)
                    p1 = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or p0
                    if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < min(0.35, 0.6 * walk):
                        # stalled short: a wall the map doesn't show (board joints). r325 F
                        # 541b drove straight into walls 10+ times, 16 collisions; r331 G 541a
                        # stalled at 0.20-0.26 m three times. No more straight walks at this
                        # cell, and this try counts as the second
                        hit.add(tgt)
                        self.log(f'walk: straight walk at cell {tgt} stalled at once: a wall; '
                                 'backing off, no more straight walks at it')
                        self.back_off(0.15)
                        tries[tgt] = max(tries.get(tgt, 0), 1)
                        self.cw_pick_t = time.monotonic() - 10.0
                    return 'acted'
        if self.get_parameter('explore_mode').value == 'plan':
            step = self.plan_floor_step(cells, cur, tgt, robot, tx, ty)
            if step is not None:
                return step
        facing = math.atan2(gy - robot[1], gx - robot[0])
        return (0.0, 'frontier', SimpleNamespace(goal=(gx, gy), centroid=(tx, ty), size=1.0,
                                                 facing=facing))

    def crossing_dead_end(self, o, sc_):
        """The tile dead end a crossing of terrain track o from cell sc_ ends in (the tile's
        own cell, or the unvisited cell just past it), else None. Every way the mission
        crosses a tile goes through this (caven 2026-11-25 card): G tr518 t1's cell walk
        "(1,1) not reached by Nav2: crossing course_step 6 into it" carried the dog on into
        trial 1's walled (2, 1), the check having looked at (1, 1) only."""
        cm_d = getattr(self, 'cells', None)
        if cm_d is None or o is None:
            return None
        if not self.done_type('stairs') and (
                o.type in ('stairs', 'course_step') or
                float(getattr(o, 'max_height', 0.0)) >= 0.36 or
                (o.type == 'unknown' and self.stairs_shaped(o))):
            # maybe the stairs themselves, typed otherwise: never skipped as a dead end
            return None
        tc_ = cm_d.of(*self.far_side(o, 0.3, grid=True))
        fc_ = cm_d.of(*self.far_side(o, max(o.depth, 0.3) + 0.5, grid=True))
        if tc_ is not None and tc_ != sc_ and self.tile_dead_end(tc_, sc_):
            return tc_
        if fc_ is not None and tc_ is not None and fc_ not in (tc_, sc_) and \
                fc_ not in cm_d.first and self.tile_dead_end(fc_, tc_, need_tile=False):
            return fc_
        return None

    def tile_dead_end(self, n, frm, need_tile=True):
        """caven 2026-11-25 card "Yes, skip tile dead ends": is cell n, entered from cell frm,
        a tile cell with walls seen on its other three sides? Then crossing onto it only visits
        it, and on the tile the dog can't turn back out between the walls (trial 1's (2, 1):
        D tr485, K tr483, F tr489 t1 wedged there to the end). An outer side counts as a wall
        unless a way out was seen at it. Never the stairs or the curtain."""
        cells = getattr(self, 'cells', None)
        if cells is None or n is None or frm is None or not BOX_TILES or \
                (need_tile and self.terrain_in_cell(cells, n) is None):
            return False
        if not self.done_type('stairs') and self.maybe_stairs_cell(n):
            # the stairs' own cell reads walled on three sides (rails, side walls, the flight's
            # top): never a dead end. Trial 1's (2, 2) and trial 2's (4, 1)/(4, 2) were
            # skipped as "a tile dead end" until the track was retyped (R29: F502, K504, E528,
            # D524, H522, B525, L515)
            return False
        (cx, cy), _ = cell_centre(cells, n)
        stairs_open = not self.done_type('stairs')
        for nb in ((n[0] - 1, n[1]), (n[0] + 1, n[1]), (n[0], n[1] - 1), (n[0], n[1] + 1)):
            if nb == frm:
                continue
            if 0 <= nb[0] < cells.ni and 0 <= nb[1] < cells.nj:
                if self.cell_open_to(n, nb):
                    return False
                if stairs_open and self.maybe_stairs_cell(nb):
                    # the stairs' face reads as a wall: the cell in front of them is their
                    # approach, a way on (E tr528 t1, trial 1's (1, 2) before (2, 2))
                    return False
                continue
            # an outer side: the middle of that edge
            (ox, oy), _ = cell_centre(cells, nb)
            ex, ey = (cx + ox) / 2, (cy + oy) / 2
            if near_any((ex, ey), getattr(self, 'exits', []), 0.9):
                return False
        return True

    def maybe_stairs_cell(self, n):
        """Cell n may hold the stairs: a stairs-like track in or entering it (stairs_like_in),
        or any uncrossed track whose middle is in it standing 0.36 m+ tall (rail height)."""
        if self.stairs_like_in(n) is not None:
            return True
        cells = self.cells
        for o in (self.obstacles.obstacles if self.obstacles else []):
            if o.crossed or float(getattr(o, 'max_height', 0.0)) < 0.36 or \
                    str(o.type).startswith('curtain'):
                continue
            ex, ey, eyaw = pose_xyyaw(o.entry_pose)
            d = 0.5 * max(o.depth, 0.3)
            if cells.of(ex + d * math.cos(eyaw), ey + d * math.sin(eyaw)) == n:
                return True
        return False

    def terrain_in_cell(self, cells, c):
        """A live terrain track (or course step) whose middle is in cell c, or None."""
        for o in (self.obstacles.obstacles if self.obstacles else []):
            if self.obstacle_kind(o) != 'terrain' or o.id in getattr(self, 'not_cells', ()):
                continue
            ex, ey, eyaw = pose_xyyaw(o.entry_pose)
            d = 0.5 * max(o.depth, 0.3)
            if cells.of(ex + d * math.cos(eyaw), ey + d * math.sin(eyaw)) == c:
                return o
        return None

    def terrain_cell_step(self, cells, cur, tgt, robot):
        """terrain_cells (caven 2026-11-21): one step between neighbouring cells when either
        holds terrain, as a cell walk, not a crossing. From this cell's middle, square to the
        grid (30 deg bouts with a settle on terrain), stand terrain_cell_settle s, switch to
        the gait of the cell being entered, walk straight to the next cell's middle in one
        committed move, stand again. 'acted', or None to leave it to the old ways (no terrain
        on this step, or it stalled here before)."""
        into = self.terrain_in_cell(cells, tgt)
        here = self.terrain_in_cell(cells, cur)
        if into is None and here is None and self.track_under(robot) is None:
            return None
        failed = self.__dict__.setdefault('terrain_step_failed', set())
        if (cur, tgt) in failed:
            return None
        under0 = self.track_under(robot)
        if under0 is not None and under0[0].type in NO_TURN_TYPES:
            # standing on the stairs: never a terrain step (no turning there), and not again
            # from this cell (r632 D 546: 110 "terrain step onto floor" decisions in 58 s
            # from on top of stairs 21, the dog never moving)
            failed.add((cur, tgt))
            return None
        (fx, fy), _ = cell_centre(cells, cur)
        (tx, ty), _ = cell_centre(cells, tgt)
        yaw = math.atan2(ty - fy, tx - fx)
        # this cell's middle first (on floor only: on terrain the dog is in it already)
        if here is None and self.track_under(robot) is None and \
                math.hypot(robot[0] - fx, robot[1] - fy) > 0.25:
            self.log(f'walk: terrain step {cur} -> {tgt}: to the middle of {cur} first')
            self.goto(fx, fy, math.degrees(yaw), timeout=15.0)
            robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
        if into is not None:
            segs = self.config.plan(into.type, into.depth, into.entry_step_height) or []
            gait = segs[0].gait if segs else self.get_parameter('explore_walk_gait').value
            step_speed = getattr(segs[0], 'speed', None) if segs else None
            hi = max(float(getattr(into, 'entry_step_height', 0.0) or 0.0),
                     float(getattr(into, 'max_height', 0.0) or 0.0))
            stepup = is_step_up(getattr(into, 'entry_step_height', 0.0), into.type) and \
                (os.environ.get('LITE3_STEPUP_GAIT', '') or 'rug_general') == 'rug_general'
            if gait == 'rug_general' and hi > 0.10 and not stepup:
                # (a box tile stepped up onto in General by choice: LITE3_STEPUP_GAIT)
                # the General gait only on a cell measured low enough for it: sim r625 550
                # walked a terrain_blocks cell typed terrain_cell in General and fell at a 15 cm
                # edge (limit 12 cm); r625 549 a course_step at 14 cm. Any type taller than
                # 10 cm goes in H-Step, the gait for every type
                gait = 'rug_h_step'
        else:
            gait = self.get_parameter('explore_walk_gait').value
            step_speed = None
        settle = float(self.get_parameter('terrain_cell_settle').value)
        what = into.type if into is not None else 'floor'
        self.decision(f'cell {cur}', f'cell {tgt}', f'terrain step onto {what} in {gait}')
        # square to the grid: on terrain in 30 deg bouts with a settle between (never the
        # stairs: no terrain step starts on them), on floor one turn
        err = math.atan2(math.sin(yaw - robot[2]), math.cos(yaw - robot[2]))
        under = self.track_under(robot)
        if under is not None and under[0].type in NO_TURN_TYPES:
            return None
        if abs(err) > math.radians(3.0):
            if under is not None or self.raised():
                bout = math.radians(self.get_parameter('terrain_turn_max_deg').value)
                pause = self.get_parameter('terrain_turn_pause').value
                self.stop()
                self.sleep(pause)
                while abs(err) > math.radians(3.0):
                    part = max(-bout, min(bout, err))
                    self.turn(part)
                    self.sleep(pause)
                    err -= part
            else:
                self.turn(err)
        self.stop()
        self.sleep(settle)                     # stand still before the height change
        p0 = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
        dist = math.hypot(tx - p0[0], ty - p0[1])
        ign = {o.id for o in (into, here) if o is not None}
        # the climb gets the crossing's patience: 8 s for 2 cm of progress, at the type's own
        # segment speed (sim r629-631: 12 of 13 steps "stalled" at 0.00-0.09 m on the 3.5 s
        # floor-walk check while the H-Step gait worked its way up the edge)
        # a ~20 cm box tile: 20 s (caven 2026-11-22: slowly, try longer than expected)
        up = into is not None and is_step_up(getattr(into, 'entry_step_height', 0.0), into.type)
        self.walk_straight(dist, gait, ignore=ign, speed=step_speed,
                           stall_s=20.0 if up else 8.0)  # one committed move, heading held
        self.stop()
        self.sleep(settle)                     # and still after it
        p1 = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or p0
        moved = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        if moved < min(0.35, 0.5 * dist):
            failed.add((cur, tgt))
            self.log(f'walk: terrain step {cur} -> {tgt} stalled at {moved:.2f} m: the old '
                     'crossing from here next')
        return 'acted'

    def plan_floor_step(self, cells, cur, tgt, robot, tx, ty):
        """Plan mode's one-cell move over plain floor: square to the grid and walk straight to
        the next cell's middle when the SLAM map shows the way clear, instead of a Nav2 goal
        (focus runs r411-r453 stood still 72-86 s a run with 8-9 Nav2 failures; set 32 plan
        runs stood still ~45% of the time). None: leave it to Nav2."""
        if cur is None or abs(cur[0] - tgt[0]) + abs(cur[1] - tgt[1]) != 1:
            return None
        if tgt in self.room_cells():
            self.log(f'walk: plan step {cur} -> {tgt}: a room, not walking in')
            return 'acted'
        gait = self.get_parameter('explore_walk_gait').value
        if not gait or self.map is None:
            return None
        if tgt in getattr(self, 'cw_wall_hit', set()) or \
                tgt in getattr(self, 'cw_nav_failed', ()):
            return None
        live = list(self.obstacles.obstacles if self.obstacles else [])
        for o in live:
            if o.crossed or self.obstacle_kind(o) is None:
                continue
            ex, ey, eyaw = pose_xyyaw(o.entry_pose)
            if cells.of(ex + 0.5 * math.cos(eyaw), ey + 0.5 * math.sin(eyaw)) == tgt:
                return None             # something to cross in it: the crossing code's job
        risky = self.stairs_like_in(tgt)
        if risky is None and tgt in getattr(self, 'cw_lead_cells', set()):
            risky = SimpleNamespace(type='a stairs lead', id='')
        if risky is not None:
            # maybe the stairs, untyped: never a blind straight walk in (3x5_real trial 2 on
            # 6ffe946: "plan step (4, 1) -> (4, 2)" walked over the stairs lead in rug_general).
            # One look from here so the detector can type it, then Nav2 (it doesn't plan over
            # the steps) or the crossing code once it is typed
            looked = self.__dict__.setdefault('square_looked', set())
            if tgt in looked:
                if BOX_TILES:
                    # not Nav2 onto it: Nav2 drove at a slant onto the raised tile, stopped on
                    # the height change and rolled 17 deg (real dog 24 Nov box_0840, an
                    # "unknown (stairs-like)" troughs/triangles tile). Square on, box gait
                    self.log(f'walk: plan step {cur} -> {tgt}: {risky.type} {risky.id} still '
                             'there after the look: a square-on walk in, not a Nav2 leg')
                    if not self.enter_cell_square(tgt, robot, 'stairs-like cell',
                                                  wall_risky_ok=True):
                        self.sleep(2.0)     # refused: no tight loop (still never Nav2 onto it)
                        # twice refused: not this step again (8 refusals in 15 s, real dog 25
                        # Nov troughs run 2)
                        rf_ = self.__dict__.setdefault('square_refused', {})
                        rf_[tgt] = rf_.get(tgt, 0) + 1
                        if rf_[tgt] >= 2:
                            self.__dict__.setdefault('cw_wall_hit', set()).add(tgt)
                    self.cw_pick_t = time.monotonic()
                    return 'acted'
                return None
            looked.add(tgt)
            (lx, ly), _ = cell_centre(cells, tgt)
            self.log(f'walk: plan step {cur} -> {tgt}: {risky.type} {risky.id} there '
                     f'(stairs-like): a look first, no straight walk in')
            self.face(lx, ly, min_deg=5.0, dwell=3.0, look=True)
            self.cw_pick_t = time.monotonic()
            return 'acted'
        (fx, fy), _ = cell_centre(cells, cur)
        ax, ay = tx - fx, ty - fy
        al = math.hypot(ax, ay)
        if al < 1e-6:
            return None
        off = abs((robot[0] - fx) * ay - (robot[1] - fy) * ax) / al
        # off the middle: 0.12 m off the cell line, a step 0.15 m+ off one cell long, or a 45 deg+
        # turn to face it (real dog 26 Nov: plan steps of 1.40/0.88/0.77 m, 0.15-0.38 m off the
        # middle, hind legs on the walls, "both ways sweep a wall"). Level floor only
        turn_ = abs(math.atan2(math.sin(math.atan2(ay, ax) - robot[2]),
                               math.cos(math.atan2(ay, ax) - robot[2])))
        off_mid = off > 0.12 or abs(math.hypot(tx - robot[0], ty - robot[1]) - al) > 0.15 or \
            (turn_ > math.radians(45) and math.hypot(robot[0] - fx, robot[1] - fy) > 0.10)
        if self.get_parameter('cell_centres').value and \
                ((off > 0.25 and math.hypot(robot[0] - fx, robot[1] - fy) > 0.2) or
                 (off_mid and not self.raised() and self.track_under(robot) is None and
                  math.hypot(robot[0] - fx, robot[1] - fy) > 0.10)):
            # cell_centres: back to this cell's middle first, facing the step, then straight on
            self.log(f'walk: cell centres: to the middle of {cur} first')
            self.goto(fx, fy, math.degrees(math.atan2(ay, ax)), timeout=15.0)
            robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
            off = abs((robot[0] - fx) * ay - (robot[1] - fy) * ax) / al
        if off > 0.25:
            return None                 # off the cell line: Nav2 gets it there
        d = math.hypot(tx - robot[0], ty - robot[1])
        yaw = math.atan2(ay, ax)        # along the grid, not at a slant
        free = free_distance(Grid.from_msg(self.map), robot[0], robot[1], yaw,
                             skip=0.35, max_range=d + 0.3, half_width=0.22)
        walk = min(free - 0.3, d)
        if walk < d - 0.2 or walk < 0.4:
            return None
        # seen clear, not just not seen: unknown counts as clear in free_distance, and 558's
        # start-cell wall at x 1.02 (board joints) was not on the map at 10 s, so the first
        # plan step stalled at 0.16 m into it (r457 F b, G b). Every point of the strip
        # around the cell edge must be known free floor
        g = Grid.from_msg(self.map)
        mx, my = (fx + tx) / 2.0, (fy + ty) / 2.0
        c_, s_ = math.cos(yaw), math.sin(yaw)
        for t in (-0.25, -0.1, 0.0, 0.1, 0.25):
            for off in (-0.2, 0.0, 0.2):
                i, j = g.cell(mx + t * c_ - off * s_, my + t * s_ + off * c_)
                H, W = g.data.shape
                if not (0 <= i < H and 0 <= j < W) or g.data[i, j] < 0:
                    return None
        if BOX_TILES and self.leaning_steep(10.0):
            # leaning 10+ deg (a foot on a rib or a box edge): not a 0.9 m plan step from
            # here, the same gate as the square-on walks. K tr385 t1: square-on walk refused
            # "leaning 10+", then "plan step (1,1) -> (1,0) ... 0.89 m straight" at tilt 12 on
            # trial 1's troughs, tilt 21 to the end. The one stuck-on-a-tile move instead
            if not self.tile_recover(robot, f'walk: plan step {cur} -> {tgt}'):
                self.log(f'walk: plan step {cur} -> {tgt}: leaning 10+ deg: no straight walk')
            self.cw_pick_t = time.monotonic()
            return 'acted'
        self.log(f'walk: plan step {cur} -> {tgt}: square to the grid, {walk:.2f} m straight')
        self.face(robot[0] + math.cos(yaw), robot[1] + math.sin(yaw), min_deg=5.0, dwell=0.3)
        p0 = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
        e0 = math.atan2(math.sin(yaw - p0[2]), math.cos(yaw - p0[2]))
        if abs(e0) > math.radians(20.0):
            # the turn was refused (leaning, a wall in the sweep): the straight walk would go
            # where the nose points, not into tgt. G CLIMB t1: "not turning 172 deg here", then
            # the 1.13 m step walked the other way off a 15 cm tile edge, fell at 32 deg
            self.log(f'walk: plan step {cur} -> {tgt}: still {math.degrees(abs(e0)):.0f} deg '
                     'off after the turn: no straight walk')
            self.__dict__.setdefault('cw_wall_hit', set()).add(tgt)
            self.cw_pick_t = time.monotonic()
            return 'acted'
        kw = {}
        if BOX_TILES and (self.raised() or self.track_under(p0) is not None):
            # up on a tile (often the box a curtain crossing ended on): this step is a step
            # down, so a pause first, then the box gait at STEPUP_SPEED in one committed move
            # (caven 21 Nov height changes). A real_705r8: curtain 9 ended on the box (+0.22),
            # the plan step to (2, 2) walked off it in the walking gait and froze at tilt 22,
            # rolled 20, for 600 s; E real_704r7 and real_719r6 the same
            gait = step_up_gait(gait, BOX_STEP, 'terrain')
            kw = dict(speed=STEPUP_SPEED, stall_s=12.0)
            self.log(f'walk: plan step {cur} -> {tgt} starts up on a tile: a step down, '
                     f'{gait} at {STEPUP_SPEED:.2f} m/s after a pause')
            self.stop()
            self.sleep(self.get_parameter('terrain_turn_pause').value)
        pe_ = self.pitch_edge_on_leg(p0, p0[2], walk) if BOX_TILES else None
        if pe_ is not None:
            self.log(f'walk: plan step {cur} -> {tgt} runs past an edge it pitched up on at '
                     f'({pe_[0]:.2f},{pe_[1]:.2f}): no straight walk')
            self.__dict__.setdefault('cw_wall_hit', set()).add(tgt)
            self.cw_pick_t = time.monotonic()
            return 'acted'
        self.pitch_stopped = None
        if not kw and STEP_BACK_PITCH > 0.0:
            # plain floor: stop if the front feet pitch up in the first 0.3 m (caven card)
            # (first 0.6 m, was 0.3: caven 2026-11-25 card "Yes, first 0.6 m"; the next
            # cell's edge is ~0.5 m from the middle, L tr446 t2 climbed after 0.3 m)
            kw = dict(pitch_stop=(0.60, STEP_BACK_PITCH))
        self.walk_straight(walk, gait, ignore=None, **kw)
        if self.pitch_stopped is not None:
            self.__dict__.setdefault('cw_wall_hit', set()).add(tgt)
            self.pitch_step_back(p0, why=f'plan step {cur} -> {tgt}')
            self.cw_pick_t = time.monotonic()
            return 'acted'
        p1 = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or p0
        moved = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        st_c_ = self.cells.of(*self.cells.bounds.start[:2])
        if moved < min(0.35, 0.6 * walk) and cur == st_c_ and \
                self.__dict__.setdefault('start_step_tries', 0) < 2:
            # the first step out of the start: no "wall the map does not show" (the start
            # fixes walled the unseen sides; the way ahead is the one the map saw open). Real
            # dog 26 Nov full5: blocked (1,2) from (0,2) after one stalled step
            self.start_step_tries += 1
            self.log(f'walk: first step out of the start cell into {tgt} stalled at {moved:.2f} m: '
                     f'trying again ({self.start_step_tries}/2)')
        elif moved < min(0.35, 0.6 * walk):
            self.__dict__.setdefault('cw_wall_hit', set()).add(tgt)
            self.log(f'walk: plan step at cell {tgt} stalled: a wall the map does not show; '
                     'backing off, Nav2 from here')
            self.back_off(0.15)
        elif moved < walk - 0.3:
            # cut short part way (547 r462 I b: (1,2)->(1,1) ran twice, 1.18 m each, and never
            # got in): no more straight steps at it, Nav2 next
            self.__dict__.setdefault('cw_wall_hit', set()).add(tgt)
            self.log(f'walk: plan step at cell {tgt} cut short at {moved:.2f} of {walk:.2f} m: '
                     'Nav2 from here')
        self.cw_pick_t = time.monotonic()
        return 'acted'

    OBSTACLE_KINDS = ('curtain', 'stairs', 'course_step')

    def obstacle_kind(self, o):
        """The planner's kind of a track's cell: 'curtain', 'stairs', 'terrain' or None."""
        t = str(getattr(o, 'type', ''))
        if t in ('curtain', 'stairs'):
            return t
        if t.startswith('terrain') or t == 'course_step':
            return 'terrain'
        return None

    def plan_edge_look(self, robot, cur, open_to):
        """Stairs still to find past the curtain: face each edge of the dog's cell into an
        unvisited cell further along that reads walled on the map, once, for 1.5 s, so terrain
        there (which marks the map like a wall) gets typed and the edge opens. 547 r465 G b
        stood in (3,3), the gravel turn cell, with the tilted cell (4,3) north of it (the only
        way to the stairs) read as a wall; it never faced north and planned back east, then
        stood 86 s. True if it turned."""
        cells = self.cells
        if cur is None:
            return False
        (cx, cy), _ = cell_centre(cells, cur)
        # 0.6 m, not 0.45: 541 r476 H b came into (2,3) sideways off the logs, near its east
        # edge, never looked north at (3,3) (the checker, the only way on) and went back east
        if math.hypot(robot[0] - cx, robot[1] - cy) > 0.6:
            return False
        if time.monotonic() - getattr(self, 'loc_jump_t', -1e9) < 10.0:
            return False                # (the map just jumped: a wall read now may be shifted)
        looks = self.__dict__.setdefault('plan_edge_looks', set())
        todo = [n for n in cells.neighbours(cur)
                if n not in cells.first and (cur, n) not in looks and
                cells.dist(n) >= cells.dist(cur) and n not in self.room_cells() and
                not open_to(cur, n)]
        if not todo:
            return False
        todo.sort(key=lambda n: -cells.dist(n))
        for n in todo:
            looks.add((cur, n))
            (nx, ny), _ = cell_centre(cells, n)
            self.log(f'plan: edge {cur} -> {n} reads walled: looking at it 1.5 s')
            self.face(nx, ny, min_deg=10.0, dwell=1.5, look=True)
        return True

    def plan_far_wall_look(self, robot, cur):
        """Stairs and curtain done, in a cell of the far row: face the far wall (where the exit
        is, booklet v5) once from that cell for 1.5 s, so its gap gets on the map. 541 r475,
        r477 and r478 I b planned (4,1) -> (5,1) -> (5,0) after the stairs, never faced north
        and found "0 ways out through a seen gap" from the exit's own cell. True if it turned."""
        cells = self.cells
        sp = self.start_pose
        if cur is None or sp is None:
            return False
        if self.raised() or self.up_on_box() or self.track_under(robot) is not None:
            # level floor only (not marked looked: again once off the tile). D tr1536b t1: just
            # past the curtain on the blocks at tilt 3, this look's turn took it to 16.8 and
            # froze it to the end
            return False
        (cx, cy), _ = cell_centre(cells, cur)
        if not self.far_wall_only():
            # the exit may be in any outer wall (caven 2026-11-21): in an outline cell, face
            # its outer wall(s) once each
            sides = [n for n in outward_sides(self.bounds, cx, cy, near=0.6 * cells.cell)
                     if self.exit_side_ok(n[0], n[1], cx, cy)]
            looked = self.__dict__.setdefault('plan_far_looks', set())
            if not sides or cur in looked or math.hypot(robot[0] - cx, robot[1] - cy) > 0.6:
                return False
            looked.add(cur)
            for ox, oy in sides:
                self.log(f'plan: in outline cell {cur}: facing its outer wall 1.5 s for the '
                         'exit gap')
                self.face(robot[0] + ox, robot[1] + oy, min_deg=10.0, dwell=1.5, look=True)
                now_ = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                e_l = math.atan2(oy, ox) - now_[2] if now_ is not None else 0.0
                if now_ is None or abs(math.atan2(math.sin(e_l), math.cos(e_l))) < \
                        math.radians(30.0) or (self.raised() or self.up_on_box()):
                    continue
                # the look turn refused (both ways sweep a wall): once, a Nav2 goal to the
                # cell's middle facing that wall (Nav2 turns with the costmap in view). H tr1317
                # t2: in the final cell (4, 2) with both must-dos done at 166 s, "not turning -80
                # deg for a look", no gap seen, explored on to 300 s
                self.log(f'plan: in outline cell {cur}: the look turn was refused: to the cell '
                         'middle facing its outer wall (Nav2)')
                self.goto(cx, cy, math.degrees(math.atan2(oy, ox)), timeout=15.0)
                self.stop()
                self.sleep(1.5)
            return True
        top = max((cells.ahead((i, j)) for i in range(cells.ni) for j in range(cells.nj)),
                  default=0)
        # or the row before it: the stairs on 550 land in (4,3), 1 m below the final cell in a
        # walled pocket, and the gap is seen only from there (notes/sim_worker/exit_550.md)
        if cells.ahead(cur) < top - 1:
            return False
        looked = self.__dict__.setdefault('plan_far_looks', set())
        if cur in looked:
            return False
        (cx, cy), _ = cell_centre(cells, cur)
        if math.hypot(robot[0] - cx, robot[1] - cy) > 0.6:
            return False
        looked.add(cur)
        t0 = time.monotonic()
        self.log(f'plan: in the far row at {cur}: facing the far wall 1.5 s for the exit gap')
        self.face(robot[0] + math.cos(sp[2]), robot[1] + math.sin(sp[2]), min_deg=10.0,
                  dwell=1.5)
        # a SLAM jump just before or during the look smears the gap off the map: 541 r506 D
        # faced the far wall in (5,0), the exit's own cell, as a 0.51 m jump came, never saw
        # the gap and walked west to time up. Look once more from this cell.
        redo = self.__dict__.setdefault('plan_far_redo', set())
        if getattr(self, 'loc_jump_t', -1e9) >= t0 - 3.0 and cur not in redo:
            redo.add(cur)
            looked.discard(cur)
            self.log(f'plan: a SLAM jump during the far-wall look at {cur}: looking again')
        return True

    def plan_options(self, robot, cur, blocked, far, crow, lead_cells, live_obs, open_to):
        """explore_mode 'plan': the next cell to walk to on the best whole route, as the cells
        walk's options list [(score, target cell, from cell)] (empty: nothing left). Moves are
        one cell N/S/E/W; a terrain cell is a crossing from the cell before it on its axis,
        never a wall; an obstacle cell is passed straight through; the goal is the cell whose
        value beats its time by most, kept unless another wins by 15 s."""
        cells = self.cells
        self.plan_crow = crow           # behind_curtain reads it
        rooms = self.room_cells()
        nav_failed = getattr(self, 'cw_nav_failed', set())
        kind, gate, kind_of = {}, {}, {}
        for o in (self.obstacles.obstacles if self.obstacles else []):
            k = self.obstacle_kind(o)
            if k is None and getattr(o, 'type', '') == 'unknown' and \
                    not getattr(o, 'crossed', False) and \
                    float(getattr(o, 'max_height', 0.0)) >= 0.15:
                # a tall unknown: maybe the stairs not typed yet. Not a plain cell to walk
                # through: 541 r473 G b routed (4,3)->(4,2)->(4,1) over the untyped stairs
                # (unknown 35 on them from 149 s), a fall risk on the real course
                k = 'tall'
            if k is None or getattr(o, 'entry_pose', None) is None:
                continue
            x, y, yaw = pose_xyyaw(o.entry_pose)
            cx, cy = math.cos(yaw), math.sin(yaw)
            n = cells.of(x + 0.5 * cx, y + 0.5 * cy)
            c = cells.of(x - 0.5 * cx, y - 0.5 * cy)
            if n is None or (k == 'tall' and n in cells.first):
                continue             # (a tall unknown in a cell stood in already: a prop)
            kind.setdefault(n, k)
            kind_of[o.id] = k
            if c is not None and abs(c[0] - n[0]) + abs(c[1] - n[1]) == 1:
                gate[(c, n)] = o
        done_c = self.done_curtain()

        edge_looks = getattr(self, 'plan_edge_looks', set())
        wall_seen = {}
        seen_open = {}
        force = getattr(self, 'plan_force_goal', None)

        def walled_after_look(c, n):
            """An edge looked at (plan_edge_look) with a wall line on the map along it. 541
            r476 G b looked at (3,2) -> (4,2) at 146 s, read walled (a real wall), then
            planned (4,2) by that edge at 212 s and stood 150 s in (3,2)."""
            if (c, n) not in edge_looks:
                return False
            if (c, n) not in wall_seen:
                (ax, ay), _ = cell_centre(cells, c)
                (bx, by), _ = cell_centre(cells, n)
                d = math.hypot(bx - ax, by - ay) or 1.0
                mx, my = (ax + bx) / 2, (ay + by) / 2
                # not with a terrain track at the doorway: its raised edge reads as a wall
                # line. 541 r502 D read (2,3) -> (3,3) walled across terrain_checker at
                # (0.51,3.06) and gave up the west column (r494/r496/r498 crossed it).
                # Typed terrain only: an unknown lead by 558's real (3,2)->(4,2) wall
                # reopened it and r499 I b spent 177-300 s on it. Typed stairs too: their
                # riser read (4,1) -> (5,1) walled into 558's stairs cell (r498 F b)
                # A firm stairs lead into n too (5+ sightings, 0.13 m+): 547's stairs face +x
                # from (5,3) into (5,2), and r502 J b read that riser walled with the lead on
                # (5,2) at 235 s, then planned 59 s back west
                strong = n in getattr(self, 'cw_strong_leads', ())

                def mid_on_edge(o):
                    # a track whose middle sits on the edge itself: 547's gravel at (1.02,3.57)
                    # straddles (3,2)/(3,3), the winning route, and its bumps read the open
                    # edge walled (r503 F b, r502 I b went the other way). Typed terrain, or a
                    # low unknown (under 0.25 m: not the board of a real wall)
                    ex, ey, eyaw = pose_xyyaw(o.entry_pose)
                    dep_ = max(float(getattr(o, 'depth', 0.0) or 0.0), 0.0)
                    h_ = 0.5 * dep_
                    ce, se = math.cos(eyaw), math.sin(eyaw)
                    along_ = ce * (mx - ex) + se * (my - ey)
                    side_ = abs(-se * (mx - ex) + ce * (my - ey))
                    across_ = abs(ce * (bx - ax) / d + se * (by - ay) / d) > 0.8
                    # or one running across the edge whose length spans it: 547 r509 J b's
                    # gravel tracked at (1.77,3.37) yaw -167, 2.08 m deep, its entry 0.78 m off
                    # the (3,2)/(3,3) edge's middle, and the edge read walled after the look
                    if not (across_ and -0.1 <= along_ <= dep_ + 0.1 and side_ < 0.35) and \
                            math.hypot(ex + h_ * ce - mx, ey + h_ * se - my) >= 0.35:
                        return False
                    return o.type.startswith('terrain') or o.type == 'course_step' or (
                        o.type == 'unknown' and
                        float(getattr(o, 'max_height', 1.0)) < 0.25)
                at_door = any(not getattr(o, 'crossed', False) and mid_on_edge(o)
                              for o in live_obs) or any(
                    not getattr(o, 'crossed', False) and
                    (o.type.startswith('terrain') or o.type in ('course_step', 'stairs') or
                     (strong and getattr(o, 'observations', 1) >= 5 and
                      float(getattr(o, 'max_height', 0.0)) >= 0.13 and
                      # facing across the edge into n, as a flight up from c would (547
                      # r509 G b: a false lead in the (4,2) room reopened (3,2)->(4,2))
                      abs(math.cos(pose_xyyaw(o.entry_pose)[2]) * (bx - ax) / d +
                          math.sin(pose_xyyaw(o.entry_pose)[2]) * (by - ay) / d) > 0.8)) and
                    math.hypot(pose_xyyaw(o.entry_pose)[0] - mx,
                               pose_xyyaw(o.entry_pose)[1] - my) < 0.6
                    for o in live_obs)
                wall_seen[(c, n)] = not at_door and self.wall_line_on_edge(
                    mx, my, (bx - ax) / d, (by - ay) / d)
            return wall_seen[(c, n)]

        terrain_cells = bool(self.get_parameter('terrain_cells').value)
        # cell costs are walking time (caven 2026-11-21): a new cell ~10 s with its cell stop,
        # a visited one the same less the stop, a terrain cell ~15 s (settle, walk, settle)
        new_s = float(self.get_parameter('cell_new_s').value)
        visited_s = max(1.0, new_s - float(self.get_parameter('cell_stop_s').value or 0.0))
        terrain_s = float(self.get_parameter('terrain_cell_s').value)

        def edge_cost(c, n):
            if (c, n) in blocked:
                return None
            o = gate.get((c, n))
            if (o is None or (not o.crossed and (kind_of.get(o.id) or
                                                  self.obstacle_kind(o)) not in
                              ('stairs', 'curtain'))) and walled_after_look(c, n):
                return None
            extra = 20.0 if n in nav_failed else 0.0
            if self.behind_curtain(n):
                # behind_curtain: the one stay-past-the-curtain rule. Off limits unless next
                # to a stairs lead, then 10 s more in the curtain's own row, 40 s further back
                # no route back behind the curtain: 541 r499 D planned (2,1)
                # "in 132 s by (2,2) (1,2) (0,2) (0,1) (1,1) (2,1)", back through the curtain
                # to the start side, with the stairs never seen. No way at all since 558
                # r499 G b planned "(3,0) in 118 s by (1,1) (1,0) (2,0) (3,0)" from (3,1)
                # with the 40 s on and sat on it to the end. (Toward a stairs lead back
                # there, 40 s a cell still: 559's stairs are start-side of its curtain)
                # 10 s only in the curtain's own row: 559 r517 H b had its stairs lead on (3,3),
                # walled from (3,2), and planned (4,2) away from it over (2,3), the stairs' foot
                if self.behind_curtain(n, lead_cells):
                    return None
                extra += 10.0 if cells.ahead(n) == crow else 40.0
            if o is not None:
                k = kind_of.get(o.id) or self.obstacle_kind(o)
                if k == 'tall':
                    return None
                if (o.crossed and (k == 'stairs' or
                                   o.id == getattr(self, 'stairs_credit_id', None))) or \
                        getattr(self, 'on_crossed_stairs', lambda _o: False)(o):
                    # not back over the stairs once crossed: E real_701r9 planned (0, 0) by
                    # (4, 0) (3, 0) (2, 0) back over crossed stairs 8/12, walked into (3, 0)
                    # square on as a plain walk and froze on the steps at tilt 17 for 340 s
                    return None
                if o.crossed:
                    return 60.0 + extra
                if k == 'stairs':
                    return 45.0 + extra if done_c else None
                if k == 'curtain':
                    return 50.0 + extra
                if terrain_cells and str(k).startswith('terrain'):
                    return terrain_s + extra
                return 35.0 + extra
            if kind.get(n) is not None:
                # into an obstacle cell from its side: no way, unless it is terrain the dog
                # stood in already. 559 r511 J b crossed terrain (3,1)->(4,1) on to (4,2), read
                # (4,2)'s other edges walled, and had "no goal worth its time from (4,2) ...
                # (4,1) None/terrain": no way back over the cell it had just walked
                if n in cells.first and kind[n] not in ('stairs', 'curtain', 'tall'):
                    return (terrain_s if terrain_cells and kind[n] == 'terrain'
                            else 35.0) + extra
                if kind[n] == 'terrain' and terrain_cells:
                    # terrain_cells: entered from any side (it reads walled on the map: an
                    # edge not seen open costs 15 s more; a real wall stalls the walk and
                    # blocks it)
                    return (terrain_s if open_to(c, n) else terrain_s + 15.0) + extra
                return None
            if not open_to(c, n):
                return None
            if force is not None:
                # to the curtain's line-up cell: an edge not seen open costs 15 s more. 556
                # r483 F b planned (0,2) (0,1) (1,1) through the unseen (0,1)/(1,1) wall
                if (c, n) not in seen_open:
                    seen_open[(c, n)] = self.edge_seen_open(c, n)
                if not seen_open[(c, n)]:
                    extra += 15.0
            if n in rooms and n in cells.first:
                extra += 30.0        # a seen room is a dead end, not a way through
            return (visited_s if n in cells.first else new_s) + extra

        def through_only(c):
            return kind.get(c) is not None

        def turn_extra(c):
            """terrain_corners: a terrain cell may be a corner of the route, turned
            in 30 deg steps with a pause each (caven 2026-11-21: "it is inevitable that there
            will be a rough terrain cell in the corner, so 90 deg or more is necessary").
            Never the stairs, the curtain or a tall unknown. 120 s a corner: only when no other
            way is near as quick (A/B r604-r606 at 15 s: corner routes failed their pre-stage,
            ~70 s lost each, 5/24 passes vs 9/24)"""
            if kind.get(c) == 'terrain' and terrain_cells:
                return 10.0         # 90 deg in 30 deg bouts with a settle each, in the middle
            if kind.get(c) == 'terrain' and self.get_parameter('terrain_corners').value:
                return float(self.get_parameter('terrain_corner_s').value)
            return None

        self.crow_open = False  # the curtain's own row, once nothing past it is left

        # stairs that settle the search: confirmed, seen 5+ times, past the curtain. Any stairs
        # track dropped the far pull and the leads: 547 r469 F b saw stairs? at 222 s, never
        # planned toward them and went back to rows 0-1 (r468 F b the same)
        stairs_seen = any(o.type == 'stairs' and getattr(o, 'confirmed', False) and
                          int(getattr(o, 'observations', 5)) >= 5 and self.past_curtain(o)
                          for o in live_obs)

        def region(n):
            """Unvisited, untyped cells reachable from n without passing a visited cell (unseen
            walls count open), up to 12: what going there can still show. A dead-end pocket
            whose cells are all seen (552's gravel cell and bathroom north of the start) is
            worth nothing; the course beyond a terrain cell is."""
            seen, todo = {n}, [n]
            while todo and len(seen) < 13:
                c = todo.pop(0)
                for m in cells.neighbours(c):
                    if m in seen or m in cells.first or m in rooms:
                        continue
                    # into or out of a typed obstacle cell counts open: its raised edge reads
                    # as a wall line. 547 r509 H b typed terrain 29 into (4,3) from (3,3), and
                    # (4,3) fell from 32 s / 113 to 60 s / 46, (5,3) past it from 123 to 25:
                    # the plan went 50 s east to (3,0), the stairs at (5,2) never seen
                    if not open_to(c, m) and kind.get(m) is None and kind.get(c) is None:
                        continue
                    seen.add(m)
                    todo.append(m)
            return sum(1 for m in seen if m != n and kind.get(m) is None)


        # a curtain not crossed yet: tracks typed curtain, curtain suspects, or a "cell" or
        # unknown track standing over 0.6 m tall (terrain cells are under 0.2 m). 540 r494 E's
        # curtain track 1 read {terrain_cell 27, unknown 29, curtain 6} at the first plan line
        # (7.8 s), which went east to (0,1) for 50 s; "curtain first" came at 60 s
        exit_goal = False       # the far-row search for the exit gap (endgame value_far)
        cur_sus, cur_firm = set(), set()
        if not self.done_curtain():
            sus_ids = getattr(self, 'curtain_suspects', set())
            dropped = getattr(self, 'gave_up', set()) | getattr(self, 'not_cells', set())
            for o in live_obs:
                if getattr(o, 'id', None) in dropped:
                    continue        # given up on (a "no" from the curtain check)
                if o.type == 'curtain' or getattr(o, 'id', None) in sus_ids or \
                        (o.type in ('terrain_cell', 'unknown') and getattr(o, 'max_height', 0.0) > 0.6):
                    ox_, oy_, oyaw_ = pose_xyyaw(o.entry_pose)
                    c_ = cells.of(ox_, oy_)
                    if c_ is not None:
                        cur_sus.add(c_)
                        if o.type == 'curtain' and int(getattr(o, 'observations', 0)) >= 5:
                            # its own cell and the line-up cell before it on its axis only,
                            # not the cells beside it: 552 r524 J b planned (3,1) and (2,1)
                            # (150 each, beside curtain cell (3,0)) round the curtain and
                            # never lined up on it
                            ca_, sa_ = math.cos(oyaw_), math.sin(oyaw_)
                            for c2_ in (cells.of(ox_ + 0.5 * ca_, oy_ + 0.5 * sa_),
                                        cells.of(ox_ - 0.5 * ca_, oy_ - 0.5 * sa_)):
                                if c2_ is not None:
                                    cur_firm.add(c2_)

        def value(n):
            if force is not None:
                # the curtain's line-up cell (cell_walk_pick): that cell only
                return 500.0 if n == force else 0.0
            if n in cells.first or n in rooms:
                return 0.0
            if cur_firm and self.get_parameter('curtain_policy').value == 'first' and \
                    n in cur_firm:
                # a curtain tracked 5+ times with "curtain first" on: a hard priority (caven
                # 2026-11-14). 541 r528 D planned (0,1) 10 s / 97 and (3,1) 34 s / 109 round
                # curtain 4 (60 next to it), went up the east column and never crossed it
                return 150.0
            if cur_sus and any(abs(n[0] - c_[0]) + abs(n[1] - c_[1]) <= 1 for c_ in cur_sus):
                return 60.0
            if self.behind_curtain(n, lead_cells):
                # behind_curtain: the one stay-past-the-curtain rule (558 r493 G b: 116 s on
                # cells beside the curtain cell with the stairs in row 5)
                return 0.0
            # a cell whose content is known (a typed obstacle) is only a way through
            v = 0.0 if kind.get(n) is not None else 25.0
            r_ = region(n)
            v += 6.0 * r_
            if v <= 0.0:
                return 0.0
            a = cells.dist(n)       # by distance from the start, not rows (caven 2026-11-21)
            if far and not stairs_seen:
                # the stairs sit near the end: the far rows, and any stairs lead. Not for a
                # cell with nothing past it on the map (a dead end): from (2,2) on 541/546
                # (sets 35-36, D) the first move to (2,3) passed 8 of 10, to the dead end
                # (3,2) one row on 0 of 10
                v += 10.0 * a if r_ > 0 else 0.0
            else:
                v += 2.0 * a
            if far and any(abs(n[0] - lc[0]) + abs(n[1] - lc[1]) <= 1 for lc in lead_cells):
                # (a small pull: most "stairs leads" in sets 31-32 were false and sent the
                # walk east on 541, 546, 556 and 558 while the stairs were elsewhere)
                # 20 since the lead filters of sets 35-38: the plan took (3,2) "leads
                # elsewhere" over a (2,3) stairs lead on 541/546 in 3 of 10 L5 runs
                # (r572/r574/r575 I), the stairs in (3,3) never reached
                v += 20.0
                if any(abs(n[0] - lc[0]) + abs(n[1] - lc[1]) <= 1
                       for lc in getattr(self, 'cw_strong_leads', ())):
                    # a firm lead (seen 5+ times and stairs-typed or 0.13 m+ high, or a look
                    # that never happened): 30 s more. 556 r489 F b saw the real stairs at
                    # 159 s and in 141 s never planned a goal near them
                    v += 30.0
            return v

        if far and not stairs_seen:
            self.plan_edge_look(robot, cur, open_to)
        if self.done_curtain() and self.done_type('stairs'):
            self.plan_far_wall_look(robot, cur)
            left = self.time_left()
            gap = self.exit_gap_seen() if left is not None else None
            if left is not None and (left < 60.0 or not gap):
                # (no exit gap seen: the far row first, whatever the time. 550 r506 A, both
                # done at 225 s with 72 s left, planned (3,3) south for a frontier into a wall
                # and ended 81 cm short; 549 r504 E planned a 126 s trip back to (3,1) from
                # the far row at 170 s, the gap seen only at 208 s. Once the far row is all
                # visited (todo empty) the usual goals come back)
                # both done and under a minute: no more goals, the exit step takes over. 550
                # r493 A stood in the final cell at 243-251 s, then planned (3,2) for a
                # frontier and walked out of it; back with 6 s to spare
                top = max((cells.ahead((i, j)) for i in range(cells.ni)
                           for j in range(cells.nj)), default=0)

                def exit_cell(c):
                    # a cell the exit may be in: on the outline, not the start cell (caven
                    # 2026-11-21: any outer wall); the far row only with exit_far_wall on
                    if self.far_wall_only():
                        return cells.ahead(c) == top
                    if not cells.on_outline(c):
                        return False
                    (cx_, cy_), _ = cell_centre(cells, c)
                    return any(self.exit_side_ok(ox_, oy_, cx_, cy_) for ox_, oy_ in
                               outward_sides(self.bounds, cx_, cy_, near=0.6 * cells.cell))
                todo = {(i, j) for i in range(cells.ni) for j in range(cells.nj)
                        if exit_cell((i, j)) and (i, j) not in cells.first and
                        (i, j) not in blocked}
                if (gap or not todo) and left < 60.0:
                    self.log(f'plan: curtain and stairs done, {left:.0f} s left: no more goals')
                    self.plan_goal = None
                    return []
                if not gap and todo:
                    # no exit gap seen yet: the unvisited cells the exit may be in only (any
                    # outline cell; the far row with exit_far_wall on). 550 r497 A said "no more goals" in (5,3) at 255 s and the
                    # frontier ranking walked it back south to (4,3); it ended 32 cm short
                    key = tuple(sorted(todo))
                    if getattr(self, 'plan_far_logged', None) != key:
                        self.plan_far_logged = key
                        self.log(f'plan: curtain and stairs done, {left:.0f} s left, no exit '
                                 f'gap seen: the outline cells {sorted(todo)} only')

                    def value_far(n, todo=todo):
                        return 100.0 if n in todo else 0.0
                    value = value_far
                    exit_goal = True
        yaw = robot[2] if len(robot) > 2 else 0.0
        ahead_c = cells.of(robot[0] + 1.02 * math.cos(yaw), robot[1] + 1.02 * math.sin(yaw))
        h = heading_of(cur, ahead_c) if ahead_c is not None else None
        keep = getattr(self, 'plan_goal', None)
        # a route starting straight ahead wins near ties (plan_route's straight_bonus); an
        # exact tie goes to the cell nearer the dog (caven 2026-11-21: no "the exit is near
        # the start's column" tie-break)
        def tie(n):
            return abs(n[0] - cur[0]) + abs(n[1] - cur[1])
        if not exit_goal and self.get_parameter('curtain_policy').value == 'zones' and \
                self.zones_hold() and \
                any(self.past_curtain_cell(c_) for c_ in cur_firm | cur_sus):
            # 'zones': the far side of the curtain is worth nothing yet, the line-up not forced
            value_all = value
            if force is not None:
                self.plan_force_goal = force = None

            def value_zone(n, value_all=value_all):
                return 0.0 if self.past_curtain_cell(n) else value_all(n)
            best = plan_route(cells.ni, cells.nj, cur, h, edge_cost, value_zone, through_only,
                              keep=keep if keep is None or not self.past_curtain_cell(keep) else None,
                              tie=tie, turn_extra=turn_extra)
            if best is None:
                self.zones_released = True
                self.log('zones: nothing left on this side of the curtain: the curtain now')
            else:
                value = value_zone
                if getattr(self, 'zones_logged', None) != best[0]:
                    self.zones_logged = best[0]
                    self.log(f'zones: the curtain\'s far side later, {best[0]} first')
        else:
            best = None
        if best is None:
            best = plan_route(cells.ni, cells.nj, cur, h, edge_cost, value, through_only,
                              keep=keep, tie=tie, turn_extra=turn_extra)
        if best is not None and keep is not None and best[0] != keep and keep != cur and \
                force is None and self.get_parameter('plan_commit').value and \
                keep not in cells.first and value(keep) > 0.0:
            # committed: the goal picked before holds until reached or failed (unreachable, or
            # worth nothing now). Only a confirmed curtain, a firm stairs lead or the exit
            # search takes over (558 r591 B: (3,3) picked at (3,0), dropped for (4,1) one cell
            # on, (4,1) walled, back to (3,3) with 68 s left)
            def must_do(n):
                # any stairs lead past the curtain, not only firm ones: r605 E NEW 540 held
                # (5,2) 52 s over a lead at (4,2) 14 s and never crossed the stairs
                return exit_goal or n in cur_firm or any(
                    abs(n[0] - lc[0]) + abs(n[1] - lc[1]) <= 1
                    for lc in set(getattr(self, 'cw_strong_leads', ())) | set(lead_cells or ()))
            left_k = self.time_left()
            if not must_do(best[0]) or must_do(keep):
                reach_k = times_from(cells.ni, cells.nj, cur, h, edge_cost, through_only,
                                   turn_extra=turn_extra)
                if keep in reach_k and (left_k is None or reach_k[keep][0] < 0.6 * left_k):
                    # (not a goal that eats most of the time left: r604 E NEW 549 held (3,3)
                    # at 188 s with 138 s left)
                    t_k, path_k = reach_k[keep]
                    if getattr(self, 'plan_hold_logged', None) != (keep, best[0]):
                        self.plan_hold_logged = (keep, best[0])
                        self.log(f'plan: committed to {keep} ({t_k:.0f} s), not switching to '
                                 f'{best[0]} ({best[2]:.0f} s)')
                    best = (keep, path_k, t_k, t_k - value(keep))
        if best is None and force is not None:
            # no route to the curtain's line-up cell: the usual goals, and not forced again
            self.log(f'plan: no route to the curtain line-up cell {force}')
            # (tried again 30 s on: 559's way into its line-up cell (1,1) is over the stones
            # or the platform, untracked at 12-14 s when "no route" came, and the force was
            # never tried again, r514-r515 H b)
            self.__dict__.setdefault('plan_force_none', {})[force] = time.monotonic()
            self.plan_force_goal = force = None
            best = plan_route(cells.ni, cells.nj, cur, h, edge_cost, value, through_only,
                              keep=keep, tie=tie, turn_extra=turn_extra)
        if best is None and far and crow is not None:
            # every cell left reads 0 (typed terrain in it, nothing unseen past it): any
            # unvisited cell past the curtain row still beats the explore ranking. 547 r504 I b
            # had "no goal worth its time from (3,1)" with (3,2)->(3,3)->(4,3) open; explore
            # spent 51 s on terrain 32, and the plan took that very route at 252 s
            def value_any(n):
                if n in cells.first or n in rooms or cells.ahead(n) <= crow:
                    return 0.0
                return 5.0 + 2.0 * cells.dist(n)
            best = plan_route(cells.ni, cells.nj, cur, h, edge_cost, value_any, through_only,
                              keep=keep, tie=tie, turn_extra=turn_extra)
            if best is None and getattr(self, 'crow_along', False):
                # nothing past the curtain row left either: its own row, beside the cloth. 559's
                # stairs are entered from (2,3), in the curtain's row 2: r514 J b had "no goal
                # worth its time from (3,1)" with (2,1) None/curtain and never went west
                self.crow_open = True

                def value_row(n):
                    if n in cells.first or n in rooms or cells.ahead(n) != crow:
                        return 0.0
                    return 5.0
                best = plan_route(cells.ni, cells.nj, cur, h, edge_cost, value_row,
                                  through_only, keep=keep, tie=tie, turn_extra=turn_extra)
                if best is not None:
                    self.log(f'plan: nothing left past the curtain row: its own row, '
                             f'{best[0]}')
                else:
                    self.crow_open = False
        if best is None:
            # (546 r507/r508 D: no goal from (1,2) just past the curtain, and the explore
            # gateway took over unlogged)
            if getattr(self, 'plan_none_logged', None) != cur:
                self.plan_none_logged = cur
                try:
                    reach = times_from(cells.ni, cells.nj, cur, h, edge_cost, through_only,
                                   turn_extra=turn_extra)
                    nb = ', '.join(f'{n} {edge_cost(cur, n)}/{kind.get(n)}'
                                   for n in cells.neighbours(cur))
                    why = f' (reach {sorted(reach)}; next to it {nb})'
                except Exception as e:
                    why = f' ({e})'
                self.log(f'plan: no goal worth its time from {cur}: the explore ranking '
                         f'takes over{why}')
            self.plan_goal = None
            return []
        goal, path, t, score = best
        self.plan_goal = goal
        self.plan_path_cells = set(path)
        # (a visited terrain cell entered from its side is a step of its own too, not part of
        # a Nav2 walk through known floor)
        centres = bool(self.get_parameter('cell_centres').value)
        # (cell_centres: every cell is a step of its own, no multi-cell Nav2 walk that cuts
        # the corners)
        step = next_step(path, lambda a, b: centres or b not in cells.first or (a, b) in gate or
                         b == goal or kind.get(b) is not None)
        if step is None:
            return []
        a, b = step
        if (goal, tuple(path)) != getattr(self, 'plan_logged', None):
            self.plan_logged = (goal, tuple(path))
            self.log(f'plan: goal {goal} in {t:.0f} s by {" ".join(str(c) for c in path)}; '
                     f'next {a} -> {b}')
            if force is not None and goal == force:
                why_d = 'curtain line-up cell'
            elif exit_goal:
                why_d = 'exit search (outline cell)'
            elif goal == keep:
                why_d = 'kept goal'
            elif any(abs(goal[0] - lc[0]) + abs(goal[1] - lc[1]) <= 1
                     for lc in (lead_cells or ())):
                why_d = 'stairs lead'
            elif goal not in cells.first:
                why_d = 'nearest unvisited' if len(path) == 2 else 'best unvisited'
            else:
                why_d = 'backtrack'
            self.decision(f'cell {a}', f'cell {b}', f'{why_d}, goal {goal} {t:.0f} s',
                          straight=(h is None or heading_of(a, b) == h))
            try:
                # the runners-up, time / value: why this goal and not the next (547 set 37:
                # (3,0) over a lead at (3,3), (4,2) through terrain over (3,3))
                reach = times_from(cells.ni, cells.nj, cur, h, edge_cost, through_only,
                                   turn_extra=turn_extra)
                alts = sorted((tn - value(n), n, tn, value(n)) for n, (tn, _) in reach.items()
                              if n != cur and n != goal and value(n) > 0)[:3]
                if alts:
                    self.log('plan: next best ' + ', '.join(
                        f'{n} {tn:.0f} s / {v:.0f}' for _, n, tn, v in alts) +
                        f' (goal {t:.0f} s / {value(goal):.0f})')
            except Exception:
                pass
        return [(score, b, a)]

    def late_start_fit(self, robot):
        """The start fit found no back wall: the scan drops hits within 0.45 m of the dog
        (range_min, its own legs), and the start cell's back wall stands 0.3-0.5 m behind the
        base (real dog 26 Nov, 'back wall ?' even after 10 s). Once the dog is 0.6 m+ from the
        start, level, the walls round the start spot are on the map: fit again from the start
        pose and move the grid (cell indices kept). Once."""
        if not getattr(self, 'start_fit_late', False) or robot is None:
            return
        raw = getattr(self, 'start_pose_raw', None)
        out_ = math.hypot(robot[0] - raw[0], robot[1] - raw[1]) if raw is not None else 0.0
        if raw is not None and out_ > 1.5:
            # (only on the way out of the start cell: from 2-3 m the map round the start had
            # drifted, J tr1173 "back wall 0.05" from 2.9 m, the grid moved 0.30 m)
            self.start_fit_late = False
            self.log(f'explore: late start fit: already {out_:.1f} m out: grid kept')
            return
        if raw is None or self.map is None or self.bounds is None or out_ < 0.6 or self.raised():
            return
        self.start_fit_late = False
        cell = self.cells.cell
        half = cell / 2
        g = Grid.from_msg(self.map)

        def wall(a):
            d = free_distance(g, raw[0], raw[1], raw[2] + a, skip=0.0, max_range=half + 0.45,
                              half_width=0.05)
            return d if d < half + 0.40 else None
        back, left, right = wall(math.pi), wall(math.pi / 2), wall(-math.pi / 2)
        if back is None or not 0.25 <= back <= half + 0.25:
            # (a wall 0.25 m or less behind the start pose is no back wall: the dog stood there)
            self.log(f'explore: late start fit: back wall {"?" if back is None else f"{back:.2f}"} '
                     'm: not a usable back wall, grid kept')
            return
        left = left if left is not None and left >= 0.25 else None
        right = right if right is not None and right >= 0.25 else None
        dx = max(-0.30, min(0.30, half - back))
        if left is not None and right is not None:
            dy = (left - right) / 2
        elif left is not None:
            dy = left - half
        elif right is not None:
            dy = half - right
        else:
            dy = 0.0
        dy = max(-0.30, min(0.30, dy))
        dx = 0.0 if abs(dx) < 0.06 else dx
        dy = 0.0 if abs(dy) < 0.06 else dy
        self.log(f'explore: late start fit from {math.hypot(robot[0] - raw[0], robot[1] - raw[1]):.1f} '
                 f'm out: back wall {back:.2f} m, left {"?" if left is None else f"{left:.2f}"}, '
                 f'right {"?" if right is None else f"{right:.2f}"}: grid moved {dx:+.2f} m '
                 f'forward, {dy:+.2f} m left of the start pose')
        if dx == 0.0 and dy == 0.0:
            return
        c, s_ = math.cos(raw[2]), math.sin(raw[2])
        self.start_pose = (raw[0] + c * dx - s_ * dy, raw[1] + s_ * dx + c * dy, raw[2])
        b = self.bounds
        nb = Bounds(self.start_pose, b.xmin, b.xmax, b.ymin, b.ymax)
        self.bounds = nb
        self.cells.bounds = nb
        self.grid_pub.publish(String(data=json.dumps({
            'start': [float(v) for v in nb.start],
            'bounds': [nb.xmin, nb.xmax, nb.ymin, nb.ymax],
            'cell': float(self.cells.cell)})))

    def fit_start_to_walls(self, cell):
        """The grid is the start pose, so a dog put down off the start cell's middle shifts every
        cell (real dog 26 Nov full1: base_link 0.21 m behind the middle, walls at x -0.29/2.75/
        4.73 for -0.51/2.55/4.59). From the SLAM map at the start: the back wall straight behind,
        and both side walls when both are seen, moved to half a cell off. At most 0.30 m.
        Yaw unchanged. The raw pose stays as start_pose_raw (scene_agnes's arena frame)."""
        sp = self.start_pose
        self.start_pose_raw = sp
        if sp is None or self.map is None:
            self.log('explore: start fit: no map yet, grid on the start pose as it is')
            return
        half = cell / 2

        def wall(g, a):
            d = free_distance(g, sp[0], sp[1], sp[2] + a, skip=0.0, max_range=half + 0.45,
                              half_width=0.05)
            return d if d < half + 0.40 else None
        # the map may not show the walls yet (real dog 26 Nov full2: "back wall ?" at 11 s):
        # standing still, a new look every second for up to 10 s for the back wall (the sides
        # may be open cells)
        t_end = time.monotonic() + 10.0
        while True:
            g = Grid.from_msg(self.map)
            back, left, right = wall(g, math.pi), wall(g, math.pi / 2), wall(g, -math.pi / 2)
            if back is not None or time.monotonic() > t_end:
                break
            self.stop()
            self.sleep(1.0)
        # no back wall: again once the dog is out of the start spot (late_start_fit)
        self.start_fit_late = back is None
        dx = 0.0 if back is None else max(-0.30, min(0.30, half - back))
        dy = 0.0 if left is None or right is None else max(-0.30, min(0.30, (left - right) / 2))
        # (under 6 cm is map noise: J tr1074 sim, side walls 0.45/0.53, -0.04 m)
        dx = 0.0 if abs(dx) < 0.06 else dx
        dy = 0.0 if abs(dy) < 0.06 else dy
        c, s_ = math.cos(sp[2]), math.sin(sp[2])
        self.start_pose = (sp[0] + c * dx - s_ * dy, sp[1] + s_ * dx + c * dy, sp[2])
        self.log(f'explore: start fit: back wall {"?" if back is None else f"{back:.2f}"} m, '
                 f'left {"?" if left is None else f"{left:.2f}"}, right '
                 f'{"?" if right is None else f"{right:.2f}"}: grid moved {dx:+.2f} m forward, '
                 f'{dy:+.2f} m left (LITE3_START_FIT=false turns it off)')

    def do_explore(self, spec):
        spec = spec if isinstance(spec, dict) else {}
        if self.start_pose is None:
            # map -> base_link can be missing for a moment (SLAM's first map -> odom, a TF gap):
            # wait for it instead of crashing the mission thread on Bounds(None, ...)
            self.start_pose = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame,
                                           timeout=15.0)
            if self.start_pose is None:
                self.get_logger().error(f'explore: no {self.frame} -> {self.robot_frame} after 15 s')
                return False
        self.raised()                   # the floor height, from the start on flat floor
        if START_FIT and not getattr(self, 'start_fitted', False):
            self.start_fitted = True
            self.fit_start_to_walls(float(spec.get('cell', 1.02) or 1.02))
        b = spec.get('bounds', [-15.0, 15.0, -15.0, 15.0])
        if spec.get('missions'):
            # booklet v5: {rooms: [room types named by M01/M02], survivors: 2, qr: 1}
            self.missions = spec['missions']
        bounds = Bounds(self.start_pose, *[float(v) for v in b])
        self.bounds = bounds
        if getattr(self, 'cells', None) is None or self.cells.bounds != bounds:
            self.cells = CellMap(bounds, spec.get('cell'))
            self.log(f'explore: {self.cells.ni} x {self.cells.nj} cells of '
                     f'{self.cells.cell:.2f} m, depth-first')
            # the grid is the start pose: its error is the whole grid's offset/rotation against
            # the real walls (LITE3_GRID_SNAP snaps obstacle tracks to it, not it to the walls)
            self.log(f'explore: grid from the start pose ({bounds.start[0]:.3f},'
                     f'{bounds.start[1]:.3f}) yaw {math.degrees(bounds.start[2]):.2f} deg, '
                     f'bounds {bounds.xmin:.2f}..{bounds.xmax:.2f} x {bounds.ymin:.2f}..'
                     f'{bounds.ymax:.2f}')
            self.grid_pub.publish(String(data=json.dumps({
                'start': [float(v) for v in bounds.start],
                'bounds': [bounds.xmin, bounds.xmax, bounds.ymin, bounds.ymax],
                'cell': float(self.cells.cell)})))
        self.explore_commit = None
        timeout = float(spec.get('timeout', 900.0))
        start = time.monotonic()
        # no_plan: frontier goals Nav2 found no path to (dropped after 3; a busy planner or a
        # costmap still filling in fails now and then). failed_goals: visited or timed out.
        state = {'blocked': set(getattr(self, 'gave_up', ())) if
                 getattr(self, 'reexplore_exits', None) is not None else set(),
                 'inspected': set(), 'crossed': set(), 'failed_goals': [],
                 'no_plan': [], 'cross_fail': {}, 'looked': [], 'walls_looked': [],
                 'guarded': set(), 'no_plan_seen': [], 'walked': []}
        retries = 0
        self.set_state('EXPLORE')
        self.log(f'exploring inside {b} (start frame), for up to {timeout:.0f} s')
        if spec.get('look_around', self.get_parameter('explore_look_around').value):
            self.look_around(self.get_parameter('explore_look_dwell').value)
        elif spec.get('start_look', self.get_parameter('explore_start_look').value):
            self.start_look()
        self.wait_map_covers_robot()
        while time.monotonic() - start < timeout:
            self.check_pause()
            robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if robot is None or self.map is None:
                # said out loud: 542 r262 B logged nothing for its last 108 s after a cancel
                self.get_logger().warn(
                    f'waiting: {"no robot pose (map -> base TF)" if robot is None else "no map"}',
                    throttle_duration_sec=10.0)
                self.sleep(0.5)
                continue
            g = getattr(self, 'walked_gap', None)
            left_o = self.time_left() if g is not None else None
            spare_o = SCAN_BACK_IN and g is not None and left_o is not None and \
                not self.missions_done() and \
                left_o > self.exit_reserve(state) + 120.0 and \
                getattr(self, 'cells', None) is not None and \
                len(self.cells.first) < self.cells.ni * self.cells.nj and \
                state.get('walk_back_in', 0) < 2
            if spare_o and state.get('back_in_cells') is not None and \
                    len(self.cells.first) <= state['back_in_cells']:
                # the last time back in stood in no new cell: out for good. H tr248 t2 walked
                # out and back in twice (7 of 15 cells each time, ~65 s stalled at the gap
                # each round) before heading out at 498 s
                spare_o = False
            if g is not None and not bounds.inside(robot[0], robot[1], -0.3) and \
                    self.done_type('stairs') and self.done_curtain() and spare_o:
                state['back_in_cells'] = len(self.cells.first)
                # both must-dos done but minutes left, scans to do and cells never stood in:
                # back in for them (caven: the dog should score scans; A1 "room scans along the
                # way"). E tr142/154/155 t2 walked out here at ~245 s with 395-466 s unused,
                # 7 of 15 cells visited, 0 rooms looked at. The exit is known now; the reserve
                # brings it back out in time
                self.log(f'explore: walked out through the gap at ({g[0]:.1f},{g[1]:.1f}) with '
                         f'the stairs and the curtain done, but {left_o:.0f} s left and scans to '
                         'do: back in for the unvisited cells first')
            elif g is not None and not bounds.inside(robot[0], robot[1], -0.3) and \
                    self.done_type('stairs') and self.done_curtain():
                # walked out through a gap with both must-dos done: that is the exit, go out
                # by it now. B tr58 t2 left through it twice chasing no-plan goals, came back
                # in twice and headed out only at the reserve, 291 s after the stairs
                self.log(f'explore: walked out through the gap at ({g[0]:.1f},{g[1]:.1f}) with '
                         'the stairs and the curtain done: heading for the exit')
                return True
            if self.done_type('stairs'):
                self.__dict__.setdefault('stairs_done_seen_t', time.monotonic())
            if STAIRS_FAR_FINAL and self.done_type('stairs') and \
                    time.monotonic() - self.stairs_done_seen_t < 30.0 and \
                    getattr(self, 'cells', None) is not None and \
                    getattr(self, 'stairs_land_cell', None) is None and \
                    self.cells.of(robot[0], robot[1]) is not None and not self.raised() and \
                    not self.leaning_steep(6.0) and self.track_under(robot) is None and \
                    self.cells.of(robot[0], robot[1]) not in self.stairs_track_cells():
                # the first cell the dog stands level in once the stairs are done: the one
                # straight off their far side (not a cell the stairs stand in: B tr1627 t2
                # "landed" at (1.4,4.7), still on the stairs, then held there tilted 18 deg)
                self.stairs_land_cell = self.cells.of(robot[0], robot[1])
                self.log(f'explore: stairs done, landed in cell {self.stairs_land_cell}')
            land_ = getattr(self, 'stairs_land_cell', None)
            if MissionRunner.stairs_far_final(self, robot):
                # caven card 26 Nov ~18:40Z: the outline cell straight off the stairs' far side,
                # curtain and stairs done, is the final cell. B tr1503 t2, J tr1487, G1465,
                # E1475: in it, the exit gap never seen, walked off and lost the run
                self.log(f'explore: in cell {land_} straight off the stairs, on the outline, '
                         'with the stairs and the curtain done: the final cell, staying')
                return True
            if not SCAN_BACK_IN and self.final_mode() and self.done_type('stairs') and \
                    self.done_curtain() and self.in_gap_cell(robot):
                # the sims' final cell is inside the outline: standing in it with both must-dos
                # done is "out", and caven 25 Nov: no scan trips back in once out with the
                # stairs and the curtain done (LITE3_SCAN_BACK_IN off). H tr732 t2 was in the
                # final cell at 139 s with both done, went on for extras, walked out of the
                # arena and froze on the stairs foot, FAIL
                self.log('explore: in the final cell with the stairs and the curtain done: '
                         'staying (no scan trips back in)')
                return True
            if g is not None and not bounds.inside(robot[0], robot[1], -0.3) and \
                    state.setdefault('walk_back_in', 0) < 3:
                # out of the arena while exploring (the exit found by walking through it):
                # back in through that gap, to the middle of its cell. tr13 B t2 walked on
                # round the outside of the left wall for 300 s
                state['walk_back_in'] += 1
                bx, by = self.final_target(g[0], g[1], g[2], g[3])
                self.log(f'explore: outside the arena at ({robot[0]:.1f},{robot[1]:.1f}): back '
                         f'in through the gap at ({g[0]:.1f},{g[1]:.1f}) to ({bx:.1f},{by:.1f})')
                self.set_state('EXPLORE:BACK_IN')
                he_ = math.atan2(g[3], g[2]) - robot[2]
                along_ = -(g[2] * (bx - robot[0]) + g[3] * (by - robot[1]))
                if abs(math.atan2(math.sin(he_), math.cos(he_))) < math.radians(40.0) and \
                        0.15 < along_ < 1.2:
                    # still facing out through the gap: straight back in the way it came, no
                    # turn outside and no Nav2 leg (Nav2 has no map out there). A tr178 t2:
                    # "back in ... to (0.5,4.8)", Nav2 no progress, 3 recoveries, a 162 deg
                    # turn refused, 300 s outside at (0.66,5.60) before the final cell
                    self.log(f'explore: facing out: backing {along_:.2f} m straight in')
                    self.back_off(min(along_, 0.9))
                    continue
                self.goto(bx, by, math.degrees(math.atan2(-g[3], -g[2])), timeout=40.0)
                continue
            left = self.time_left()
            reserve = self.exit_reserve(state) if left is not None else 0.0
            if left is not None and self.done_type('stairs') and self.done_curtain() and \
                    not self.missions_done():
                # must-dos done, missions to find: the real walk beside a seen way out
                reserve = self.near_exit_reserve(robot, reserve)
            # set by record_view on first entering a cell; acted on once, in that cell
            new_cell = getattr(self, 'new_cell', None) is not None and \
                self.new_cell == self.cells.of(robot[0], robot[1])
            self.new_cell = None
            # cell-by-cell walk (caven 2026-11-21, sim A/B): a short stand on first entering a
            # floor cell, for the LiDAR to fill in its junctions and room openings
            # (every floor cell once, whenever the loop first finds the dog in it: the
            # new_cell flag alone fired in 2-4 of ~10 cells, r616)
            stop_s = self.get_parameter('cell_stop_s').value
            c_here = self.cells.of(robot[0], robot[1]) if stop_s > 0.0 else None
            stood = self.__dict__.setdefault('cell_stood', set())
            self.late_start_fit(robot)
            bounds = self.bounds or bounds
            if c_here is not None and c_here not in stood:
                # (marked stood only once it stands: right after the curtain the dog's body is
                # still on the curtain's footprint, and the far-side cell was marked and never
                # stood in, the cell where it then stalled, r640 D 604. The curtain is floor)
                under_ = self.track_under(robot)
                if (left is None or left > reserve + 15.0) and not self.raised() and \
                        (under_ is None or under_[0].type == 'curtain'):
                    stood.add(c_here)
                    self.stop()
                    self.log(f'explore: new cell {c_here}: standing {stop_s:.1f} s')
                    self.cell_stand(stop_s)
            if self.get_parameter('room_photos').value in (True, 'true'):
                if left is not None and left <= reserve + 20.0:
                    if not getattr(self, 'room_time_logged', False):
                        self.room_time_logged = True
                        self.log(f'room photos: off from here, {left:.0f} s left, reserve '
                                 f'{reserve:.0f} s + 20 s')
                elif self.room_photos(robot):
                    continue
            if MissionRunner.junction_look(self, robot, left, reserve):
                continue
            self.retry_retyped(state)
            self.retry_unreached(state, robot, left)
            self.unpin_if_stuck(robot)
            room_s = time.monotonic() - getattr(self, 'room_t0', 0.0)
            if getattr(self, 'room_cell', None) is not None and \
                    (self.cells.current != self.room_cell or room_s > 40.0):
                if room_s > 40.0:
                    self.log(f'explore: 40 s in room cell {self.room_cell}: moving on')
                self.room_cell = None
            if getattr(self, 'room_cell', None) is not None and \
                    self.scan_convenient(robot, max_d=1.5, budget=False):
                # in a room: finish its scans within 40 s of looking in, even if time has run
                # into the exit reserve meanwhile (caven 2026-11-14: 40 s is the hard limit per
                # room; under it, let it finish, even when the next step is the exit)
                if left is not None and left < reserve:
                    self.log(f'explore: finishing the room scans with {left:.0f} s left, '
                             f'{reserve:.0f} s reserve')
                continue
            # 30 s on top: the check only runs between steps, and a crossing or a route leg
            # takes 30-60 s (3x6 round 19: three runs turned for the exit with 8-24 s left and
            # 110-124 s needed)
            # once the must-dos are done the way out comes first: only an item right by the
            # dog and with a minute to spare (4x6c round 130 seed 517: a 24 s scan after the
            # stairs, then time ran out inside)
            ready = left is not None and self.exits and self.done_type('stairs') and \
                self.done_curtain()
            spare_s = self.get_parameter('scan_spare').value
            # the stairs and the curtain still to do are time the reserve doesn't count: 515
            # scanned twice before its stairs and got out at exactly 300 s (4x6c round 133)
            # (30 s each, caven 2026-11-21; was 45)
            spare_s += 30.0 * ((not self.done_type('stairs')) + (not self.done_curtain()))
            # the stairs seen and no exit gap: cross them now, whatever the time, till the
            # time-out (caven 2026-11-12). No scans or detours first.
            # Only once time is short (where it would head for the exit): with time to spare
            # the usual ranking, scans and detours (caven 2026-11-12)
            # with a gap seen too while over 45 s are left: the endgame rule says stairs
            # first, and only logging it walked 549 r231 A to frontiers twice
            stairs_now = left is not None and left < reserve + 30.0 and \
                self.stairs_to_do(state) and (not self.exit_gap_seen() or left > 45.0)
            # (no stairs look-round scans: caven 2026-11-21, the cell walk finds them)
            # ONE scan rule (caven 2026-11-21): spare time (reserve + 30 s per must-do left),
            # the 1.2 m detour (1 m once both must-dos are done), 40 s per room. No separate
            # "item within 1 m: reserve + 15" or "room within 3 m: reserve + 30" tiers
            if not stairs_now and (left is None or left > reserve + spare_s) and \
                    self.scan_convenient(robot, max_d=1.0 if ready else None, room_cap=40.0):
                continue
            if SCAN_PENDING and not stairs_now and not ready and \
                    (left is None or left > reserve + spare_s + 30.0) and \
                    not self.raised() and self.track_under(robot) is None and \
                    self.scan_convenient(robot, max_d=3.0, types=('survivor', 'qr_code'),
                                         room_cap=40.0, cells_max=2):
                # a survivor or QR the missions still need, seen from afar: one trip of up to
                # two cells, with spare time (LITE3_SCAN_PENDING). H tr1619: QR-1 seen 2.9 m off
                # from the blocks, never scanned
                continue
            # a new floor cell: face its walls the camera hasn't seen if the turn is cheap
            # (caven 2026-11-14: see more of the QR codes and room scenes on the way)
            if new_cell and not stairs_now and (left is None or left > reserve + 30.0) and \
                    not self.raised() and self.track_under(robot) is None and \
                    (self.room_look(robot) or self.cell_glance(bounds, robot)):
                continue
            reexplore = getattr(self, 'reexplore_exits', None)
            if stairs_now:
                self.get_logger().info(
                    f'explore: {left:.0f} s left, no exit gap seen: crossing the stairs '
                    'first, whatever the time', throttle_duration_sec=20.0)
            elif reexplore is not None:
                # exploring again after a failed exit: the reserve is for exits that just
                # failed, so handing back to the exit on it returned at once (4x5 round 23:
                # "exploring again" then "heading for the exit" in the same second, 3 times in
                # 4 runs). Go back only for a newly seen way out, or at the very end.
                # A new open area outside with the stairs still not crossed is no reason: the
                # map grows all the time, and 515 went back to "0 ways out" 5 times in 130 s
                # with its stairs unseen (round 166)
                # Nor is one with no gap in the outline seen: r191 548 went back with 0 seen
                # gaps, walked into the outer wall and stood the last 53 s
                new_way = len(self.exits) > reexplore and self.done_type('stairs') and \
                    self.exit_gap_seen()
                # or 45 s on with both must-dos done: 548 r343 E failed its exit with 131 s
                # left (a 1.25 m pose jump), explored 120 s and retried with 13 s left
                stale = self.done_type('stairs') and self.done_curtain() and \
                    time.monotonic() - getattr(self, 'reexplore_t', time.monotonic()) > 45.0
                if new_way or stale or (left is not None and left < 20.0):
                    why = 'a new way out seen' if new_way else \
                        ('45 s of exploring again' if stale else 'time up')
                    self.log(f'explore: {why} with {left or 0:.0f} s left: trying the exit again')
                    return True
            elif left is not None and self.exits and left < reserve + 30.0 and \
                    left > 45.0 and self.stairs_to_do(state):
                # the stairs seen and not crossed: on these courses the way out climbs them
                # (rule: stairs near the end). Heading out first aimed through a side wall,
                # failed, then the stairs, then out at 300 s (4x6b round 91 seeds 503, 504)
                self.get_logger().info(
                    f'explore: {left:.0f} s left, {reserve:.0f} s needed to get out, but the '
                    'stairs are seen and not crossed: stairs first', throttle_duration_sec=20.0)
            elif left is not None and self.exits and left < reserve + 30.0 and \
                    not self.done_type('stairs') and not self.exit_gap_seen():
                # no gap in the outline seen and no stairs: heading "out" goes for open floor
                # seen through the wall boards and back, a minute of dithering (caven
                # 2026-11-12 on 512: be decisive, explore the other branch instead)
                self.get_logger().info(
                    f'explore: {left:.0f} s left, but no exit gap seen and the stairs not '
                    'found: exploring on', throttle_duration_sec=20.0)
            elif left is not None and self.exits and left < reserve + 30.0 and \
                    left > max(40.0, reserve - 30.0) and not self.exit_gap_seen() and \
                    not (self.stairs_long_done() and self.done_curtain()):
                # (not past 30 s into the reserve: 546 looked along the outline from 66 s left
                # with 93 s needed, headed out at 36 s and was still inside at 300, r214)
                # the stairs crossed but no gap in the outline seen: heading "out" walked 548
                # into the outer wall with 109 s left (r191). Look along the outline first
                # (cell_costs ranks outline cells ahead), out at 40 s whatever
                self.get_logger().info(
                    f'explore: {left:.0f} s left, stairs crossed but no exit gap seen: '
                    'looking along the outline', throttle_duration_sec=20.0)
            elif left is not None and self.exits and left < reserve + 30.0 and \
                    left > 45.0 and not self.done_type('stairs') and \
                    not self.planned_gap_exit():
                # the stairs not crossed and no Nav2 plan out through a seen gap: the
                # outline check said "gap" but the exit step finds 0 ways out (546 r218, 547
                # r213: out with the stairs unseen, failed, 8-20 s lost each)
                self.get_logger().info(
                    f'explore: {left:.0f} s left, but no planned way out through a seen gap '
                    'and the stairs not crossed: exploring on', throttle_duration_sec=20.0)
            elif left is not None and self.exits and left < reserve + 30.0 and \
                    left > (reserve + 15.0 if self.done_type('stairs') and self.done_curtain()
                            else 20.0) and not self.planned_gap_exit():
                # (both must-dos done: out at the time needed + 15 s, not 20 s. E real_700o
                # and 701o explored on from 55-63 s left, 36-39 needed, headed out with 18 and
                # 9 s left and never stopped in the final cell)
                # no exit seen yet (rules A3: the "exit" is one through a seen gap): the ways
                # out known are open only where no wall was seen, which the exit step refuses.
                # Heading for them walked away from the real exit (t1 D 619, B 603): explore
                # on for it, out whatever under 20 s
                self.get_logger().info(
                    f'explore: {left:.0f} s left, {reserve:.0f} s needed, but no way out '
                    'through a seen gap yet: exploring on for the exit',
                    throttle_duration_sec=20.0)
            elif left is not None and self.exits and left < reserve + 30.0:
                self.log(f'explore: {left:.0f} s left, {reserve:.0f} s needed to get out: '
                         f'heading for the exit')
                return True
            elif left is not None and self.exits and spec.get('depth_first') and \
                    self.done_type('stairs') and self.done_curtain() and \
                    (self.missions_done() or left < reserve + 50.0) and \
                    (self.planned_gap_exit() or left < 40.0):
                # (only a way out the exit step would take: r646 D 610 headed out with 78 s
                # left on a 1.9 m "gap" that was outer wall missing from the map, which the
                # exit step refused, and timed out. Under 40 s: out anyway)
                # (+50, not +30: the walk out ran over the estimate, 543 r277 C headed out with
                # 97 s left, 98 needed, and was still inside at 300 after its scans at 127 s)
                # booklet v5: the missions (45 points) beat the fastest-finish bonus (20 at
                # most): explore on for them till the usual reserve + 30 s (a minute past the
                # reserve still sent 543 out with 154 s left, r225). 543
                # and 549 headed out with 140-160 s left and 0-2 of 5 missions (r224)
                # caven 2026-11-11: getting out beats exploring on (the fastest-finish bonus and
                # the exit itself), until the dog is good enough to explore after the must-dos
                # one look only now that the camera's items get proper scan stops: three cost
                # the course 35 s (4x6w round 136)
                if left > reserve + 90.0 and state.get('exit_scans', 0) < 1 and \
                        self.scan_walls(bounds, robot, state, max_d=2.0):
                    # time to spare: face the walls next to the dog first (QR codes and room
                    # scenes hang on them; it walked out past all of them, caven 2026-11-12).
                    # Only within 2 m, at most 3, so the way out stays the plan (60 s spare: 90
                    # never fired, 517 left with 139 s and its reserve, 4x6c round 126)
                    state['exit_scans'] = state.get('exit_scans', 0) + 1
                    continue
                self.log(f'explore: stairs and curtain done, a way out seen, {left:.0f} s left: '
                         'heading for the exit')
                return True
            # wall looks are detours: only with time to spare
            spare = left is None or left > reserve + self.get_parameter('look_spare').value
            # On the clock, at most 3 wall looks from the same spot: each is a turn on the spot,
            # and a dozen of them in one cell is the dog spinning without getting anywhere
            # (5x6 seed 230: 90 s of looks within a metre, beside a curtain it never crossed)
            spots = state.setdefault('look_spots', [])
            if left is not None and sum(near_any(robot[:2], [p], 0.6) for p in spots) >= 3:
                spare = False
            cells = getattr(self, 'cells', None)
            if spec.get('stop_when_all_visited') and cells is not None and \
                    len(set(cells.first) | self.room_cells()) >= cells.ni * cells.nj and \
                    not (BOX_TILES and self.leaning_steep(10.0)):
                # (not while leaning 10+ deg: real dog 25 Nov troughs, "all 3 cells visited",
                # MISSION COMPLETE with the hind legs in the last gap at tilt 11.5)
                # test courses (box_one.yaml): done once the dog has stood in every cell
                self.log(f'exploration done in {time.monotonic() - start:.0f} s: all '
                         f'{cells.ni * cells.nj} cells visited (stop_when_all_visited)')
                return True
            targets = self.explore_targets(bounds, spec, robot, state)
            if not targets and spare and (self.look_at_walls(bounds, robot, state)
                                          or self.look_at_blocked(bounds, robot, state)):
                spots.append(tuple(robot[:2]))
                continue
            if not targets and spare and spec.get('scan_walls', False) and \
                    self.scan_walls(bounds, robot, state):
                spots.append(tuple(robot[:2]))
                continue
            if not targets and left is not None and left > 60.0 and \
                    self.recross_curtain(bounds, robot, state):
                retries = 0
                continue
            if not targets and state['no_plan'] and retries < 2:
                retries += 1
                self.log(f'explore: nothing left but {len(state["no_plan"])} goals with no plan; '
                         f'clearing the global costmap and looking again')
                self.clear_global_costmap()
                state['no_plan'].clear()
                self.sleep(2.0)
                continue
            if not targets and self.walk_through(bounds, robot, state):
                retries = 0
                continue
            if not targets and (left is None or left > 90.0) and \
                    self.retry_given_up_stairs(state):
                # nothing left to explore and the stairs not done: back to the main task
                # (caven 26 Nov, real dog: stairs given up at 6 min, then wandering)
                retries = 0
                continue
            if not targets and left is not None and not self.exits and \
                    state.setdefault('looks', 0) < 3 and left > reserve + 30.0:
                # on the clock with no way out seen yet: never stop early. Look round from this
                # floor cell (a turn on a flat platform is safe; challenge course 9 stopped at
                # 40 s just past the stairs, SLAM paused on them had left the map blank there)
                state['looks'] += 1
                if self.last_resort_cross(robot, state):
                    state['looks'] -= 1         # a new cell: its own looks
                    retries = 0
                    continue
                up = self.raised()
                self.log(f'explore: nothing left and no exit seen with {left:.0f} s to go: '
                         f'looking round from this {"terrain" if up else "floor"} cell')
                self.clear_global_costmap()
                if up and state['looks'] > 1:
                    pass        # one full turn on a cell is enough
                elif up:
                    # on a cell (round 5 seed 3 ended explore at 95 s facing a wall from one):
                    # step back off the wall, then round in 30 deg steps with a pause each
                    self.back_off(0.2)
                    self.look_around(1.0, steps=12)
                else:
                    self.look_around(self.get_parameter('explore_look_dwell').value)
                state['no_plan'].clear()
                state['failed_goals'].clear()
                self.stall_spots = []      # last resort: every way is open again
                retries = 0
                continue
            if not targets and left is not None and left > 45.0 and \
                    self.stairs_to_do(state) and state.setdefault('stairs_resets', 0) < 2:
                # the stairs seen and not crossed, but no goal with a plan: heading out now
                # leaves them undone. Clear the maps' memory of failed goals and try again
                # (548 ended explore at 216 s with 85 s left and stairs 46 seen, r221 E)
                state['stairs_resets'] += 1
                self.log(f'explore: nothing left with a plan but the stairs not crossed, '
                         f'{left:.0f} s left: clearing failed goals and trying the stairs again')
                self.clear_global_costmap()
                state['no_plan'].clear()
                state['failed_goals'].clear()
                self.stall_spots = []
                self.sleep(1.0)
                continue
            if not targets and left is not None and left > 60.0 and \
                    not self.done_type('stairs') and state.setdefault('cell_walks', 0) < 2 and \
                    self.walk_to_unvisited(robot):
                # nothing left on the map but cells never stood in, the stairs not found: 548
                # r265 F ended explore at 216 s with the NE quarter (its stairs) never visited,
                # the walls there missing from the map after two pose jumps
                state['cell_walks'] += 1
                state['no_plan'].clear()
                state['failed_goals'].clear()
                retries = 0
                continue
            if targets and not self.lead_looks_left():
                # the lead look budget is used up: no more looks at leads, walk cells instead
                if any(self.is_lead_look(t) for t in targets) and \
                        not getattr(self, 'lead_budget_logged', False):
                    self.lead_budget_logged = True
                    self.log(f'explore: {getattr(self, "lead_look_spent", 0.0):.0f} s of lead '
                             'looks past the curtain: no more looks, walking unvisited cells')
                rest = [t for t in targets if not self.is_lead_look(t)]
                if rest or self.done_type('stairs'):
                    targets = rest
                elif not getattr(self, 'lead_budget_over_logged', False):
                    # nothing but leads left and the stairs not crossed: the leads again, not
                    # "exploration done". t2 A x_600 (d11c976) ended explore at 211 s with its
                    # real stairs a "stairs?" lead, then failed the exit 6 times (no way out
                    # without the stairs) to the end
                    self.lead_budget_over_logged = True
                    self.log('explore: lead look budget used, but nothing else left and the '
                             'stairs not crossed: the leads again')
            if not targets and BOX_TILES and self.leaning_steep(10.0) and \
                    state.get('lean_waits', 0) < 6 and (left is None or left > 30.0):
                # leaning on a tile, where every way on is refused: not "done", level off and
                # look again (3x5_real local trial 1 on ef47ccc ended explore that way at 277 s
                # with 240 s left, then the exit failed and the mission stopped)
                state['lean_waits'] = state.get('lean_waits', 0) + 1
                self.log('explore: nothing left from here while leaning 10+ deg: levelling off '
                         'and looking again')
                self.level_first('explore')
                self.sleep(1.0)
                state['no_plan'].clear()
                state['failed_goals'].clear()
                self.__dict__.pop('cw_wall_hit', None)
                continue
            # (with stop_when_all_visited too, missions or not: real dog 25 Nov box_one
            # 034617, "1 of 3 cells visited and nothing left to try: NOT done" at the start,
            # the test mission has no rooms, so missions_done() skipped this walk)
            if not targets and robot is not None and \
                    (not self.missions_done() or spec.get('stop_when_all_visited')) and \
                    (left is None or left > reserve + 60.0) and \
                    state.get('unvisited_walks', 0) < 6 and \
                    getattr(self, 'cells', None) is not None and \
                    len(set(self.cells.first) | self.room_cells()) < self.cells.ni * self.cells.nj:
                # nothing on the map to go for, but cells never stood in and minutes left: the
                # rooms and their items are in those (12 min runs, caven: spend spare time
                # exploring). E tr113 t2: "exploration done" at 250 s with 7 of 15 cells
                # visited, out at 286 s with 434 s left and 0/7 scanned
                state['unvisited_walks'] = state.get('unvisited_walks', 0) + 1
                self.log(f'explore: nothing on the map left, {len(self.cells.first)} of '
                         f'{self.cells.ni * self.cells.nj} cells visited and '
                         f'{"?" if left is None else f"{left:.0f}"} s left: walking to an '
                         'unvisited cell')
                if self.walk_to_unvisited(robot):
                    state['no_plan'].clear()
                    state['failed_goals'].clear()
                    continue
            if not targets and spec.get('stop_when_all_visited') and cells is not None and \
                    len(set(cells.first) | self.room_cells()) < cells.ni * cells.nj:
                # a test course whose target is every cell: never "done" with one unvisited.
                # Real dog 24 Nov (box_0813, blocks): backed off the 23 cm box at tilt 25, called
                # the box cell "a look, not walk in", "exploration done in 14 s" and MISSION
                # COMPLETE with 1 of 2 cells. A failed step: the operator decides (r / n / k)
                msg = (f'explore: {len(cells.first)} of {cells.ni * cells.nj} cells visited and '
                       'nothing left to try: NOT done (stop_when_all_visited)')
                self.get_logger().error(msg)
                self.set_state(msg)
                return False
            if not targets:
                self.log(f'exploration done in {time.monotonic() - start:.0f} s: no frontier, '
                         f'obstacle or unknown left inside the bounds; exits seen: '
                         f'{[(round(x, 1), round(y, 1)) for x, y in self.exits]}')
                return True
            kinds = [k for _, k, _ in targets]
            self.get_logger().info(
                f'explore: {kinds.count("frontier")} frontiers, {kinds.count("gateway")} '
                f'obstacles to cross, {kinds.count("inspect")} to look at; best {kinds[0]}',
                throttle_duration_sec=5.0)
            # Euclidean first, then the real plan length for the best few (walls in between)
            walk = None
            if self.get_parameter('explore_mode').value in ('cells', 'plan') and not stairs_now and \
                    getattr(self, 'cells', None) is not None:
                walk = self.cell_walk_pick(targets, robot, state, left, reserve)
                if walk == 'acted':
                    continue
                if walk is not None:
                    targets = [walk]
                elif self.get_parameter('explore_mode').value == 'plan' and \
                        self.done_curtain() and not self.done_type('stairs') and \
                        getattr(self, 'plan_crow', None) is not None:
                    # the planner had nothing: the old picks, but none back behind the
                    # curtain. 558 r496 I b took "gateway into cell (2,1), backtrack" from
                    # (3,0) at 210 s and ended on the start side
                    def behind(t):
                        # behind_curtain: the one stay-past-the-curtain rule
                        return self.behind_curtain(self.target_cell(t[1], t[2]))
                    keep_t = [t for t in targets if not behind(t)]
                    if keep_t:
                        targets = keep_t
            if walk is not None:
                pass
            elif stairs_now:
                st = [t for t in targets if t[1] == 'gateway' and t[2][0].type == 'stairs']
                if self.done_curtain() and any(self.past_curtain(t[2][0]) for t in st):
                    # the stairs sit past the curtain: 541 r295 F crossed a false "stairs"
                    # (a 0.15 m terrain step at (3.5,1.1), start side) for its last 36 s
                    st = [t for t in st if self.past_curtain(t[2][0])]
                elif self.done_curtain() and st:
                    # only start-side stairs typed, but a stairs? past the curtain to look at:
                    # that first. 558 r460 H b went for stairs 29 back by the start at 219 s
                    # with the real stairs? 48 seen 0.6 m away (559's real stairs are on the
                    # start side, so a start-side one still goes when nothing is past it)
                    near = [t for t in targets if t[1] == 'inspect' and
                            t[2][0].type == 'stairs' and self.past_curtain(t[2][0])]
                    if near:
                        st = near
                if not st:
                    # stairs not confirmed yet: go and look at them, not at a frontier. 540 said
                    # "crossing the stairs first" three times and walked to frontiers, each cut
                    # off by the exit timer, its stairs tracked 8 times (r187)
                    st = [t for t in targets if t[1] == 'inspect' and t[2][0].type == 'stairs']
                if not st:
                    st = self.stairs_fallback(robot, state)
                if st:
                    targets = st[:1]
            elif left is None or left > reserve + 30.0:
                # a tracked curtain not yet crossed beats every other target (caven
                # 2026-11-14: curtain first, a hard rule). Rooms and items on the way are
                # scanned before this point; a curtain that failed once goes back to the usual
                # ranking, to be tried from somewhere else
                cw = self.curtain_waiting(state)
                ct = [t for t in targets if t[1] != 'frontier' and t[2][0].id in cw]
                ct.sort(key=lambda t: (not t[2][0].confirmed, -int(t[2][0].observations)))
                # (frontiers too: their t[2] is a Frontier, not a tuple. A real_709r8 crashed
                # explore here with "'Frontier' object is not subscriptable")
                rest = [t for t in targets if t[1] == 'frontier' or t[2][0].id not in cw] \
                    if ct else []
                if ct and rest and self.zones_hold():
                    # 'zones': this side of the curtain first, the cloth itself left out
                    self.get_logger().info(f'explore: curtain {ct[0][2][0].id} seen: this side '
                                           'first (zones)', throttle_duration_sec=20.0)
                    targets = rest
                elif ct:
                    self.get_logger().info(f'explore: curtain {ct[0][2][0].id} seen: curtain first',
                                           throttle_duration_sec=20.0)
                    targets = ct
                elif self.done_curtain() and not self.done_type('stairs'):
                    # the curtain done and the stairs tracked: the stairs next, not more
                    # frontiers. 540 had its stairs at 117 s and explored east until 180 s,
                    # then ran out of time on them (r192). Not yet confirmed: go and look
                    # (546 had its stairs labelled at 87 s and crossed them at 207 s, r195)
                    # past the curtain only: 546 r242 D took a stairs track at the start
                    # (terrain_washboard) for stairs next, 50 s on two unreachable pre-stages
                    st = [t for t in targets if t[1] == 'gateway' and t[2][0].type == 'stairs'
                          and self.past_curtain(t[2][0]) and not self.platform_edge(t[2][0])]
                    # (no "try a tall step as the stairs" suspects: caven 2026-11-21)
                    if not st:
                        # a stairs? glimpse remembered before the curtain is no better than any
                        # other start-side lead: 542 looked at its false stairs? 9 (44 s) twice
                        # right after the curtain (r204)
                        ct1 = getattr(self, 'curtain_t', None)
                        ht1 = getattr(self, 'hint_t', {})
                        st = [t for t in targets if t[1] == 'inspect' and
                              t[2][0].type == 'stairs' and
                              (t[2][0].id not in getattr(self, 'hint_ids', ()) or
                               (ct1 is not None and ht1.get(t[2][0].id, 0.0) > ct1))]
                    if not st:
                        # no stairs track: a remembered "unknown?" glimpse within 3 m before
                        # another crossing or frontier. 540 left its real unknown? 19 for an
                        # 80 s triangles crossing and never looked (r196)
                        # Only glimpses remembered after the curtain: 544 and 541 went back to
                        # ones from the start side (r197, r198)
                        ct0 = getattr(self, 'curtain_t', None)
                        ht = getattr(self, 'hint_t', {})
                        st = [t for t in targets if t[1] == 'inspect' and
                              t[2][0].type == 'unknown' and ct0 is not None and
                              ht.get(t[2][0].id, 0.0) > ct0 and
                              getattr(self, 'hint_looks', {}).get(t[2][0].id, 0) == 0 and
                              math.hypot(t[2][1] - robot[0], t[2][2] - robot[1]) < 3.0 and
                              self.past_curtain(t[2][0])]
                        # two unknown? leads at most: 541 followed four false ones in a row
                        # for 100 s after its curtain (r206)
                        # A third while over 100 s are left: the real glimpse was often the
                        # third or later and never looked at (549 A, 541 B r232)
                        # one lead twice at most: 541 r299 J and r301 J picked the same false
                        # "maybe stairs" (2.0-2.3,2.5) again and again, its look out of reach,
                        # with the real glimpse at y 3.8-5.0 never looked at
                        snc = self.__dict__.setdefault('stairs_next_picks', {})
                        # once when its look spot was out of reach and the lead is untyped:
                        # 541 r475 G b went 33, 34, 33 from 156 s to 248 s, each look spot out
                        # of reach, both leads false, and never went west of (3,2)
                        lfl = getattr(self, 'look_fail', {})
                        st = [t for t in st if snc.get(t[2][0].id, 0) <
                              (1 if lfl.get(t[2][0].id) and t[2][0].type == 'unknown' else 2)]
                        if not self.lead_looks_left():
                            st = []
                        cm = getattr(self, 'cells', None)
                        if cm is not None and len(st) > 1:
                            # furthest along the course first: the stairs sit near the far
                            # end. 543 r247 C took leads at y 3.0 and 3.6 and never the real
                            # one at y 4.5; 544 F looked at two false ones first (r238)
                            # (one once typed stairs before any other)
                            ev = getattr(self, 'ever_stairs', set())
                            # nearest lead first (caven 2026-11-21: no "stairs at the far end")
                            st.sort(key=lambda t: (t[2][0].id not in ev,
                                                   math.hypot(t[2][1] - robot[0],
                                                              t[2][2] - robot[1])))
                            st = st[:1]   # the pick below goes by cost: only this one
                        sn = self.__dict__.setdefault('stairs_next_unknown', set())
                        if st:
                            sn.add(st[0][2][0].id)
                            snc[st[0][2][0].id] = snc.get(st[0][2][0].id, 0) + 1
                    if st:
                        self.get_logger().info(f'explore: curtain done, {st[0][2][0].type} '
                                               f'{st[0][2][0].id} seen: stairs next',
                                               throttle_duration_sec=20.0)
                        targets = st
            best, best_cost = None, None
            on_cell = self.track_under(robot) is not None or self.raised()
            for est, kind, data in targets[:5]:
                if kind == 'gateway':
                    xy = data[1:3]
                elif kind == 'inspect':
                    xy = data[1:3]
                else:
                    xy = data.goal
                L = self.plan_length(*xy, bounds=bounds)
                if L is None and kind == 'frontier':
                    # often the goal is in the inflation of a wall or an obstacle face in a
                    # 1.2 m cell: try spots nearer the dog (grid seed 3 ended explore here)
                    dx, dy = robot[0] - xy[0], robot[1] - xy[1]
                    n = math.hypot(dx, dy)
                    for back in (0.3, 0.6):
                        if n <= back + 0.2:
                            break
                        alt = (xy[0] + dx / n * back, xy[1] + dy / n * back)
                        if not self.goal_clear(*alt):
                            continue
                        L = self.plan_length(*alt, bounds=bounds)
                        if L is not None:
                            data.goal = alt
                            xy = alt
                            break
                if L is None:
                    if kind == 'frontier':
                        state['no_plan'].append(xy)
                        state['no_plan_seen'].append(xy)
                    continue
                cost = est + (L - math.hypot(xy[0] - robot[0], xy[1] - robot[1]))
                if on_cell:
                    # on a terrain cell every big turn is slow small steps: rather a goal
                    # ahead or to the side than one behind (4x6b round 60: 600-900 deg turned
                    # on cells a run, 160 deg turns back for a frontier or a wall look)
                    err = abs(math.atan2(math.sin(math.atan2(xy[1] - robot[1], xy[0] - robot[0])
                                                  - robot[2]),
                                         math.cos(math.atan2(xy[1] - robot[1], xy[0] - robot[0])
                                                  - robot[2])))
                    cost += 1.5 * max(0.0, err - math.radians(30))
                if best is None or cost < best_cost:
                    best, best_cost = (kind, data), cost
            if best is None:
                if all(k == 'frontier' for _, k, _ in targets[:5]):
                    continue          # all blacklisted now: look again
                # gateways/inspections with no plan: try the nearest one anyway. Nearest by
                # distance, not by priority: a curtain's must-do bonus picked it over the ramp
                # between the dog and it, and Nav2 can't get past the ramp (3x6 seed 101)
                def spot(t):
                    k, dat = t[1], t[2]
                    xy = dat[1:3] if k in ('gateway', 'inspect') else dat.goal
                    return math.hypot(xy[0] - robot[0], xy[1] - robot[1])
                best = min(targets[:6], key=spot)[1:]
            kind, data = best
            self.explore_commit = (kind, tuple(data.goal) if kind == 'frontier' else data[0].id)
            c, rule = getattr(self, 'cell_why', {}).get(id(data), (None, 'none'))
            if c is not None:
                self.log(f'explore: cell {self.cells.current} ({len(self.cells.first)} visited): '
                         f'{kind} into cell {c}, {rule}')
            # only with a planned way out: a guessed one made seed 106 (3x6 round 17) give up
            # exploring with 158 s left, twice
            if kind == 'gateway' and left is not None and self.exits and reexplore is None and \
                    left - 40.0 < self.exit_reserve(state) and state.get('reserve_planned') and \
                    (data[0].type not in MUST_BONUS or self.done_type(data[0].type)) and \
                    ((self.exit_gap_seen() and (self.done_type('stairs') or
                                                self.planned_gap_exit())) or
                     (self.done_type('stairs') and
                      (left <= 40.0 or self.stairs_long_done()))) and \
                    not (left > 45.0 and self.stairs_to_do(state)):
                # (with the stairs not crossed, only with a planned way out through a seen
                # gap: 541 r275 G headed out at 124 s left with its stairs unseen and 0 ways
                # out, caven's rule)
                # (the stairs seen and not crossed with over 45 s left: stairs first, caven's
                # endgame rule. 548 headed out here with 86 s left past its seen stairs, r214)
                # stairs crossed but no gap seen: the outline look goes on until 40 s (r194 548
                # headed out here with 104 s left and 0 seen gaps, into the outer wall)
                # a crossing takes 30-60 s and the reserve is only checked between steps: after
                # one, seed 100 (3x6 round 14) had 41 s left and needed 111 s to get out
                self.log(f'explore: {left:.0f} s left: no time to cross {data[0].type} '
                         f'{data[0].id} and get out; heading for the exit')
                return True
            if kind == 'gateway':
                o = data[0]
                if self.walkable(o) and self.walk_over(o, state):
                    if spec.get('look_around', self.get_parameter('explore_look_around').value):
                        self.look_around(self.get_parameter('explore_look_dwell').value)
                    continue
                rp = self.__dict__.setdefault('stairs_repicked', set())
                if o.type not in ('stairs', 'curtain') and o.id not in rp and \
                        self.done_curtain() and self.stairs_to_do(state):
                    rp.add(o.id)
                    # the stairs were typed while the walk-over ran: pick again (stairs
                    # next) before crossing this cell. 542 r291 B typed its real stairs at
                    # 185 s during a walk-over and crossed that cell till 223 s instead
                    self.log(f'explore: stairs tracked since picking {o.type} {o.id}: '
                             'picking again')
                    continue
                if o.type in ('stairs', 'curtain') and self.bounds is not None and \
                        not self.bounds.inside(data[1], data[2], 0.0):
                    # a closer line-up first: the entry is often right, only the standoff runs
                    # past the outer wall. 543's real stairs entry at (0.9,4.6) put the spot at
                    # (-0.0,4.5) and they were refused (r274 C, r275 C); the crossing manager
                    # fits its own standoff to the wall behind
                    ex, ey, eyaw = pose_xyyaw(o.entry_pose)
                    for st in (0.6, 0.5, 0.4):
                        sx, sy = ex - st * math.cos(eyaw), ey - st * math.sin(eyaw)
                        if self.bounds.inside(ex, ey, 0.2) and \
                                self.bounds.inside(sx, sy, 0.25):
                            self.log(f'explore: {o.type} {o.id} line-up spot ({data[1]:.1f},'
                                     f'{data[2]:.1f}) is outside the course: lining up '
                                     f'{st:.1f} m out at ({sx:.1f},{sy:.1f}) instead')
                            data = (o, sx, sy)
                            break
                if o.type in ('stairs', 'curtain') and self.bounds is not None and \
                        not self.bounds.inside(data[1], data[2], 0.0):
                    # its line-up spot is outside the outer wall: seen side-on or a mis-typed
                    # track. 548 r259 J tried "stairs 22" with its line-up spot at (4.2,2.7),
                    # past the 4.08 m wall, twice for 60 s (likely its real curtain side-on)
                    looks = self.__dict__.setdefault('outside_looks', {})
                    looks[o.id] = looks.get(o.id, 0) + 1
                    if looks[o.id] <= 2:
                        # a look from inside first: the track's entry is often at the wrong
                        # end or side (547 r265 E's real stairs tracked at (0.5,5.6), entry at
                        # the west wall); a closer view moves it, then the next pick can cross
                        ox, oy, _ = pose_xyyaw(o.entry_pose)
                        u, v = self.bounds.local(data[1], data[2])
                        cell = self.cells.cell if getattr(self, 'cells', None) else 1.0
                        b = self.bounds
                        u = min(max(u, b.xmin + 0.4 * cell), b.xmax - 0.4 * cell)
                        v = min(max(v, b.ymin + 0.4 * cell), b.ymax - 0.4 * cell)
                        sx, sy, syaw = b.start
                        lx = sx + math.cos(syaw) * u - math.sin(syaw) * v
                        ly = sy + math.sin(syaw) * u + math.cos(syaw) * v
                        self.log(f'explore: {o.type} {o.id} line-up spot ({data[1]:.1f},'
                                 f'{data[2]:.1f}) is outside the course: looking at it from '
                                 f'({lx:.1f},{ly:.1f}) instead')
                        if math.hypot(lx - robot[0], ly - robot[1]) > 0.3:
                            self.goto(lx, ly, math.degrees(math.atan2(oy - ly, ox - lx)),
                                      timeout=15.0)
                        self.face(ox, oy, min_deg=10.0, dwell=2.5)
                        continue
                    self.log(f'explore: {o.type} {o.id} line-up spot ({data[1]:.1f},'
                             f'{data[2]:.1f}) is outside the course: not crossing it from there')
                    state['blocked'].add(o.id)
                    continue
                refused = self.__dict__.setdefault('side_on_refused', set())
                if o.id in getattr(self, 'side_on', ()) and o.id not in refused and \
                        o.type not in ('stairs', 'curtain') and len(self.cells.first) > 3:
                    # (not while still in the start cells: the way out of them is often a
                    # cell along the outer wall, and 547/548 refused every one and were boxed
                    # in all run, r203-r206)
                    # once per mission: each explore pass refused 548's terrain 4 again, the
                    # one way out of its start cells, and it never left them (r203)
                    refused.add(o.id)
                    # its crossing line runs out of the course: seen side-on, so a crossing
                    # squares up on the outer wall. Two such tries hit the wall, 2 collisions
                    # and 60 s each (4x6c round 120 seed 516, round 122 seed 515). Later, if
                    # nothing else is left (blocked is cleared then)
                    self.log(f'explore: {o.type} {o.id} points out of the course: '
                             'not crossing it for now')
                    state['blocked'].add(o.id)
                    self.side_on.discard(o.id)
                    continue
                routed = state.setdefault('routed_to_lineup', set())
                if o.type in ('stairs', 'curtain') and o.id not in routed:
                    # no Nav2 plan to the line-up spot from here: walk the SLAM route first
                    # instead of spending a 60 s try finding that out (4x6c round 96: 511)
                    sx, sy = data[1], data[2]
                    rb = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                    left_pre = self.time_left()
                    # (the stairs nearer and later too: 559's line-up spot sits on the 0.1 m
                    # platform in (2,3), Nav2 never plans onto it, and the stairs were seen
                    # and given up on "pre-stage unreachable" in 7 runs since r484, C)
                    st_ = o.type == 'stairs'
                    if rb is not None and \
                            math.hypot(sx - rb[0], sy - rb[1]) > (0.8 if st_ else 1.5) and \
                            (left_pre is None or left_pre > (45.0 if st_ else 100.0)) and \
                            self.plan_path(sx, sy) is None:
                        routed.add(o.id)
                        self.log(f'explore: {o.type} {o.id}: no plan to its line-up spot '
                                 f'({sx:.1f},{sy:.1f}); walking the SLAM route first')
                        # at most 40 s: a long way round to it took 163 s and the run
                        # (4x6c round 97 seed 512)
                        t_rw = time.monotonic()
                        self.route_walk(sx, sy, 'line-up', max_legs=6, tol=0.3,
                                        stop_if=lambda: time.monotonic() - t_rw > 40.0)
                        self.sleep(1.0)       # /obstacles catches up with a crossing on the way
                        now = next((t for t in (self.obstacles.obstacles if self.obstacles
                                                else []) if t.id == o.id), None)
                        here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                        ex, ey, eyaw = pose_xyyaw(o.entry_pose)
                        # and only with the dog past its entry: 542 r271 B's curtain 16 read
                        # "crossed on the route" after the terrain cell before it, with the dog
                        # still at its line-up spot, and was never tried (5th round lost on it)
                        past = here is None or math.cos(eyaw) * (here[0] - ex) + \
                            math.sin(eyaw) * (here[1] - ey) > 0.3
                        if past and (o.id in state['crossed'] or
                                     o.id in getattr(self, 'crossed_ids', ()) or
                                     (now is not None and now.crossed)):
                            # the route crossed it on the way: a second try at the curtain
                            # behind the dog cost 24 s and failed (4x6c round 119 seed 515)
                            state['crossed'].add(o.id)
                            if o.type == 'curtain' and not hasattr(self, 'curtain_t'):
                                self.curtain_t = t_rw
                            self.log(f'explore: {o.type} {o.id} crossed on the route')
                            continue
                via = state.setdefault('via_first', set())
                budget_type = None
                # only after a failed try at it: crossing the cell first cost 540 its pass
                # (62 s, timed out, r222 G) and failed at the pre-stage in 4 of 9 runs
                via_o = None
                if o.type in ('stairs', 'curtain') and o.id not in via and \
                        o.id not in getattr(self, 'via_failed', set()) and \
                        (state['cross_fail'].get(o.id, 0) > 0 or
                         self.plan_path(data[1], data[2]) is None):
                    # the stairs too when Nav2 has no plan to the line-up spot at all: 540's
                    # stairs line-up past triangles 13/17 failed two full tries first (about 30 s,
                    # "the line runs over terrain_triangles", r572-r573 E, L4/L5 J), then the
                    # walk over the triangles got it across
                    b = self.track_over(data[1], data[2], skip=o.id, state=state)
                    if b is None and robot is not None:
                        # or a terrain cell between the dog and it: 549's curtain line-up spot
                        # (1.7,1.2) sits past the gravel/washboard cells round its start, so
                        # Nav2 never plans there and the curtain was given up every run
                        # (r260 F, r263 A, r264 A/F)
                        d = math.hypot(data[1] - robot[0], data[2] - robot[1])
                        for k in range(1, int(d / 0.2)):
                            f = k * 0.2 / d
                            b = self.track_over(robot[0] + f * (data[1] - robot[0]),
                                                robot[1] + f * (data[2] - robot[1]),
                                                skip=o.id, state=state)
                            if b is not None:
                                break
                    if b is not None and o.type == 'curtain':
                        # only a track in line with the curtain: 556 r406 took ramp 15 at right
                        # angles to it, square-up blocked 3x at +15 deg, 17 s lost. 557's blocks
                        # run with the curtain axis and lead straight onto its pre-stage
                        byaw = pose_xyyaw(b.entry_pose)[2]
                        cyaw = pose_xyyaw(o.entry_pose)[2]
                        if abs(math.cos(byaw - cyaw)) < 0.9:
                            b = None
                    if b is not None and o.type == 'stairs' and b.type != 'curtain' and \
                            self.map is not None:
                        # a tile in front of the stairs' line-up crossing into a wall on the map
                        # is a phantom (G tr1423 t1: terrain_triangles 16, 7 votes, crossed 0.87 m
                        # into the (2,1)/(3,1) wall at 0.20 m/s): not crossed first
                        bx0, by0, byaw0 = pose_xyyaw(b.entry_pose)
                        need_ = max(float(b.depth), 0.3) + 0.3
                        fd_ = free_distance(Grid.from_msg(self.map), bx0, by0, byaw0, skip=0.1,
                                            max_range=need_ + 0.1, half_width=0.15)
                        if fd_ < need_:
                            self.log(f'explore: {o.type} {o.id} line-up spot past {b.type} {b.id},'
                                     f' but a wall {fd_:.2f} m into it on the map: not crossing '
                                     'it first')
                            b = None
                    if b is not None:
                        # the line-up spot is on another cell: Nav2 can't plan onto it and
                        # the straight drive stalls at its edge. 544's curtain sat right behind
                        # its blocks cell: two 30 s tries and 3 collisions every round, then
                        # the blocks crossing carried on through the curtain (r214-r220)
                        via.add(o.id)
                        bx_, by_, byaw_ = pose_xyyaw(b.entry_pose)
                        self.log(f'explore: {o.type} {o.id} line-up spot ({data[1]:.1f},'
                                 f'{data[2]:.1f}) is on or past {b.type} {b.id}: crossing that first'
                                 f' ({b.type} {b.id} entry ({bx_:.2f},{by_:.2f}) yaw '
                                 f'{math.degrees(byaw_):.0f}, w {b.face_width:.2f} d '
                                 f'{b.depth:.2f} step {b.entry_step_height:.2f} top {b.max_height:.2f})')
                        # with the stairs' / curtain's time budget: the terrain's own (30 s with
                        # the exit reserve) ran out on Nav2's 25 s to its pre-stage, cancelled
                        # 5 s into the drive (540 r571 J, 549 r574 J)
                        budget_type = o.type
                        via_o = o
                        o = b
                left0 = self.time_left()
                if left0 is not None and self.exits and o.type not in ('stairs', 'curtain') and \
                        budget_type not in ('stairs', 'curtain') and \
                        self.done_type('stairs') and self.done_curtain() and \
                        left0 - self.exit_reserve(state) < 40.0:
                    # both must-dos done and no time for a crossing on top of the walk out
                    # (cross_time never gives under 30 s): A real_701j crossed terrain_triangles
                    # 15 with ~73 s left and a 45 s reserve, it ran 37 s over and the dog headed
                    # out with 4 s left; 703j the same with 14 s left
                    self.log(f'explore: {o.type} {o.id}: {left0:.0f} s left, '
                             f'{self.exit_reserve(state):.0f} s needed to get out: no time for '
                             'this crossing')
                    state['blocked'].add(o.id)
                    continue
                routed0 = state.setdefault('routed_to_lineup', set())
                cm0 = getattr(self, 'cells', None)
                if o.type == 'curtain' and o.id not in routed0 and robot is not None and \
                        math.hypot(data[1] - robot[0], data[2] - robot[1]) > 0.5 and \
                        not (cm0 is not None and
                             cm0.of(robot[0], robot[1]) == cm0.of(data[1], data[2])) and \
                        (left0 is None or left0 > 70.0) and \
                        self.plan_path(data[1], data[2]) is None:
                    # no Nav2 plan to its line-up spot: the SLAM route there first, not after
                    # three 8 s Nav2 tries at the pre-stage and their back-offs. 556 and 558
                    # (set 35, r479-r484 B): the line-up spot on a terrain cell, the pre-stage
                    # failed 3-6 times (25-50 s), then the SLAM route got there
                    # (not from the line-up spot's own cell: 556 r485 I b stood in (1,1), the
                    # route's first leg went 1.4 m west over triangles 21 and cost 130 s; the
                    # crossing's direct drive from there confirmed in 44 s)
                    routed0.add(o.id)
                    self.log(f'explore: {o.type} {o.id}: no Nav2 plan to its line-up spot '
                             f'({data[1]:.1f},{data[2]:.1f}): the SLAM route there first')
                    t_rw0 = time.monotonic()
                    self.route_walk(data[1], data[2], 'line-up', max_legs=6, tol=0.3,
                                    stop_if=lambda: time.monotonic() - t_rw0 > 45.0)
                if getattr(self, 'no_rise_fails', {}).get(o.id, 0) >= 2:
                    # two crossings with no rise: a wall, not a tile, for the rest of the run
                    # (I tr308 t1: phantom triangles 11 by the start cell's east wall, marked
                    # at 379 s, then crossed into the wall again at 391 s from a new explore)
                    self.log(f'explore: {o.type} {o.id}: two crossings with no rise before: '
                             'not again')
                    state['blocked'].add(o.id)
                    continue
                self.log(f'explore: crossing {o.type} {o.id}')
                # cells explored before this crossing: the pose timer marks the ones walked
                # through during it (r186: every curtain "led to explored cells" that way)
                before_seen = set(self.cells.first)
                self.set_state(f'EXPLORE:CROSS:{o.type}')
                MissionRunner.junction_note(self, o)
                g = CrossObstacle.Goal()
                g.obstacle_id = o.id
                g.obstacle_type = 'curtain' if o.id in getattr(self, 'curtain_suspects', set()) \
                    else 'stairs' if o.id in getattr(self, 'stairs_suspects', set()) else o.type
                t_cross = time.monotonic()
                self.cross_from = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                r = self.run_action(self.cross, g, 'cross_obstacle',
                                    self.cross_time(budget_type or o.type))
                ok = r is not None and r.result.success
                msg = r.result.message if r is not None else 'no result'
                if r is None:
                    # the clock ran out in the look round after the crossing: the crossing
                    # manager had already marked it crossed (4x6b round 87: the stairs on 503
                    # and the curtain on 501 logged "False no result" after crossing)
                    self.sleep(1.0)
                    now = next((t for t in (self.obstacles.obstacles if self.obstacles else [])
                                if t.id == o.id), None)
                    if now is not None and now.crossed:
                        ok, msg = True, 'crossed (timed out in the look round after it)'
                if not ok and g.obstacle_type == 'stairs' and \
                        'stairs' not in getattr(self, 'crossed_types', set()):
                    # timed out / aborted on the far side: credit it when the climb rose 0.12 m+
                    # and the dog stands past the stairs' far edge in another cell. D tr1463 t2:
                    # stairs 22 "timed out after 60 s" with the dog in the final cell (4,2), no
                    # credit, then hunting a way back over them to the end
                    cl_ = getattr(self, '_climb', None)
                    now_ = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                    fr_ = getattr(self, 'cross_from', None)
                    if cl_ is not None and (cl_.get('high') or cl_.get('top', 0.0) >= 0.12) and \
                            now_ is not None and fr_ is not None and \
                            self.cells.of(now_[0], now_[1]) != self.cells.of(fr_[0], fr_[1]):
                        tx_, ty_, tyaw_ = pose_xyyaw(o.entry_pose)
                        al_ = math.cos(tyaw_) * (now_[0] - tx_) + math.sin(tyaw_) * (now_[1] - ty_)
                        if al_ >= float(o.depth) - 0.15:
                            self.log(f'explore: cross stairs {o.id} ended {msg}, but the dog rose '
                                     f'{cl_.get("top", 0.0):+.2f} m and stands {al_:.2f} m past '
                                     'their entry in another cell: the stairs are done')
                            self.__dict__.setdefault('crossed_types', set()).add('stairs')
                            self.stairs_credit_xy = (tx_, ty_)
                            self.stairs_credit_pose = (tx_, ty_, tyaw_, max(float(o.depth), 0.95))
                            self.stairs_credit_id = o.id
                            ok = True
                self.log(f'explore: cross {o.type} {o.id}: {ok} {msg}')
                if ok and self.final_mode() and self.final_outside_on() and \
                        self.done_type('stairs') and self.done_curtain() and \
                        self.bounds is not None:
                    # over the stairs and out past the outline straight off them: that is the
                    # final cell outside the maze (arena A: above the stairs). Stop here, never
                    # back in through the stairs gap (real dog fullA_1804: "walked out of the
                    # arena at (4.61,0.22)", then "back in through it", stuck at (5.52,0.27))
                    p_ = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                    if p_ is not None and not self.bounds.inside(p_[0], p_[1], 0.1):
                        self.stop()
                        self.log(f'exit: over the stairs and out of the maze at ({p_[0]:.2f},'
                                 f'{p_[1]:.2f}), curtain done: the final cell, stopping here')
                        self.last_stop_done = True
                        self.stop_here = True
                        self.last_stop_dir = (math.cos(p_[2]), math.sin(p_[2]))
                        raise LastStop()
                if not ok:
                    spent = self.__dict__.setdefault('cross_spent', {})
                    spent[o.id] = spent.get(o.id, 0.0) + time.monotonic() - t_cross
                if not ok and 'on a box tile: no Nav2 leg' in msg:
                    if not self.off_box_towards(o) and not self.align_on_box(o):
                        self.off_box_back()
                if not ok and via_o is not None:
                    # the tile before the stairs/curtain line-up failed: not again this run,
                    # and no chain to a third tile (its own line-up "onto that tile first").
                    # E tr189 t1: stairs 2 -> course_step 10 -> terrain_cell 27, never done,
                    # the stairs never got a real try from t176 to the end
                    self.__dict__.setdefault('via_failed', set()).add(via_o.id)
                    self.log(f'explore: {o.type} {o.id} before {via_o.type} {via_o.id} failed: '
                             f'{via_o.type} {via_o.id} straight from now on')
                elif not ok and 'onto that tile first' in msg:
                    self.onto_lineup_tile(o)
                if ok:
                    self.prestage_fails = []
                    # /obstacles says so only on its next message: don't go back for it
                    state['crossed'].add(o.id)
                    self.note_crossed(o, msg)
                    self.cross_done_t = time.monotonic()
                    if ('(curtain)' in msg or (o.type == 'curtain' and
                                               'timed out in the look round' in msg)) and \
                            not hasattr(self, 'curtain_t'):
                        # (a crossing that timed out in the look round after it has no type:
                        # 546 never set the curtain time and its real stairs? 25 waited 104 s, r205)
                        # only a crossing done as the curtain: 540 "crossed curtain 2" as the
                        # terrain cell in front of it and looked back at the start side (r198).
                        # Any track done as the curtain counts (540 r202: terrain_cell 1 became
                        # the curtain mid-crossing). From the start of the crossing: glimpses
                        # of the real stairs came 2-3 s before the crossing ended (546, 549 r201-202)
                        # 40% into it: the line-up part is still on the start side (543 took
                        # an unknown? seen 13 s into a 50 s crossing back there, r207)
                        self.curtain_t = t_cross + 0.4 * (time.monotonic() - t_cross)
                        self.curtain_xy = pose_xyyaw(o.entry_pose)[:2]
                        # its far side: 541 r309 J took unknown 14 at (0.5,1.5), beside the
                        # curtain cell on the start side, for stairs next (the entry pose sits
                        # on the start side, so it read as past it)
                        cyaw = pose_xyyaw(o.entry_pose)[2]
                        self.curtain_yaw = cyaw
                        cd = min(max(float(o.depth), 0.0), 1.3)
                        self.curtain_far = (self.curtain_xy[0] + cd * math.cos(cyaw),
                                            self.curtain_xy[1] + cd * math.sin(cyaw))
                    if o.type == 'curtain' and '(curtain)' in msg and \
                            self.curtain_bounce(o, before_seen):
                        continue
                    # a crossing ends facing the next wall more often than not in 1.2 m cells:
                    # look round the new cell before choosing where to go
                    if spec.get('look_around', self.get_parameter('explore_look_around').value):
                        self.look_around(self.get_parameter('explore_look_dwell').value)
                if not ok:
                    # a failed target is not kept: 541 kept two false curtains for 190 s (r185)
                    self.explore_commit = None
                    if self.override.engaged:
                        raise Paused()
                    if NEEDS_PERSON in msg and not self.carry_on_after_stall(o, msg):
                        raise NeedsOperator(msg)
                    if 'pre-stage' in msg and self.prestage_suspect(o.id):
                        continue
                    if 'no matching confirmed obstacle' in msg:
                        # an unconfirmed lead the crossing manager won't take: not a reason to
                        # cross the cells round it first (541 r273 B, 55 s on terrain 40)
                        state['blocked'].add(o.id)
                        if o.type == 'stairs' and self.obstacles is not None:
                            # the track was dropped or merged: a track on the same spot takes
                            # over as the lead. 542 r303 B lost its real stairs? 24 this way
                            # with unknown 25 (48 sightings) 0.3 m off, never looked at
                            ox_, oy_, _ = pose_xyyaw(o.entry_pose)
                            for t in self.obstacles.obstacles:
                                tx_, ty_, _ = pose_xyyaw(t.entry_pose)
                                if t.id != o.id and not t.crossed and \
                                        t.type in ('unknown', 'stairs') and \
                                        math.hypot(tx_ - ox_, ty_ - oy_) < 0.6:
                                    self.__dict__.setdefault('ever_stairs', set()).add(t.id)
                                    self.__dict__.setdefault('hint_ids', set()).add(t.id)
                                    self.__dict__.setdefault('hint_t', {})[t.id] = \
                                        time.monotonic()
                                    self.log(f'explore: stairs {o.id} gone: {t.type} {t.id} '
                                             'on the same spot is the lead now')
                                    break
                        continue
                    # (a stall too: F tr252 t1 stalled twice 0.15-0.20 m into triangles 9, a
                    # track on the start cell's east wall, rose 0.00, 4 collisions)
                    if (r is None or 'stalled' in msg or 'needs a person' in msg) and \
                            str(o.type).startswith('terrain'):
                        # a terrain crossing that ran and timed out with no rise and the dog
                        # barely moved: twice is a wall, not a tile. F/I CLIMB t1: a phantom
                        # triangles track on trial 1's (2,1) pocket wall crossed into the wall
                        # 3-6 times, rise 0.00, 7-11 collisions, ~450 s
                        cf_ = getattr(self, 'cross_from', None)
                        at_ = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                        rz_ = getattr(self, 'cross_rise', None)
                        if cf_ is not None and at_ is not None and (rz_ is None or rz_ < 0.03) \
                                and math.hypot(at_[0] - cf_[0], at_[1] - cf_[1]) < 0.4:
                            nr_ = self.__dict__.setdefault('no_rise_fails', {})
                            # (stopped dead at the line-up with no rise: a wall at once, E
                            # tr322 t1)
                            nr_[o.id] = nr_.get(o.id, 0) + \
                                (2 if 'a wall, not a tile' in msg else 1)
                            self.publish_written_off()
                            # (and per start spot, any track: G tr232 t1 ran triangles 9 then
                            # triangles 6 from the start cell, 122 s each, no rise, 14 hits)
                            spots_ = self.__dict__.setdefault('no_rise_spots', [])
                            near_ = sum(math.hypot(q[0] - cf_[0], q[1] - cf_[1]) < 0.5
                                        for q in spots_)
                            spots_.append((cf_[0], cf_[1]))
                            if nr_[o.id] >= 2 or near_ >= 1:
                                self.log(f'explore: {o.type} {o.id}: two crossings with no rise '
                                         'and no way in: a wall, not a tile, not again')
                                state['blocked'].add(o.id)
                                self.gave_up = getattr(self, 'gave_up', set()) | {o.id}
                                continue
                    if o.type in ('curtain', 'stairs') and 'half over an edge' in msg:
                        # refused for the dog's own lean, not for the curtain/stairs: no fail
                        # mark (that sent it to explore elsewhere first, "failed from here").
                        # Level off and try it again, 3 times at most. A tr192 t2 / E tr189 t2:
                        # curtain 1 refused at t35 "leaning 20 deg (half over an edge)", the
                        # dog left for the west side, froze on a tile and never came back
                        lr = self.__dict__.setdefault('lean_refusals', {})
                        lr[o.id] = lr.get(o.id, 0) + 1
                        if lr[o.id] <= 3:
                            self.log(f'explore: {o.type} {o.id} refused for the lean, not for '
                                     f'itself: levelling off, then it again ({lr[o.id]}/3)')
                            self.level_first('cross')
                            if self.leaning_steep(10.0):
                                # still leaning (level_first ran tile_recover): a settle, not
                                # three tries in 5 s (E tr199 t2)
                                self.stop()
                                self.sleep(4.0)
                            continue
                    # (no "a wall behind its edge: try it as the curtain" suspects: caven
                    # 2026-11-21)
                    routed = state.setdefault('routed_to_lineup', set())
                    left_now = self.time_left()
                    if o.type in ('stairs', 'curtain') and o.id not in routed and \
                            (r is None or 'pre-stage' in msg) and \
                            (left_now is None or left_now > 70.0):
                        # Nav2 never got to the line-up spot (a tight cell, a wall in the
                        # straight line): walk the route on the SLAM map to it, then try again
                        # from there. Two 60 s tries from the same place ate the run (4x6c
                        # round 95: the stairs on 511 and 517)
                        routed.add(o.id)
                        sx, sy = data[1], data[2]
                        self.log(f'explore: {o.type} {o.id}: walking the SLAM route to its '
                                 f'line-up spot ({sx:.1f},{sy:.1f})')
                        # at most 45 s: a 9-leg detour round the course ate the run (4x6c
                        # round 102 seed 512)
                        t_rw = time.monotonic()
                        if self.route_walk(sx, sy, 'line-up', max_legs=6, tol=0.3,
                                           stop_if=lambda: time.monotonic() - t_rw > 45.0):
                            continue
                    cells_ = getattr(self, 'cells', None)
                    here_ = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                    if BOX_TILES and o.type == 'stairs' and 'pre-stage' in msg and \
                            cells_ is not None and here_ is not None and \
                            not self.raised():
                        # the line-up cell has no floor way in from here: by way of the tile
                        # between, square on into each. E tr215 t1: in trial 1's (2,1) pocket,
                        # the stairs line-up (2.55,1.61) in (1,2) is reached only over the
                        # troughs (1,1); three Nav2 pre-stage fails, then "giving up"
                        pc_ = cells_.of(data[1], data[2])
                        if pc_ is not None and pc_ != cells_.of(here_[0], here_[1]) and \
                                self.plan_path(data[1], data[2]) is None and \
                                self.two_step_into(pc_, here_, f'explore: {o.type} {o.id} line-up'):
                            continue
                    if BOX_TILES and o.type in ('stairs', 'curtain') and 'pre-stage' in msg and \
                            here_ is not None and not self.raised() and \
                            not self.leaning_steep(6.0) and \
                            self.plan_path(data[1], data[2]) is None and \
                            self.back_over_last(here_):
                        # no floor way to the line-up from a pocket entered over a tile: back
                        # over that tile (once per tile), then try again from there. E tr356
                        # t1: over the troughs into trial 1's (1,2) dead end, curtain and
                        # stairs pre-stages unreachable x8/x5 (the crossed troughs stay a Nav2
                        # keep-out); back_over_last ran only once no unvisited cell was left
                        self.log(f'explore: {o.type} {o.id}: line-up unreachable from a pocket '
                                 'past a crossed tile: walked back over it')
                        continue
                    n = state['cross_fail'].get(o.id, 0) + 1
                    if 'faces behind the dog' in msg and here_ is not None:
                        # the line-up behind the dog again from the same spot, over the whole
                        # mission (a re-explore starts cross_fail afresh): give it up for good.
                        # E tr234 t1: terrain_cell 9 from the box top at (0.41,1.56), one
                        # "staging again" fail per re-explore, 19 times, 141-700 s
                        fb_ = self.__dict__.setdefault('behind_fails', {}).setdefault(o.id, [])
                        near_b = sum(math.hypot(q[0] - here_[0], q[1] - here_[1]) < 0.5
                                     for q in fb_)
                        fb_.append((here_[0], here_[1]))
                        if near_b >= 1:
                            n = max(n, 2)
                            tot_b = self.__dict__.setdefault('gave_up_total', {})
                            tot_b[o.id] = max(tot_b.get(o.id, 0), 1)   # +1 below: kept
                            self.log(f'explore: {o.type} {o.id}: line-up behind the dog '
                                     'twice from this spot: not again')
                    state['cross_fail'][o.id] = n
                    state.setdefault('fail_t', {})[o.id] = time.monotonic()
                    pre = self.__dict__.setdefault('prestage_only', {})
                    pre[o.id] = pre.get(o.id, True) and 'pre-stage' in msg
                    if o.type == 'curtain' and 'CURTAIN_CHECK' in msg and NOT_PASSABLE in msg:
                        # two "no"s from one line-up spot: 548 r258 E (and r255) gave its
                        # real curtain up 0.55 m short of it and never crossed it. One more
                        # ask from another spot later, like an unreached line-up spot
                        pre[o.id] = True
                        self.__dict__.setdefault('check_no', set()).add(o.id)
                    at = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                    if at is not None:
                        state.setdefault('fail_at', {})[o.id] = at[:2]
                        if getattr(self, 'cells', None) is not None:
                            # every side it failed from: gave_up holds from those only
                            self.__dict__.setdefault('gave_up_cells', {}).setdefault(
                                o.id, set()).add(self.cells.of(at[0], at[1]))
                    # under the clock a crossing that timed out once costs too much to retry
                    # (round 4 seed 1: 90 s + 56 s on the same cell)
                    # the curtain is a must-do: one more go after a timeout
                    # so are the stairs: on these courses every way out climbs them
                    must_n_ = 4 if MUSTDO_FIRST else 2
                    timed_out = self.time_limit and r is None and \
                        not (o.type in ('curtain', 'stairs') and n < must_n_)
                    h_c = float(getattr(o, 'max_height', 0.0) or 0.0)
                    if o.type == 'curtain' and NOT_PASSABLE in msg and 0.55 <= h_c <= 0.95 and \
                            0.6 <= float(getattr(o, 'face_width', 0.0) or 0.0) <= 1.0 and \
                            0.08 <= float(getattr(o, 'entry_step_height', 0.0) or 0.0) <= 0.25:
                        # not a curtain (CURTAIN_CHECK no, or pushed and did not give way), stairs-tall with a first step on a
                        # stairs-wide face: the stairs, not given up (H tr1457 t2: curtain 22
                        # h 0.63 step 0.08 w 0.74 was the real stairs, never typed stairs)
                        self.__dict__.setdefault('curtain_was_stairs', set()).add(o.id)
                        self.log(f'explore: curtain {o.id} did not give way, h {h_c:.2f} with a '
                                 f'{o.entry_step_height:.2f} m step: the stairs, not a curtain')
                        msg = msg.replace(NOT_PASSABLE, 'not a curtain: the stairs')
                        state['cross_fail'][o.id] = 0
                        n = 0
                    if NOT_PASSABLE in msg:
                        # not a cell (a wall foot, a curtain that wasn't one): never "on" it.
                        # 549 sat on its false course_step 2 at the start walking 0.12 m "to
                        # turn in the middle of the cell" into the wall, 6 collisions (r181)
                        self.__dict__.setdefault('not_cells', set()).add(o.id)
                    if NOT_PASSABLE in msg or NEEDS_PERSON in msg or timed_out or \
                            n >= (must_n_ if o.type in ('curtain', 'stairs') else 2):
                        self.get_logger().warn(f'explore: giving up on {o.type} {o.id}')
                        if NOT_PASSABLE in msg or NEEDS_PERSON in msg:
                            # stood on it or pushed at it already: no more walk stops in
                            # front of it. 547 r350 G b: false stairs 14 (a ramp edge) stalled,
                            # then stopped every walk for 80 s "stairs 14 0.3 m ahead", 7
                            # collisions in the side-steps
                            self.__dict__.setdefault('no_guard', set()).add(o.id)
                        state['blocked'].add(o.id)
                        self.__dict__.setdefault('gave_up_as', {})[o.id] = o.type
                        self.gave_up = getattr(self, 'gave_up', set()) | {o.id}
                        # counted over the whole mission: a re-explore after a failed exit
                        # starts fresh, and went straight back to the same cell 4 times (4x6
                        # round 41 seed 402, 25 s Nav2 timeouts each)
                        tot = self.__dict__.setdefault('gave_up_total', {})
                        tot[o.id] = tot.get(o.id, 0) + 1
                        self.__dict__.setdefault('gave_up_t', {})[o.id] = time.monotonic()
            elif kind == 'inspect':
                o, vx, vy, yaw = data
                look_t0 = time.monotonic() if self.lead_look_phase() and \
                    o.type in ('stairs', 'unknown') and not o.confirmed else None
                if o.id in state['inspected']:
                    if o.id in state.setdefault('side_looked', set()) or \
                            (o.type == 'unknown' and self.lead_near_edge(o)):
                        state.setdefault('cell_looked', set()).add(o.id)
                    state['side_looked'].add(o.id)
                state['inspected'].add(o.id)
                self.__dict__.setdefault('look_yaw', {})[o.id] = yaw
                if o.type == 'curtain' and not o.confirmed:
                    looks = state.setdefault('curtain_looks', {})
                    looks[o.id] = looks.get(o.id, 0) + 1
                looks = None
                if o.id in getattr(self, 'wall_stairs_ids', ()):
                    wl_ = self.__dict__.setdefault('wall_stairs_looks', {})
                    wl_[o.id] = wl_.get(o.id, 0) + 1
                if o.id in getattr(self, 'hint_ids', ()):
                    looks = self.__dict__.setdefault('hint_looks', {})
                    looks[o.id] = looks.get(o.id, 0) + 1
                elif o.type == 'stairs' and not o.confirmed:
                    looks = state.setdefault('stairs_looks', {})
                    looks[o.id] = looks.get(o.id, 0) + 1
                if o.type == 'unknown' and self.done_curtain() and \
                        not self.done_type('stairs'):
                    self.unknown_looks_after_curtain = \
                        getattr(self, 'unknown_looks_after_curtain', 0) + 1
                self.log(f'explore: looking at {o.type}{"" if o.confirmed else "?"} {o.id} from '
                         f'({vx:.1f},{vy:.1f})')
                self.set_state('EXPLORE:INSPECT')
                if math.hypot(vx - robot[0], vy - robot[1]) < 0.2:
                    ox, oy, _ = pose_xyyaw(o.entry_pose)
                    self.face(ox, oy, min_deg=10.0, dwell=2.5)
                    reached = True
                else:
                    ox0, oy0, _ = pose_xyyaw(o.entry_pose)
                    close = o.type in ('unknown', 'stairs') and \
                        math.hypot(ox0 - robot[0], oy0 - robot[1]) < 3.0
                    ub_ = [q for q in getattr(self, 'untracked_boxes', [])
                           if math.hypot(q[0] - robot[0], q[1] - robot[1]) > 0.3]
                    back_over = BOX_TILES and (
                        (self.bounds is not None and not self.bounds.inside(vx, vy, 0.0)) or
                        any(math.hypot(robot[0] + k / 10.0 * (vx - robot[0]) - q[0],
                                       robot[1] + k / 10.0 * (vy - robot[1]) - q[1]) < 0.4
                            for q in ub_ for k in range(11)))
                    if back_over:
                        # the look spot outside the outline, or the way there back over an
                        # untracked box the dog walked off: a look from here. Real dog 25 Nov
                        # box_one: "looking at unknown 3 from (1.0,0.7)" (outside the outline)
                        # sent Nav2 from (1.65,0.07) back over the blocks' edge, tilt 16-26
                        self.log(f'explore: the look spot ({vx:.1f},{vy:.1f}) is outside the '
                                 'outline or back over an untracked box: looking from here')
                        self.face(ox0, oy0, min_deg=10.0, dwell=2.5)
                        vx, vy = robot[0], robot[1]
                    # 10 s when the lead is close enough to look at from here if the walk
                    # fails: 542 r252 F spent 78 s on three 20 s looks at its real stairs?
                    reached = back_over or self.goto(vx, vy, math.degrees(yaw),
                                        timeout=(10.0 if close else 20.0)
                                        if spec.get('depth_first') else 40.0)
                    if reached:
                        self.sleep(2.5)
                    else:
                        ox, oy, _ = pose_xyyaw(o.entry_pose)
                        here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                        if o.type in ('unknown', 'stairs') and here is not None and \
                                math.hypot(ox - here[0], oy - here[1]) < 3.0:
                            # the look spot was out of reach but the lead is close: a look
                            # from here beats none. 541 r249 F dropped its real stairs,
                            # unknown? 26 1.5 m away, 0.5 s after "looking at" for a gateway
                            self.log(f'explore: look spot out of reach: looking at '
                                     f'{o.type} {o.id} from here')
                            self.face(ox, oy, min_deg=10.0, dwell=2.5)
                            self.sleep(1.0)
                        # a look from wherever the walk got to doesn't use up the lead: 556
                        # r443 H b, real stairs? 23 looked at from the side, dropped as "looked,
                        # not confirmed", and the walk went north-east. Once per track
                        fh = self.__dict__.setdefault('cw_from_here_looks', set())
                        if o.id not in fh:
                            fh.add(o.id)
                            getattr(self, 'cw_stairs_looks', set()).discard(o.id)
                if not reached and o.type == 'stairs' and \
                        math.hypot(vx - robot[0], vy - robot[1]) >= 0.2:
                    # the spot was out of reach, not the stairs: a look from another side
                    # doesn't use up a try
                    self.__dict__.setdefault('look_fail', {}).setdefault(o.id, []).append((vx, vy))
                    if looks is not None and looks.get(o.id, 0) > 0 and \
                            len(self.look_fail[o.id]) < 3:
                        looks[o.id] -= 1
                elif not reached and o.type == 'unknown' and \
                        (o.id in getattr(self, 'stairs_next_unknown', ()) or
                         (o.id in getattr(self, 'hint_ids', ()) and self.done_curtain() and
                          not self.done_type('stairs'))) and \
                        math.hypot(vx - robot[0], vy - robot[1]) >= 0.2:
                    # (or a remembered glimpse past the curtain with the stairs still to do:
                    # 541 r286 F dropped unknown? 33 at (1.1,4.1), 0.5 m from its real stairs,
                    # after one unreachable look spot and never saw them again)
                    # a stairs-next lead whose look spot Nav2 couldn't reach: one more look
                    # from another spot. 546 never looked at its real stairs, unknown 14, after
                    # "no way there" from (0.5,2.3) (r221)
                    lf = self.__dict__.setdefault('look_fail', {}).setdefault(o.id, [])
                    lf.append((vx, vy))
                    if len(lf) < 2:
                        state['inspected'].discard(o.id)
                        # and still a stairs-next lead: the look never happened. 541 r291 G
                        # had its real stairs as unknown 26, the look cut short by a pinned
                        # walk, and never picked it again (stairs next wants 0 looks)
                        hl = getattr(self, 'hint_looks', {})
                        if hl.get(o.id, 0) > 0:
                            hl[o.id] -= 1
                        self.log(f'explore: no way to the look spot for unknown {o.id}: '
                                 f'one more look from another spot')
                if reached and o.id in getattr(self, 'hint_ids', ()):
                    # a remembered glimpse looked at from its spot is done: the second look is
                    # for a walk that timed out. Seen from in front and not stairs, a second
                    # look cost 511 and 512 their last 120 s (round 169)
                    self.__dict__.setdefault('hint_looks', {})[o.id] = 2
                if look_t0 is not None:
                    self.lead_look_spent = getattr(self, 'lead_look_spent', 0.0) + \
                        time.monotonic() - look_t0
            else:
                f = data
                self.set_state('EXPLORE:FRONTIER')
                self.log(f'explore: frontier at ({f.centroid[0]:.1f},{f.centroid[1]:.1f}), '
                         f'{f.size:.1f} m')
                stalls = getattr(self, 'stall_spots', [])
                path = self.plan_path(*f.goal) if len(stalls) >= 3 else None
                # 3 stalls, not 2: after 2 it skipped both of 513's last frontiers, the only
                # ways on (4x6c round 121)
                here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                # the stall spot under the dog's own feet blocks nothing: every way starts
                # there, so all 12 frontiers were skipped for 130 s (r146 seed 518)
                bad = next((q for q in (path or [])
                            if (here is None or math.hypot(q[0] - here[0], q[1] - here[1]) > 0.6)
                            and sum(math.hypot(q[0] - sx, q[1] - sy) < 0.3
                                   for sx, sy in stalls) >= 3), None)
                if bad is not None:
                    # Nav2 walked it into the same corner four times on the way west, a
                    # collision and a back-off each, 90 s (4x6c round 120 seed 518)
                    self.log(f'explore: the way to the frontier runs through '
                             f'({bad[0]:.1f},{bad[1]:.1f}), where the dog stalled 3 times: '
                             'skipping it')
                    state['failed_goals'].append(f.goal)
                    continue
                ffails = self.__dict__.setdefault('frontier_fails', [])
                if here is not None and sum(
                        math.hypot(g[0] - f.goal[0], g[1] - f.goal[1]) < 0.4 and
                        math.hypot(h[0] - here[0], h[1] - here[1]) < 0.5 and
                        time.monotonic() - t_f < 120.0
                        for g, h, t_f in ffails) >= 2:
                    # this frontier failed twice from here already, across explore rounds
                    # (failed_goals is per round): E tr66 t1 sent "frontier at (1.5,1.5)" 15
                    # times from (1.4,2.7), 11 collisions over 460 s. For 2 min only: local
                    # t1 on 178da44 had that one frontier left and never left the start cell
                    self.log(f'explore: frontier at ({f.centroid[0]:.1f},{f.centroid[1]:.1f}) '
                             'failed twice from here: not again')
                    state['failed_goals'].append(f.goal)
                    continue
                self.face(*self.first_leg(*f.goal))
                ok = self.goto(f.goal[0], f.goal[1], math.degrees(f.facing),
                               # on the clock a frontier a metre away is not worth 45 s (3x6
                               # round 18 seed 102: two such timeouts ate the last 90 s)
                               timeout=min(self.get_parameter('frontier_timeout').value,
                                           20.0 + 10.0 * math.hypot(f.goal[0] - robot[0],
                                                                    f.goal[1] - robot[1]))
                               if self.time_limit else
                               self.get_parameter('frontier_timeout').value,
                               stop_if=lambda: self.obstacle_ahead(state['guarded']) or
                               self.exit_due(state))
                if ok:
                    self.sleep(1.0)          # let the camera see what is ahead
                else:
                    # stopped short (no progress, a new track ahead, timed out): what blocked
                    # it is usually between here and the frontier, often a cell the camera only
                    # saw side-on (grid seed 2: the triangles beside a corner cell)
                    self.face(*f.centroid, min_deg=10.0, dwell=2.0)
                    if here is not None:
                        ffails.append((tuple(f.goal), here[:2], time.monotonic()))
                # reached or not, don't come back to the same spot
                state['failed_goals'].append(f.goal)
        self.get_logger().warn(f'exploration stopped at the {timeout:.0f} s timeout')
        return True

    def tentative_curtain_look(self, o, x, y, yaw, robot, state):
        """A curtain the detector has seen once or twice: a must-do, so go square on to it,
        about a metre back, and let the camera see it (5x6 seed 230: seen in ones and twos from
        the side while explore turned to face walls beside it, never confirmed, never crossed).
        Two looks per track at most. An inspect target, or None."""
        if o.type != 'curtain':
            return None
        looks = state.setdefault('curtain_looks', {})
        if looks.get(o.id, 0) >= 2 or self.done_curtain():
            return None
        spot = self.look_spot(x, y, yaw, (1.0, 1.2, 0.8))
        if spot is None:
            return None
        vx, vy, fy = spot
        d = math.hypot(vx - robot[0], vy - robot[1])
        return (d - self.get_parameter('inspect_bonus').value - MUST_BONUS['curtain'],
                'inspect', (o, vx, vy, fy))

    def track_in_between(self, robot, x, y, exclude_id, half_width=0.4):
        """Is an uncrossed, confirmed, typed track's entry on the straight way from the robot
        to (x, y), within half_width of the line?"""
        dx, dy = x - robot[0], y - robot[1]
        L = math.hypot(dx, dy)
        if L < 0.3:
            return False
        ux, uy = dx / L, dy / L
        for o in (self.obstacles.obstacles if self.obstacles else []):
            # anything raised counts, typed or not (3x6 round 17 seed 103: an untyped tilted cell
            # between the start and the curtain; two Nav2 tries at the curtain cost 120 s)
            if o.id == exclude_id or o.crossed or o.observations < 2 or o.type == 'curtain':
                continue
            ex, ey, _ = pose_xyyaw(o.entry_pose)
            a = (ex - robot[0]) * ux + (ey - robot[1]) * uy
            b = -(ex - robot[0]) * uy + (ey - robot[1]) * ux
            if 0.2 < a < L - 0.1 and abs(b) < half_width:
                return True
        return False

    def walked_through_curtain(self, a=None, b=None, firm=False):
        """Did the last crossing take the dog through a curtain track's line? 540's curtain
        stands right behind terrain cell 2: crossing the cell crossed the curtain, and the dog
        went back south for it twice (r206, r208). With a and b: that walk instead, through
        a confirmed, tall curtain only (firm)."""
        if a is None:
            a = getattr(self, 'cross_from', None)
            b = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            self.cross_from = None
        if a is None or b is None or self.obstacles is None:
            return False
        if firm and math.hypot(b[0] - a[0], b[1] - a[1]) > 1.6:
            # a plain walk's two cell-change poses 1.6 m+ apart (a crossing between them, its
            # moves not tracked): the straight line between them is no path. J tr1529: entry
            # into (0,1) at x~1.0, then a 2.4 m crossing north at x~1.5, credited the curtain
            # at x 0.50 (crossing point ~0.62 m off its middle)
            return False
        for c in self.obstacles.obstacles:
            if c.type != 'curtain' or c.crossed:
                continue
            if firm and not (getattr(c, 'confirmed', False) and
                             getattr(c, 'max_height', 0.0) > 0.5):
                continue
            x, y, yaw = pose_xyyaw(c.entry_pose)
            ux, uy = math.cos(yaw), math.sin(yaw)
            # signed distances along the crossing direction, from the cloth (depth ~0)
            da = (a[0] - x) * ux + (a[1] - y) * uy
            db = (b[0] - x) * ux + (b[1] - y) * uy
            if da < -0.2 and db > 0.4:
                # and within the cloth's width where the path met its line
                t = -da / (db - da)
                px, py = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
                lat = abs(-(px - x) * uy + (py - y) * ux)
                # (0.6 m at most off its middle: J tr1529 credited a tile crossing a column
                # over, beside the curtain, then skipped the real one)
                if lat < min(0.6, max(0.4, c.face_width / 2 + 0.1)):
                    self.log(f'walked through curtain {c.id}\'s line on that crossing '
                             f'({a[0]:.2f},{a[1]:.2f})->({b[0]:.2f},{b[1]:.2f}), {lat:.2f} m off '
                             'its middle: the curtain is done')
                    if getattr(self, 'curtain_xy', None) is None:
                        # where it was, for the planner's "behind the curtain" rows
                        self.curtain_xy = (x, y)
                        self.curtain_yaw = yaw
                        self.curtain_far = (x + 0.3 * ux, y + 0.3 * uy)
                    return True
        return False

    def track_over(self, x, y, skip=None, state=None):
        """An uncrossed, not given-up terrain track (not the curtain or the stairs) whose cell
        (about a metre deep from its face) holds (x, y), else None."""
        gave = getattr(self, 'gave_up', set())
        for t in (self.obstacles.obstacles if self.obstacles else []):
            if t.id == skip or t.crossed or t.type in ('stairs', 'curtain', 'unknown') or \
                    t.id in gave or (state is not None and (t.id in state['blocked'] or
                                                            t.id in state['crossed'])):
                continue
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            c, s_ = math.cos(tyaw), math.sin(tyaw)
            a = c * (x - tx) + s_ * (y - ty)
            b = -s_ * (x - tx) + c * (y - ty)
            if -0.05 <= a <= max(t.depth, 1.0) and abs(b) <= max(t.face_width, 0.8) / 2 + 0.1:
                return t
        return None

    def platform_edge(self, o):
        """A stairs-typed track as wide as a whole cell (face 0.98 m+), 0.42 m+ deep and low
        (under 0.2 m): the edge of a 0.10 m floor platform, not a flight between handrails.
        r487 D 546 stairs 50 (w 1.02, d 0.49, step 0.13) was crossed "stairs next" and stuck
        at 0.55 m, "needs a person"; real flights read w 0.75-0.87, d 0.32-0.35."""
        mh = float(getattr(o, 'max_height', 0.0))
        return float(getattr(o, 'face_width', 0.0)) >= 0.98 and \
            float(getattr(o, 'depth', 0.0)) >= 0.42 and 0.0 < mh < 0.2

    def stairs_shaped(self, o):
        """Could this untyped / "stairs?" track be the stairs by its shape? Not wider than
        1.3 m or deeper than 1.2 m (the stairs fill one cell), and its entry within 0.42 m of a
        cell's centre line across it. 556 r405-r408 (notes/sim_worker/stairs_leads_556.md): the
        corner track (3.1,3.0) where four cells meet (0.49 m off) and wide hints on the
        blocks/logs/hurdles cells (1.3-2.5 m) pulled every stairs lead east; the real stairs
        sat 0.03-0.06 m off their centre line. Typed, confirmed stairs always pass."""
        if o.type == 'stairs' and getattr(o, 'confirmed', False):
            return True
        if getattr(o, 'face_width', 0.0) > 1.3 or getattr(o, 'depth', 0.0) > 1.2:
            return False
        if getattr(o, 'face_width', 0.0) >= 0.98 and \
                0.0 < float(getattr(o, 'max_height', 0.0) or 0.0) < 0.55:
            # box-wide (stairs faces read 0.63-0.96) and under rail height: a tile. Trial 2's
            # blocks tile in (1, 0) read unknown 1 w 1.04 h 0.47 {unknown 352}, "stairs-like:
            # a look, not walking in blind", and the dog never left the start cell (E tr193
            # t2 on 04e023b, terrain-profile r3 t2)
            return False
        cells = getattr(self, 'cells', None)
        if cells is None or getattr(o, 'entry_pose', None) is None:
            return True
        x, y, yaw = pose_xyyaw(o.entry_pose)
        # square to the grid within 15 deg: the stairs stand along a cell; 546 r411 D's false
        # stairs? 32/33 at yaw 18/36 deg on the terrain cells pulled the leads east again
        off = abs(math.degrees(yaw)) % 90.0
        if min(off, 90.0 - off) > 15.0:
            return False
        c = cells.of(x, y)
        if c is None:
            return True
        (cx, cy), _ = cell_centre(cells, c)
        return abs(-math.sin(yaw) * (x - cx) + math.cos(yaw) * (y - cy)) <= 0.42

    def past_curtain(self, o):
        """Is a track further from the start than the curtain was? A glimpse between the start
        and the curtain is a start-side lead whatever its time: 541 took unknown? 23 at
        (1.0,1.1), 0.8 m from the start, for stairs next after its curtain (r208)."""
        cxy = getattr(self, 'curtain_xy', None)
        if cxy is None or self.bounds is None:
            return True
        sx, sy = self.bounds.start[:2]
        x, y = pose_xyyaw(o.entry_pose)[:2]
        cells = getattr(self, 'cells', None)
        # in a cell the dog stood in before it went through the curtain: start side, however
        # far along. 542's curtain crosses sideways (yaw 0), and stairs 20 at (0.49,2.88), in
        # cell (2,3) walked before the curtain, read as past it: "stairs first" walked the dog
        # back for its last 125 s (r361 G a)
        ct = getattr(self, 'curtain_t', None)
        lc = cells.of(x, y) if cells is not None else None
        t_in = getattr(self, 'cell_first_t', {}).get(lc)
        if ct is not None and t_in is not None and t_in < ct - 5.0:
            return False
        cf = getattr(self, 'curtain_far', None) or cxy
        a, ac = (cells.along(x, y), cells.along(*cf[:2])) if cells is not None else (None, None)
        if a is not None and ac is not None:
            # along the course towards the far end, not straight-line distance: 542 took
            # unknowns at (2.0,3.0) and (3.4,1.6), back towards the start row but further
            # away in a straight line, for stairs next after its curtain (r220)
            return a > ac - 0.3
        return math.hypot(x - sx, y - sy) > math.hypot(cxy[0] - sx, cxy[1] - sy) - 0.3

    def curtain_row(self):
        """The curtain's row in cells along the course (CellMap.ahead), or None; sets
        self.crow_along (crossed along the rows: the cloth's own row is start side too) and
        self.plan_crow. Used by behind_curtain."""
        cells = getattr(self, 'cells', None)
        if cells is None:
            return None
        far = self.done_curtain() and not self.done_type('stairs')
        if far and getattr(self, 'curtain_xy', None) is None:
            # done with no pose kept (crossed inside another crossing: 547 r507 F b went
            # through the cloth on terrain 7's crossing and logged "its row None"): the
            # curtain track's own pose, a crossed one first
            ct = sorted((o for o in (self.obstacles.obstacles if self.obstacles else [])
                         if o.type == 'curtain' and
                         getattr(o, 'entry_pose', None) is not None),
                        key=lambda o: (not o.crossed,
                                       -int(getattr(o, 'observations', 0))))
            if ct:
                cx_, cy_, cyw_ = pose_xyyaw(ct[0].entry_pose)
                cd_ = min(max(float(getattr(ct[0], 'depth', 0.0) or 0.0), 0.0), 1.3)
                self.curtain_xy = (cx_, cy_)
                self.curtain_yaw = cyw_
                self.curtain_far = (cx_ + cd_ * math.cos(cyw_), cy_ + cd_ * math.sin(cyw_))
        cf = getattr(self, 'curtain_far', None) or getattr(self, 'curtain_xy', None)
        crow = None
        cxy = getattr(self, 'curtain_xy', None)
        if cf is not None and cxy is not None:
            # the cloth's cell: 0.15 m past the entry towards the far side (the entry
            # sits at the cloth's near face, mid-cell on the challenge course)
            dx, dy = cf[0] - cxy[0], cf[1] - cxy[1]
            dd = math.hypot(dx, dy)
            cyw = getattr(self, 'curtain_yaw', None)
            if cyw is not None and dd < 0.3:
                # the cloth's depth is a few cm (or 0): its crossing direction instead
                dx, dy, dd = math.cos(cyw), math.sin(cyw), 1.0
            k = min(0.15, dd) / dd if dd > 1e-6 else 0.0
            cc = cells.of(cxy[0] + k * dx, cxy[1] + k * dy)
            if cc is not None:
                crow = cells.ahead(cc)
                # crossed along the rows (into a row further on): the cloth's own row is
                # the start side too (558's curtain sits mid-cell in row 2)
                # (a cell on past the cloth, not curtain_far itself: that can sit in the
                # cloth's own cell, and 558 r495 G b still planned (2,0) at 175 s)
                fc = cells.of(cxy[0] + 1.02 * dx / max(dd, 1e-6),
                              cxy[1] + 1.02 * dy / max(dd, 1e-6)) if dd > 1e-6 else None
                self.crow_along = fc is not None and cells.ahead(fc) > crow
        elif cf is not None:
            cc = cells.of(*cf[:2])
            if cc is not None:
                crow = cells.ahead(cc)
        self.plan_crow = crow
        if far and (crow, getattr(self, 'crow_along', None)) != getattr(self, 'crow_logged', 0):
            self.crow_logged = (crow, getattr(self, 'crow_along', None))
            self.log(f'walk: past the curtain: its row {crow}, crossed along the rows '
                     f'{getattr(self, "crow_along", None)} (curtain at {cxy}, far {cf})')
        return crow

    def zones_hold(self):
        """curtain_policy 'zones': True while the curtain is seen, not crossed, and the time
        left still beats what the far side needs. Released for good once spare time runs out
        or the start side has nothing left (zones_released)."""
        if self.get_parameter('curtain_policy').value != 'zones' or self.done_curtain() or \
                getattr(self, 'zones_released', False):
            return False
        left = self.time_left()
        if left is None:
            return True
        need = self.get_parameter('zones_after_s').value + \
            (0.0 if self.done_type('stairs') else self.get_parameter('zones_stairs_s').value)
        if left <= need:
            self.zones_released = True
            self.log(f'zones: {left:.0f} s left, the far side needs {need:.0f} s: the curtain '
                     'now')
            return False
        return True

    def past_curtain_cell(self, c, cells=None):
        """Is cell c on the far side of a curtain track (its centre 0.3 m+ past the entry
        line along the axis)? For the 'zones' policy, before the crossing."""
        cells = cells or getattr(self, 'cells', None)
        if c is None or cells is None or self.obstacles is None:
            return False
        (x, y), _ = cell_centre(cells, c)
        for o in self.obstacles.obstacles:
            if o.type != 'curtain' or getattr(o, 'entry_pose', None) is None or \
                    int(getattr(o, 'observations', 0)) < 5:
                continue
            ex, ey, eyaw = pose_xyyaw(o.entry_pose)
            ax = round(eyaw / (math.pi / 2)) * (math.pi / 2)
            if math.cos(ax) * (x - ex) + math.sin(ax) * (y - ey) > 0.3:
                return True
        return False

    def behind_curtain(self, c, leads=None):
        """THE one "stay past the curtain" rule (caven 2026-11-21: one rule, not seven). With
        the curtain crossed and the stairs still to find, cell c on the start side of the
        curtain is off limits: a row nearer the start than the cloth's, or the cloth's own row
        when it was crossed along the rows (unless nothing past that row is left:
        self.crow_open). The one exception: a cell in or next to a stairs lead (`leads`, a set
        of cells; 559's stairs are start-side of its curtain). False when the rule is off
        (curtain not crossed, stairs done, no grid or no curtain row) or c is None.
        History it replaces: r311 G, 541 r499 D, 558 r493/r496/r499/r522 B, 556 r523 B."""
        cells = getattr(self, 'cells', None)
        if c is None or cells is None or not self.done_curtain() or self.done_type('stairs'):
            return False
        crow = getattr(self, 'plan_crow', None)
        if crow is None:
            crow = self.curtain_row()
        if crow is None:
            return False
        a = cells.ahead(c)
        behind = a < crow or (a == crow and getattr(self, 'crow_along', False) and
                              not getattr(self, 'crow_open', False))
        if not behind:
            return False
        if leads and any(abs(c[0] - l[0]) + abs(c[1] - l[1]) <= 1 for l in leads):
            return False
        return True

    def track_behind_curtain(self, o):
        """behind_curtain for a track: the cell its crossing leads into (or its own cell)."""
        cells = getattr(self, 'cells', None)
        if cells is None:
            return self.done_curtain() and not self.done_type('stairs') and \
                not self.past_curtain(o)
        x, y, yaw = pose_xyyaw(o.entry_pose)
        c = cells.of(x + 0.5 * math.cos(yaw), y + 0.5 * math.sin(yaw)) or cells.of(x, y)
        return self.behind_curtain(c, getattr(self, 'cw_lead_cells', None))

    def done_curtain(self):
        return self.done_type('curtain')

    def on_operator_mark(self, c):
        """The operator's teleop t / c / f keys (caven 2026-11-21): after teleoping the stairs or
        the curtain, mark it crossed so the mission carries on from there; f = the dog is in
        the final cell, do the final stop now."""
        if c == 'stairs_done':
            self.__dict__.setdefault('crossed_types', set()).add('stairs')
            self.log('operator: stairs marked crossed')
        elif c == 'curtain_done':
            self.__dict__.setdefault('crossed_types', set()).add('curtain')
            if getattr(self, 'curtain_t', None) is None:
                self.curtain_t = time.monotonic()
            self.log('operator: curtain marked crossed')
        elif c == 'finish':
            self.finish_requested = True
            self.log('operator: finish now, final stop here')

    def retry_retyped(self, state):
        """A track given up on as one type that has since firmed up as the curtain or the
        stairs gets one more go: 540 refused its curtain seen edge-on as a terrain cell ("a wall
        foot, not a step"), the track then read curtain 125 times and was never tried (r212)."""
        gave_as = getattr(self, 'gave_up_as', {})
        for o in (self.obstacles.obstacles if self.obstacles else []):
            was = gave_as.get(o.id)
            if was is None or was == o.type or o.type not in ('curtain', 'stairs') or \
                    o.crossed or self.done_type(o.type):
                continue
            share = float(getattr(o, 'type_share', 0.0) or 0.0)
            if o.type == 'stairs' and share > 0.0 and \
                    (share <= 0.2 or share * int(getattr(o, 'observations', 0) or 0) < 10):
                # a brief stairs label is no reason to go back: A real_717f '1:stairs' h 1.12
                # {unknown 259, stairs few}, 2.4 m from the real stairs, retried and fell
                continue
            del gave_as[o.id]
            if getattr(self, 'gave_up_total', {}).get(o.id, 0) > 1:
                continue
            spent = getattr(self, 'cross_spent', {}).get(o.id, 0.0)
            if spent >= 100.0:
                # failed tries on that spot already cost 100+ s: not again under a new name.
                # 3x5_real D real_706b: the blocks tile, 3 tries as triangles (38-188 s), then
                # retyped stairs and tried again 223-315 s, ~240 of 360 s on one tile
                self.log(f'explore: {o.type} {o.id} was given up on as {was} after {spent:.0f} '
                         f's of tries: not again as {o.type}')
                continue
            self.log(f'explore: {o.type} {o.id} was given up on as {was}: one more go as '
                     f'{o.type}')
            state['blocked'].discard(o.id)
            state['cross_fail'].pop(o.id, None)
            self.gave_up = getattr(self, 'gave_up', set()) - {o.id}
            getattr(self, 'not_cells', set()).discard(o.id)

    def retry_given_up_stairs(self, state):
        """Explore has run dry with the stairs not done: one more go at each given-up track that
        could be the stairs (typed or ever typed stairs, or 0.6 m+ tall on a 0.6-1.0 m face),
        from any side. Once a track. True if one was freed."""
        if self.done_type('stairs') or self.obstacles is None:
            return False
        tried = self.__dict__.setdefault('dry_retried', set())
        ever = getattr(self, 'ever_stairs', set())
        freed = False
        for o in self.obstacles.obstacles:
            if o.crossed or o.id in tried or o.id in getattr(self, 'not_cells', set()):
                continue
            if o.id not in state['blocked'] and o.id not in getattr(self, 'gave_up', set()):
                continue
            h, w = float(o.max_height or 0.0), float(o.face_width or 0.0)
            if not (o.type == 'stairs' or o.id in ever or (h >= 0.6 and 0.6 <= w <= 1.0)):
                continue
            tried.add(o.id)
            self.log(f'explore: nothing left and the stairs not done: one more go at '
                     f'{o.type} {o.id} (h {h:.2f}, w {w:.2f})')
            state['blocked'].discard(o.id)
            state['cross_fail'].pop(o.id, None)
            state.get('routed_to_lineup', set()).discard(o.id)
            self.gave_up = getattr(self, 'gave_up', set()) - {o.id}
            freed = True
        return freed

    def retry_unreached(self, state, robot, left):
        """gave_up holds from the side it failed from only (caven 2026-11-21, like blocked
        cells): an obstacle given up on gets one more go from each other cell the dog comes to
        next to it. Not one that is no cell at all (not_cells: "not passable") or needed a
        person, and not in the last minute. 543 r257 J gave its real stairs up after two
        pre-stage aborts and explored on "stairs not found" to the end."""
        if left is not None and left < 60.0:
            return
        cells = getattr(self, 'cells', None)
        here = cells.of(robot[0], robot[1]) if cells is not None else None
        sides = getattr(self, 'gave_up_cells', {})
        nc = getattr(self, 'not_cells', set())
        ng = getattr(self, 'no_guard', set())
        for o in (self.obstacles.obstacles if self.obstacles else []):
            if o.id not in state['blocked'] or o.crossed or o.id in nc or \
                    (o.type in ('curtain', 'stairs') and self.done_type(o.type)):
                continue
            if o.id in ng and o.type not in ('curtain', 'stairs'):
                continue            # stood on or pushed at already ("needs a person" too)
            # (65 s after a curtain check's "no": the crossing manager keeps that answer for
            # 60 s, and an earlier retry was turned down at once on it)
            if o.id in getattr(self, 'check_no', set()) and \
                    time.monotonic() - getattr(self, 'gave_up_t', {}).get(o.id, 0.0) < 65.0:
                continue
            if not self.track_in_course(o, -0.15) and o.type != 'curtain':
                # on or past the outer wall (548 r267 J). Not for a curtain, the must-do: its
                # track wanders (F tr1344 t1: curtain 4 "in the outer wall" early, given up,
                # walked past from its line-up cell (3, 1) at 576 s with no retry, no curtain)
                continue
            failed = sides.get(o.id, set())
            if here is None or not failed or here in failed:
                continue
            # only from a cell next to it (or its own line-up cell): a new side, not anywhere
            ex, ey, _ = pose_xyyaw(o.entry_pose)
            ec = cells.of(ex, ey)
            if ec is None or abs(ec[0] - here[0]) + abs(ec[1] - here[1]) > 1:
                continue
            self.log(f'explore: {o.type} {o.id}: given up from {sorted(failed)}, one more go '
                     f'from {here}')
            state['blocked'].discard(o.id)
            state['cross_fail'].pop(o.id, None)
            state.get('routed_to_lineup', set()).discard(o.id)
            self.gave_up = getattr(self, 'gave_up', set()) - {o.id}

    def done_type(self, type_name):
        if type_name in getattr(self, 'crossed_types', ()):
            return True
        if type_name == 'stairs':
            # only a crossing that ended as the stairs (note_crossed): a track crossed as
            # something else and relabelled stairs afterwards, or one inherited from a cell
            # walked over, sent 545 "stairs crossed, looking along the outline" with its stairs
            # never tried (r212)
            return False
        return any(o.type == type_name and o.crossed
                   for o in (self.obstacles.obstacles if self.obstacles else []))

    def look_at_blocked(self, bounds, robot, state):
        """Unknown space Nav2 can't plan to is often behind something the detector hasn't
        classified yet: a curtain is a wall to SLAM and the costmaps until the camera sees it
        from the front, from a metre or so. Go to a reachable spot 1.3-2.4 m short of the
        nearest such frontier, on the robot's side, face it and look. (The frontier is up to a
        metre behind the blocker; in Gazebo, looking from closer put the camera 20 cm from a
        curtain, too close to see its width and posts.) True if it went."""
        todo = [g for g in state['no_plan'] if not near_any(g, state['looked'], 0.8)]
        todo.sort(key=lambda g: math.hypot(g[0] - robot[0], g[1] - robot[1]))
        # nearest first, but don't stop at the first one with no reachable spot to look from
        for gx, gy in todo[:4]:
            state['looked'].append((gx, gy))
            d = math.hypot(robot[0] - gx, robot[1] - gy)
            if d < 1e-3:
                continue
            ux, uy = (robot[0] - gx) / d, (robot[1] - gy) / d
            for k in (2.0, 1.7, 2.4, 1.3, 1.0):   # 1.0: 1.2 m cells
                vx, vy = gx + k * ux, gy + k * uy
                if not bounds.inside(vx, vy, 0.3) or self.plan_length(vx, vy, bounds) is None:
                    continue
                yaw = math.degrees(math.atan2(gy - vy, gx - vx))
                self.log(f'explore: no way to ({gx:.1f},{gy:.1f}); looking at it from '
                         f'({vx:.1f},{vy:.1f})')
                self.set_state('EXPLORE:LOOK')
                if math.hypot(vx - robot[0], vy - robot[1]) < 0.5:
                    # nearly there: just turn. Nav2 timed out turning the dog on the spot in a
                    # tight cell (tight grid round 4), and never got the camera onto the cell.
                    self.face(gx, gy, min_deg=20.0, dwell=2.5)
                elif self.goto(vx, vy, yaw, timeout=40.0):
                    self.sleep(2.5)
                else:
                    self.face(gx, gy, min_deg=20.0, dwell=2.5)
                return True
            if d < 3.0:
                # no spot to drive to: turn (the short way) to face it from here and look. In a
                # tight course the way on is often a terrain cell beside the dog that the camera
                # never faced (Gazebo, tight grid round 2: explore ended next to one).
                self.log(f'explore: no way to ({gx:.1f},{gy:.1f}) and no spot to look from; '
                         'facing it from here')
                self.set_state('EXPLORE:LOOK')
                self.face(gx, gy, min_deg=20.0, dwell=2.5)
                return True
        return False

    def on_known_obstacle(self, x, y, margin=0.4, min_depth=0.0):
        """Is (x, y) on or next to an obstacle the detector has already typed? Its outline has
        unknown space inside, but there is nothing behind it to look for. min_depth: count a
        track at least this deep (the detector often sees only the front of a cell)."""
        for o in (self.obstacles.obstacles if self.obstacles else []):
            if o.type == 'unknown' or not o.confirmed:
                continue
            ex, ey, yaw = pose_xyyaw(o.entry_pose)
            c, s = math.cos(yaw), math.sin(yaw)
            u = c * (x - ex) + s * (y - ey)           # into the obstacle
            v = -s * (x - ex) + c * (y - ey)
            depth = o.depth if o.type == 'stairs' else max(o.depth, min_depth)
            if -margin <= u <= depth + margin and abs(v) <= o.face_width / 2 + margin:
                return True
        return False

    def curtain_waiting(self, state):
        """Ids of curtains tracked and not crossed yet: they come first (caven 2026-11-14)."""
        if self.done_curtain():
            return []
        # and a cell to be tried as the curtain ("a wall right behind its edge"): 540 r292 A
        # said "trying it as the curtain next" and went to frontiers, the curtain never crossed
        sus = getattr(self, 'curtain_suspects', set())
        pre = getattr(self, 'prestage_only', {})
        now = time.monotonic()

        def retry(i):
            # one failed try that never reached the line-up spot: a must-do again 40 s later,
            # from wherever the walk got to. 547 r345 I/F and r347 G: "pre-stage unreachable"
            # once under curtain first, the curtain never tried again and never crossed
            return state['cross_fail'].get(i, 0) == 1 and pre.get(i) and \
                now - state.get('fail_t', {}).get(i, now) > 40.0
        return [o.id for o in (self.obstacles.obstacles if self.obstacles else [])
                if (o.type == 'curtain' or o.id in sus) and o.confirmed and not o.crossed and
                o.id not in state['blocked'] and o.id not in state['crossed'] and
                (o.id in sus or not state['cross_fail'].get(o.id) or retry(o.id)) and
                self.bounds.inside(*pose_xyyaw(o.entry_pose)[:2], 0.15) and
                self.bounds.inside(*self.far_side(o, 0.8), 0.0)]

    def far_side(self, o, d, grid=False):
        """The point d m past track o's entry along its crossing direction. A curtain whose
        far side is past the outer wall leads nowhere: 548's false curtain 9 at the east wall
        got "curtain first" and 55 s of curtain checks (r266, r275 I)."""
        x, y, yaw = pose_xyyaw(o.entry_pose)
        b = getattr(self, 'bounds', None)
        if grid and b is not None:
            # along the nearest grid axis: the crossing manager crosses a terrain tile square to
            # the grid (square_to_grid, box_face_to_dog), whatever yaw the track fitted. The
            # real dog's course_step 2 at (1.1,-0.3) in the one-cell-wide box_one test was
            # dropped "crosses into the outer wall" on its fitted yaw (24 Nov, -180130)
            a0 = b.start[2]
            yaw = a0 + round((yaw - a0) / (math.pi / 2)) * (math.pi / 2)
        return x + d * math.cos(yaw), y + d * math.sin(yaw)

    def room_look(self, robot):
        """Just in a new floor cell with walls on three sides (a dead end: the scene rooms
        are only in dead ends, their QR code and survivor on the side walls): face the left
        side wall, then the right one, 1.5 s each, so the camera sees both (caven 2026-11-14:
        room 2's QR code was never seen). The scans follow from scan_convenient. True if it
        looked."""
        if self.simple_extras():
            return False
        if self.map is None or self.cells.current is None or self.missions_done():
            return False
        grid = Grid.from_msg(self.map)
        (cx, cy), yaws = cell_centre(self.cells, self.cells.current)
        # from the cell's middle on the map, wherever in the cell the dog is: it fired 2 times
        # in 16 runs when the dog had to stand near the middle (r186)
        half = 0.5 * self.cells.cell
        walls = [free_distance(grid, cx, cy, a, skip=0.1, max_range=half + 0.3) < half + 0.15
                 for a in yaws]
        k = dead_end_opening(walls)
        if k is None:
            return False
        # just off a crossing into this cell: always look (caven 2026-11-14). 544 walked into
        # a room over its false stairs and never faced the side walls, the false tracks
        # around the cell reading as crossings in front of it
        after_cross = time.monotonic() - getattr(self, 'cross_done_t', -1e9) < 20.0
        if not after_cross and any(
                math.hypot(*(a - b for a, b in zip(pose_xyyaw(o.entry_pose)[:2], (cx, cy))))
                < 1.0 * self.cells.cell for o in (self.obstacles.obstacles if self.obstacles else [])
                if not o.crossed):
            # an obstacle track next to the cell: its face reads as a wall on the map, so the
            # "dead end" is a cell in front of a crossing (549 r187: a 40 s false room)
            return False
        sides = [yaws[(k + 1) % 4], yaws[(k + 3) % 4]]
        # the nearer turn first
        sides.sort(key=lambda a: abs(math.atan2(math.sin(a - robot[2]), math.cos(a - robot[2]))))
        # the cap runs from the first time in this room: stepping out over the cell line and
        # back restarted it, 70 s in 547's room (r212)
        t0 = self.__dict__.setdefault('room_first_t', {}).setdefault(
            self.cells.current, time.monotonic())
        if time.monotonic() - t0 > 40.0:
            return False
        self.log(f'explore: cell {self.cells.current} is a dead end (a room?): looking at '
                 'both side walls')
        self.room_t0 = t0
        self.room_cell = self.cells.current
        self.set_state('EXPLORE:ROOM')
        for a in sides:
            before = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            self.face(robot[0] + math.cos(a), robot[1] + math.sin(a), min_deg=10.0, dwell=1.5,
                      force=True)
            after = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if before is not None and after is not None:
                want = abs(math.atan2(math.sin(a - before[2]), math.cos(a - before[2])))
                got = abs(math.atan2(math.sin(after[2] - before[2]),
                                     math.cos(after[2] - before[2])))
                if want > math.radians(20) and got < 0.3 * want:
                    # wedged against a wall: 547 r246 E spent 35 s on the two turns of a
                    # false room at (0.34,1.14) without turning
                    self.log('explore: room look: not turning (against something?): stopping '
                             'it and leaving the room')
                    # and out of the room: 547 r254/r255 E stood there 70-80 s after it, 3
                    # collisions, until a get-loose and the room cap
                    self.back_off(0.3)
                    here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or after
                    self.clear_global_costmap()
                    if self.walk_to_new_cell(here):
                        self.room_cell = None
                    break
        # looking on purpose is not being pinned: the scan and the room look at 548's start
        # room kept the dog within 0.3 m for 34 s, and a get-loose backed it into the wall
        # right after (r380 I, H, E: collisions at (0.66-0.68,0.96-1.06))
        rb = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if rb is not None:
            self.pin_anchor = (rb[0], rb[1], time.monotonic())
        return True

    def cell_glance(self, bounds, robot):
        """Just in a new floor cell: turn to the nearest wall piece within about a metre the
        camera never faced, if that is a turn of 100 deg or less, and look 1 s. Items it sees
        are scanned by scan_convenient next. True if it turned."""
        if self.simple_extras():
            return False
        if self.map is None:
            return False
        grid = Grid.from_msg(self.map)
        found = unseen_barriers(grid, bounds, list(self.views), inner_margin=-0.3,
                                rng=(0.4, 1.8), unknown_behind=False, min_size=0.3, max_len=0.6)
        best = None
        for b in found:
            cx, cy = b.centroid
            if math.hypot(cx - robot[0], cy - robot[1]) > 1.2 or \
                    self.on_known_obstacle(cx, cy, margin=0.2, min_depth=1.1):
                continue
            a = math.atan2(cy - robot[1], cx - robot[0]) - robot[2]
            turn = abs(math.atan2(math.sin(a), math.cos(a)))
            if turn <= math.radians(100.0) and (best is None or turn < best[0]):
                best = (turn, cx, cy)
        if best is None:
            return False
        turn, cx, cy = best
        self.log(f'explore: new cell {self.cells.current}: facing its wall at '
                 f'({cx:.1f},{cy:.1f}), {math.degrees(turn):.0f} deg turn')
        self.face(cx, cy, min_deg=15.0, dwell=1.0)
        return True

    def scan_walls(self, bounds, robot, state, max_d=None):
        """Face the nearest wall piece (outline included) the camera never saw from 0.4-2 m,
        from about a metre in front of it, or from where the dog stands if there is no spot.
        The objectives (QR codes, scenes) hang on walls. True if it looked at one."""
        if self.simple_extras():
            return False
        looked = state.setdefault('scanned', [])
        if len(looked) >= self.get_parameter('scan_look_max').value or self.map is None:
            return False
        grid = Grid.from_msg(self.map)
        found = unseen_barriers(grid, bounds, list(self.views), inner_margin=-0.3,
                                rng=(0.4, 2.0), unknown_behind=False, min_size=0.3,
                                # 0.6 m pieces: a 1.2 m piece of a long outer wall counted as seen
                                # from its middle while the QR code at its end was outside the
                                # view (mixed courses 16, 30)
                                max_len=0.6)
        todo = [b for b in found if not near_any(b.centroid, looked, 0.6)
                and not self.on_known_obstacle(*b.centroid, margin=0.2, min_depth=1.1)
                and not MissionRunner.in_dead_end_wall(self, b)]
        if max_d is not None:
            todo = [b for b in todo if math.hypot(b.centroid[0] - robot[0],
                                                  b.centroid[1] - robot[1]) < max_d]
        if not todo:
            return False
        todo.sort(key=lambda b: math.hypot(b.centroid[0] - robot[0], b.centroid[1] - robot[1]))
        b = todo[0]
        looked.append(b.centroid)
        (cx, cy), (nx, ny) = b.centroid, b.normal
        self.set_state('EXPLORE:SCAN')
        for k in (1.0, 0.8, 1.3, 0.6):
            vx, vy = cx + k * nx, cy + k * ny
            if not bounds.inside(vx, vy, 0.2) or not self.goal_clear(vx, vy) or \
                    self.plan_length(vx, vy, bounds) is None:
                continue
            self.log(f'explore: scanning the wall at ({cx:.1f},{cy:.1f}) from ({vx:.1f},{vy:.1f}) '
                     f'({len(todo)} left)')
            if math.hypot(vx - robot[0], vy - robot[1]) < 0.4:
                self.face(cx, cy, min_deg=15.0, dwell=self.get_parameter('scan_dwell').value)
            elif self.goto(vx, vy, math.degrees(math.atan2(-ny, -nx)), timeout=40.0):
                self.sleep(self.get_parameter('scan_dwell').value)
            else:
                self.face(cx, cy, min_deg=15.0, dwell=self.get_parameter('scan_dwell').value)
            return True
        if math.hypot(cx - robot[0], cy - robot[1]) < 2.0:
            self.log(f'explore: scanning the wall at ({cx:.1f},{cy:.1f}) from here')
            self.face(cx, cy, min_deg=15.0, dwell=self.get_parameter('scan_dwell').value)
        return True

    def in_dead_end_wall(self, b):
        """A wall piece of a dead-end cell (a room cell, or a dead end the VLM called no room):
        no wall scan for it. caven 26 Nov 14:19Z: no QR or signs in a non-room dead end, and a
        room is photographed from its opening."""
        cells = getattr(self, 'cells', None)
        if cells is None:
            return False
        dead = set(self.room_cells()) | set(getattr(self, 'dead_end_clear', set()))
        if not dead:
            return False
        (cx, cy), (nx, ny) = b.centroid, b.normal
        return any(cells.of(cx + k * nx, cy + k * ny) in dead for k in (0.2, -0.2))

    def look_at_walls(self, bounds, robot, state):
        """Nothing left to explore. Before ending, face every stretch of wall inside the arena
        that the camera never faced (from 1.2-2.3 m, square on) and that has unknown space right
        behind it, or that the costmap blocks while SLAM sees through it (explore.phantom_walls). A curtain the dog only passed side-on is closed on the SLAM map, so it leaves
        no frontier; seen from the front, the detector labels it and explore crosses it as a
        gateway. True if it went to look at one."""
        if len(state['walls_looked']) >= self.get_parameter('wall_look_max').value \
                or self.map is None:
            return False
        grid = Grid.from_msg(self.map)
        views = list(self.views)
        found = unseen_barriers(grid, bounds, views)
        if self.costmap is not None:
            found += phantom_walls(grid, Grid.from_msg(self.costmap), bounds, views)
        todo = [b for b in found if not near_any(b.centroid, state['walls_looked'], 0.8)
                and not self.on_known_obstacle(*b.centroid)
                and not MissionRunner.in_dead_end_wall(self, b)]
        self.log(f'explore: {len(found)} walls the camera never faced (unknown space behind, or '
                 f'blocked for Nav2 but not for SLAM), {len(todo)} still to look at')
        if not todo:
            return False
        todo.sort(key=lambda b: math.hypot(b.centroid[0] - robot[0], b.centroid[1] - robot[1]))
        d0 = self.get_parameter('wall_look_dist').value
        for b in todo[:3]:
            state['walls_looked'].append(b.centroid)
            (cx, cy), (nx, ny) = b.centroid, b.normal
            sides = [(nx, ny)]
            if b.two_sided:       # the robot's side first
                sides.append((-nx, -ny))
                if (robot[0] - cx) * nx + (robot[1] - cy) * ny < 0:
                    sides.reverse()
            why = []
            for (nx, ny), k in ((sd, k) for sd in sides for k in (d0, d0 - 0.3, d0 - 0.6, d0 + 0.4, d0 + 0.8)):
                vx, vy = cx + k * nx, cy + k * ny
                if not bounds.inside(vx, vy, 0.3):
                    why.append('out')
                    continue
                if not self.goal_clear(vx, vy):
                    why.append('cost')
                    continue
                if self.plan_length(vx, vy, bounds) is None:
                    why.append('plan')
                    continue
                yaw = math.degrees(math.atan2(-ny, -nx))
                self.log(f'explore: wall at ({cx:.1f},{cy:.1f}) has unknown space behind it and '
                         f'was never faced; looking from ({vx:.1f},{vy:.1f})')
                self.set_state('EXPLORE:LOOK_WALL')
                if math.hypot(vx - robot[0], vy - robot[1]) < 0.5:
                    self.face(cx, cy, min_deg=20.0, dwell=self.get_parameter('wall_look_dwell').value,
                              look=True)
                elif self.goto(vx, vy, yaw, timeout=40.0):
                    self.sleep(self.get_parameter('wall_look_dwell').value)
                else:
                    self.face(cx, cy, min_deg=20.0, dwell=self.get_parameter('wall_look_dwell').value,
                              look=True)
                return True
            self.log(f'explore: no spot to look at the wall at ({cx:.1f},{cy:.1f}) from: {why}')
            if math.hypot(cx - robot[0], cy - robot[1]) < 2.5:
                # in a tight cell every spot is in the inflation: look from where the dog is,
                # stepping back first when it's close. From 0.5 m the camera (20 deg down) sees
                # nothing above ~45 cm: a curtain right after a cell stayed a wall on the map
                # (3x6 round 12 seed 104, explore ended at 129 s)
                self.set_state('EXPLORE:LOOK_WALL')
                # (look only: D tr152 t1, 2 of 26 spin hits were this turn at a wall)
                self.face(cx, cy, min_deg=20.0, dwell=0.5, look=True)
                now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
                d = math.hypot(cx - now[0], cy - now[1])
                if d < 0.95:
                    self.back_off(min(0.5, 1.0 - d))
                self.sleep(self.get_parameter('wall_look_dwell').value)
                return True
        return False

    def do_exit(self, spec):
        """Leave the arena, then walk on clear of it: odometry drifts up to 4 % in the sim, and
        the fixed course "got out" 0.06 m past the line by the truth (4x6b round 48, MISSION
        COMPLETE at (3.74,6.06), scored as not out)."""
        self.exit_choice = None
        self.final_xy = None
        # the room cap is for exploring: 550 r519 A's exit leg into its room cell (5,2), on the
        # exit row, was stopped by "the 40 s room cap" and the exit failed
        self.room_cell = None
        # already standing in the final cell with both must-dos done (explore's 'staying'):
        # stop here. H776 t2 searched for a gap from inside it, 2 collisions and 48 s
        r0 = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        stay = (not SCAN_BACK_IN and self.final_mode() and self.done_type('stairs') and
                self.done_curtain() and self.in_gap_cell(r0)) or \
            MissionRunner.stairs_far_final(self, r0)
        if stay:
            self.log(f'exit: in the final cell at ({r0[0]:.1f},{r0[1]:.1f}) with the stairs and '
                     'the curtain done: stopping here')
        elif not self.leave_arena(spec):
            return False
        # Nav2 "arrives" still moving: stand first (round 49, "gait switch while moving" here)
        self.stop()
        self.sleep(0.8)
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if self.final_mode():
            # booklet v5: stop in the final cell, facing the drone target through its open
            # side (+10 for the stop, +10 more for facing it at the launch)
            if robot is not None and self.bounds is not None and self.start_pose is not None \
                    and not stay:
                n = self.bounds.outward(robot[0], robot[1])
                ch = getattr(self, 'exit_choice', None)
                if ch is not None and self.final_cell_at(robot) is None:
                    gx, gy, gox, goy = ch[:4]
                    side = abs(-goy * (robot[0] - gx) + gox * (robot[1] - gy))
                    if side > 0.6:
                        # beside the gap chosen, not in its cell: E tr73 t2 "still inside the
                        # arena at (1.4,4.7)" then "stopped in the final cell" a cell east of
                        # the gap at (0.7,5.1) with 286 s left, scored not in the final cell
                        self.log(f'exit: at ({robot[0]:.1f},{robot[1]:.1f}), {side:.2f} m beside '
                                 'the gap chosen: not the final cell')
                        return False
                    # and far enough in: E tr183 t2 rerun "stopped in the final cell at
                    # (0.5,4.5)" beside the gap chosen but 0.64 m off the outline (5.14), the
                    # truth (0.53,4.35), short of the scoring line; the same 0.45 m-past-the-
                    # entry-edge test as final_cell_at
                    b = self.bounds
                    u, v = b.local(robot[0], robot[1])
                    c_, s_ = math.cos(b.start[2]), math.sin(b.start[2])
                    lu, lv = c_ * gox + s_ * goy, -s_ * gox + c_ * goy
                    if abs(lu) >= abs(lv):
                        dout = b.xmax - u if lu > 0 else u - b.xmin
                    else:
                        dout = b.ymax - v if lv > 0 else v - b.ymin
                    cell = self.cells.cell if getattr(self, 'cells', None) is not None else 1.0
                    if dout > cell - 0.45:
                        self.log(f'exit: at ({robot[0]:.1f},{robot[1]:.1f}), {dout:.2f} m from the '
                                 'outline: not far enough into the final cell')
                        return False
                if ch is None and self.final_cell_at(robot) is None and \
                        self.bounds.inside(robot[0], robot[1], 0.0):
                    # no gap chosen, inside the outline and not in a cell whose outer wall is
                    # open on the map: not the final cell. A tr106 t1 "still inside the arena
                    # at (0.4,3.6)" then "stopped in the final cell at (0.4,3.6)" by the start-
                    # side wall with 38 s left (also tr94 t1, tr52 t1)
                    self.log(f'exit: at ({robot[0]:.1f},{robot[1]:.1f}), inside and no open outer '
                             'wall in front: not the final cell')
                    return False
                if not self.exit_side_ok(n[0], n[1], robot[0], robot[1]) and \
                        self.final_cell_at(robot) is None:
                    # "out" by a side wall on a map gone wrong: 548 r255 G "stopped in the
                    # final cell at (5.0,4.4)", east of the course, 2 cells from the real one
                    self.log(f'exit: "out" at ({robot[0]:.1f},{robot[1]:.1f}) by a side wall: '
                             'not the final cell')
                    return False
            left = self.time_left()
            # 45 s: 548 r332 E reached the final cell with 30 s left, tried QR-1 (out of
            # reach, 25 s) and stopped at 295 s, too late for the stop's points
            if robot is not None and left is not None and left > 45.0 and \
                    not self.missions_done():
                # a mission item by the final cell first (caven 2026-11-15: the room next to
                # the exit cell was never looked at before the stop ended the run), then back
                # to this spot for the stop
                spot = robot
                # (it also returns True for "not on the way" with no move: 546 r323 D logged
                # this with nothing scanned)
                n0 = len(self.scanned)
                if self.scan_convenient(robot, max_d=2.0, budget=False) and \
                        len(self.scanned) > n0:
                    self.log(f'exit: scanned an item by the final cell with {left:.0f} s left: '
                             'back for the stop')
                    self.goto(spot[0], spot[1], math.degrees(spot[2]), timeout=15.0)
                    self.stop()
                    self.sleep(0.5)
                    robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or spot
            if robot is not None and self.bounds is not None:
                fc = self.final_cell_at(robot)
                ch = getattr(self, 'exit_choice', None)
                # out through the gap chosen (in a corner cell the nearest side is a wall)
                ox, oy = ch[2:] if ch else (fc[2:] if fc else
                                            getattr(self, 'gap_cell_out', None) if stay else
                                            None) or self.bounds.outward(robot[0], robot[1])
                # (the far-side final cell stays with no gap seen: B tr1627 t2 crashed 4x here)
                self.face(robot[0] + ox, robot[1] + oy, min_deg=8.0, dwell=0.5)
                # 0.3 m on towards the gap first, where the floor is clear: past the cell's
                # inner 0.3 m everything out to and through the opening counts, and 550 r428 H a
                # and r422 a "stopped in the final cell" with the map 0.4-0.55 m ahead of the
                # dog, short of the cell
                gait = self.get_parameter('explore_walk_gait').value
                lt = self.time_left()
                if stay and getattr(self, 'cells', None) is not None and \
                        self.cells.of(robot[0], robot[1]) is not None and \
                        (lt is None or lt > 12.0):
                    # stopped where explore stayed (often the stairs' far end, on the cell's
                    # edge): to the final cell's middle first, by Nav2, facing out, instead of
                    # the step across to the gap's middle. G tr900 t2: stopped off the stairs
                    # at (1.0,4.5), the step across hit the wall, truth 0.25 m into the cell
                    # (0.3 needed)
                    (mx_, my_), _ = cell_centre(self.cells, self.cells.of(robot[0], robot[1]))
                    # 0.2 m past the middle towards the opening: pose error margin on the
                    # scorer's 0.3 m line (E tr894 t2 stopped 0.30 m in by the truth, 0.28 m
                    # of drift, "0.3 m inside False")
                    mx_, my_ = mx_ + 0.2 * ox, my_ + 0.2 * oy
                    # and 0.15 m towards any other outline side of this cell: the scorer's line
                    # can be across the gap's way (D tr1189 t2: out sideways, stopped at the
                    # middle (0.7,4.6), the map 0.23 m ahead, truth 1 cm short of 0.3 m past
                    # the row's inner line). 0.36 m from that wall, along it
                    for sx_, sy_ in outward_sides(self.bounds, mx_, my_, near=0.75):
                        if abs(sx_ * ox + sy_ * oy) < 0.5:
                            mx_, my_ = mx_ + 0.15 * sx_, my_ + 0.15 * sy_
                    if math.hypot(mx_ - robot[0], my_ - robot[1]) > 0.15:
                        self.log(f'exit: to the final cell\'s middle ({mx_:.1f},{my_:.1f}) for '
                                 'the stop')
                        ok_ = self.goto(mx_, my_, math.degrees(math.atan2(oy, ox)), timeout=15.0)
                        self.stop()
                        self.sleep(0.5)
                        robot = lookup_xyyaw(self.tf_buffer, self.frame,
                                             self.robot_frame) or robot
                        d_m = math.hypot(mx_ - robot[0], my_ - robot[1])
                        if not ok_ and d_m > 0.25 and gait and self.map is not None:
                            # Nav2 refused or timed out (H923, H925 R81: stopped 0.11 m from the
                            # cell's side edge): a short straight walk towards the middle, as
                            # far as the map is clear
                            self.face(mx_, my_, min_deg=8.0, dwell=0.3)
                            here_ = lookup_xyyaw(self.tf_buffer, self.frame,
                                                 self.robot_frame) or robot
                            # (a terrain track's map cells count as floor, and its walk stop
                            # is off: in the final cell it is a phantom. H tr1564 t2: phantom
                            # triangles 18 in the final cell, Nav2 refused, no straight walk,
                            # stopped 0.18 m from the edge, "NOT STOPPED")
                            free_ = self.free_over_terrain(Grid.from_msg(self.map), here_[0],
                                                           here_[1], here_[2], skip=0.2,
                                                           max_range=1.0, half_width=0.2)
                            # (the turn to face the middle may be refused, walls in both
                            # sweeps: then only the part of the way along the nose. H tr1580:
                            # face refused, nothing logged, stopped 0.18 m from the edge)
                            e_m = math.atan2(my_ - here_[1], mx_ - here_[0]) - here_[2]
                            e_m = math.atan2(math.sin(e_m), math.cos(e_m))
                            d_on = d_m * math.cos(e_m) if abs(e_m) < math.radians(75.0) else 0.0
                            # (and the outline: a phantom tile's cells on the wall count as
                            # floor above. H tr1630: 0.24 m into the final cell's west wall)
                            dw = min(d_on, free_ - self.config.robot_length / 2 - 0.08,
                                     self.outline_room(here_))
                            if dw < 0.1:
                                self.log(f'exit: no Nav2 way to the middle, and no straight walk '
                                         f'towards it ({math.degrees(e_m):.0f} deg off, '
                                         f'{free_:.2f} m clear)')
                            fc_ = self.cells.of(here_[0], here_[1])
                            ign_ = {t.id for t in (self.obstacles.obstacles
                                                   if self.obstacles else [])
                                    if t.type != 'stairs' and
                                    self.cells.of(*pose_xyyaw(t.entry_pose)[:2]) == fc_}
                            if dw >= 0.1:
                                self.log(f'exit: no Nav2 way to the middle: {dw:.2f} m straight '
                                         'towards it')
                                self.walk_straight(dw, gait, ignore=ign_)
                            robot = lookup_xyyaw(self.tf_buffer, self.frame,
                                                 self.robot_frame) or robot
                        self.face(robot[0] + ox, robot[1] + oy, min_deg=8.0, dwell=0.5)
                    lt = self.time_left()
                elif gait and self.map is not None and (lt is None or lt > 12.0):
                    robot = self.centre_in_gap(robot, ox, oy, gait) or robot
                    lt = self.time_left()
                if gait and self.map is not None and (lt is None or lt > 8.0):
                    here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
                    free = free_distance(Grid.from_msg(self.map), here[0], here[1], here[2],
                                         skip=0.35, max_range=1.0, half_width=0.2)
                    # 0.5 m when the map allows: local trial 2 (e83c) odom said (0.5,4.6) in
                    # the cell, the truth was (0.35,4.31), 0.3 m behind after box step-downs
                    d = min(0.5, free - self.config.robot_length / 2 - 0.1)
                    if d <= 0.1:
                        # a narrower strip: the gap's own posts sit inside the 0.2 m half
                        # width. E tr102 t2: "stopped in the final cell at (0.5,4.7)" with no
                        # walk on, the truth (0.51,4.38), 0.3 m behind and short of the
                        # scoring line (0.3 m into the cell)
                        free2 = free_distance(Grid.from_msg(self.map), here[0], here[1],
                                              here[2], skip=0.35, max_range=1.0,
                                              half_width=0.12)
                        d2 = min(0.5, free2 - self.config.robot_length / 2 - 0.1)
                        self.log(f'exit: map clear {free:.2f} m ahead (0.2 m strip), '
                                 f'{free2:.2f} m (0.12 m strip)')
                        d = d2
                    he = math.atan2(oy, ox) - here[2]
                    # never on past the outline: G tr362 t2 backed 0.78 m in from outside, but
                    # not all the way (stopped at the outline), then "0.50 m on towards the gap"
                    # took it back out, "stopped in the final cell at (0.1,6.0)", truth 0.63 m
                    # past the final cell's far edge. The walk-on ends 0.30 m inside the
                    # outline; outside or nearer than 0.20 m, back in to 0.45 m inside instead
                    b_ = self.bounds
                    u_, v_ = b_.local(here[0], here[1])
                    c2_, s2_ = math.cos(b_.start[2]), math.sin(b_.start[2])
                    lu_, lv_ = c2_ * ox + s2_ * oy, -s2_ * ox + c2_ * oy
                    if abs(lu_) >= abs(lv_):
                        din = b_.xmax - u_ if lu_ > 0 else u_ - b_.xmin
                    else:
                        din = b_.ymax - v_ if lv_ > 0 else v_ - b_.ymin
                    if din < 0.20 and abs(math.atan2(math.sin(he), math.cos(he))) < \
                            math.radians(25):
                        self.log(f'exit: {-din:.2f} m past the outline facing out: backing '
                                 f'{min(0.45 - din, 0.9):.2f} m into the final cell')
                        self.back_off(min(0.45 - din, 0.9))
                        d = 0.0
                        robot = lookup_xyyaw(self.tf_buffer, self.frame,
                                             self.robot_frame) or robot
                    elif d > din - 0.30:
                        d = din - 0.30
                    if d > 0.1 and abs(math.atan2(math.sin(he), math.cos(he))) > math.radians(25):
                        # the face towards the gap was refused: a walk would go sideways
                        self.log(f'exit: not facing the gap ({math.degrees(he):.0f} deg off): no '
                                 'walk on before the stop')
                    elif d > 0.1:
                        self.log(f'exit: {d:.2f} m on towards the gap before the stop')
                        self.walk_straight(d, gait)
                        robot = lookup_xyyaw(self.tf_buffer, self.frame,
                                             self.robot_frame) or robot
                self.stop()
                if not self.bounds.inside(robot[0], robot[1], 0.0):
                    # still outside after the back-in (refused or short): no stop claimed
                    # here, the exit tries again. H tr386 t2, G tr362 t2
                    self.log(f'exit: at ({robot[0]:.1f},{robot[1]:.1f}), outside the outline: '
                             'not the final cell')
                    return False
                outside = FINAL_OUTSIDE or (isinstance(spec, dict) and
                                            bool(spec.get('final_outside', False)))
                if outside:
                    # the real course (caven 25 Nov): the final cell is one more cell OUTSIDE
                    # the 3x5 maze, past the exit gap. From the stop just inside the gap, on
                    # through it to that cell's middle, half a cell past the outline
                    out_ = self.final_cell_outside(robot, ox, oy)
                    self.stop()
                    lt_ = self.time_left()
                    if out_ is None and (lt_ is None or lt_ > 20.0):
                        # not out in the final cell: no stop claimed, the exit tries again.
                        # J tr1041 t2: "not facing out through the gap (258 deg off)", then
                        # "stopped in the final cell ... outside the maze" inside (4,0), 400 s left
                        self.log('exit: not out in the final cell outside the maze: not '
                                 'stopping here')
                        return False
                    robot = out_ or robot
                    if out_ is None:
                        # (time nearly up: the stop where it is, said as it is, J tr1075 t2)
                        outside = False
                        self.log('exit: time nearly up: stopping inside the gap cell, not out in '
                                 'the final cell')
                self.log(f'exit: stopped in the final cell at ({robot[0]:.1f},{robot[1]:.1f}), '
                         f'{"outside the maze, " if outside else ""}facing the drone target')
                # and still before the run ends (H tr522 t2: the stop was scored while the dog
                # still drifted). FINAL_HOLD_S (4 s): the stop counts after 3 s still with all
                # four feet inside (caven 26 Nov). The drone's step out comes after this
                self.stop()
                self.log(f'exit: holding still {FINAL_HOLD_S:.1f} s for the final stop')
                self.sleep(FINAL_HOLD_S)
            return True
        gait = self.get_parameter('explore_walk_gait').value
        if robot is not None and gait and self.bounds is not None:
            ox, oy = self.bounds.outward(robot[0], robot[1])
            self.face(robot[0] + ox, robot[1] + oy, min_deg=30.0, dwell=0.2)
            robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
            free = 0.8
            if self.map is not None:
                free = free_distance(Grid.from_msg(self.map), robot[0], robot[1], robot[2],
                                     skip=0.35, max_range=1.2, half_width=0.2)
            d = min(0.8, free - self.config.robot_length / 2 - 0.1)
            if d > 0.15:
                self.log(f'exit: out, walking {d:.2f} m on clear of the line')
                self.walk_straight(d, gait)
        return True

    def final_cell_outside(self, robot, ox, oy):
        """Walk out through the exit gap to the middle of the final cell outside the maze
        (half a cell past the outline), straight along (ox, oy). The SLAM map ahead caps the
        walk. Returns the pose after, or None with no walk."""
        gait = self.get_parameter('explore_walk_gait').value
        b = self.bounds
        if not gait or b is None or robot is None:
            return None
        cell = self.cells.cell if getattr(self, 'cells', None) is not None else 1.02
        self.face(robot[0] + ox, robot[1] + oy, min_deg=8.0, dwell=0.5)
        here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
        he = math.atan2(oy, ox) - here[2]
        if abs(math.atan2(math.sin(he), math.cos(he))) > math.radians(25):
            # once more (J tr1041 t2: 258 deg off after the first face)
            self.face(here[0] + ox, here[1] + oy, min_deg=8.0, dwell=0.5, force=True)
            here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or here
            he = math.atan2(oy, ox) - here[2]
        if abs(math.atan2(math.sin(he), math.cos(he))) > math.radians(25):
            self.log(f'exit: not facing out through the gap ({math.degrees(he):.0f} deg off): '
                     'no walk into the final cell outside')
            return None
        u, v = b.local(here[0], here[1])
        c_, s_ = math.cos(b.start[2]), math.sin(b.start[2])
        lu, lv = c_ * ox + s_ * oy, -s_ * ox + c_ * oy
        if abs(lu) >= abs(lv):
            din = b.xmax - u if lu > 0 else u - b.xmin
        else:
            din = b.ymax - v if lv > 0 else v - b.ymin
        # (at most 1.2 m: the stop is just inside the gap. Bounds not set on the day put din
        # up to 2 cells out, and past the final cell is open space with nothing to cap it)
        d = min(din + cell / 2, 1.2)
        if self.map is not None:
            free = free_distance(Grid.from_msg(self.map), here[0], here[1], here[2],
                                 skip=0.35, max_range=d + 0.6, half_width=0.2)
            cap = free - self.config.robot_length / 2 - 0.1
            if cap < d:
                self.log(f'exit: map clear {free:.2f} m out through the gap: '
                         f'{max(cap, 0.0):.2f} m of {d:.2f} m')
                d = cap
        if d < min(din + 0.30, 1.0):
            # (not even 0.3 m past the outline: the cell outside not reached, stop where it is)
            self.log(f'exit: no room to walk into the final cell outside the maze '
                     f'({d:.2f} m, outline {din:.2f} m ahead)')
            return None
        self.log(f'exit: {d:.2f} m out through the gap into the final cell outside the maze')
        # (not stopped by a track out past the outline, or on the wall line: J tr1098 t2, "walk
        # stopped at 0.35 m: course_step 19 0.89 m ahead", claimed the stop 12 cm short)
        far_ids = {t.id for t in (self.obstacles.obstacles if self.obstacles else [])
                   if not b.inside(*pose_xyyaw(t.entry_pose)[:2], -0.15)}
        self.walk_straight(d, gait, ignore=far_ids)
        now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if now is None:
            return None
        u2, v2 = b.local(now[0], now[1])
        past = (u2 - b.xmax if lu > 0 else b.xmin - u2) if abs(lu) >= abs(lv) else \
            (v2 - b.ymax if lv > 0 else b.ymin - v2)
        if past < 0.30:
            self.log(f'exit: only {past:.2f} m past the outline after the walk out: not in the '
                     'final cell outside')
            return None
        # all four feet FOOT_CLEAR inside the final cell's frame (caven 26 Nov): the rear feet
        # past the gap's frame, the front ones short of the far side
        # (0.45 m at least: the map can be 0.2 m off the truth, J tr1175 t2 0.299 m past the
        # line in truth, 0.5 m on the map, the stop not scored)
        lo, hi = max(FOOT_X + FOOT_CLEAR, 0.45), cell - FOOT_X - FOOT_CLEAR
        if past < lo:
            self.log(f'exit: {past:.2f} m past the outline: {lo + 0.05 - past:.2f} m on, the rear '
                     'feet clear of the frame')
            self.walk_straight(lo + 0.05 - past, gait, ignore=far_ids)
        elif past > hi:
            self.log(f'exit: {past:.2f} m past the outline: backing {past - hi + 0.05:.2f} m, '
                     'the front feet clear of the far frame')
            self.back_off(past - hi + 0.05)
        now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or now
        self.final_feet_log(now, lu, lv, cell, math.atan2(oy, ox))
        return now

    def final_feet_log(self, now, lu, lv, cell, out_yaw):
        """Log the final pose and the smallest foot-to-frame clearance (feet at +-FOOT_X,
        +-FOOT_Y; the final cell taken as the one past the outline in the walk-out direction,
        across centred on the grid's cell lines)."""
        try:
            b = self.bounds
            u2, v2 = b.local(now[0], now[1])
            along = abs(lu) >= abs(lv)
            past = (u2 - b.xmax if lu > 0 else b.xmin - u2) if along else \
                (v2 - b.ymax if lv > 0 else b.ymin - v2)
            a = (v2 - b.ymin) if along else (u2 - b.xmin)
            off = a - (math.floor(a / cell) + 0.5) * cell        # across, from the cell's middle
            yaw_l = now[2] - out_yaw                            # body yaw off the way out
            c_, s_ = abs(math.cos(yaw_l)), abs(math.sin(yaw_l))
            ext_a = FOOT_X * c_ + FOOT_Y * s_                     # feet reach along / across
            ext_c = FOOT_X * s_ + FOOT_Y * c_
            clear = min(past - ext_a, cell - past - ext_a, cell / 2 - abs(off) - ext_c)
            self.log(f'exit: final pose ({now[0]:.2f},{now[1]:.2f}) yaw {math.degrees(now[2]):.0f}, '
                     f'{past:.2f} m past the outline, {off:+.2f} m across: smallest foot-to-frame '
                     f'clearance {clear:.2f} m' + ('' if clear >= FOOT_CLEAR else
                                                   f' (under {FOOT_CLEAR:.2f})'))
        except Exception as e:      # noqa: BLE001 - a log line only
            self.log(f'exit: final pose log failed: {e!r}')

    def final_mode(self):
        return bool(self.get_parameter('exit_final_cell').value)

    def exit_walk_speed(self):
        """m/s for the walk-out time budget: exit_speed if set, else walk_speed x factor."""
        v = float(self.get_parameter('exit_speed').value or 0.0)
        if v > 0.0:
            return v
        return max(0.05, float(self.get_parameter('walk_speed').value) *
                   float(self.get_parameter('exit_speed_factor').value))

    def far_wall_only(self):
        try:
            return bool(self.get_parameter('exit_far_wall').value)
        except Exception:
            return False

    def exit_side_ok(self, nx, ny, x=None, y=None):
        """May a way out with outward direction (nx, ny) at (x, y) be the exit? Any outer wall
        (caven 2026-11-21: no assumption about where the exit is, not even "not the start
        cell's"). With exit_far_wall on, only the far wall (the one the dog faced at the start).
        x, y are unused, kept for callers."""
        sp = getattr(self, 'start_pose', None)
        if sp is None:
            return True
        if not self.far_wall_only():
            return True
        return math.cos(sp[2]) * nx + math.sin(sp[2]) * ny > 0.7

    def far_row_sweep(self):
        """Both must-dos done and the exit step found no way out: walk the cells along the far
        (exit) wall, nearest first, and stop in the one whose outer wall is open (raises
        LastStop). The exit gap is the one cell of the far wall with no board; the outline
        checks saw only side-wall holes in the map and never offered it: 542 r359 J (61 s
        left), r363 I (92 s), 544 r366 C (77 s), all with the stairs crossed."""
        cells = getattr(self, 'cells', None)
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if cells is None or robot is None:
            return
        row = []
        for i in range(cells.ni):
            for j in range(cells.nj):
                (cx, cy), _ = cell_centre(cells, (i, j))
                od = self.exit_wall_dir((cx, cy, 0.0))
                if od is not None:
                    row.append((math.hypot(cx - robot[0], cy - robot[1]), cx, cy, od))
        self.log(f'exit: no way out found: walking the {len(row)} cells along the exit wall')
        # any cell's open wall counts, not only the last exit try's target: 548 r367 E walked
        # the row for 90 s and was in the final cell, not stopped, at 300 s
        self.final_xy = None

        def in_final():
            here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            left_ = self.time_left()
            if left_ is not None and left_ < 6.0:
                return 'time up'
            return 'in the final cell' if here is not None and \
                self.final_cell_at(here) is not None else None
        half = 0.5 * cells.cell

        def walled(c):
            # the cell's outer board on the map already: the gap is not there
            _, cx_, cy_, (ox_, oy_) = c
            return self.wall_line_on_edge(cx_ + half * ox_, cy_ + half * oy_, ox_, oy_)
        todo = list(row)
        while todo:
            # re-ranked every cell: those whose outer wall the map shows go last, nearest
            # first otherwise. 541 r504 D walked 3 boarded cells from the west end (81 s) and
            # saw the gap at the east end at 314 s
            here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
            # the far wall's cells (facing the way the dog started) before the side walls':
            # both real test mazes exit there. D tr201 t1 (trial 1, both must-dos done, 271 s
            # left, no gap seen) ended in a west-wall cell, scored not the final cell
            sp_ = self.start_pose

            def far_(c):
                if sp_ is None:
                    return True
                return math.cos(sp_[2]) * c[3][0] + math.sin(sp_[2]) * c[3][1] > 0.7
            todo.sort(key=lambda c: (walled(c), not far_(c),
                                     math.hypot(c[1] - here[0], c[2] - here[1])))
            _, cx, cy, _ = todo.pop(0)
            left = self.time_left()
            if left is not None and left < 6.0:
                self.last_stop_check()
                return
            sy = math.degrees(self.start_pose[2]) if self.start_pose is not None else 0.0
            pinned = sum(math.hypot(here[0] - p[0], here[1] - p[1]) < 0.35
                         for p in getattr(self, 'stall_spots', []))
            if pinned >= 3:
                # Nav2 pushed into the wall here 3+ times already: not again (E tr53 t2: 13
                # collisions at (0.65,4.42) from 251 to 577 s, one per exit-row cell, -80).
                # The SLAM route's short legs only
                self.get_logger().info(f'exit row: pinned here {pinned} times: no Nav2 goal '
                                       'from here', throttle_duration_sec=10.0)
            else:
                self.goto(cx, cy, sy, timeout=min(25.0, max(5.0, (left or 60.0) - 4.0)),
                          stop_if=in_final)
            robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if robot is not None and math.hypot(cx - robot[0], cy - robot[1]) > 0.5 and \
                    in_final() is None:
                t0 = time.monotonic()
                self.route_walk(cx, cy, 'exit row', max_legs=4, tol=0.35,
                                stop_if=lambda: time.monotonic() - t0 > 25.0 or
                                in_final() is not None)
                robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if self.time_left() is not None and self.time_left() < 6.0:
                self.last_stop_check()
            fc = self.final_cell_at(robot) if robot is not None else None
            if fc is not None:
                self.log(f'exit: the exit wall is open at ({fc[0]:.1f},{fc[1]:.1f}): stopping '
                         'here as the final cell')
                self.last_stop_done = True
                self.last_stop_dir = fc[2:4]
                raise LastStop()

    def final_outside_on(self):
        """The final cell is one cell outside the maze (LITE3_FINAL_OUTSIDE or the exit step's
        final_outside: true)."""
        if FINAL_OUTSIDE:
            return True
        for st in getattr(self, 'steps', None) or []:
            v = st.get('exit') if isinstance(st, dict) else None
            if isinstance(v, dict) and bool(v.get('final_outside', False)):
                return True
        return False

    def outside_stop_ok(self, robot):
        """With the final cell outside the maze, an exit-wall stop only in the gap cell (the walk
        out starts there) unless the clock is nearly out. J tr1049 t2: "the row sweep got
        nowhere ... stopping here" 2 m from the gap with 300 s left, then "no room to walk into
        the final cell outside"."""
        if not self.final_outside_on() or robot is None:
            return True
        lt = self.time_left()
        if lt is not None and lt <= 20.0:
            return True
        ok = self.in_gap_cell(robot)
        if not ok:
            self.log('exit: final cell outside the maze, not in the gap cell: not stopping here')
        return ok

    def last_stop_check(self):
        """In the last 6 s (4 s left a 545 r377 D stop at 300 s uncounted), stairs and curtain done, standing in a cell on the exit (far)
        wall: raise LastStop so the run ends with the stop there. Runs ended at time-up in
        the final cell, not stopped, 10 points short (r322-r333: B 542, D 545/546, H 541,
        C 544, A 549): the stop only counts when the mission ends itself."""
        if getattr(self, 'finish_requested', False) and not getattr(self, 'last_stop_done', False):
            # the operator's f: stop where the dog stands, facing the way it faces
            robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame, timeout=0.2)
            yaw = robot[2] if robot is not None else 0.0
            self.last_stop_done = True
            self.finish_by_operator = True
            self.last_stop_dir = (math.cos(yaw), math.sin(yaw))
            raise LastStop()
        if getattr(self, 'last_stop_done', False) or not self.final_mode() or \
                self.bounds is None or self.start_pose is None:
            return
        left = self.time_left()
        if left is None or left > 20.0:
            return
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame, timeout=0.2)
        if robot is not None and (not self.done_type('stairs') or not self.done_curtain()):
            # in the final cell in the last 20 s, a must-do not credited: stop there anyway
            # (the scorer counts the final stop on its own). H tr1413 t2: over the untracked
            # stairs blind, in the final cell, no credit, wandered and never stopped
            fc_ = self.final_cell_at(robot)
            if fc_ is not None:
                self.log(f'exit: {left:.0f} s left, in the final cell, stairs/curtain not '
                         'credited: stopping here anyway')
                self.last_stop_done = True
                self.last_stop_dir = fc_[2:4]
                raise LastStop()
        # final cell outside the maze: 15 s, time for the walk out through the gap first
        if left is None or left > (15.0 if self.final_outside_on() else 6.0):
            return
        if not self.done_type('stairs') or not self.done_curtain():
            # must-dos not both counted, but beside a gap the dog walked out through: stop
            # there anyway, the last seconds are worth nothing else. H tr227 t2 stood 0.4 m
            # from its walked-out gap (0.6,5.1), the stairs credited by the scorer but not
            # the mission, and the run ended there unstopped
            wg = getattr(self, 'walked_gap', None) or \
                (getattr(self, 'walked_gap_dropped', None) or (None,))[0]
            if robot is None or wg is None or math.hypot(wg[0] - robot[0],
                                                         wg[1] - robot[1]) > 1.2:
                return
        d = self.exit_wall_dir(robot)
        if d is not None:
            # (set only when stopping: set on the first check, a dog walking into the exit row
            # in its last seconds was never stopped there, 548 r377 H)
            self.last_stop_done = True
            self.last_stop_dir = d
            raise LastStop()

    def exit_wall_dir(self, robot):
        """The outward direction of the exit (far) wall if the dog stands well inside a cell
        on it, else None."""
        if robot is None or self.bounds is None or self.start_pose is None:
            return None
        if not self.bounds.inside(robot[0], robot[1], -0.10):
            # outside the outline is no cell on the exit wall: E tr505 t2 walked out of the real
            # gap, wandered 1 m west outside, and "time up in a cell on the exit wall at
            # (-1.0,4.4)" stopped it there
            return None
        if BOX_TILES and self.leaning_steep(10.0) and (self.time_left() or 0.0) > 30.0:
            # frozen leaning (on the stairs, a tile) with minutes left: not the stop yet, the
            # teleop handover may free it. B tr585 t2: "time up in a cell on the exit wall at
            # (2.1,4.7)" at 276 s of 720, frozen on trial 2's stairs at tilt 18, waiting for
            # teleop
            return None
        cell = self.cells.cell if getattr(self, 'cells', None) is not None else 1.0
        # well inside the row, not on its inner edge: 540 r334 A stopped at (2.30,5.23) by the
        # scorer, 0.85 m off the exit wall and in the cell below the final one
        sp_ = self.start_pose
        for ox, oy in outward_sides(self.bounds, robot[0], robot[1], near=0.6 * cell):
            if not self.exit_side_ok(ox, oy, robot[0], robot[1]):
                continue
            far = math.cos(sp_[2]) * ox + math.sin(sp_[2]) * oy > 0.7
            if not far and self.behind_crossed_curtain(robot[0] + 0.5 * cell * ox,
                                                       robot[1] + 0.5 * cell * oy, ox, oy):
                continue        # E1, as final_cell_at

            if not far and BOX_TILES and (self.on_box_tile() or self.up_on_box()):
                # up on a box beside a side wall, tracked or not: the wall reads open past the
                # box. E tr597 t1: "time up in a cell on the exit wall at (0.4,3.5), facing
                # (-1.0,0.0)" on trial 1's untracked blocks (z +0.11), 239 s left, one cell
                # short of the final cell
                continue
            if not far and self.leaning_steep(10.0):
                # tilted 10+ deg beside a side wall: on a tile against it, tracked or not
                # (G tr398 t1, "time up in a cell on the exit wall at (0.4,3.6)" at tilt 19-20
                # on trial 1's untracked blocks tile)
                continue
            if not far and self.tile_by_point(robot[0] + 0.5 * cell * ox,
                                              robot[1] + 0.5 * cell * oy) is not None:
                # a side wall beside a tracked tile reads open behind the box (as 111812e
                # for the exit gaps): F tr379 t1 "time up in a cell on the exit wall at
                # (0.4,3.6), facing (-1.0,0.0)", trial 1's west wall by the blocks
                continue
            return (ox, oy)
        return None

    def tile_by_point(self, px, py, margin=0.35):
        """A confirmed, non-curtain track whose footprint lies within margin of (px, py), or
        None."""
        for t in (self.obstacles.obstacles if self.obstacles else []):
            if not t.confirmed or str(t.type).startswith('curtain') or \
                    t.id in getattr(self, 'not_cells', ()):
                continue
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            c, s_ = math.cos(tyaw), math.sin(tyaw)
            a = c * (px - tx) + s_ * (py - ty)
            b = -s_ * (px - tx) + c * (py - ty)
            if -margin < a < max(t.depth, 0.3) + margin and \
                    abs(b) < max(t.face_width, t.entry_width) / 2 + margin:
                return t
        return None

    def behind_crossed_curtain(self, px, py, ox, oy):
        """Is the outline point (px, py), outward (ox, oy), a wall of the cell just past a
        crossed curtain?"""
        cells_ = getattr(self, 'cells', None)
        if cells_ is None or self.obstacles is None:
            return False
        here = cells_.of(px - 0.3 * ox, py - 0.3 * oy)
        if here is None:
            return False
        for t in self.obstacles.obstacles:
            if t.crossed and t.type == 'curtain':
                tx, ty, tyaw = pose_xyyaw(t.entry_pose)
                if cells_.of(tx + 0.6 * math.cos(tyaw), ty + 0.6 * math.sin(tyaw)) == here:
                    return True
        return False

    def stairs_track_cells(self):
        """The cells under any stairs-typed track (its entry, middle and far end)."""
        out = set()
        cells = getattr(self, 'cells', None)
        if cells is None or self.obstacles is None:
            return out
        for t in self.obstacles.obstacles:
            if t.type != 'stairs' or getattr(t, 'entry_pose', None) is None:
                continue
            x, y, yaw = pose_xyyaw(t.entry_pose)
            d = min(max(float(t.depth), 0.5), 1.2)
            for f in (0.05, 0.5, 0.95):
                c = cells.of(x + f * d * math.cos(yaw), y + f * d * math.sin(yaw))
                if c is not None:
                    out.add(c)
        return out

    def stairs_far_final(self, robot):
        """Standing level in the outline cell the dog first stood in once the stairs were done
        (straight off their far side), stairs and curtain done, not the crossed curtain's cell:
        the final cell (caven card 26 Nov ~18:40Z, LITE3_STAIRS_FAR_FINAL)."""
        land_ = getattr(self, 'stairs_land_cell', None)
        cells_ = getattr(self, 'cells', None)
        if not STAIRS_FAR_FINAL or land_ is None or cells_ is None or robot is None or \
                not self.final_mode() or not self.done_type('stairs') or \
                not self.done_curtain() or cells_.of(robot[0], robot[1]) != land_ or \
                not cells_.on_outline(land_) or self.raised() or self.leaning_steep(6.0) or \
                self.track_under(robot) is not None:
            return getattr(self, 'far_final_held', False) and land_ is not None and \
                cells_ is not None and robot is not None and \
                cells_.of(robot[0], robot[1]) == land_
        # (walled: at most one inner side seen open, the way the stairs came in. J tr1550c
        # seed 712: "(4, 2) straight off the stairs" was a corridor cell, the final cell a
        # column over)
        if sum(1 for m_ in cells_.neighbours(land_) if self.edge_seen_open(land_, m_)) > 1:
            return False
        for t in (self.obstacles.obstacles if self.obstacles else []):
            if t.type == 'curtain' and getattr(t, 'crossed', False):
                tx, ty, tyaw = pose_xyyaw(t.entry_pose)
                if cells_.of(tx + 0.3 * math.cos(tyaw), ty + 0.3 * math.sin(tyaw)) == land_:
                    return False
        self.far_final_held = True      # (held: do_exit stops there too, J tr1550c walked on)
        return True

    def in_gap_cell(self, robot):
        """Standing in an outline cell whose outer wall has a seen exit gap (on an allowed
        side), level, not on a tile. final_cell_at needs the exit's final_xy, set only once
        the exit step chooses it: H tr743 t2 stood in trial 2's final cell for 70 s after both
        must-dos and the explore stop never fired."""
        cells_ = getattr(self, 'cells', None)
        if robot is None or cells_ is None or self.bounds is None or self.leaning_steep(10.0):
            return False
        here = cells_.of(robot[0], robot[1])
        if here is None:
            return False
        for t in (self.obstacles.obstacles if getattr(self, 'obstacles', None) else []):
            if t.type == 'curtain' and getattr(t, 'crossed', False):
                tx, ty, tyaw = pose_xyyaw(t.entry_pose)
                if cells_.of(tx + 0.3 * math.cos(tyaw), ty + 0.3 * math.sin(tyaw)) == here:
                    # the crossed curtain's own cell is never the final cell: G tr1255 t1
                    # "in the final cell at (0.2,3.7)" with the curtain just crossed, truth
                    # (0.37,3.91), a row short of it
                    return False
        if not self.raised() and self.track_under(robot) is None and \
                self.outer_wall_open_at(here):
            # (level floor only: B tr842 t1 stood +0.19 m on the blocks under trial 1's
            # curtain in (3, 0), the outer wall read open from up there, stopped a cell short)
            return True
        if not self.exits or not self.exit_gap_seen():
            return False
        if self.raised():
            # (up on a tile: the outer wall reads open from up there, as above. G tr1077 t1 on
            # trial 1's untracked blocks under the curtain, (3, 0), "in the final cell", a row short)
            return False
        sy_ = self.bounds.start[2]
        for e in self.exits:
            ox, oy = self.bounds.outward(e[0], e[1])
            if not self.exit_side_ok(ox, oy, e[0], e[1]):
                continue
            if math.cos(sy_) * ox + math.sin(sy_) * oy <= 0.7 and \
                    self.behind_crossed_curtain(e[0], e[1], ox, oy):
                continue            # E1: a side wall of the cell just past a crossed curtain
            # the frontier goal sits outside: in to the outline, then 0.3 m on into its cell
            for k in range(0, 16):
                qx, qy = e[0] - 0.1 * k * ox, e[1] - 0.1 * k * oy
                if self.bounds.inside(qx, qy, 0.0):
                    # and this exit's own floor seen, with the outline open on the map from the
                    # cell out through it: J770 t2 and B tr769 t2 'stayed' in trial 2's east
                    # cell (2.5,4.6) on another exit's seen gap, the real final cell 2 m west
                    if cells_.of(qx - 0.3 * ox, qy - 0.3 * oy) == here and \
                            self.map is not None and \
                            seen_exit_gap(Grid.from_msg(self.map), self.bounds, [e]) and \
                            self.in_sight(*cell_centre(cells_, here)[0],
                                          cell_centre(cells_, here)[0][0] + 1.0 * ox,
                                          cell_centre(cells_, here)[0][1] + 1.0 * oy,
                                          near=0.0):
                        # (open straight out from the cell's MIDDLE, not from where the exit
                        # point meets the outline: J tr830 real_708, a frontier at the gap's end
                        # counted the cell beside it, stopped one cell east, final cell no)
                        self.gap_cell_out = (ox, oy)
                        return True
                    break
        return False

    def outer_wall_open_at(self, c):
        """Cell c is on the outline and its outer wall, straight out from its middle, is seen
        open floor on the map (0.5 m wide, 0.65-0.95 m out), not only an exit frontier. R75/R76
        trial 2 (K838, H810, H835, H815 t2): in the final cell with both must-dos done for
        70-100 s, no 'staying', because no exit frontier was listed then."""
        if self.map is None:
            return False
        g = Grid.from_msg(self.map)
        (cx, cy), _ = cell_centre(self.cells, c)
        syaw = self.bounds.start[2]
        for k in range(4):
            a = syaw + k * math.pi / 2
            ox, oy = math.cos(a), math.sin(a)
            if self.cells.of(cx + self.cells.cell * ox, cy + self.cells.cell * oy) is not None:
                continue            # an inner side
            if not self.exit_side_ok(ox, oy, cx, cy):
                continue
            if self.behind_crossed_curtain(cx + 0.51 * ox, cy + 0.51 * oy, ox, oy) and \
                    math.cos(syaw) * ox + math.sin(syaw) * oy <= 0.7:
                # E1, as final_cell_at: a side wall of the cell just past a crossed curtain
                # reads open behind the tile the cloth hid (E tr1005 t1 stopped there)
                continue
            ok = True
            for lat in (-0.25, 0.0, 0.25):
                for d in (0.45, 0.55, 0.65, 0.8, 0.95):     # the wall line itself seen free too
                    i, j = g.cell(cx + d * ox - lat * oy, cy + d * oy + lat * ox)
                    if not (0 <= i < g.data.shape[0] and 0 <= j < g.data.shape[1]) or \
                            not (0 <= g.data[i, j] <= FREE_MAX):
                        ok = False
                        break
                if not ok:
                    break
            if ok and self.in_sight(cx, cy, cx + 1.0 * ox, cy + 1.0 * oy, near=0.0):
                self.gap_cell_out = (ox, oy)
                return True
        return False

    def final_cell_at(self, robot):
        """The final cell (the one with its outer wall missing) if the dog stands in it:
        (gap x, gap y, out x, out y), else None. The dog is within a cell of the outline, past
        its first 0.35 m, and the outline straight out in front of it is open on the SLAM map
        for 0.6 m or more."""
        if self.bounds is None or robot is None:
            return None
        left = self.time_left()
        if not self.done_type('stairs') and (left is None or left > 30.0):
            # the final cell is past the stairs on every course: with them not crossed it is
            # a side cell on a map gone wrong. 547 r233 E "stopped in the final cell" 4.8 m
            # from it with 50 s left and MISSION COMPLETE
            return None
        if BOX_TILES and self.leaning_steep(10.0):
            # frozen leaning on a tile is not standing in the final cell: D tr176 t2 froze at
            # tilt 26 on the SLAM route out, read "in the final cell" by its cell, and ended
            # the run there (scored not in it); also D tr165 t2 at (0.6,4.5)
            return None
        cell = self.cells.cell if getattr(self, 'cells', None) is not None else 1.0
        u, v = self.bounds.local(robot[0], robot[1])
        b = self.bounds
        sides = [(u - b.xmin, (-1.0, 0.0)), (b.xmax - u, (1.0, 0.0)),
                 (v - b.ymin, (0.0, -1.0)), (b.ymax - v, (0.0, 1.0))]
        if min(d_ for d_, _ in sides) < -0.05:
            # outside the outline is never the final cell: H tr386 t2 "stopped in the final
            # cell at (-0.3,5.5)", outside in x and y (truth (-0.35,5.34))
            return None
        c, s_ = math.cos(b.start[2]), math.sin(b.start[2])
        for d, (lu, lv) in sorted(sides):
            # (cell - 0.15, not 0.35: the target is half a cell in and the goto stops 0.3 m
            # short of it, 0.71 m from the outline; 546 r234 D stopped "in the final cell", then
            # read "still inside the arena" and walked on)
            if d > cell - 0.15:
                break
            ox, oy = c * lu - s_ * lv, s_ * lu + c * lv
            px, py = robot[0] + d * ox, robot[1] + d * oy
            if not self.exit_side_ok(ox, oy, robot[0], robot[1]):
                # (with exit_far_wall on, the far wall only:
                # 548 r251 E "stopped in the final cell" two cells east of the real one)
                continue
            if self.behind_crossed_curtain(px, py, ox, oy) and \
                    math.cos(b.start[2]) * ox + math.sin(b.start[2]) * oy <= 0.7:
                # a side wall of the cell just past a crossed curtain (a tile the cloth hid,
                # its wall reads open): D tr477 t1 "stopped in the final cell at (0.3,3.5)"
                # 0.9 s after setting off, one cell short
                continue
            fxy = getattr(self, 'final_xy', None)
            if fxy is not None:
                fu, fv = b.local(*fxy)
                # 0.3 m of its middle, not anywhere in it: 0.4 m of drift put 545 r228 H
                # 0.3 m past the cell's side when it stopped near the edge on its own map
                if abs(u - fu) < 0.2 and abs(v - fv) < 0.2:
                    return (px, py, ox, oy)
                cells_ = getattr(self, 'cells', None)
                if cells_ is not None and cells_.of(*fxy) is not None and \
                        cells_.of(robot[0], robot[1]) == cells_.of(*fxy):
                    # in the final cell, within 0.25 m of its middle (the target sits 0.3 of a
                    # cell in from the gap, nearer the outline): A tr160 t2 stood at (0.6,4.5),
                    # the cell's middle (0.51,4.59), every turn to the target refused
                    # and well in: the centre 0.45 m+ past the cell's entry edge (d = to the
                    # outline, under cell - 0.45), within 0.25 m of its middle along the wall.
                    # D tr165 t2: "stopped in the final cell" at y 4.5 by the 0.25 m-of-middle
                    # test, settled to 4.33; the scorer wants 0.30 m past the entry edge (4.38)
                    (mx, my), _ = cell_centre(cells_, cells_.of(*fxy))
                    lat = abs(-oy * (robot[0] - mx) + ox * (robot[1] - my))
                    # (0.35 m, not 0.25: K tr578 t2 stood at (0.79,4.90) in trial 2's final
                    # cell, 0.28 m off its middle along the wall, for 300 s, every walk to
                    # the target stalled, and stopped at time-up 2 cm past the cell's side;
                    # the stop's side walk to the middle line then centres it)
                    if d <= cell - 0.45 and lat < 0.35:
                        return (px, py, ox, oy)
                continue
            # no final cell chosen yet: none. Judging it from the map alone took a wall
            # missing from the map for the final cell and stopped 2.6 m from the real one
            # (548, r224)
        return None

    def gap_from_wall_end(self, grid, x, y, ox, oy):
        """An open stretch of the outline wider than the one-cell exit: boards missing from the
        map past one side of the gap. When only one end is a wall end on the map, the exit is
        the cell next to that end, half a cell in from it. 540 left at x 2.0-2.2 for its
        1.02-2.04 gap three times (r289, r297, r298 A) with the pose right: the boards east of
        it were missing from the map and the stretch's middle sat on the cell border."""
        cells = getattr(self, 'cells', None)
        if cells is None:
            return x, y
        cell = cells.cell
        cx, cy, w = gap_stretch(grid, x, y, ox, oy)
        if w < 1.3 * cell or w > 2.5 * cell:
            # (not over ~3 cells: boards missing on both sides, the one wall end seen says
            # little. 540 r352 A: a 3.05 m stretch at x 0.6-3.6 put the exit at x 3.1, the cell
            # east of the real one (1.02-2.04), and it stopped there)
            return x, y
        tx, ty = -oy, ox
        H, W = grid.data.shape

        def solid(sign):
            ex, ey = cx + sign * w / 2 * tx, cy + sign * w / 2 * ty
            for a in (0.05, 0.1, 0.15):
                for d in (-0.3, -0.15, 0.0, 0.15, 0.3):
                    i, j = grid.cell(ex + sign * a * tx + d * ox, ey + sign * a * ty + d * oy)
                    if 0 <= i < H and 0 <= j < W and grid.data[i, j] >= OCC_MIN:
                        return True
            return False
        s1, s2 = solid(-1), solid(1)
        if s1 == s2:
            return x, y
        sign = -1 if s1 else 1
        ex, ey = cx + sign * w / 2 * tx, cy + sign * w / 2 * ty
        nx, ny = ex - sign * 0.5 * cell * tx, ey - sign * 0.5 * cell * ty
        self.log(f'exit: open stretch {w:.2f} m wide at ({cx:.1f},{cy:.1f}), one wall end on '
                 f'the map: the exit is the cell next to it, ({nx:.1f},{ny:.1f})')
        return nx, ny

    def gap_off_border(self, x, y, ox, oy, robot):
        """A gap point within 0.2 m of a border between two cells of the outline: the open
        stretch ran on past the gap where boards are missing from the map. The exit is one
        cell, so the middle of the cell on the dog's side of that border (the stairs come
        just before the exit). 540 r289 A left at (2.0,6.1) for the 1.02-2.04 gap and stopped
        in the cell east of it; 545 r291 D at (2.1,6.1), on the margin."""
        b = getattr(self, 'bounds', None)
        cells = getattr(self, 'cells', None)
        if b is None or cells is None or robot is None:
            return x, y
        cell = cells.cell
        c, s_ = math.cos(b.start[2]), math.sin(b.start[2])
        along = 1 if abs(c * ox + s_ * oy) > 0.7 else 0      # wall runs along v, else along u
        lo = b.ymin if along else b.xmin
        hi = b.ymax if along else b.xmax
        pt = list(b.local(x, y))
        t = pt[along] - lo
        k = round(t / cell)
        if abs(t - k * cell) > 0.2 or k <= 0 or lo + k * cell >= hi - 0.1:
            return x, y
        r = b.local(robot[0], robot[1])[along] - lo
        pt[along] = lo + (k - 0.5 if r < k * cell else k + 0.5) * cell
        sx, sy, _ = b.start
        u, v = pt
        nx, ny = sx + c * u - s_ * v, sy + s_ * u + c * v
        self.log(f'exit: gap point ({x:.1f},{y:.1f}) is on a cell border: using the middle of '
                 f'the cell on this side, ({nx:.1f},{ny:.1f})')
        return nx, ny

    def final_target(self, x, y, ox, oy):
        """The middle of the final cell for the gap at (x, y), outward (ox, oy): half a cell
        in, kept half a cell inside the outline. A gap found at a corner sits past
        the side wall: half a cell in from it was outside the course, and Nav2 had "no way
        there" twice (549, r224)."""
        cells = getattr(self, 'cells', None)
        cell = cells.cell if cells is not None else 1.0
        # 0.3 of a cell in, not half: the goal stops 0.15 m short coming in, and the dog's
        # pose runs ahead of the real one more often than behind (leg slip): 546 stopped
        # 0.02-0.12 m short of the scorer's 0.3 m body margin with its pose 0.15-0.3 m too far
        # out in r236, r252, r260 and r261; 542 r256 B the same
        px, py = x - 0.3 * cell * ox, y - 0.3 * cell * oy
        if cells is None or self.bounds is None:
            return px, py
        # clamped inside the outline, not snapped to the grid: with the map 0.6 m off,
        # snapping moved 545's target into the next cell (r225)
        b = self.bounds
        u, v = b.local(px, py)
        # along the wall, up to 0.3 m towards the middle of the cell the gap is in: 549 r367
        # stopped "in the final cell" at the gap's x 0.28 m from the cell's side, its pose
        # 0.3 m off, and the scorer had it 0.13 m outside the cell (stairs and curtain done)
        # 0.3, not 0.2: 550 r427 H b aimed at the gap's edge (0.8,6.2), its middle at 0.51,
        # and hit the end of the exit wall three times in 34 s
        sx, sy, syaw = b.start
        co, si = math.cos(syaw), math.sin(syaw)
        lu = co * ox + si * oy
        lv = -si * ox + co * oy
        u0, v0 = b.local(x, y)

        def mid_of(t, lo, along_v):
            mid = lo + (math.floor((t - lo) / cell) + 0.5) * cell
            # within 0.2 m of a cell line the gap point is often the gap's wall end: the
            # side whose cell middle on the outline is open. 556 r449 H b: gap point (0.9,6.1)
            # on the x=1.02 line, the stop went into col 0 behind the exit wall, 0.6 m off
            # the final cell
            k = round((t - lo) / cell)
            if abs(t - (lo + k * cell)) < 0.2 and getattr(self, 'map', None) is not None:
                try:
                    grid = Grid.from_msg(self.map)
                    ws = []
                    for m in (lo + (k - 0.5) * cell, lo + (k + 0.5) * cell):
                        pu, pv = (u0, m) if along_v else (m, v0)
                        wx, wy = sx + co * pu - si * pv, sy + si * pu + co * pv
                        ws.append((gap_stretch(grid, wx, wy, ox, oy, search=0.1, band=0.1,
                                               bounds=b)[2], m))
                    # one side clearly open, the other walled (unseen reads open: no call)
                    (wa, ma), (wb, mb) = ws
                    if max(wa, wb) > 0.3 and abs(wa - wb) > 0.3:
                        return (ma if wa > wb else mb), 0.65   # all the way to its middle
                except Exception:   # a map read must never stop the exit
                    pass
            return mid, 0.3
        if abs(lu) >= abs(lv):
            mid, cap = mid_of(v, b.ymin, True)
            v += min(max(mid - v, -cap), cap)
        else:
            mid, cap = mid_of(u, b.xmin, False)
            u += min(max(mid - u, -cap), cap)
        u = min(max(u, b.xmin + 0.3 * cell), b.xmax - 0.3 * cell)
        v = min(max(v, b.ymin + 0.3 * cell), b.ymax - 0.3 * cell)
        return sx + co * u - si * v, sy + si * u + co * v

    def in_final_cell(self):
        if not self.final_mode():
            return False
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        return self.final_cell_at(robot) is not None

    def leave_arena(self, spec):
        """Leave the arena through the gap seen during explore."""
        spec = spec if isinstance(spec, dict) else {}
        timeout = float(spec.get('timeout', 120.0))
        if not self.exits or self.bounds is None:
            self.get_logger().error('no way out of the arena was seen while exploring')
            return False
        # an exit is good when the plan to it leaves the arena through a gap the dog has seen
        # (explore.crosses_through_gap); shortest first. Others only if none passes.
        # on the way out: only an item right here, and only with time to spare
        self.level_first('exit')
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        left = self.time_left()
        for _ in range(2):
            # 90 s: a room scan with 63 s left got 518 out with 3 s to spare (4x6b_boards
            # round 138)
            if robot is None or (left is not None and left < 90.0) or \
                    not self.scan_convenient(robot, max_d=1.5):   # 544's Survivor-3 by the exit was 1.4 m off (set 8 video)
                break
            robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            left = self.time_left()
        grid = Grid.from_msg(self.map) if self.map is not None else None
        g = getattr(self, 'walked_gap', None)
        dropped = getattr(self, 'walked_gap_dropped', None)
        if g is None and dropped is not None and time.monotonic() - dropped[1] > 60.0 and \
                dropped[2] < 2:
            # dropped 60 s+ ago: try it again, twice at most. C tr207 t2: the real trial-2 exit
            # (0.5,5.1) dropped after one try that didn't register as out, then "0 way(s) out
            # (41 no plan)" and ~100 s on the exit-wall row before getting out there anyway
            g = self.walked_gap = dropped[0]
            self.walked_gap_dropped = None
            self.walked_gap_retries = dropped[2] + 1
            self.log(f'exit: the walked-out gap at ({g[0]:.1f},{g[1]:.1f}) again (dropped 60 s+ '
                     'ago)')
        if g is not None:
            # the gap the dog has walked through itself: no map check can beat that
            gx, gy, ox, oy = g
            tx, ty = gx + 1.2 * ox, gy + 1.2 * oy
            if self.final_mode():
                tx, ty = self.final_target(gx, gy, ox, oy)
                self.final_xy = (tx, ty)
            self.exit_choice = (gx, gy, ox, oy)
            self.decision('exit', f'({tx:.1f},{ty:.1f})', f'walked out at ({gx:.1f},{gy:.1f})')
            self.log(f'exit: through the gap at ({gx:.1f},{gy:.1f}) the dog walked out by '
                     f'before, to ({tx:.1f},{ty:.1f})')
            self.set_state('EXIT')

            def at_target(tx=tx, ty=ty):
                p = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                if self.final_mode() and p is not None and \
                        math.hypot(p[0] - tx, p[1] - ty) < 0.15:
                    return 'in the final cell'
                return None
            if self.final_mode() and robot is not None and self.bounds is not None and \
                    not self.bounds.inside(robot[0], robot[1], 0.0):
                he_ = math.atan2(oy, ox) - robot[2]
                along_ = -(ox * (tx - robot[0]) + oy * (ty - robot[1]))
                if abs(math.atan2(math.sin(he_), math.cos(he_))) < math.radians(40.0) and \
                        0.15 < along_ < 1.2:
                    # outside, still facing out: straight back into the final cell, nose to
                    # the drone target (A tr178 t2: Nav2 "no way there" from outside, 300 s
                    # at (0.66,5.60))
                    self.log(f'exit: outside facing out: backing {along_:.2f} m into the final '
                             'cell')
                    self.back_off(min(along_, 0.9))
                    if self.out_of_bounds():
                        return True
                now_ = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                if now_ is not None and not self.bounds.inside(now_[0], now_[1], 0.0) and \
                        math.hypot(gx - now_[0], gy - now_[1]) < 2.0:
                    # outside and not facing out: back in through the gap on the SLAM route
                    # first, Nav2 has no way from outside (A tr185 t2 at (1.4,5.7): "no way
                    # there", then "did not get it out" and walked round the arena)
                    self.log('exit: outside beside the walked-out gap: back in through it on '
                             'the SLAM route')
                    self.route_walk(gx - 0.35 * ox, gy - 0.35 * oy, 'exit back in',
                                    out_ok=(gx, gy, 0.7),
                                    max_legs=4, tol=0.3)
            if (self.goto(tx, ty, math.degrees(math.atan2(oy, ox)), timeout=timeout,
                          stop_if=at_target) or at_target()) and self.out_of_bounds():
                return True
            # one try only: a gap it walked out by while exploring need not be the exit.
            # 3x5_real E tr29 t2: "walked out at (0.9,5.1)" failed 4 times from 447 s, the real
            # gap at (-1.5,4.6) only at 578 s, the final cell 3 s late
            self.log(f'exit: the walked-out gap at ({gx:.1f},{gy:.1f}) did not get it out: '
                     'not again for now, the gaps on the map now')
            self.walked_gap_dropped = (g, time.monotonic(),
                                       getattr(self, 'walked_gap_retries', 0))
            self.walked_gap = None
        self.unseen_exit_ok = False
        for attempt in range(3):
            self.unseen_rejected = 0
            good, other, side = [], [], []
            why = {'no plan': 0, 'behind start': 0, 'slit': 0}
            for x, y in self.exits:
                # the gap checks alone can run past time-up: 550 r577 A sat in the final cell
                # re-checking a side-wall gap from 291 s to the end, never stopped
                self.last_stop_check()
                poses = self.plan_path(x, y)
                if poses is None:
                    why['no plan'] += 1
                    # (full7 real dog: "15 no plan" with nothing to say why)
                    self.log(f'exit: open area ({x:.1f},{y:.1f}): no plan '
                             f'({getattr(self, "plan_why", None) or "?"}; '
                             f'{"inside" if self.bounds.inside(x, y, 0.0) else "outside"} the '
                             'bounds)')
                    continue
                ok = grid is not None and crosses_through_gap(poses, self.bounds, grid)
                # leave from where the plan crosses the outline, not from the open area at its
                # end: that is often past a corner, and "out" from there is sideways along the
                # outer wall (mixed courses 17, 27, 28)
                cross = next(((px, py) for px, py in poses
                              if not self.bounds.inside(px, py, 0.0)), (x, y))
                if self.slit(grid, *cross):
                    why['slit'] += 1
                    continue
                if not self.exit_side_ok(*self.bounds.outward(*cross), *cross):
                    # (exit_far_wall on) a side wall.
                    # 541 r477 H b took a false gap on the west wall at (-0.04,5.08) and spent
                    # 85 s there with the stairs done; only if nothing else is left
                    side.append((path_length(poses), *cross))
                    continue
                (good if ok else other).append((path_length(poses), *cross))
            if not good and not other and side:
                other = side
            self.log(f'exit: {len(good)} way(s) out through a seen gap, {len(other)} other '
                     f'(of {len(self.exits)} open areas seen outside the bounds; '
                     f'{len(side)} side wall, '
                     + ', '.join(f'{v} {k}' for k, v in why.items()) + ')')
            if good or other or attempt == 2:
                break
            if attempt == 1 or (attempt == 0 and self.unseen_rejected):
                if not self.unseen_rejected:
                    break
                # last resort: a way out where the wall is unseen beats none
                self.unseen_exit_ok = True
                continue
            # ghosts on the costmap block the gap more often than real walls do
            self.clear_global_costmap()
            self.sleep(2.0)
        ranked = []
        sy0 = self.start_pose[2] if self.start_pose is not None else 0.0

        def far_wall(r):
            # a wall the exit may be in: any outer wall but the start cell's (with exit_far_wall
            # on, the far wall only: 545/546 D and 548 G left east, the final cell in the far
            # wall, r238)
            n = self.bounds.outward(r[1], r[2]) if self.bounds is not None else (0.0, 0.0)
            return self.exit_side_ok(n[0], n[1], r[1], r[2])
        # only the far wall, stairs crossed or not (the final-cell stop only counts there).
        # 549 r244 A left east "at (4.1,3.6)" through a seen side-wall gap, 2 cells short of
        # the final cell; 542 r255 B, stairs crossed, left "at (-0.0,5.1)" through the west wall
        good = [r for r in good if far_wall(r)]
        # a guess with no seen gap only through the far wall, stairs crossed or not: 548
        # r251 E crossed its stairs, saw no gap, walked to a side wall and "stopped in the
        # final cell" 2.7 m from the real one (also 548 r250 E, 547 r233 E)
        other = [r for r in other if far_wall(r)]

        rob_ = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        on_tile_now = self.leaning_steep(10.0)

        def side_by_tile(r):
            # a side-wall way out (not the wall the dog started facing) beside a tracked tile
            # (stairs, terrain, unknown; not the curtain): the wall behind a box reads open on
            # the map. F tr365 t1 (stairs + curtain done, the post-curtain blocks tile against
            # trial 1's west wall): "way out at (-0.0,3.6)", stopped in (0,3), one cell short;
            # also K tr350, D tr355, E tr346 on the same box
            if self.obstacles is None or self.bounds is None:
                return False
            n = self.bounds.outward(r[1], r[2])
            if math.cos(sy0) * n[0] + math.sin(sy0) * n[1] > 0.7:
                return False
            if on_tile_now and rob_ is not None and \
                    math.hypot(r[1] - rob_[0], r[2] - rob_[1]) < 1.0:
                # the dog itself tilted 10+ deg within a cell of this side wall: it stands on
                # a tile against the wall, tracked or not. G tr398 t1: the blocks tile behind
                # trial 1's curtain was never tracked (the cloth masks it), the dog on it at
                # tilt 19-20 took "(-0.0,3.8)" in the west wall as the exit
                return True
            cells_ = getattr(self, 'cells', None)
            for t in self.obstacles.obstacles:
                n_ = self.bounds.outward(r[1], r[2])
                if cells_ is not None and t.crossed and t.type == 'curtain' and \
                        self.behind_crossed_curtain(r[1], r[2], *n_):
                    # the cell behind a crossed curtain: often a tile (both trial mazes), and
                    # the cloth masks it from the tracker. D tr477 t1 crossed curtain 6 west
                    # onto trial 1's blocks tile, took the west-wall hole beside it at
                    # (-0.0,3.5) "100% seen free", "stopped in the final cell" one cell short
                    return True
                if not t.confirmed or t.type.startswith('curtain') or \
                        t.id in getattr(self, 'not_cells', ()):
                    continue
                tx, ty, tyaw = pose_xyyaw(t.entry_pose)
                c, s_ = math.cos(tyaw), math.sin(tyaw)
                a = c * (r[1] - tx) + s_ * (r[2] - ty)
                b = -s_ * (r[1] - tx) + c * (r[2] - ty)
                if -0.35 < a < max(t.depth, 0.3) + 0.35 and \
                        abs(b) < max(t.face_width, t.entry_width) / 2 + 0.35:
                    return True
            return False
        n_bt = len(good) + len(other)
        good = [r for r in good if not side_by_tile(r)]
        other = [r for r in other if not side_by_tile(r)]
        if len(good) + len(other) < n_bt:
            self.log(f'exit: {n_bt - len(good) - len(other)} side-wall way(s) out beside a '
                     'tracked tile left out (the wall behind a box reads open)')

        def wide(r):
            # a gap seen open the width of a missing wall first, nearest after that: 548 r260 H
            # and 545 r259 F left "at (3.5,6.1)" and "(3.2,6.1)", the nearest of 7 and 36 seen
            # gaps along the far wall, with the real exit at x 1.53
            if grid is None:
                return False
            n = self.bounds.outward(r[1], r[2])
            # on the outline itself (0 and 0.1 m out): inside it the cell floor is wide
            # anywhere, and past it the floor is often unseen
            ws = self.open_widths(grid, r[1], r[2], *n, seen=True, bounds=self.bounds)[1]
            return min(ws[2:4]) >= 0.7
        def seen_short(r):
            # an "other" way out open only where the wall was never seen (under 0.3 m of seen
            # floor on the outline) after the ones with seen floor: K tr278_b14 t1 took the
            # west-wall hole at (-0.0,3.6), "0.10 m seen floor", the nearest of 11 on the last
            # pass, stairs and curtain done, the real far-wall exit 3 m on
            if grid is None:
                return False
            n = self.bounds.outward(r[1], r[2])
            sw_ = max(gap_stretch(grid, r[1] + k * n[0], r[2] + k * n[1], n[0], n[1],
                                  band=0.05, seen=True, bounds=self.bounds)[2]
                      for k in (0.0, 0.05))
            return sw_ < 0.3
        for r in sorted(good, key=lambda r: (not far_wall(r), not wide(r), r)) + \
                sorted(other, key=lambda r: (not far_wall(r), seen_short(r), r)):
            # one goal per gap: 4x6 round 38 seed 401 sent the same one twice, 47 s each
            if not near_any(r[1:], [q[1:] for q in ranked], 0.6):
                ranked.append(r)
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or self.start_pose
        left = self.time_left()
        # in the final-cell mode a side wall never counts: 548 r227 E left "towards
        # (0.5,3.9)" at the start end with 8 s left, the final cell 7 m away
        if not good and other and not self.done_type('stairs') and \
                (left is None or left > 25.0 or self.final_mode()):
            # no plan through a seen gap and the stairs not crossed: the "other" ways are side
            # walls (the stairs sit before the real exit). 515 left east four times with the
            # stairs unseen and 122 s left (4x6b_boards round 157); caven 2026-11-12: no
            # heading out with no exit gap seen and the stairs unseen. Only the SLAM routes
            # through a seen gap below, then back to exploring.
            self.log(f'exit: {len(other)} way(s) out through no seen gap and the stairs not '
                     'crossed: not taking them')
            ranked = []
        routed = False
        if not good:
            # an exit Nav2 plans to without a seen gap is a gap in the costmap along the outer
            # wall more often than the way out (challenge course 0 walked into the start wall)
            # no Nav2 plan out (terrain cells on the way are blocked on its costmap): the
            # route on the SLAM map, crossing the cells on the way, nearest exit first
            routed = True
            routes_ = self.gap_routes(grid, robot)
            gx_ = getattr(self, 'gap_route_cross', {})
            kept_ = [xy for xy in routes_
                     if not side_by_tile((0.0, *gx_.get((round(xy[0], 2), round(xy[1], 2)),
                                                        xy)))]
            if kept_ and len(kept_) < len(routes_):
                # (the same side-wall-by-a-tile test as the Nav2 ways out above)
                self.log(f'exit: {len(routes_) - len(kept_)} SLAM route(s) out through a side '
                         'wall beside a tile left out')
                routes_ = kept_
            for x, y in routes_[:3]:
                self.log(f'exit: no Nav2 plan; taking the route on the SLAM map to ({x:.1f},'
                         f'{y:.1f})')
                tx, ty = x, y
                if self.final_mode():
                    # walk to the final cell's middle, not the gap point past it: 546 r227 D
                    # walked a route to (2.7,6.8) outside the outline and was still walking at
                    # 300 s from inside the final cell
                    cx_, cy_ = getattr(self, 'gap_route_cross', {}).get(
                        (round(x, 2), round(y, 2)), (x, y))
                    self.final_xy = self.final_target(cx_, cy_, *self.bounds.outward(cx_, cy_))
                    tx, ty = self.final_xy
                self.set_state('EXIT')
                self.route_walk(tx, ty, 'exit', max_legs=20, stop_if=self.past_line)
                if self.out_of_bounds():
                    return True
        for k, (_, x, y) in enumerate(ranked[:3]):
            ox, oy = self.bounds.outward(x, y)
            if grid is not None:
                sides = outward_sides(self.bounds, x, y)
                if len(sides) > 1:
                    # at a corner: out through the side with the wider seen opening. The
                    # nearest side sent the course "towards (5.2,4.2)", into the side wall,
                    # with the gap round the corner (4x6b_boards rounds 138-139)
                    # Wall-only widths still chose east at the course's corner: the floor past
                    # the side wall is unknown, so nothing closes it (r147). Seen-free first.
                    # Then the far wall (the way the dog started facing): the course left
                    # "towards (4.8,6.0)" along its top wall from the real corner gap (r166)
                    # 510 still left east from its north corner gap with both seen open past
                    # 0.6 m only on the east (r168): the far wall wins once 0.3 m of it is seen
                    sy = self.start_pose[2] if self.start_pose is not None else 0.0

                    def side_key(n):
                        seen = self.open_widths(grid, x, y, *n, seen=True, bounds=self.bounds)[0]
                        far = self.far_wall_only() and \
                            math.cos(sy) * n[0] + math.sin(sy) * n[1] > 0.7
                        return (far and seen >= 0.3, min(seen, 0.6), far,
                                self.open_widths(grid, x, y, *n, bounds=self.bounds)[0])
                    ox, oy = max(sides, key=side_key)
                x, y = gap_centre(grid, x, y, ox, oy)
                x, y = self.gap_from_wall_end(grid, x, y, ox, oy)
            # (not gap_off_border: with the map 0.5 m off the outline it moved 545 r295 D's
            # right gap point (2.1,6.1) a cell east, out of the final cell)
            tx, ty = x + 1.2 * ox, y + 1.2 * oy
            if self.final_mode():
                # the middle of the final cell, inside the gap: the run ends there
                tx, ty = self.final_target(x, y, ox, oy)
                self.final_xy = (tx, ty)
            self.decision('exit', f'({tx:.1f},{ty:.1f})', f'way out at ({x:.1f},{y:.1f})')
            self.log(f'exit: leaving at ({x:.1f},{y:.1f}) towards ({tx:.1f},{ty:.1f})')
            # the gap chosen: a straight walk out goes through it, not out the nearest side
            # (r191-192 548 chose (1.9,6.0) and walked east into the outer wall twice)
            self.exit_choice = (x, y, ox, oy)
            self.set_state('EXIT')
            # on the clock, the first goal gets at most 40% of what is left: Nav2 sat 69 s on
            # "starting point in lethal space" with the right gap seen and the SLAM route never
            # tried (4x6 rounds 33-34 seed 401)
            left = self.time_left()
            near = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if k == 0 and left is not None and left < 90.0 and near is not None and \
                    math.hypot(x - near[0], y - near[1]) < 2.0 and self.walk_out(grid) and \
                    self.out_of_bounds():
                # short on time with the gap close: straight out first. Nav2 took 20 s for the
                # last 1.2 m, the straight walk 17 s, and the dog crossed the line at 300 s
                # (4x6b round 78 seed 505, stairs and curtain done)
                return True
            t_go = timeout if left is None or k else min(timeout, max(20.0, 0.4 * left))
            def near_final(tx=tx, ty=ty):
                # in the final cell's middle: stop there, don't wait for Nav2 to settle (548
                # walked into the final cell and was still going 12 s on, r225)
                if not self.final_mode():
                    return None
                p = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                # 0.15 m: stopping 0.3 m short left 546 r236 D 0.2 m into the cell, under the
                # body-in-the-cell margin (0.3 m), with MISSION COMPLETE
                if p is not None and math.hypot(p[0] - tx, p[1] - ty) < 0.15:
                    return 'in the final cell'
                # anywhere in it with the clock nearly out: the stop needs its 2 s still
                # before 300 s. 552 r433 G b walked on in the final cell to time-up, no stop
                lt = self.time_left()
                if p is not None and lt is not None and lt < 12.0 and \
                        self.final_cell_at(p) is not None:
                    return 'in the final cell, time nearly up'
                return None
            if (self.goto(tx, ty, math.degrees(math.atan2(oy, ox)), timeout=t_go,
                          stop_if=near_final) or near_final()) and \
                    self.out_of_bounds():
                return True
            near = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if k == 0 and near is not None and math.hypot(x - near[0], y - near[1]) < 1.5 and \
                    self.walk_out(grid) and self.out_of_bounds():
                # the gap a step away and Nav2 stuck short of it: straight out before a SLAM
                # route that goes round (4x6b round 62 seed 508: 0.9 m from the gap, then two
                # routes over the cells behind it, 145 s and out of time)
                return True
            if k == 0 and not routed and grid is not None:
                # Nav2 planned through the gap but could not drive it (terrain cells on the
                # way): the route on the SLAM map, crossing them, before the same goal again.
                # 4x6 round 33 seed 401 sent the same exit goal 3 times, 45 s each, with the
                # right gap seen and 100 s on the clock
                routed = True
                robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
                routes = self.gap_routes(grid, robot)[:2]
                if self.final_mode():
                    # the gap chosen first: 543 r263 F left at (1.5,6.1), the right column,
                    # then routed east over blocks 31 and terrain 36 to another gap and ran
                    # out of time (the same on the laptop in r255, r258, r261 and r264)
                    routes = [(x, y)] + [g for g in routes if math.hypot(g[0] - x, g[1] - y) > 0.6]
                for gx, gy in routes[:2]:
                    self.log(f'exit: Nav2 did not get out; taking the route on the SLAM map to '
                             f'({gx:.1f},{gy:.1f})')
                    if self.final_mode():
                        cx_, cy_ = getattr(self, 'gap_route_cross', {}).get(
                            (round(gx, 2), round(gy, 2)), (gx, gy))
                        self.final_xy = self.final_target(cx_, cy_,
                                                          *self.bounds.outward(cx_, cy_))
                        gx, gy = self.final_xy
                    rt = grid_route(grid, robot[:2], (gx, gy))
                    if rt:
                        pts = [tuple(robot[:2])] + [tuple(p_) for p_ in rt]
                        rlen = sum(math.hypot(b_[0] - a_[0], b_[1] - a_[1])
                                   for a_, b_ in zip(pts, pts[1:]))
                        direct = math.hypot(gx - robot[0], gy - robot[1])
                        if rlen > 2.5 * direct + 1.0:
                            # a route round the cells behind: 547 r504 J b, stuck 0.6 m short
                            # of its gap with 43 s left, routed back over terrain_cell 23
                            # towards (2.6,3.0) and timed up 2 m from the exit
                            self.log(f'exit: the SLAM route to ({gx:.1f},{gy:.1f}) is '
                                     f'{rlen:.1f} m for {direct:.1f} m straight: not taking it')
                            continue
                    self.set_state('EXIT')
                    self.route_walk(gx, gy, 'exit', max_legs=20, stop_if=self.past_line)
                    if self.out_of_bounds():
                        return True
        if self.walk_out(grid) and self.out_of_bounds():
            return True
        self.get_logger().error('no plan to any open area outside the arena')
        return False

    def past_line(self, margin=0.25):
        """Quietly: outside the outline by margin (stops an exit route once out: 531 walked
        on round the outside of the course to the route's end, fresh check round 144)."""
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if self.final_mode() and self.final_cell_at(robot) is not None:
            return True
        return robot is not None and self.bounds is not None and \
            not self.bounds.inside(robot[0], robot[1], -margin)

    def out_of_bounds(self, margin=0.25):
        """Is the dog outside the arena outline (by margin)? An exit walk that "arrived" short of
        it is not out (3x6 round 16 seed 107: MISSION COMPLETE 0.2 m inside the line). 0.5 m
        was tried after one false "out" (4x6 round 41 seed 405) and kept a dog 0.3 m past the
        line walking about outside until the clock ran out (round 43 seed 404). 0.35 kept 512
        (4x6c round 115) 0.3 m past the line, stalled at a wall end, scored out but never done."""
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if robot is None or self.bounds is None:
            return True
        if self.final_mode() and self.final_cell_at(robot) is not None:
            return True
        out = not self.bounds.inside(robot[0], robot[1], -margin)
        if not out:
            self.log(f'exit: still inside the arena at ({robot[0]:.1f},{robot[1]:.1f})')
        return out

    def wait_map_covers_robot(self, margin=0.15, timeout=4.0):
        """Hold the first Nav2 goal until the SLAM map covers the dog (margin m): a goal
        sent with the dog off the edge of the young map made planner_server segfault on "Robot
        is out of bounds of the costmap", six times over 80 s (4x6b_boards round 162 seed 512)."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            r = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            m = self.map
            if r is not None and m is not None:
                i = m.info
                x0, y0 = i.origin.position.x, i.origin.position.y
                x1, y1 = x0 + i.width * i.resolution, y0 + i.height * i.resolution
                if x0 + margin <= r[0] <= x1 - margin and y0 + margin <= r[1] <= y1 - margin:
                    return True
            self.sleep(0.5)
        self.get_logger().warn(f'the SLAM map still does not reach {margin} m round the dog '
                               f'after {timeout:.0f} s: exploring anyway')
        return False

    def planned_gap_exit(self):
        """A Nav2 plan out through a seen gap, as the exit step judges it (not behind the
        start, not a slit). Re-checked at most every 10 s."""
        now = time.monotonic()
        c = getattr(self, '_planned_gap', None)
        if c is not None and now - c[0] < 10.0:
            return c[1]
        r = False
        if self.map is not None and self.bounds is not None:
            grid = Grid.from_msg(self.map)
            for x, y in self.exits[:8]:
                poses = self.plan_path(x, y)
                if poses is None or not crosses_through_gap(poses, self.bounds, grid):
                    continue
                cross = next(((px, py) for px, py in poses
                              if not self.bounds.inside(px, py, 0.0)), (x, y))
                if self.slit(grid, *cross):
                    continue
                r = True
                break
        self._planned_gap = (now, r)
        return r

    def exit_gap_seen(self):
        """A way out through an opening in the outline whose floor the LiDAR has seen.
        Re-checked at most every 2 s (it is asked from inside goal waits too)."""
        if self.map is None or self.bounds is None or not self.exits:
            return False
        now = time.monotonic()
        c = getattr(self, '_gap_seen', None)
        if c is not None and now - c[0] < 2.0:
            return c[1]
        ex = list(self.exits)
        r = bool(ex) and seen_exit_gap(Grid.from_msg(self.map), self.bounds, ex)
        self._gap_seen = (now, r)
        return r

    def recross_curtain(self, bounds, robot, state):
        """A dead end past the curtain: nothing reachable left on this side, but unexplored
        floor back on the side the dog came from. Go back through the curtain at once and take
        the other way at the junction, once, and never come back to the goals that failed
        here (caven 2026-11-12, 512: a minute and a half of dithering in the dead end after
        the curtain; "it might have to go thru curtain twice, but at least you now know to go
        the other direction"). True if it went back through."""
        if state.get('recrossed') or self.map is None:
            return False
        if getattr(self, 'recross_n', 0) >= 2 or self.final_cell_at(robot) is not None:
            # twice a run at most, and never from the final cell: G tr623 t2 went back through
            # the curtain 12 times from 223 to 644 s, each "in the final cell", 16 collisions
            return False
        if self.done_type('stairs'):
            # the stairs crossed too: the way out is ahead, past them, not back through the
            # curtain. 543 r236 C went back at 171 s with 130 s left and never got out
            return False
        c = next((o for o in (self.obstacles.obstacles if self.obstacles else [])
                  if o.type == 'curtain' and (o.crossed or o.id in state['crossed'])), None)
        if c is None:
            return False
        x, y, yaw = pose_xyyaw(c.entry_pose)
        ux, uy = math.cos(yaw), math.sin(yaw)
        if (robot[0] - x) * ux + (robot[1] - y) * uy < 0.3:
            return False                      # not past it
        if self.track_under(robot) is not None or self.raised():
            # not from a terrain cell: the curtain's flat gait on one fell (4x6b_boards round
            # 140 seed 516, "4 cm edge in gait flat_slow")
            return False
        grid = Grid.from_msg(self.map)
        dead = state.setdefault('dead_goals', [])
        back = [f.goal for f in find_frontiers(grid, self.get_parameter('frontier_clearance').value,
                                               self.get_parameter('frontier_min_size').value)
                if f.goal is not None and bounds.inside(*f.centroid, 0.1) and
                (f.goal[0] - x) * ux + (f.goal[1] - y) * uy < -0.5 and
                not near_any(f.goal, dead, 0.8)]
        if not back:
            return False
        cells_ = getattr(self, 'cells', None)
        left_ = self.time_left()
        if cells_ is not None and (left_ is None or left_ > 180.0):
            for n_ in sorted(getattr(self, 'cw_lead_cells', set())):
                (cx_, cy_), _ = cell_centre(cells_, n_)
                if (cx_ - x) * ux + (cy_ - y) * uy >= 0.5:
                    # a stairs lead on this side, the stairs still to do: not back through
                    # (3 min+ left). H tr756, K tr752, E tr748 t2: "stairs leads {(4, 1): ...}",
                    # then back through the curtain each time, onto the pipe tile behind it,
                    # frozen; the stairs were in (4, 1) all along
                    self.get_logger().info(
                        f'explore: dead end past curtain {c.id}? a stairs lead in {n_} on this '
                        'side: not back through it yet', throttle_duration_sec=20.0)
                    return False
        if time.monotonic() - getattr(self, 'recross_look_t', -1e9) < 20.0:
            # just looked at a blocked cell on this side: give the detector and the leads
            # time first. H tr764 t2 went back through 9 s after the look; the stairs were
            # remembered as "unknown? 13" one second later
            return False
        for h_id in getattr(self, 'hint_ids', ()):
            o_h = next((t for t in self.obstacles.obstacles if t.id == h_id), None) \
                if self.obstacles is not None else None
            if o_h is None:
                continue
            hx_, hy_ = pose_xyyaw(o_h.entry_pose)[:2]
            if (hx_ - x) * ux + (hy_ - y) * uy >= 0.5 and (left_ is None or left_ > 180.0):
                self.get_logger().info(
                    f'explore: dead end past curtain {c.id}? a remembered maybe-stairs '
                    f'{o_h.type} {o_h.id} on this side: not back through it yet',
                    throttle_duration_sec=20.0)
                return False
        looked_ = self.__dict__.setdefault('recross_looked', set())
        for n_ in sorted(getattr(self, 'cw_nav_failed', set())):
            if cells_ is None or n_ in looked_ or n_ in cells_.first:
                continue
            (cx_, cy_), _ = cell_centre(cells_, n_)
            if (cx_ - x) * ux + (cy_ - y) * uy < 0.5:
                continue
            # the stairs still to do and a cell on this side "blocked that way" (the stairs'
            # steps in the way, not yet typed): one look at it before going back. K tr668 t2:
            # (4, 1) blocked twice at 94 s, back through the curtain at 133 s, the stairs
            # there tracked only at 152 s
            looked_.add(n_)
            self.log(f'explore: dead end past curtain {c.id}? cell {n_} on this side was '
                     'blocked, the stairs still to do: a look at it first')
            self.face(cx_, cy_, min_deg=5.0, dwell=3.0, look=True)
            self.recross_look_t = time.monotonic()
            return False
        state['recrossed'] = True
        self.recross_n = getattr(self, 'recross_n', 0) + 1
        dead += list(state['no_plan']) + list(state['failed_goals'])
        self.log(f'explore: dead end past curtain {c.id}: {len(back)} frontiers back the way '
                 f'it came; going back through it')
        self.back_through_curtain(c, robot)
        state['no_plan'].clear()
        state['failed_goals'].clear()
        # no look round: it knows where it is going, the frontiers back here (caven
        # 2026-11-12). The explore loop picks the nearest of them next.
        return True

    def centre_in_gap(self, robot, ox, oy, gait):
        """In the final cell facing out: when the dog stands within 0.3 m of the gap's end on
        the map (or outside it), step sideways towards the middle of the open run first. 547
        r467 J b "stopped in the final cell at (2.5,5.7)", the scorer had it at (3.02,5.66),
        0.04 m short of the cell (pose 0.5 m off after a jump); 541 r467 D the same, 0.05 m
        short. The outline drifts with the map, so the run is read off the map ahead. Returns
        the new pose, or None if it did not move."""
        here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
        run = open_run_across(Grid.from_msg(self.map), here[0], here[1], ox, oy)
        if run is None or run[1] - run[0] < 0.7:
            return None
        mid = 0.5 * (run[0] + run[1])
        if run[0] + 0.3 <= 0.0 <= run[1] - 0.3 or abs(mid) > 0.7:
            return None
        tx, ty = -oy, ox
        d = mid
        gx, gy = here[0] + d * tx, here[1] + d * ty
        self.log(f'exit: {abs(d):.2f} m from the middle of the gap on the map (open '
                 f'{run[0]:+.2f}..{run[1]:+.2f}): stepping across to ({gx:.1f},{gy:.1f})')
        self.face(gx, gy, min_deg=10.0, dwell=0.2)
        self.walk_straight(abs(d), gait)
        self.face(gx + ox, gy + oy, min_deg=8.0, dwell=0.3)
        return lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)

    def last_stop_deeper(self, robot):
        """Stopping in a cell on the exit wall at time-up: still near the cell's inner edge
        (the exit wall 0.7 m+ ahead), a short straight walk towards it first, so the stop is
        well inside the cell. 552 r459 A stopped 5 cm short of the final cell's scoring line
        (0.3 m in) with 9 s left."""
        d = getattr(self, 'last_stop_dir', None)
        gait = self.get_parameter('explore_walk_gait').value
        if d is None or not gait or self.map is None or (self.time_left() or 0.0) < 6.0:
            return
        if self.track_under(robot) is not None or self.raised():
            return                      # no turning on terrain or a step
        yaw = math.atan2(d[1], d[0])
        cells = getattr(self, 'cells', None)
        c_ = cells.of(robot[0], robot[1]) if cells is not None else None
        if c_ is not None and (self.time_left() or 0.0) >= 10.0:
            # off to one side of the cell (along the exit wall): a short side walk to its
            # middle line first. K tr578 t2 sat in trial 2's final cell for 300 s, then the
            # time-up stop at (1.04,4.64), 2 cm past its side edge x 1.02: FAIL
            (mx, my), _ = cell_centre(cells, c_)
            lat = -math.sin(yaw) * (mx - robot[0]) + math.cos(yaw) * (my - robot[1])
            if abs(lat) > 0.25:
                side = yaw + (math.pi / 2 if lat > 0 else -math.pi / 2)
                go = min(abs(lat), 0.5)
                free_s = free_distance(Grid.from_msg(self.map), robot[0], robot[1], side,
                                       skip=0.2, max_range=go + 0.5, half_width=0.22)
                go = min(go, free_s - 0.35)
                if go >= 0.15:
                    self.log(f'exit: {abs(lat):.2f} m off the middle of cell {c_} along the '
                             f'exit wall: {go:.2f} m towards it before stopping')
                    self.face(robot[0] + math.cos(side), robot[1] + math.sin(side),
                              min_deg=10.0, dwell=0.0)
                    self.walk_straight(go, gait, ignore=None)
                    self.stop()
                    robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
        free = free_distance(Grid.from_msg(self.map), robot[0], robot[1], yaw,
                             skip=0.35, max_range=1.2, half_width=0.22)
        if free < 0.7:
            return
        walk = min(free - 0.4, 0.4)
        self.log(f'exit: the exit wall {free:.2f} m ahead: {walk:.2f} m further into the cell '
                 'before stopping')
        self.face(robot[0] + math.cos(yaw), robot[1] + math.sin(yaw), min_deg=10.0, dwell=0.0)
        self.walk_straight(walk, gait, ignore=None)
        self.stop()

    def curtain_bounce(self, c, before_seen):
        """Just through the curtain into cells already explored (caven 2026-11-14: then turn
        round and go back through it, and carry on from that side). True if it went back."""
        p = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        cells = getattr(self, 'cells', None)
        if p is None or cells is None:
            return False
        now = cells.of(p[0], p[1])
        if now is None or now not in before_seen:
            return False
        # and the cell past the curtain's own: a curtain hangs in the middle of its cell, so
        # just through it the dog can still be in that cell. 540 r456 E crossed the curtain
        # cell earlier as "terrain_cell 2" and backed out, then the real crossing ended in
        # (2,3), "explored already", and it went back to the start side with (3,3) unseen
        far = cells.of(*self.far_side(c, 1.2))
        if far is not None and far != now and far not in before_seen:
            return False
        self.log(f'explore: through curtain {c.id} into cell {now}, explored already: '
                 'turning round and back through it')
        self.back_through_curtain(c, p)
        self.clear_global_costmap()
        return True

    def back_through_curtain(self, c, robot):
        """From the far side of crossed curtain c, line up behind it and walk back through."""
        x, y, yaw = pose_xyyaw(c.entry_pose)
        ux, uy = math.cos(yaw), math.sin(yaw)
        depth = 0.2
        back_d = depth + 0.75
        t = self.tile_by_point(x + 0.6 * ux, y + 0.6 * uy, margin=0.1) if BOX_TILES else None
        if t is not None:
            # a tile right behind the curtain (rule 13): line up on the floor beyond the tile
            # and go back over tile and cloth in one committed walk, not a Nav2 leg up onto the
            # tile. E tr393 t2: the leg to the line-up spot stepped onto the pipe tile's edge,
            # tilt 12, "no walk back from here", frozen at (2.55,4.2) to the end
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            dx, dy = math.cos(tyaw), math.sin(tyaw)
            a0 = (tx - x) * ux + (ty - y) * uy
            a1 = a0 + max(t.depth, 0.3) * (dx * ux + dy * uy)
            back_d = max(back_d, max(a0, a1) + 0.40)
            self.log(f'explore: back through curtain {c.id}: tile {t.id} behind it, lining up '
                     f'{back_d:.2f} m out, beyond the tile')
        sx, sy = x + back_d * ux, y + back_d * uy
        self.log(f'explore: back through curtain {c.id} from ({sx:.1f},{sy:.1f})')
        self.set_state('EXPLORE:RECROSS:curtain')
        if math.hypot(sx - robot[0], sy - robot[1]) > 0.3 and \
                not self.goto(sx, sy, math.degrees(yaw + math.pi), timeout=30.0):
            self.route_walk(sx, sy, 'curtain', max_legs=6, tol=0.3)
        p0_ = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if BOX_TILES and t is not None and p0_ is not None and \
                math.hypot(sx - p0_[0], sy - p0_[1]) > 0.45:
            # the line-up beyond the tile never reached: the walk back would start on or by
            # the tile, not from the floor beyond it. K tr533 t2: "the leg to (2.6,4.2) runs
            # past an edge it pitched up on: not walking it", then the 2.25 m walk back from
            # there climbed the pipe tile to tilt 27, frozen to the end
            self.log(f'explore: back through curtain {c.id}: line-up spot ({sx:.1f},{sy:.1f}) '
                     f'not reached ({math.hypot(sx - p0_[0], sy - p0_[1]):.2f} m off): no walk '
                     'back from here')
            return False
        self.face(x, y, min_deg=5.0, dwell=0.5, force=True)
        p = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if p is None:
            return True
        e_b = math.atan2(y - p[1], x - p[0]) - p[2]
        e_b = abs(math.atan2(math.sin(e_b), math.cos(e_b)))
        if BOX_TILES and (self.leaning_steep(10.0) or e_b > math.radians(20.0)):
            # leaning 10+ deg after the turn (a foot on a tile), or the turn refused: no 1-2 m
            # blind walk from there. G tr381 t2: at tilt 11.8 after "30 deg steps", the walk
            # back through curtain 1 went to tilt 28 / roll 25 into a wall, frozen to the end
            self.log(f'explore: back through curtain {c.id}: leaning 10+ deg or '
                     f'{math.degrees(e_b):.0f} deg off it: no walk back from here')
            return False
        # H-Step always: the cell on the far side is often terrain, and the flat gait fell
        # off its 5 cm edge both from a platform (fresh round 165 seed 557) and from the floor
        # (r185 542, 0.03 m into the walk back)
        gait = 'rug_h_step'
        dist = (p[0] - x) * ux + (p[1] - y) * uy + 0.75
        if BOX_TILES:
            # the box gait under box tiles: the real curtain sits on or beside a tile (D tr191
            # t2: back through curtain 1 over the pipe tile in H-Step, "FALL: 18 cm edge in
            # gait rug_h_step (limit 16 cm)")
            went = self.walk_straight(dist, 'rug_general', ignore={c.id}, speed=STEPUP_SPEED,
                                      stall_s=12.0) or 0.0
        else:
            went = self.walk_straight(dist, gait, ignore={c.id}) or 0.0
        self.log(f'explore: back through curtain {c.id}: walked {went:.2f} of {dist:.2f} m')
        self.clear_global_costmap()
        return True

    @staticmethod
    def open_widths(grid, x, y, ox, oy, seen=False, bounds=None):
        """(narrowest, all) open widths along the outline through (x, y), outward (ox, oy),
        from 0.2 m in to 0.3 m out; only wall cells close it. At a corner the side to leave
        by: the nearest-side rule and then the widest seen run both sent the course "towards
        (5.0,6.0)" along the top wall from the gap's corner (rounds 136-146; it got out
        anyway)."""
        ws = [gap_stretch(grid, x + k * ox, y + k * oy, ox, oy, band=0.05, seen=seen,
                          bounds=bounds)[2]
              for k in (-0.2, -0.1, 0.0, 0.1, 0.2, 0.3)]
        return min(ws), ws

    def slit(self, grid, x, y, min_w=0.4):
        """The outline at (x, y) is open (no wall cell) for less than min_w along it: floor beyond a
        wall seen through a joint or a slot in the boards (fans of free cells on the SLAM map
        past the side walls), not the exit (4x6b_boards rounds 138-140: side-wall exits on most
        seeds, 511 "15 ways out through a seen gap" at the west wall). Only the outline cells
        themselves count (band 0.1 m): with 0.3 m a room panel beside the real 1 m gap made it
        "open for only 0.35 m" (518, round 140)."""
        if grid is None:
            return False
        ox, oy = self.bounds.outward(x, y)
        # at several steps out: the bounds sit a little off the real wall line, and on the
        # floor in front of it the run is wide (516, round 141: the west wall a "seen gap").
        # Through the real gap it is open all the way.
        # Unknown cells don't close it, only walls do: the real gap seen at a slant from the
        # stairs top had its far floor unseen and was rejected 42 times (518, round 142)
        w, ws = self.open_widths(grid, x, y, ox, oy, bounds=self.bounds)
        self.get_logger().info(f'exit: outline at ({x:.2f},{y:.2f}) out ({ox:.1f},{oy:.1f}): '
                               f'open {[round(v, 2) for v in ws]}', throttle_duration_sec=3.0)
        if w < min_w:
            # throttled: r330 A 549 printed this 232 times in 11 s
            self.get_logger().info(f'exit: the way out at ({x:.1f},{y:.1f}) is open for only '
                                   f'{w:.2f} m: a gap between wall boards, not the exit',
                                   throttle_duration_sec=3.0)
            return True
        # open for more than a cell all the way across: the exit is one cell wide, and the real
        # gaps read 0.75-1.0 m at their narrowest; a stretch of outer wall missing from the map
        # read 1.7-2.4 m (course east wall r149, 514 r146, 511 r147, 518 r146)
        # Around the wall line itself (0.1 m either side): the course's east wall read
        # [3.05 x4, 2.55, 1.5] and slipped under 1.5 by its far-out reading (r154)
        # The last-resort fallback lets this one through only at the very end: on its second
        # pass 4 s after 33 "wall missing" rejections the course left east through its side
        # wall (4x6b_boards round 159)
        # Not just because the stairs are crossed: that sent the course east through its side
        # wall again (round 162); exploring on finds the real gap (518, round 161, reached the
        # final cell that way)
        left = self.time_left()
        # The far wall (facing the way the dog started) with the stairs crossed is let through:
        # the exit is at the far end and a map jump during the curtain widened the real gap
        # there to 1.8-2.0 m, refused 300-380 times (course r164, 543 r165, 518 r161/r163). Side
        # walls stay refused (the course's east wall, r159/r162/r163).
        # (only with exit_far_wall on: with the exit anywhere, a gap that wide is let through
        # only under a minute left)
        far = False
        if self.start_pose is not None and self.far_wall_only():
            far = math.cos(self.start_pose[2]) * ox + math.sin(self.start_pose[2]) * oy > 0.7
        # (or under a minute left: 540 r265 A refused its real final cell at 37 s left, the
        # far-wall gap read 1.75 m, the stairs never found, and ended with no final cell)
        # exit on any wall (far wall off): with the stairs and the curtain done and under 90 s
        # left, a gap up to 2.5 m (the exit's cell edge and a missing stretch beside it) goes
        # through too. t3 D n_619 (d11c976): stairs done at 103 s, its real far-wall gap read
        # 1.9 m and was refused from 68 s left to 25 s, out of time one cell short (x_604 too)
        late = not self.far_wall_only() and self.done_type('stairs') and \
            self.done_curtain() and left is not None and left < 90.0 and min(ws[1:4]) <= 2.5
        # 1.6 with both must-dos done: E tr197 t2's real 1.02 m gap read "open for 1.40 m" (thin
        # post boards unseen) and was refused twice; two cells would read 2.04 m
        wide_max = 1.6 if self.done_type('stairs') and self.done_curtain() else 1.4
        if min(ws[1:4]) > wide_max and not late and \
                not (far and (self.done_type('stairs') or (left is not None and left < 60.0))) and \
                not (getattr(self, 'unseen_exit_ok', False) and left is not None and left < 30.0):
            self.unseen_rejected = getattr(self, 'unseen_rejected', 0) + 1
            # throttled: 241 of these in 2 s (548 r233 F)
            self.get_logger().info(
                f'exit: the way out at ({x:.1f},{y:.1f}) is open for {min(ws[1:4]):.2f} m even '
                'at its narrowest: wall missing from the map, not the one-cell exit',
                throttle_duration_sec=2.0)
            return True
        # open only because the wall there was never seen: 511 left "towards (5.2,0.0)" through
        # its SE, S and SW walls, read 2-3 m open with no wall cell (4x6b_boards round 147).
        # The real gap's outline is seen floor (the course base edge).
        sw = max(gap_stretch(grid, x + k * ox, y + k * oy, ox, oy, band=0.05, seen=True,
                             bounds=self.bounds)[2]
                 for k in (0.0, 0.05))
        # the far wall with the stairs crossed (or under a minute left) goes through at once:
        # 546 r560 D had its real far-wall gap refused 3 times as "never seen" with 83 s left
        # and stopped on the exit wall; "never seen" cost 30-60 s in 3 of 4 546 passes in set
        # 42, and 540 r558 E twice. The side walls keep the rule (511, round 147).
        # (nor a one-cell-wide opening with both must-dos done, on any wall: A tr203 t1 rerun's
        # real trial-1 gap (0.8,5.1) read open [0.95, 1.0, 1.0, 1.0] and was refused "never
        # seen" to time-up; the false side-wall areas read 1.5-3 m)
        one_cell = self.done_type('stairs') and self.done_curtain() and \
            0.7 <= min(ws[1:4]) <= 1.2
        if sw < 0.3 and not getattr(self, 'unseen_exit_ok', False) and not one_cell and \
                not (far and (self.done_type('stairs') or (left is not None and left < 60.0))):
            self.unseen_rejected = getattr(self, 'unseen_rejected', 0) + 1
            self.get_logger().info(
                f'exit: the way out at ({x:.1f},{y:.1f}) is open only where the wall was '
                f'never seen ({sw:.2f} m seen floor): not the exit yet', throttle_duration_sec=2.0)
            return True
        return False

    def gap_routes(self, grid, robot):
        """Exits whose route on the SLAM map leaves the arena through a gap the LiDAR has seen
        free, shortest route first. The others go out over a wall or through one it never saw
        (challenge round 4: three runs set off for open floor past the side wall, x < 0, and
        stuck on a cell turning towards it)."""
        if grid is None:
            return []
        out = []
        for x, y in self.exits:
            route = grid_route(grid, robot[:2], (x, y))
            if not route:
                continue
            pts, length, prev = [], 0.0, robot[:2]
            for wx, wy in route:
                seg = math.hypot(wx - prev[0], wy - prev[1])
                n = max(1, int(seg / 0.05))
                pts += [(prev[0] + (wx - prev[0]) * k / n, prev[1] + (wy - prev[1]) * k / n)
                        for k in range(1, n + 1)]
                length += seg
                prev = (wx, wy)
            cross = next(((px, py) for px, py in pts if not self.bounds.inside(px, py)), None)
            if cross:
                # where the route leaves the outline: the final cell is next to that, not to
                # the open area past it (J real_707r11: the route to (0.5,5.7) left through
                # the real gap at x 1.0-2.0, and the final cell was taken by (0.5,5.7))
                self.__dict__.setdefault('gap_route_cross', {})[(round(x, 2), round(y, 2))] = \
                    cross
            if cross and self.slit(grid, *cross):
                continue
            if crosses_through_gap(pts, self.bounds, grid):
                out.append((0, length, x, y))
                continue
            share = gap_share(pts, self.bounds, grid)
            if share is not None and not share[1] and share[0] >= 0.5:
                # mostly seen free and no wall where it leaves: the real exit seen at a
                # glance from far off (round 7 seeds 8, 9: every route out rejected)
                out.append((1, length, x, y))
                self.log(f'exit: the SLAM route to ({x:.1f},{y:.1f}) leaves through a gap '
                         f'{share[0]:.0%} seen free')
            else:
                self.log(f'exit: the SLAM route to ({x:.1f},{y:.1f}) leaves through no seen gap')
        # far wall first (the way the dog started facing): 548 r240 E tried three routes
        # out the side and back by the start before its far-wall exit
        sy = self.start_pose[2] if self.start_pose is not None else 0.0

        def side(x, y):
            n = self.bounds.outward(x, y)
            return not self.exit_side_ok(n[0], n[1], x, y)
        # the stairs not crossed: the far wall only (547 r246 F took a route out the west
        # side wall with the stairs unseen)
        # stairs crossed too (542 r255 B left by the west wall after its stairs)
        return [(x, y) for _, _, _, x, y in sorted((side(x, y), k, L, x, y)
                                                   for k, L, x, y in out
                                                   if not side(x, y))]

    def edge_tracks(self, margin=0.4):
        """Ids of tracks at the arena outline: the course base's own edge where the exit gap
        steps down to the hall floor reads as a course_step (3x6 round 13 seed 100 stopped
        in the exit gap in front of one, every try)."""
        if self.obstacles is None or self.bounds is None:
            return set()
        return {o.id for o in self.obstacles.obstacles
                if not self.bounds.inside(o.entry_pose.position.x, o.entry_pose.position.y,
                                          margin)}

    def walk_out(self, grid):
        """No Nav2 way out: walk straight out through the nearest seen gap whose line is
        clear on the SLAM map (Gazebo, tight grid round 7: every cell crossed, the exit 1.3 m
        ahead, no plan through it)."""
        gait = self.get_parameter('explore_walk_gait').value
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        if not gait or grid is None or robot is None:
            return False
        # not again from where one stalled: the exit retries walked into the same wall 4 times
        # (4x6 round 38 seed 402, 7 collisions)
        # (for 90 s: A tr203 t1 rerun had the real trial-1 gap (0.8,5.1) refused "stalled here
        # before" to time-up, the stall from a tilted start 60 s earlier)
        stalled = [q for q in getattr(self, 'walk_out_stalled', [])
                   if len(q) < 3 or time.monotonic() - q[2] < 90.0]
        self.walk_out_stalled = stalled
        if near_any(robot[:2], [q[:2] for q in stalled], 0.5):
            self.log('exit: a walk out stalled here before: not again')
            return False
        targets = []
        choice = getattr(self, 'exit_choice', None)
        # booklet v5: into the middle of the final cell, not out past the line
        cell = self.cells.cell if getattr(self, 'cells', None) is not None else 1.0
        beyond = -0.5 * cell if self.final_mode() else 1.0
        # straight out through the nearest side first: the line to an exit point at an angle
        # clipped the wall end of the gap (tight grid round 8). With a gap chosen, only when
        # that side's crossing point is at the gap: otherwise it walks into the outer wall
        # (r191-192 548). Then the chosen gap itself.
        ox, oy = self.bounds.outward(robot[0], robot[1])
        near_final = None
        for k in range(1, 20):
            if not self.bounds.inside(robot[0] + 0.25 * k * ox, robot[1] + 0.25 * k * oy):
                px, py = robot[0] + 0.25 * k * ox, robot[1] + 0.25 * k * oy
                # with no gap chosen, only once a gap has been seen at all: 546 walked west
                # into the outer wall with 0 seen gaps (r201)
                # nor with a gap "seen" but no way out through it chosen: 548 walked east into
                # a wall missing from the map, 0 ways out through a seen gap (r208)
                # no gap chosen (every way out "no plan") but the far wall right here is open
                # the width of a real gap (0.75-1.0 m read; a wall missing from the map reads
                # 1.7-2.4): A tr149 t2, down the stairs into the exit cell at (0.9,4.5), the gap
                # 0.6 m north open [2.25 x3, 1.05, 0.95, 0.95], 29 open areas "no plan", the
                # SLAM legs clipping the gap's wall end; out only at t714 with 13 wall hits
                near_gap = choice is None and self.exit_side_ok(ox, oy, px, py) and \
                    0.7 <= self.open_widths(grid, px, py, ox, oy, seen=True,
                                            bounds=self.bounds)[0] <= 1.4
                tries_ = [q for q in getattr(self, 'near_gap_tries', [])
                          if math.hypot(q[0] - robot[0], q[1] - robot[1]) < 0.5]
                if near_gap and len(tries_) >= 2:
                    # twice from here already and still inside: the "gap" is a wall the map
                    # lacks. D tr204 t1: the west wall at (-0.2,3.7) "open a gap wide" 8 times
                    # from (0.5,3.7), every walk blocked or refused, the real exit north
                    # unvisited, time up there
                    self.log(f'exit: the outer wall straight out at ({px:.1f},{py:.1f}) read '
                             'open, but 2 walks out from here got nowhere: not again')
                    near_gap = False
                if near_gap:
                    self.near_gap_tries = getattr(self, 'near_gap_tries', []) + \
                        [(robot[0], robot[1])]
                    self.log(f'exit: the outer wall straight out at ({px:.1f},{py:.1f}) is open '
                             'a gap wide: walking out that way')
                    if self.final_mode():
                        # its final cell, not the one a far route's gap point gave: A tr160 t2
                        # stood in the exit cell (0.6,4.5) by the gap, final_xy (1.5,4.8) on the
                        # stairs next door from a route out at (1.3,5.7), 7 "could not turn
                        # towards (1.5,4.8)", time up there
                        near_final = self.final_target(px, py, ox, oy)
                if near_gap or (choice is not None and
                                math.hypot(px - choice[0], py - choice[1]) < 0.6):
                    if 0.25 * k + beyond > 0.2:
                        targets.append((robot[0] + (0.25 * k + beyond) * ox,
                                        robot[1] + (0.25 * k + beyond) * oy))
                break
        if self.final_mode():
            # only the final cell's middle (the nearest-side walk can be the wrong cell)
            targets = []
            if near_final is not None:
                self.final_xy = near_final
                if self.final_cell_at(robot) is not None:
                    self.log(f'exit: already in the final cell by the gap at '
                             f'({robot[0]:.2f},{robot[1]:.2f})')
                    return True
            if getattr(self, 'final_xy', None) is not None:
                targets.append(self.final_xy)
        elif choice is not None:
            targets.append((choice[0] + beyond * choice[2], choice[1] + beyond * choice[3]))
        # far wall first, then nearest: 548 r242 F walked at the east wall towards (4.1,4.2)
        # with the exit north
        sy0 = self.start_pose[2] if self.start_pose is not None else 0.0

        def side(e):
            n = self.bounds.outward(e[0], e[1])
            return not self.exit_side_ok(n[0], n[1], e[0], e[1])
        others = sorted(list(self.exits),
                        key=lambda e: (side(e), math.hypot(e[0] - robot[0],
                                                                       e[1] - robot[1])))
        # only through the far wall: 541 r266 F walked out east "by a side wall" with 26 s
        # left, the exit north (the exit step keeps to the far wall since 136a115)
        others = [e for e in others if not side(e)]
        # none of the open areas either with no gap seen: they're walls missing from the map,
        # and 548 walked 1.25 m east into one, pinned for 95 s (r207)
        for x, y in others[:0 if choice or not self.exit_gap_seen() else 5]:
            ox, oy = self.bounds.outward(x, y)
            targets.append((x + beyond * ox, y + beyond * oy))
        for tx, ty in targets:
            d = math.hypot(tx - robot[0], ty - robot[1])
            yaw = math.atan2(ty - robot[1], tx - robot[0])
            free = free_distance(grid, robot[0], robot[1], yaw, skip=0.35, max_range=d + 0.5,
                                 half_width=0.22)
            if free < d:
                self.get_logger().info(f'exit: straight out to ({tx:.1f},{ty:.1f}) blocked '
                                       f'{free:.2f} of {d:.2f} m on the map',
                                       throttle_duration_sec=3.0)
                continue
            if d > 3.0 or (self.final_mode() and not self.bounds.inside(tx, ty)):
                # a final cell outside the course or across it is a map gone wrong: 540 r521 E
                # walked "6.85 m straight out towards (-0.6,6.6)" after a 0.52 m jump, west
                # through the side wall, and time ran out
                continue
            over_ = self.stairs_on_leg(robot, yaw, d) if BOX_TILES else None
            if over_ is not None:
                # never back over the stairs (569d967), the straight fallback too. G tr424 t2:
                # "leg runs over stairs 22: not walking it" x3, then "walking 1.85 m straight
                # out" went back over them, tilt 27.5, a collision
                self.log(f'exit: straight out to ({tx:.1f},{ty:.1f}) runs over {over_.type} '
                         f'{over_.id}: not walking it')
                continue
            pe_x = self.pitch_edge_on_leg(robot, yaw, d) if BOX_TILES else None
            if pe_x is not None:
                # past an edge it pitched up on (maybe the untracked stairs): H tr1609 t2, the
                # plan step refused it, then "walking 2.00 m straight out" went up the stairs
                self.log(f'exit: straight out to ({tx:.1f},{ty:.1f}) runs past an edge it '
                         f'pitched up on at ({pe_x[0]:.2f},{pe_x[1]:.2f}): not walking it')
                continue
            self.log(f'exit: no Nav2 way out; walking {d:.2f} m straight out towards '
                     f'({tx:.1f},{ty:.1f}) in {gait}')
            self.set_state('EXIT:WALK')
            if self.face_to_walk(tx, ty, 5.0, 1.0, force=True) is None:
                # not facing it: the walk would go along whatever heading the dog has. A tr82
                # t2: "walking 0.28 m straight out towards (0.5,4.8)" (north) went west into
                # the outer wall, the turn having been refused
                self.log(f'exit: could not turn towards ({tx:.1f},{ty:.1f}): no straight walk')
                here = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
                cm_ = getattr(self, 'cells', None)
                fxy_ = getattr(self, 'final_xy', None)
                if self.final_mode() and cm_ is not None and fxy_ is not None and \
                        cm_.of(here[0], here[1]) is not None and \
                        cm_.of(here[0], here[1]) == cm_.of(*fxy_):
                    # in the final cell already, off its middle, facing roughly along it: walk
                    # on as it faces, no turn. A tr200 t2 stood at (0.9,4.6) in the final cell
                    # facing west off the stairs, every turn to (0.5,4.8) refused, and walked
                    # the exit-wall row for 170 s
                    hd = math.atan2(fxy_[1] - here[1], fxy_[0] - here[0]) - here[2]
                    hd = math.atan2(math.sin(hd), math.cos(hd))
                    along = math.hypot(fxy_[0] - here[0], fxy_[1] - here[1]) * math.cos(hd)
                    fr = free_distance(grid, here[0], here[1], here[2], skip=0.35,
                                       max_range=1.2, half_width=0.22)
                    w_ = min(along, fr - self.config.robot_length / 2 - 0.1)
                    if abs(hd) < math.radians(60.0) and w_ > 0.1:
                        self.log(f'exit: in the final cell facing {math.degrees(hd):.0f} deg off '
                                 f'its middle: {w_:.2f} m on as it faces')
                        self.walk_straight(w_, gait, ignore=self.edge_tracks())
                        now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                        if now is not None and self.final_cell_at(now) is not None:
                            return True
                continue
            self.walk_straight(d, gait, ignore=self.edge_tracks())
            now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            # a stall is never out, whatever the pose says: 548 stalled 0.07 m into a walk
            # against the outer wall, read outside on a drifted pose and logged MISSION
            # COMPLETE inside with 56 s left (r194)
            if now is not None and math.hypot(now[0] - robot[0], now[1] - robot[1]) < 0.3:
                self.walk_out_stalled = stalled + [(robot[0], robot[1], time.monotonic())]
                return False
            if now is not None and (not self.bounds.inside(now[0], now[1], 0.0) or
                                    self.final_cell_at(now) is not None):
                return True
        if choice is not None and robot is not None:
            # no straight line out: two legs, to a spot 0.6 m inside the chosen gap, then
            # square out through it. 540 stood 0.8 m from its right gap with both must-dos
            # done and 33 s left, the line to it clipping the wall end (r196)
            cx, cy, ox, oy = choice
            lx, ly = cx - 0.6 * ox, cy - 0.6 * oy
            if self.final_mode() and getattr(self, 'final_xy', None) is not None:
                lx, ly = self.final_xy
            d1 = math.hypot(lx - robot[0], ly - robot[1])
            if 0.2 < d1 < 2.5:
                y1 = math.atan2(ly - robot[1], lx - robot[0])
                f1 = free_distance(grid, robot[0], robot[1], y1, skip=0.35,
                                   max_range=d1 + 0.3, half_width=0.22)
                f2 = free_distance(grid, lx, ly, math.atan2(oy, ox), skip=0.0,
                                   max_range=1.7, half_width=0.22)
                st1 = self.stairs_on_leg(robot, y1, d1) if BOX_TILES else None
                st2 = self.stairs_on_leg((lx, ly, 0.0), math.atan2(oy, ox), 1.6) \
                    if BOX_TILES and st1 is None else None
                if st1 is not None or st2 is not None:
                    t_ = st1 or st2
                    self.log(f'exit: the two legs out via ({lx:.1f},{ly:.1f}) run over '
                             f'{t_.type} {t_.id} (the stairs): not walking them')
                    f1 = -1.0
                if f1 >= d1 and f2 >= 1.6:
                    self.log(f'exit: no straight line out; {d1:.2f} m to ({lx:.1f},{ly:.1f}) '
                             f'in front of the gap, then 1.6 m out in {gait}')
                    self.set_state('EXIT:WALK')
                    self.face(lx, ly, min_deg=5.0, dwell=1.0)
                    self.walk_straight(d1, gait, ignore=self.edge_tracks())
                    self.face(lx + ox, ly + oy, min_deg=5.0, dwell=1.0)
                    if not self.final_mode():
                        self.walk_straight(1.6, gait, ignore=self.edge_tracks())
                    now = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                    if now is not None and math.hypot(now[0] - robot[0],
                                                      now[1] - robot[1]) < 0.3:
                        self.walk_out_stalled = stalled + [(robot[0], robot[1], time.monotonic())]
                        return False
                    if now is not None and (not self.bounds.inside(now[0], now[1], 0.0) or
                                            self.final_cell_at(now) is not None):
                        return True
        return False

    def run_step(self, kind, arg):
        if kind == 'explore':
            return self.do_explore(arg)
        if kind == 'exit':
            return self.do_exit(arg)
        if kind == 'goto':
            return self.do_goto(arg)
        if kind == 'cross':
            return self.do_cross(arg)
        if kind == 'wait':
            self.sleep(float(arg))
            return True
        if kind == 'gait':
            if BOX_TILES and arg == 'rug_h_step':
                # under LITE3_BOX_TILES the walking gait is the step-up gait (rugged General):
                # mission_auto.yaml's "gait: rug_h_step" walked real seed 701 onto a box edge in
                # H-Step at 43 s (20 cm edge, limit 16)
                arg = step_up_gait(arg, BOX_STEP, 'terrain')
                self.log(f'gait step: {arg} under LITE3_BOX_TILES (not rug_h_step)')
            cmds.wait_for_subscriber(self.simple_pub, 5.0, self.get_logger(), self)
            self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, self.config.gaits[arg]))
            self.last_gait_code = self.config.gaits[arg]
            time.sleep(1.5)
            return True
        if kind == 'auto_mode':
            cmds.wait_for_subscriber(self.simple_pub, 5.0, self.get_logger(), self)
            self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, cmds.AUTO_MODE))
            time.sleep(1.0)
            return True
        self.get_logger().error(f'unknown step {kind}')
        return False

    def step_options(self, kind, arg):
        opts = arg if isinstance(arg, dict) else {}
        default_retries = {'goto': self.goto_retries, 'cross': self.cross_retries}.get(kind, 0)
        return int(opts.get('retries', default_retries)), opts.get('on_fail', self.on_fail)

    # ---------------------------------------------------------------- operator
    def wait_for_release(self, label):
        """Paused by the operator. Returns the command they handed back with."""
        self.set_state(f'PAUSED:{label}')
        self.get_logger().warn(f'{label}: paused for manual override')
        while self.override.engaged and rclpy.ok():
            time.sleep(0.05)
        released = time.monotonic()
        cmd = None
        while cmd is None and time.monotonic() - released < self.release_command_wait:
            cmd = self.override.command_since(released - 2.0)
            time.sleep(0.05)
        cmd = cmd or 'retry'
        self.log(f'{label}: operator handed back control: {cmd}')
        return cmd

    def wait_for_operator(self, label):
        """A step failed and its retries are used up. Wait for retry / skip / abort."""
        self.set_state(f'WAITING_OPERATOR:{label}')
        self.get_logger().error(
            f'{label} failed. Waiting for the operator: teleop r = retry, n = skip, '
            f'k = abort (or: ros2 topic pub --once /mission/command std_msgs/String '
            f'"{{data: retry}}")')
        start = time.monotonic()
        while rclpy.ok():
            if self.override.engaged:
                return self.wait_for_release(label)
            cmd = self.override.command_since(start)
            if cmd:
                self.log(f'{label}: operator says {cmd}')
                return cmd
            if self.operator_timeout and time.monotonic() - start > self.operator_timeout:
                self.get_logger().error(f'{label}: no answer from the operator, skipping')
                return 'skip'
            self.stop()
            time.sleep(0.1)
        return 'abort'

    def run_with_recovery(self, i, kind, arg):
        """Run one step with retries, manual override and on_fail. Returns True to go on."""
        label = f'step {i + 1} ({kind})'
        retries, on_fail = self.step_options(kind, arg)
        failures = 0
        crashes = 0
        while rclpy.ok():
            try:
                if self.override.engaged:
                    raise Paused()
                self.set_state(f'STEP:{i + 1}/{len(self.steps)}:{kind}')
                if self.run_step(kind, arg):
                    return True
                failures += 1
                if failures <= retries:
                    self.get_logger().warn(f'{label} failed, retry {failures}/{retries}')
                    self.sleep(1.0)
                    continue
                if on_fail == 'skip':
                    self.get_logger().error(f'{label} failed, skipping it (on_fail: skip)')
                    self.skipped.append(i + 1)
                    return True
                if on_fail == 'stop':
                    return False
                cmd = self.wait_for_operator(label)
            except Paused:
                self.stop()
                cmd = self.wait_for_release(label)
            except NeedsOperator as e:
                # never retry or skip on our own from part-way up an obstacle
                self.get_logger().error(f'{label}: {e}')
                cmd = self.wait_for_operator(label)
            except Exception as e:      # noqa: BLE001 - a bug in the step, not a failure
                # Without this a bug anywhere in a step (KeyError, NameError, None from a TF
                # lookup ...) ended the worker thread: the node lived on, published nothing
                # and the dog stood still (or walked on to its last Nav2 goal) until time-up.
                # It happened in sims r22, r217, r334, r354, r427. Run the step again from
                # where the dog is, a few times, then treat it as a failed step
                crashes += 1
                self.stop()
                self.get_logger().error(f'{label} crashed ({crashes}): {e!r}\n'
                                        + traceback.format_exc())
                self.set_state(f'ERROR:{label}')
                if crashes <= self.crash_retries:
                    self.sleep(1.0)
                    continue
                crashes = 0
                if on_fail == 'skip':
                    self.skipped.append(i + 1)
                    return True
                if on_fail == 'stop':
                    return False
                cmd = self.wait_for_operator(label)
            if cmd == 'skip':
                self.log(f'{label} skipped by the operator')
                self.skipped.append(i + 1)
                return True
            if cmd == 'abort':
                return False
            if cmd == 'finish':
                self.finish_requested = True
                self.last_stop_check()          # raises LastStop: the final stop here
            failures = 0          # retry: a fresh set of retries
        return False

    def clear_global_costmap(self):
        """Best effort: ghost obstacles drawn from tilted clouds on a cell can box the dog in.
        Real obstacles come back from the next clouds."""
        try:
            from nav2_msgs.srv import ClearEntireCostmap
        except ImportError:
            return
        if not hasattr(self, '_clear_global'):
            self._clear_global = self.create_client(
                ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap',
                callback_group=ReentrantCallbackGroup())
        if not self._clear_global.service_is_ready():
            return
        fut = self._clear_global.call_async(ClearEntireCostmap.Request())
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 1.0:
            time.sleep(0.05)

    def wait_for_nav2(self):
        """Hold the mission until Nav2 is up. A Nav2 lifecycle manager can hang in bringup (seen
        once in Gazebo: stuck at 'Configuring collision_monitor'); then every goal is rejected and
        the mission would burn all its retries in a few seconds."""
        name = self.get_parameter('nav2_active_service').value
        if not name:
            return True
        from std_srvs.srv import Trigger
        cli = self.create_client(Trigger, name, callback_group=ReentrantCallbackGroup())
        if not cli.wait_for_service(timeout_sec=self.get_parameter('nav2_service_wait').value):
            self.get_logger().warn(f'{name} not found: not waiting for Nav2 to become active')
            return True
        deadline = time.monotonic() + self.get_parameter('nav2_active_timeout').value
        while time.monotonic() < deadline:
            fut = cli.call_async(Trigger.Request())
            t0 = time.monotonic()
            while not fut.done() and time.monotonic() - t0 < 2.0:
                time.sleep(0.05)
            if fut.done() and fut.result() is not None and fut.result().success:
                self.log('Nav2 is active')
                return True
            self.get_logger().info('waiting for Nav2 to become active', throttle_duration_sec=10.0)
            time.sleep(1.0)
        self.get_logger().error(
            f'Nav2 is still not active after {self.get_parameter("nav2_active_timeout").value:.0f} s '
            '(check the lifecycle_manager_navigation log; restart lite3_navigation)')
        return False

    def wait_for_go(self):
        """Hold until the operator sends "start" (teleop g). An "abort" ends the mission."""
        self.set_state('WAITING_START')
        asked = time.monotonic()
        self.get_logger().warn(
            'READY. Waiting for the operator: teleop g = start (or: ros2 topic pub --once '
            '/mission/command std_msgs/String "{data: start}")')
        while rclpy.ok():
            cmd = self.override.command_since(asked)
            if cmd == 'start':
                self.log('operator says start')
                return True
            if cmd == 'abort':
                return False
            self.get_logger().info('waiting for start (teleop g)', throttle_duration_sec=15.0)
            time.sleep(0.1)
        return False

    def run(self):
        try:
            self._run()
        except Exception as e:          # noqa: BLE001
            # outside any step (the exit / explore-again logic): end cleanly rather than leave
            # a live node with a dead mission thread
            self.stop()
            self.get_logger().error(f'mission crashed: {e!r}\n' + traceback.format_exc())
            self.set_state('FAILED')
            self.done = True

    def _run(self):
        time.sleep(self.start_delay)
        if not self.wait_for_nav2() or (self.wait_for_start and not self.wait_for_go()):
            self.set_state('FAILED')
            self.done = True
            return
        self.mission_t0 = time.monotonic()
        self.mission_t0_sim = self.sim_now()
        try:
            for i, step in enumerate(self.steps):
                (kind, arg), = step.items()
                if kind == 'cross' and isinstance(arg, str):
                    arg = {'type': arg}
                self.log(f'step {i + 1}/{len(self.steps)}: {kind} {arg}')
                t_step = time.monotonic()
                p_step = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                ok = self.run_with_recovery(i, kind, arg)
                # plan_commit: an exit that walked 10 s+ has started; no exploring again
                exit_walked = self.step_walked(t_step, p_step)
                # no way out found with time still on the clock: explore again (a fresh look, given-up
                # tracks included) and try the exit once more, rather than stand still until the
                # end (3x6 seed 101: exploring declared done at 109 s with 190 s left)
                explore_spec = next((v for st in self.steps[:i] for k, v in st.items()
                                     if k == 'explore'), None)
                again = 0
                # Up to 4 times while 30 s are left: two tries stopped the mission at 220 s and 174 s
                # with the curtain or the stairs still to do (4x6 round 33 seeds 402, 404).
                quick = False
                # Down to 10 s, 6 times: 548 stopped itself at 32 s left past its stairs (r217),
                # and runs have walked out through the gap while exploring
                # more than 6 with a minute or more left: 3x5_real local trial 1 on ef47ccc
                # stopped the mission after its 6th failed exit with 240 s left
                # (no try cap while 10 s+ are left, a 5 s pause after a quick round instead:
                # E real_712l hit 30 tries in a minute and stopped the mission with 60 s left)
                while not ok and kind == 'exit' and explore_spec is not None and \
                        (self.time_left() or 0.0) > 10.0:
                    again += 1
                    if quick and again > 6:
                        self.sleep(5.0)
                    robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                    d = self.exit_wall_dir(robot) if self.final_mode() and \
                        self.done_type('stairs') and self.done_curtain() else None
                    ss_ = getattr(self, 'stuck_since', None)
                    # (the must-dos not required here: stuck with 40 s left, a stop costs
                    # nothing. G tr315 t2: the real stairs crossed as triangles 18 got no credit
                    # for a remembered maybe-stairs track, frozen in the final cell, never
                    # stopped)
                    if d is None and robot is not None and self.final_mode() and \
                            (self.time_left() or 99.0) <= 40.0 and ss_ is not None and \
                            time.monotonic() - ss_[0] >= 120.0 and \
                            math.hypot(robot[0] - ss_[1], robot[1] - ss_[2]) < 0.3 and \
                            getattr(self, 'cells', None) is not None:
                        # stuck 2 min+ in a cell of the exit row, at its inner edge (not "well
                        # inside" it): it isn't moving anyway, so stop there at time-up. C
                        # tr300 t2: frozen at (2.64,4.20) in the final cell from t310, both
                        # must-dos done, never stopped (FAIL 45)
                        c_ = self.cells.of(robot[0], robot[1])
                        if c_ is not None:
                            (cx_, cy_), _ = cell_centre(self.cells, c_)
                            d = self.exit_wall_dir((cx_, cy_, robot[2]))
                            if d is not None:
                                self.log(f'exit: stuck {time.monotonic() - ss_[0]:.0f} s in '
                                         f'exit-wall cell {c_} with {self.time_left():.0f} s '
                                         'left: a stop there')
                    # with time left, only beside a way out seen: the far wall has 4 cells and
                    # 548 r358 E stopped at (2.6,5.6) with ~55 s left, one cell east of the
                    # exit (1.53), "not in the final cell"
                    # the gap the exit chose counts too: 549 r391 A stood in the final cell
                    # by its pose ("leaving at (1.7,6.1)") with 58 s left, logged "no way out
                    # seen beside it", explored again and stopped a cell west
                    ways = list(self.exits)
                    ec = getattr(self, 'exit_choice', None)
                    if ec is not None:
                        ways.append(ec[:2])
                    if getattr(self, 'final_xy', None) is not None:
                        ways.append(self.final_xy)
                    near_way = robot is not None and min(
                        (math.hypot(x - robot[0], y - robot[1]) for x, y in ways),
                        default=9.0) < 1.3
                    fx = getattr(self, 'final_xy', None)
                    in_final = robot is not None and fx is not None and \
                        math.hypot(fx[0] - robot[0], fx[1] - robot[1]) < 0.6
                    if d is not None and near_way and not in_final and \
                            (self.time_left() or 0.0) > 40.0 and \
                            not getattr(self, 'far_swept', False):
                        # time for the row first: 549 r387 J stopped beside a "way" with 64 s
                        # left, one cell west of the final cell (map 0.7 m off)
                        self.log(f'exit failed with {self.time_left():.0f} s left in a cell on '
                                 'the exit wall: walking the row before stopping')
                        d = None
                    if d is not None and not near_way and (self.time_left() or 0.0) > 25.0:
                        self.log(f'exit failed with {self.time_left():.0f} s left in a cell on '
                                 'the exit wall with no way out seen beside it: exploring again')
                        d = None
                    skips = getattr(self, 'exit_wall_stop_skips', 0)
                    skipped_stop = False
                    # past 3 skips too while the outline in front is not open on the map: E
                    # tr103 t2 stopped at (1.2,4.6), "in a cell on the exit wall" beside a gap
                    # it failed through 4 times, with 216 s left, not the final cell
                    # both must-dos done: one skip at most, then the stop (each exit retry
                    # from there pushed walls: L tr330 t2, stairs and curtain done, in trial 2's
                    # final cell from ~140 s, skipped 4 times "not open in front", 16
                    # collisions, never stopped, FAIL -115)
                    musts = self.done_type('stairs') and self.done_curtain()
                    if d is not None and (self.time_left() or 0.0) > 60.0 and \
                            (skips < (1 if musts else 3) or
                             (not musts and robot is not None and
                              self.final_cell_at(robot) is None)):
                        skipped_stop = True
                        # minutes left: not the stop yet. B tr34 t2 stopped with 300 s left at
                        # (0.4,4.5), the scorer had it 2 cm short of the final cell; local t2 on
                        # 5b33de6 with 255 s left. Explore again (at most 3 times), stop later
                        self.exit_wall_stop_skips = skips + 1
                        self.log(f'exit failed with {self.time_left():.0f} s left in a cell on '
                                 f'the exit wall: not stopping yet ({skips + 1}/3'
                                 f'{", not open in front" if skips >= 3 else ""}), exploring '
                                 'again')
                        d = None
                    if d is not None and not self.outside_stop_ok(robot):
                        d = None
                    if d is not None:
                        # already in a cell on the exit wall: stop here. 542 r339 B stood in the
                        # final cell with 56 s left, explored again away from it and ended there
                        # at time-up, not stopped (10 points)
                        self.log(f'exit failed with {self.time_left():.0f} s left, but in a '
                                 'cell on the exit wall: stopping here')
                        self.last_stop_done = True
                        self.last_stop_dir = d
                        raise LastStop()
                    if self.final_mode() and self.done_type('stairs') and self.done_curtain() \
                            and not getattr(self, 'far_swept', False) and \
                            (self.time_left() or 0.0) > 20.0:
                        self.far_swept = True
                        self.far_row_sweep()        # raises LastStop in the final cell
                        # the sweep got nowhere and both must-dos are done: still in a cell on
                        # the exit wall, stop there rather than explore again. J tr441 t2: in
                        # trial 2's final cell at 300 s, "walking the row", every row leg over
                        # the stairs or with no route, "exploring again", ended 2 cells away
                        now_ = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                        d2_ = self.exit_wall_dir(now_) if now_ is not None else None
                        if d2_ is not None and not self.outside_stop_ok(now_):
                            d2_ = None
                        if self.stairs_cross_back(now_):
                            # back over the stairs once (caven 26 Nov card): the row again
                            self.far_row_sweep()    # raises LastStop in the final cell
                        if d2_ is not None:
                            self.log(f'exit: the row sweep got nowhere, both must-dos done, in a '
                                     f'cell on the exit wall: stopping here')
                            self.last_stop_done = True
                            self.last_stop_dir = d2_
                            raise LastStop()
                    if exit_walked and self.get_parameter('plan_commit').value and \
                            not skipped_stop:
                        # (not after skipping the exit-wall stop: that is for exploring again.
                        # Local t2 on 3d94480 spent all 3 skips in 30 s on straight exit retries
                        # from the same frozen spot, then stopped 0.3 m short)
                        # committed to the exit: the way out again, not more exploring
                        self.log(f'exit failed with {self.time_left():.0f} s left after '
                                 'walking out: committed, trying the exit again')
                        t_step = time.monotonic()
                        p_step = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                        ok = self.run_with_recovery(i, kind, arg)
                        # only a retry that itself walked 10 s+ keeps the commitment: D tr69 t1/t2
                        # retried every ~6 s from 387 s / 288 s left, still inside the arena
                        # with no route out, the stairs never tried
                        exit_walked = self.step_walked(t_step, p_step)
                        continue
                    self.log(f'exit failed with {self.time_left():.0f} s left: exploring again')
                    # given-up tracks get a second chance, but not a third
                    self.gave_up = {k for k, c in getattr(self, 'gave_up_total', {}).items()
                                    if c >= 2} | \
                        {k for k, c in getattr(self, 'no_rise_fails', {}).items() if c >= 2}
                    robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
                    if quick and robot is not None and self.track_under(robot) is None:
                        # the last re-explore found nothing to do at once: the map is the same
                        # from here, so turn round slowly first for a fresh look (new frontiers,
                        # the exit gap, a curtain seen side-on)
                        self.log('exploration ended at once: looking round before trying again')
                        self.look_around(self.get_parameter('explore_look_dwell').value)
                    self.reexplore_exits = len(self.exits)
                    self.reexplore_t = time.monotonic()
                    t_ex = time.monotonic()
                    try:
                        self.run_with_recovery(i, 'explore', explore_spec)
                    finally:
                        self.reexplore_exits = None
                    quick = time.monotonic() - t_ex < 10.0
                    ok = self.run_with_recovery(i, kind, arg)
                if not ok:
                    self.get_logger().error(f'step {i + 1} failed, stopping mission')
                    self.set_state('FAILED')
                    self.done = True
                    return
        except LastStop:
            # time is up in a cell on the exit wall: stop here facing out, as in the final
            # cell; if it is the wrong cell the run ends the same as at time-up
            self.stop()
            robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            here_ = getattr(self, 'finish_by_operator', False) or getattr(self, 'stop_here', False)
            if robot is not None and not here_:
                self.last_stop_deeper(robot)
                robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
            if robot is not None and not here_ and \
                    self.final_outside_on() and self.last_stop_dir is not None:
                # the final cell is outside the maze (real course): on out through the gap to
                # its middle, as the normal exit does. J tr1040 t2 stopped at time-up inside
                # the maze at (1.0,4.7), the final cell one cell further out
                ox, oy = self.last_stop_dir
                robot = self.final_cell_outside(robot, ox, oy) or robot
                self.stop()
            if robot is not None:
                ox, oy = self.last_stop_dir
                lt_ = self.time_left()
                self.log(f'exit: last stop ({"time up" if lt_ is None or lt_ < 20.0 else f"{lt_:.0f} s left"})'
                         f' in a cell on the exit wall at ({robot[0]:.1f},'
                         f'{robot[1]:.1f}), facing ({ox:.1f},{oy:.1f}) out: stopping here '
                         'as the final cell')
            # no turn: the stop counts after 3 s standing still (caven 26 Nov): FINAL_HOLD_S
            self.log(f'exit: holding still {FINAL_HOLD_S:.1f} s for the final stop')
            for _ in range(int(FINAL_HOLD_S * 10)):
                self.stop()
                time.sleep(0.1)
        self.log('MISSION COMPLETE' + (f' (skipped steps {self.skipped})' if self.skipped else ''))
        self.set_state('COMPLETE')
        self.success = True
        self.done = True


def main():
    rclpy.init()
    node = MissionRunner()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    import threading
    worker = threading.Thread(target=node.run, daemon=True)
    worker.start()
    try:
        while rclpy.ok() and not node.done and worker.is_alive():
            try:
                ex.spin_once(timeout_sec=0.1)
            except (KeyboardInterrupt, ExternalShutdownException):
                raise
            except Exception as e:      # noqa: BLE001
                if not rclpy.ok() or 'context is not valid' in str(e):
                    # Ctrl-C / launch shutdown between rclpy.ok() and spin_once: the real dog
                    # (24 Nov, launch_20261124-180130) crashed here with RCLError "context is
                    # not valid". Shutting down, not a callback bug
                    break
                # a bug in a callback (record_view, on_items ...): the multi-threaded executor
                # re-raises it here, which ended the whole node mid-run. Log it, keep spinning
                node.get_logger().error(f'callback raised {e!r}\n' + traceback.format_exc(),
                                        throttle_duration_sec=2.0)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        ok = getattr(node, 'success', False)
        for f in (node.stop, node.destroy_node, rclpy.try_shutdown):
            try:
                f()
            except Exception:       # noqa: BLE001 - the context may already be gone
                pass
    raise SystemExit(0 if ok else 1)
