#!/usr/bin/env python3
## scene_agnes: Agnes's scene_new5 (branch agnes/scene-new, 2674ce1, 24 Nov 2026) run by the mission's launch
##   (robot.launch.py scene:=true; scene_node:=spotter brings back the old scene_spotter). Her code is kept as it
##   is; every change for the mission is marked "integration:" (grep it), so a newer scene_newN drops in the same way:
##   - topics from the environment (SCENE_IMAGE_TOPIC, SCENE_CINFO_TOPIC), sim time with SCENE_SIM_TIME=1 (not --bag:
##     that would load CLIP when the VLM is down)
##   - ONE colour copy over the NUC link: this node is the only subscriber of the camera; the mission's photos and
##     the curtain check read /scene/frame, which it republishes (serialized bytes, <= 5 Hz, only while someone
##     listens; same computer, so it costs the link nothing)
##   - /scene/vlm_hold (std_msgs/Float32, s): no new VLM query for that long (the curtain check asks the same
##     gateway, one query per group at a time: HTTP 429); 0 releases it
##   - /scene/look (String JSON {"id": ..}): the next steady frame is judged first, whatever the same-view rules say;
##     /scene/judged (String JSON) after every answer, with that id, so the mission can wait for it at a room
##   - it is the only reporter of M01-M05 (the mission's own task POST is off in this mode)
## scene_new5: scene_new4 without the depth image - distances and wall panels come from the LiDAR scan.
##   Why: on the dog the camera driver runs on the lab's System Computer and every process on the group computer
##   that subscribes to a camera topic pulls its own copy over the shared link. Raw depth (640x480 16-bit, 30 Hz)
##   is ~147 Mbit/s and cannot be throttled at the source; this node's budget is ~55 Mbit/s. /scan is made ON the
##   group computer by main's navigation launch (pointcloud_to_laserscan of cloud_relay's LiDAR copy: 360 deg,
##   0.5 deg steps, a level slice 0.2-0.9 m above the floor, frame base_flat), so reading it costs the link nothing.
##   Link load is now the colour JPEG stream only (~10-25 Mbit/s at 30 Hz) + TF.
##   How: a colour box gives bearings (colour intrinsics + camera TF at the image time); the scan nearest in time
##   (TF at the scan's own time, so a 10 Hz scan pairs with any 30 Hz frame - both land in the same arena frame) gives
##   the range along those bearings. Wall panels: the scan points under the box are fitted with a line and grown
##   along the scan until they leave it (gap at the panel end = 'edge', something in front = 'near'); the panel
##   centre is snapped to a cell edge exactly as in scene_new4. The LiDAR sees 360 deg, so both panel ends are seen
##   even when the camera only shows part of the panel.
##   Limits: the scan only sees 0.2-0.9 m above the floor (panels are; a sign on a short prop may not be) and no
##   closer than its range_min (0.45 m from the body centre). No scan -> 1 m default range, no panel cells (as
##   scene_new4 without depth).
##   Inputs: /camera/color/image_raw/compressed, /camera/color/camera_info (read once), /scan (--scan=...), /tf,
##   /tf_static. Nothing else from the camera.
##
## scene_new4: scene_new3 + cells from the wall panels. The grey panels are shorter than the post spacing, so each
##   panel shows a gap at both ends. A poster / QR / sign on a panel: find the panel in one depth row band (flat
##   surface, ends where the depth jumps away = the gap), take its centre (= middle of a cell edge) and direction,
##   check it lies along an arena axis, snap it to the nearest cell edge and report the cell on the camera's side.
##   The old box+depth estimate is kept as a fallback (far away, no panel, props). Also: the depth camera's own
##   intrinsics as default (fx 379, not the colour 461) when a bag has no camera_info.
##   The practice server's marks (true/false per field, score) are not shown anywhere (terminal, RViz board, debug
##   image, viewer): its practice course has not been updated to match the rulebook. Accepted / rejected and the
##   reason are still shown; the raw replies are still logged in ~/scene_reports.jsonl. --show-eval shows the marks.
##   M05: the QR message says nothing about the QR-less survivor's room (it is not used). All QR-less survivor tracks
##   are one target: pos from the best measured sighting, room from the views that showed the poster with its room.
##   A measured position is never replaced by a guess. No pos known -> placeholder (the server rejects null).
##   Arena origin: by default the robot's pose when the node first gets one (the dog must be on the start cell
##   facing forward then) - SLAM's map origin is not always the start cell (upd_room bag: 2.8 m away, turned 144 deg).
##   The origin is the EARLIEST pose in the TF buffer (start of the bag / run), so it does not move between replays.
##   VLM stalls: views that were never judged (pushed out by newer ones, or whose query failed) go into a backlog
##   (12 views, >= 2.5 s apart) and are judged afterwards; the VLM timeout is 20 s (giving up early only causes 429s).
##   Signs / objects: depth from the nearer part of the box (the background is in the box too); a view's room vote
##   for a thing more than 1.2 m away is weak (it is probably in the next cell).
##
## scene_new3: scene_new2 + scoring-rule changes (rules of 2026-11-24) - keeps reporting when TF is bad
##   - vocabulary: 8 scene types (+clothes_shop, fitness_centre, furniture_shop), medical_equipment;
##     M01 is always hand_tools; --m03-room is empty by default
##   - reports without a position: label + scene_type earn 5 points on their own, so they are always sent once
##     known. pos = measured cell, else a guess (the last cell seen with a good pose), else null.
##     A target with a measured position is never replaced by one with only a guess at the same score.
##   - survivors by the mission sheet: one WITH a QR code = M03, one WITHOUT = M05 (sent as soon as seen);
##     a QR-less survivor moves to M03 if a QR turns up on it.
##     The QR is paired from the same moment (+-2.5 s) or the VLM's survivor_qr, map distance only as backup.
##   - warning signs: zoomed VLM query also without TF (limited by time); finder also catches signs whose
##     pictogram cuts into the yellow (radiation trefoil): checked by their dark border on all three sides
##   - rooms without TF: weighted vote of the last ROOM_WINDOW_S seconds of answers
##
## scene_new2: scene_new + scene_alt-style terminal, warning-sign finder, RViz mission report board
##   - terminal: 'MM:SS.s  KIND     message' event lines (time since start) + a live '> ROOM .. | QR .. |' status line
##   - warning signs: local finder for (dull) yellow triangles with a dark pictogram; each new sign is zoomed and
##     sent to the VLM on its own, so small stickers are read. Every warning sign is logged + shown in RViz,
##     only the 5 official labels go to M02 (e.g. the general '!' sign is shown but not reported)
##   - RViz: a board next to the start cell lists each mission's latest report, status and the server's evaluation
##
## (scene_new: scene understanding + survivor search for the Lite3, rewritten from scratch, CPU-light)
##
## Design (runs next to SLAM + Nav2 + exploration on a weak CPU):
##   LOCAL (always, OpenCV/numpy only - no PyTorch loaded):
##     - JPEG decoded at half size (DCT scaling, ~2 ms), latest frame only, ~2 Hz; frames taken while
##       the dog turns fast (from TF) are skipped before any work
##     - QR codes read at full resolution (faster while a survivor/QR is near)
##     - cheap cues: yellow warning triangles, faces on posters, "props in view" colour score
##     - depth (not aligned to colour) mapped to colour pixels with both intrinsics -> arena cell via TF
##   BRAIN (judges a view; one query at a time, only for NEW, sharp views):
##     - vlm : course VLM gateway http://192.168.10.141:8000/analyze (zero local CPU; needs RI_network + group id)
##     - clip: local CLIP fallback, loaded lazily only if the VLM is unreachable (2 threads, ~1 query / 1.5 s)
##     - auto: vlm when /health answers; otherwise clip with --bag, or none on the robot (QR keeps working);
##             re-checked every 30 s
##   VOTING: room type per 1.02 m arena cell; survivors / hazards / objects merged by position
##   REPORT: M01-M05 JSON to the scoring server (only the latest valid submission per task counts);
##           server replies (practice mode: true/false per field) are logged and shown in the viewer
##   VIEW:  /scene/debug_image (+ /compressed)  annotated camera view (room, survivor, QR text, tasks)
##          /scene/markers   MarkerArray in the map: room per cell, survivors, hazards, objects, QR text
##          /scene/status    JSON (latched) -> history viewer in another terminal:  scene_new.py --viewer
##
## Same commands as below with scene_new5.py. A test bag needs /scan (or record /livox/points and make /scan
## on replay with main's navigation launch), the colour topics and /tf + /tf_static - NOT the depth image.
## Run on the robot (group computer, while SLAM/Nav2/exploration run):
##     python3 scene_new.py --group=group14_XXXX               reports to the scoring server
##     python3 scene_new.py --group=group14_XXXX --dry-run     VLM used, nothing reported
##   laptop (same ROS_DOMAIN_ID):  python3 scene_new.py --viewer --rviz
##
## Test with a rosbag - 3 terminals (each: source ROS; export ROS_LOCALHOST_ONLY=1 so the real dog is not touched)
##   T1  python3 scene_new4.py --bag --group=group14_XXXX      node on sim time; REPORTS (practice server) - add --dry-run to not send
##   T2  ros2 bag play ~/bags/<bag> --clock                    (restarting the bag is fine)
##   T3  python3 scene_new.py --viewer --rviz                  history/task table here + RViz window
##   Off RI_network the VLM is unreachable, so --bag falls back to local CLIP (slower, weaker; for testing only).
##   Logs: ~/scene_reports.jsonl (every submission + server reply), ~/scene_new_history.jsonl (events)
## Options (argument or environment variable):
##   --group=group##_XXXX   SCENE_GROUP_ID     team id + PIN (same for the VLM gateway and the scoring server)
##   --url=...              SCENE_REPORT_URL   http://192.168.10.141:8001/task_report
##   --vlm=...              SCENE_VLM_URL      http://192.168.10.141:8000
##   --brain=auto|vlm|clip|none  SCENE_BRAIN   who judges views (default auto)
##   --m01-label=hand_tools      SCENE_M01_LABEL   object M01 asks for (fixed by the rules: hand_tools)
##   --m03-room=                 SCENE_M03_ROOM    only if known: prefer a QR survivor in this room (default: none)
##   --start=auto|map|x,y,yaw  SCENE_START     arena origin (start cell centre, +X = initial forward) in the map frame:
##                                             auto (default) = where the dog is when the node first gets its pose
##                                             (start of the bag / of the run: the dog must be on the start cell
##                                             facing forward then); map = the map frame itself; x,y,yaw = given
##   --frame=map            SCENE_ARENA_FRAME
##   --hz=2                 SCENE_HZ           local analysis rate
##   --arena-max=8          SCENE_ARENA_MAX    positions farther than this (m) from the start = odometry jump, ignored
##   --dry-run                                 never POST (without a valid --group it is always a dry run)
##   --scan=/scan           SCENE_SCAN_TOPIC   LaserScan used for distances and wall panels (main: /scan, base_flat)
##   --scan-max-dt=0.6      SCENE_SCAN_MAX_DT  newest scan this many s from the image time at most (else no range)
##   --panel-log=FILE       SCENE_PANEL_LOG    write every wall-panel measurement (old vs panel cell) as JSON lines
##   --show-eval            SCENE_SHOW_EVAL=1  show the practice server's per-field marks (off: course not up to date)
##   --verbose                                 print every brain answer

import os, sys, re, json, math, time, uuid, queue, shutil, threading, subprocess, urllib.request, urllib.error
from collections import Counter, deque


def _arg(name, env, default):
    for a in sys.argv[1:]:
        if a.startswith(f'--{name}='):
            return a.split('=', 1)[1]
    return os.environ.get(env, default)


def _flag(name, env=None):
    return f'--{name}' in sys.argv or (env is not None and os.environ.get(env) == '1')


import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.parameter import Parameter
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, CameraInfo, LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from tf2_ros import Buffer, TransformListener
from rclpy.serialization import deserialize_message

# ---------------- configuration ----------------
GROUP_ID    = _arg('group', 'SCENE_GROUP_ID', '')
GROUP_RE    = re.compile(r'group\d{2}_[A-Za-z0-9]{4}')
BAG         = _flag('bag')
DRY_RUN     = _flag('dry-run', 'SCENE_DRY_RUN') or not GROUP_RE.fullmatch(GROUP_ID)   # a valid --group = report (bag too)
REPORT_URL  = _arg('url', 'SCENE_REPORT_URL', 'http://192.168.10.141:8001/task_report')
VLM_URL     = _arg('vlm', 'SCENE_VLM_URL', 'http://192.168.10.141:8000').rstrip('/')
BRAIN_MODE  = _arg('brain', 'SCENE_BRAIN', 'auto')
REPORT_LOG  = os.path.expanduser(_arg('report-log', 'SCENE_REPORT_LOG', '~/scene_reports.jsonl'))
HISTORY_LOG = os.path.expanduser(_arg('history-log', 'SCENE_HISTORY_LOG', '~/scene_new_history.jsonl'))
ARENA_FRAME = _arg('frame', 'SCENE_ARENA_FRAME', 'map')
_START_ARG  = _arg('start', 'SCENE_START', 'auto').strip().lower()
START_AUTO  = _START_ARG == 'auto'     # upd_room bag: SLAM's map origin was 2.6 m from the start cell, turned 144 deg
START       = [0.0, 0.0, 0.0] if _START_ARG in ('auto', 'map') else [float(v) for v in _START_ARG.split(',')]
HZ          = float(_arg('hz', 'SCENE_HZ', '2'))
VERBOSE     = _flag('verbose', 'SCENE_VERBOSE')
SHOW_EVAL   = _flag('show-eval', 'SCENE_SHOW_EVAL')   # practice marks are not trusted until the course matches the rules
SCAN_TOPIC  = _arg('scan', 'SCENE_SCAN_TOPIC', '/scan')
SCAN_MAX_DT = float(_arg('scan-max-dt', 'SCENE_SCAN_MAX_DT', '0.6'))
# integration: topics and sim time from the launch
IMAGE_TOPIC = _arg('image', 'SCENE_IMAGE_TOPIC', '/camera/color/image_raw/compressed')
CINFO_TOPIC = _arg('cinfo', 'SCENE_CINFO_TOPIC', '/camera/color/camera_info')
SIM_TIME    = BAG or os.environ.get('SCENE_SIM_TIME', '0') in ('1', 'true')
FRAME_HZ    = float(os.environ.get('SCENE_FRAME_HZ', '5'))   # /scene/frame republish rate (0 = off)
LOOK_MAX_S  = 6.0      # a /scene/look waits this long for a steady frame, then takes whatever comes

SCENE_TYPES   = ['clothes_shop', 'fitness_centre', 'kitchen', 'market', 'workshop', 'clinic', 'cleaning_room',
                 'furniture_shop']
OBJECT_LABELS = ['medical_equipment', 'hand_tools', 'food', 'water', 'utensils']
HAZARD_LABELS = ['high_voltage', 'radioactive', 'chemical', 'biological', 'flammable']
TASKS = {'M01': 'object', 'M02': 'hazard', 'M03': 'survivor', 'M04': 'qr', 'M05': 'survivor'}
M01_LABEL = _arg('m01-label', 'SCENE_M01_LABEL', 'hand_tools')
M03_ROOM  = _arg('m03-room', 'SCENE_M03_ROOM', '')
assert M01_LABEL in OBJECT_LABELS + [''], f'--m01-label must be one of {OBJECT_LABELS} or empty'
assert M03_ROOM in SCENE_TYPES + [''], f'--m03-room must be one of {SCENE_TYPES} or empty'
LABEL_ROOM_HINT = {'medical_equipment': 'clinic', 'hand_tools': 'workshop', 'food': 'market', 'utensils': 'kitchen'}

# Camera (Gemini 335 on the Lite3, from camera_info in room1/room3/scenetest/newscene/samplelayout bags):
# used when a bag has no camera_info (dog_2026-11-23). fx, fy, cx, cy at 640x480.
K_COLOR_640 = (460.9, 460.9, 321.5, 241.7)

# Arena geometry
CELL        = 1.02   # m between cell centres
NEAR_M      = 2.5    # depth beyond this is outside the cell being looked at (lab clutter over the walls)
DEFAULT_M   = 1.0    # assumed range when depth has no value
VIEW_MIN_M, VIEW_MAX_M = 0.5, 2.0   # range used to pick the cell a view looks into
PULLBACK_M  = 0.3    # things on walls sit on a cell border: step back towards the robot into the cell
MERGE_M     = 0.8    # same label closer than this = the same thing
ARENA_MAX_M = float(_arg('arena-max', 'SCENE_ARENA_MAX', '8'))   # |x| or |y| beyond this = bad pose, ignored
# Wall panels (grey plastic sections, ~0.8-1.0 m long, shorter than the 1.02 m post spacing -> a gap at each end)
PANEL_MAX_M   = 3.0      # panels farther than this are not measured (0.5 deg beams: 2.6 cm apart at 3 m)
PANEL_TOL     = 0.035    # m: a scan point this close to the panel line is on it (Mid-360 noise ~2 cm)
PANEL_JUMP    = 0.10     # m: a point this much farther along its beam than the line = the gap at a panel end
PANEL_MAX_MISS = 3       # beams off the line (or without a return) tolerated inside a panel
SCAN_MIN_BEAMS = 4       # scan points needed under a box (range or panel)
SCAN_MIN_WIDTH_DEG = 1.5 # a narrow box is widened to this many degrees so it catches a few beams
PANEL_LEN     = 0.90     # typical panel length (dog_2026-11-23: 0.82-0.98 m measured) when only one end is seen
PANEL_LEN_OK  = (0.60, 1.10)   # both ends seen: a cell-edge panel is this long (props / walls of other shapes are not)
PANEL_ONE_END_MIN = 0.45 # one end seen: at least this much flat panel (a sign on a prop face is ~0.25 m)
PANEL_AXIS_TOL = 20.0    # deg: a panel must lie along the arena x or y axis (else the pose yaw is off, or no wall)
PANEL_SNAP_TOL = 0.35    # m: the panel centre must be this close to the middle of a cell edge
PANEL_LOG   = _arg('panel-log', 'SCENE_PANEL_LOG', '')   # JSON lines per panel measurement (testing)
POSE_Z_MAX  = 0.8        # camera more than this above/below its start height = bad pose (stairs top ~0.4-0.55 m)
POSE_TILT_MAX = 0.6      # |vertical part of the optical axis| above this (~37 deg up/down) = bad pose

# Local loop / CPU
TURN_MAX_DPS   = 35.0   # camera turning faster than this -> frame skipped (blur, wrong cell)
BLUR_MIN       = 40.0   # Laplacian variance on the 320x240 grey image (blank grey boards are ~20-60: also useless)
QR_HZ, QR_HZ_ACTIVE, QR_ACTIVE_S = 2.0, 5.0, 6.0
FACE_EVERY     = 2      # run the face cue every Nth analysed frame

# Brain
VLM_TIMEOUT_S  = 20.0   # wait for slow answers: giving up does not free the gateway (one query per group at a
                        # time), the next query then only gets HTTP 429 (upd_room: 10 s timeout -> ~25 s stall)
BACKLOG_N      = 12     # views kept while the VLM is busy / stalled, judged afterwards ...
BACKLOG_GAP_S  = 2.5    # ... at least this far apart (bag/camera time), so a long stall keeps the whole stretch
BACKLOG_MAX_S  = 90.0   # ... and dropped when older than this (wall time)
LOOK_GAP_S     = 2.6    # integration: the gap before a room photo the mission waits for (gateway ~1 per 2.5 s)
VLM_MIN_GAP_S  = 4.0    # integration (real dog 26 Nov full3: 5 HTTP 429 pauses, 4 timeouts at 2.0 s; was 2.0)
                        # between VLM queries (the gateway rate-limits: HTTP 429 at ~1 query / 2.5 s)
CLIP_MIN_GAP_S = 1.5    # between local CLIP queries (CPU)
CLIP_THREADS   = 2
REVISIT_S      = 30.0   # the same cell from the same heading is judged again only after this ...
HEADING_BIN    = 45.0   # ... heading bins in degrees
FLAT_STD       = 8.0    # integration (real dog 26 Nov full2): grey std of the 32x24 thumbnail below this = one flat
                        # colour (a wall or the floor point-blank): no VLM query (it answers 'nothing there')
ROOM_GUESS_S   = 20.0   # integration (full2: M05 'waiting' all run): a survivor with no room after this long takes the
                        # room of the nearest decided cell (within ROOM_GUESS_M), so it is reported at all
ROOM_GUESS_M   = 1.6
OWN_CELL_WAIT_S = 60.0  # integration: a hazard/object's room from its own cell's vote; others only after this
# integration (real dog 26 Nov full2: QR "My friend is in the market.", the QR-less survivor never seen, M05 never
# sent; booklet: the QR text hints the other survivor's room type): with no QR-less poster seen, M05 is sent with
# the room the QR names (5 points for scene_type alone); a seen poster always replaces it. SCENE_QR_HINT_M05=0: off
QR_HINT_M05    = os.environ.get('SCENE_QR_HINT_M05', '1').lower() not in ('0', 'false', 'off', 'no')
# caven 26 Nov: the arena this run is on (robot.launch.py arena:=A|B). The server files reports
# under the arena of the group's slot; a reply naming another course means the slot is wrong.
EXPECT_ARENA   = os.environ.get('SCENE_ARENA', '').strip().upper()


def arena_mismatch(res, expect=None):
    """The course the server filed a report under, when it is not the expected arena; else ''."""
    expect = EXPECT_ARENA if expect is None else expect
    course = str((res or {}).get('course') or '').strip().upper()
    if not expect or not course:
        return ''
    return course if course != expect and not course.endswith('_' + expect) else ''
SAME_VIEW_DIFF = 6.0    # mean grey change of a 32x24 thumbnail below this = same view as the last query
OTHER_VIEW_DIFF = 14.0  # ... above this vs. the last query of the same cell+heading = worth judging again
VLM_WEIGHT, CLIP_WEIGHT = 1.0, 0.6
SIGN_REQUERY_S = 20.0   # a warning sign at the same cell is zoomed + sent to the VLM again only after this
SIGN_MIN_PX    = 9      # smallest triangle (px in the 320x240 image) worth zooming
SIGN_REQUERY_NOPOS_S = 8.0   # without a position: a sign crop goes to the VLM at most this often
NOPOS_REVISIT_S = 8.0   # without a position: a view is judged again after this (or when the picture changes)
ROOM_WINDOW_S   = 10.0  # without a position: room = weighted vote of the answers of the last ... seconds
ROOM_RECENT_MIN = 0.3   # ... the winner needs this much score (one VLM answer, conf >= 0.6, up to 10 s old)
QR_SAME_TIME_S  = 2.5   # a QR read within this many seconds of a survivor view belongs to that survivor

# Voting / confirmation
ROOM_ENTER  = 1.3       # a cell's room score must reach this (= two confident VLM views) ...
ROOM_MARGIN = 0.4       # ... and beat the runner-up by this
CONFIRM_N   = {'vlm': 1, 'clip': 2}   # sightings before a survivor/hazard/object is reported ...
CONFIRM_SCORE = 0.85                  # ... or one sighting this sure (CLIP poster prob; posters are seen briefly)
QR_PAIR_M   = 1.2       # a QR this close to a survivor belongs to it
MIN_RESEND_S = 2.0
NO_SLOT_RETRY_S = 10.0      # a report rejected with "no active competition slot": resent this often


def no_slot(res):
    """The server turned the report down only because no competition slot is open yet."""
    if not isinstance(res, dict) or str(res.get('status', '')).lower() == 'accepted':
        return False
    txt = ' '.join(str(res.get(k, '')) for k in ('reason', 'message', 'detail', 'error')).lower()
    return 'no active' in txt and 'slot' in txt
POS_SETTLE_S = 5.0      # integration: a task already sent changes only after the new answer held this long

ROOM_COLORS = {'kitchen': (1.0, 0.55, 0.0), 'market': (0.2, 0.8, 0.2), 'workshop': (0.55, 0.35, 0.2),
               'clinic': (1.0, 0.2, 0.2), 'cleaning_room': (0.2, 0.6, 1.0), 'clothes_shop': (0.9, 0.3, 0.8),
               'fitness_centre': (0.0, 0.8, 0.8), 'furniture_shop': (0.6, 0.4, 1.0), 'none': (0.5, 0.5, 0.5)}

cv2.setNumThreads(1)
try:
    os.nice(int(os.environ.get('SCENE_NICE', '10')))   # SLAM/Nav2 win when the CPU is busy
except OSError:
    pass


# ---------------- helpers ----------------
def cell_of(xy):
    return (round(round(xy[0] / CELL) * CELL, 2) + 0.0, round(round(xy[1] / CELL) * CELL, 2) + 0.0)


def map_to_arena(x, y):
    dx, dy = x - START[0], y - START[1]
    c, s = math.cos(START[2]), math.sin(START[2])
    return (c * dx + s * dy, -s * dx + c * dy)


def arena_to_map(x, y):
    c, s = math.cos(START[2]), math.sin(START[2])
    return (START[0] + c * x - s * y, START[1] + s * x + c * y)


def tf_matrix(tr):
    q, t = tr.transform.rotation, tr.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return R, np.array([t.x, t.y, t.z])


def qr_room_hint(text):
    """integration: the scene type a QR message names ("My friend is in the market." -> 'market'), or None."""
    t = ' ' + re.sub(r'[^a-z]+', ' ', str(text).lower()) + ' '
    alias = {'fitness_centre': ('fitness centre', 'fitness center', 'gym'), 'clothes_shop': ('clothes shop',
             'clothing shop', 'clothes store'), 'cleaning_room': ('cleaning room',), 'furniture_shop':
             ('furniture shop', 'furniture store')}
    for st in SCENE_TYPES:
        for w in alias.get(st, (st.replace('_', ' '),)):
            if f' {w} ' in t:
                return st
    return None


def validate(p, check_group=True):
    """Why the scoring server would reject this payload, or None."""
    if check_group and not GROUP_RE.fullmatch(p['group_id']):
        return 'group_id must look like group##_XXXX'
    tt = TASKS.get(p['task_id'])
    if p['task_type'] != tt:
        return f'{p["task_id"]} must have task_type {tt}'
    st, lb, pos, msg = p['scene_type'], p['label'], p['pos'], p['message']
    if st not in SCENE_TYPES + ['']:
        return f'invalid scene_type {st!r}'
    if tt != 'qr' and not st:
        return 'scene_type not known yet'
    allowed = {'object': OBJECT_LABELS, 'hazard': HAZARD_LABELS}.get(tt)
    if allowed is not None and lb not in allowed:
        return f'invalid label {lb!r}'
    if allowed is None and lb != '':
        return 'label must be ""'
    if tt == 'qr':
        if pos is not None:
            return 'qr pos must be null'
        if not msg:
            return 'empty QR message'
    else:
        # the rulebook says "array [x, y] or null", but the server rejects null here (2026-11-24: "pos requires
        # exactly two finite numbers"); Reporter.submit fills in a guess instead
        if not (isinstance(pos, list) and len(pos) == 2 and all(math.isfinite(v) for v in pos)):
            return 'pos must be [x, y]'
        if msg != '':
            return 'message must be ""'
    return None


def norm_box(b, w, h):
    """VLM box [x1,y1,x2,y2] as fractions (0-1) or per-mille (0-1000) -> pixel box, or None."""
    try:
        b = [float(v) for v in b][:4]
        if len(b) != 4:
            return None
        s = 1000.0 if max(b) > 1.5 else 1.0
        x1, y1, x2, y2 = b[0] / s * w, b[1] / s * h, b[2] / s * w, b[3] / s * h
        x1, x2 = sorted((max(0, min(w, x1)), max(0, min(w, x2))))
        y1, y2 = sorted((max(0, min(h, y1)), max(0, min(h, y2))))
        return (x1, y1, x2, y2) if x2 - x1 > 2 and y2 - y1 > 2 else None
    except (TypeError, ValueError):
        return None


def eval_text(res):
    """Practice-mode server reply -> 'scene_type ok, pos X, 5/10' ('' if the reply has no evaluation, or the marks
    are hidden: the practice course has not been updated to the rulebook, so they say nothing about the node)."""
    if not SHOW_EVAL:
        return ''
    ev = (res or {}).get('evaluation')
    if not isinstance(ev, dict):
        return ''
    out = ', '.join(f'{k} {"ok" if v else "X"}' for k, v in ev.items())
    if 'score' in res:
        out += f', {res["score"]}/{res.get("max_score", "?")}'
    return out


# ---------------- tracked things ----------------
class Thing:
    def __init__(self, kind, label, now):
        self.kind, self.label, self.pts, self.n, self.score = kind, label, [], 0, 0.0
        self.first = self.last = now
        self.rooms, self.qr, self.id = Counter(), None, 0
        self.symbol, self.announced = '', False
        self.guess = None                   # cell guessed while the pose was bad (used only without pts)
        self.wall = Counter()               # cell -> votes from wall-panel measurements (best source)

    def xy(self):
        """Measured position (median of sightings), or None."""
        return tuple(np.median(np.array(self.pts), axis=0)) if self.pts else None

    def measured(self):
        return bool(self.pts) or bool(self.wall)

    def cell(self):
        """Cell to report: wall-panel vote, else measured, else the guess, else None (-> placeholder pos)."""
        if self.wall:
            return self.wall.most_common(1)[0][0]
        c = self.xy()
        return cell_of(c) if c is not None else self.guess


def cell_txt(c):
    return str(list(c)) if c is not None else '?'


class Things:
    def __init__(self, kind):
        self.kind, self.items, self.count = kind, [], 0

    def add(self, label, xy, weight, now, room, guess=None, nopos_merge_s=None, wall=None, room_w=None):
        if xy is None and wall is not None:
            xy = wall                       # merge by the panel's cell when the box position is missing
        best, bd = None, MERGE_M
        for t in self.items:
            c = t.xy()
            if t.label == label and xy is not None and c is not None:
                d = math.hypot(xy[0] - c[0], xy[1] - c[1])
                if d < bd:
                    best, bd = t, d
        if best is None and xy is None:
            # no position: the same label seen without a position is the most recent one with that label
            same = [t for t in self.items if t.label == label
                    and (nopos_merge_s is None or (now - t.last <= nopos_merge_s       # one look, same room
                                                   and (not room or not t.rooms or room in t.rooms)))]
            if same:
                best = max(same, key=lambda t: t.last)
        if best is None and xy is not None:
            # a position at last for a thing only known without one: adopt it
            same = [t for t in self.items if t.label == label and not t.pts]
            if same:
                best = max(same, key=lambda t: t.last)
        if best is None:
            best = Thing(self.kind, label, now)
            self.count += 1
            best.id = self.count
            self.items.append(best)
        if xy is not None:
            best.pts = (best.pts + [tuple(xy)])[-40:]
        elif guess is not None and best.guess is None:
            best.guess = guess
        if wall is not None:
            best.wall[wall] += 1
        best.n += 1
        best.score += weight
        best.last = now
        if room and room != 'none':
            best.rooms[room] += weight if room_w is None else room_w     # room_w: how sure the room answer was
        return best


def qr_zbar_reader():
    """integration: f(gray) -> [(text, 4x2 float32 corner points)] with pyzbar, or None if pyzbar /
    libzbar0 are missing."""
    try:
        from pyzbar import pyzbar
        sym = [pyzbar.ZBarSymbol.QRCODE]
        pyzbar.decode(np.zeros((8, 8), np.uint8), symbols=sym)      # loads libzbar now, not mid-run
    except Exception:
        return None

    def read(gray):
        out = []
        for d in pyzbar.decode(gray, symbols=sym):
            t = d.data.decode('utf-8', 'replace').strip()
            if not t:
                continue
            pts = np.array([(q.x, q.y) for q in d.polygon], np.float32)
            if len(pts) < 3:
                r = d.rect
                pts = np.array([(r.left, r.top), (r.left + r.width, r.top),
                                (r.left + r.width, r.top + r.height), (r.left, r.top + r.height)], np.float32)
            out.append((t, pts))
        return out
    return read


# ---------------- brains ----------------
VLM_PROMPT = """You are the eyes of a search-and-rescue robot dog in a competition maze.
The maze is made of 1 m cells with plywood (OSB) or grey board walls. Some cells are "rooms" furnished with
toy/miniature props. Props represent the real things (a toy stove = a kitchen). The camera is low (30 cm).
Judge ONLY the inside of the maze cell(s) close to the camera. IGNORE everything outside or above the maze walls:
the lab/office, desks, chairs, real people, other robots.

Answer with ONE JSON object, no markdown, exactly these keys:
{"scene_type": one of "clothes_shop","fitness_centre","kitchen","market","workshop","clinic","cleaning_room",
               "furniture_shop","none",
 "scene_confidence": number 0-1,
 "objects": list of the visible items from "medical_equipment","hand_tools","food","water","utensils" (may be empty),
 "object_boxes": {label: [x1,y1,x2,y2]} for each listed object,
 "hazard": one of "high_voltage","radioactive","chemical","biological","flammable","other","none"
           (a yellow triangular warning sign with a black border; "other" = a warning sign that is none of the five),
 "hazard_box": [x1,y1,x2,y2] or null,
 "hazard_symbol": short name of the pictogram in the warning sign (e.g. "lightning bolt", "trefoil") or "",
 "survivor": true if a PRINTED PHOTO / POSTER of a person is on a wall inside the maze (not a real person),
 "survivor_box": [x1,y1,x2,y2] or null,
 "survivor_qr": true if that poster has a QR code printed on it or right next to it, false if clearly none,
                null if no poster or you cannot tell,
 "evidence": short string}
Boxes are fractions of the image width/height (0-1). Room hints: kitchen = toy stove, sink, microwave, pots;
market = shop shelves, toy food for sale, shopping cart/basket, cash register; workshop = tool bench, hammer,
wrench, screwdriver; clinic = medical trolley, first aid kit, medicine, red cross, doctor kit;
cleaning_room = mop, bucket, broom, cleaning sprays, wet-floor sign; clothes_shop = clothes rack, hangers,
shirts, dresses, mannequin; fitness_centre = dumbbells, weights, treadmill, exercise bike, yoga mat;
furniture_shop = toy sofa, bed, wardrobe, dining table and chairs for sale.
Warning signs: high_voltage = lightning bolt; radioactive = trefoil; chemical = corrosive liquid on a hand and a
surface; biological = biohazard symbol; flammable = flame.
Plain walls, corridors, terrain blocks/ramps/stairs/curtains = "none"."""


SIGN_PROMPT = """This is a zoomed crop around a possible warning sign seen by a search-and-rescue robot
(the signs may be printed stickers on toy props). Answer with ONE JSON object, no markdown, exactly these keys:
{"is_warning_sign": true or false,
 "hazard": one of "high_voltage","radioactive","chemical","biological","flammable","other","none",
 "symbol": short name of the pictogram, e.g. "exclamation mark", "lightning bolt", "flame", "skull", "trefoil",
           "biohazard", "magnet", "laser", "radio waves", "explosion",
 "confidence": number 0-1}
high_voltage = lightning bolt / electricity; radioactive = radiation trefoil; biological = biohazard symbol;
chemical = corrosive liquid dripping on a hand and a surface (also skull and crossbones); flammable = flame.
Any other warning pictogram (exclamation mark, magnet, laser, radio waves, explosion, ...) = "other".
Not a warning sign at all = "none"."""


def vlm_health():
    try:
        with urllib.request.urlopen(VLM_URL + '/health', timeout=2.0) as r:
            return r.status == 200
    except Exception:
        return False


def vlm_ask(jpeg, prompt=VLM_PROMPT):
    """POST /analyze (multipart: group_id, prompt, image) -> parsed dict, or raises."""
    b = uuid.uuid4().hex
    parts = []
    for k, v in (('group_id', GROUP_ID), ('prompt', prompt)):
        parts.append(f'--{b}\r\nContent-Disposition: form-data; name="{k}"\r\n\r\n{v}\r\n'.encode())
    parts += [f'--{b}\r\nContent-Disposition: form-data; name="image"; filename="view.jpg"\r\n'
              f'Content-Type: image/jpeg\r\n\r\n'.encode(), jpeg, f'\r\n--{b}--\r\n'.encode()]
    req = urllib.request.Request(VLM_URL + '/analyze', data=b''.join(parts),
                                 headers={'Content-Type': f'multipart/form-data; boundary={b}'})
    try:
        with urllib.request.urlopen(req, timeout=VLM_TIMEOUT_S) as r:
            rep = json.loads(r.read().decode('utf-8', 'replace'))
    except urllib.error.HTTPError as e:
        retry = e.headers.get('retry-after') if e.headers else None
        raise RuntimeError(f'HTTP {e.code}' + (f' retry-after {retry}' if retry else '')) from None
    if not rep.get('success', True):
        raise RuntimeError(str(rep.get('error') or rep)[:120])
    res = rep.get('result')
    if isinstance(res, dict):
        return res
    s = str(res or '')
    i, j = s.find('{'), s.rfind('}')
    if i < 0 or j < i:
        raise RuntimeError(f'no JSON in answer: {s[:80]!r}')
    return json.loads(s[i:j + 1])


class ClipBrain:
    """Local fallback. Loaded on first use only (PyTorch is never imported if the VLM works)."""
    ROOMS = {
        'kitchen': ['a toy kitchen with a stove, sink and microwave', 'toy pots and pans on a toy stove'],
        'market': ['a toy shop with shelves of toy food and a shopping cart', 'a toy cash register in a shop'],
        'clinic': ['a medical station with a first aid kit and medicine', 'a red cross first aid kit'],
        'workshop': ['toy hand tools such as a hammer, wrench and screwdriver', 'a toy tool bench'],
        'cleaning_room': ['a mop, a bucket and a broom', 'spray bottles of cleaning products'],
        'clothes_shop': ['a clothes rack with shirts on hangers', 'a toy clothing shop with a mannequin'],
        'fitness_centre': ['toy dumbbells and gym weights', 'a toy treadmill and exercise equipment'],
        'furniture_shop': ['a toy sofa, bed and wardrobe', 'miniature furniture: a table and chairs'],
        'none': ['plywood walls and a wooden floor', 'an empty corridor with grey walls', 'a grey board wall',
                 'a sheet of OSB chipboard', 'wooden blocks and ramps', 'an office with desks and chairs',
                 'a cloth curtain', 'a printed poster of a person on a wall', 'a QR code on a wall'],
    }
    LABELS = {
        'medical_equipment': ['a first aid kit', 'a toy medical trolley', 'a toy doctor kit with a stethoscope'],
        'hand_tools': ['a toy hammer', 'a toy wrench', 'a set of toy hand tools'],
        'food': ['toy fruit and vegetables', 'toy bread and cheese', 'canned food'],
        'water': ['a bottle of drinking water', 'a pack of plastic water bottles'],
        'utensils': ['toy pots and pans', 'cooking utensils, plates and cutlery'],
        'none': ['a wooden wall', 'a grey wall', 'a wooden floor', 'an empty shelf', 'a person',
                 'a QR code', 'a yellow warning sign', 'a blurry photo', 'a toy stove'],
    }
    HAZARDS = {
        'high_voltage': ['a yellow warning triangle with a black lightning bolt'],
        'radioactive': ['a yellow warning triangle with the radiation trefoil symbol'],
        'biological': ['a yellow warning triangle with the biohazard symbol'],
        'chemical': ['a yellow warning triangle with a corrosive liquid dripping on a hand',
                     'a yellow warning triangle with a chemical hazard symbol'],
        'flammable': ['a warning sign with a flame symbol'],
        'other': ['a yellow warning triangle with an exclamation mark', 'a magnetic field warning sign',
                  'a laser warning sign', 'a radio wave warning sign', 'a wooden wall', 'a toy'],
    }
    PERSON = {'paper': ['a printed photo of a person on a sheet of paper', 'a poster of a person on a wall'],
              'real': ['a real person in a room', 'people sitting at desks in an office'],
              'other': ['a QR code printed on a sheet of paper', 'a white paper sign with a black square pattern',
                        'a plywood wall', 'an empty corridor', 'a metal staircase', 'a yellow warning sign']}

    def __init__(self):
        import torch
        from transformers import CLIPModel, CLIPProcessor
        torch.set_num_threads(CLIP_THREADS)
        torch.set_num_interop_threads(1)
        self.torch = torch
        self.model = CLIPModel.from_pretrained('openai/clip-vit-base-patch32').eval()
        self.proc = CLIPProcessor.from_pretrained('openai/clip-vit-base-patch32')
        self.banks = {k: self.bank(getattr(self, k)) for k in ('ROOMS', 'LABELS', 'HAZARDS', 'PERSON')}

    def _norm(self, out):
        t = out if self.torch.is_tensor(out) else out.pooler_output
        return t / t.norm(dim=-1, keepdim=True)

    def bank(self, d):
        names, prompts, idx = list(d), [], []
        for i, k in enumerate(names):
            prompts += d[k]
            idx += [i] * len(d[k])
        with self.torch.no_grad():
            emb = self._norm(self.model.get_text_features(**self.proc(text=prompts, return_tensors='pt', padding=True)))
        return names, emb, self.torch.tensor(idx)

    def probs(self, im, bank):
        names, emb, idx = bank
        p = (100 * im @ emb.T).softmax(-1)
        return names, self.torch.zeros(len(im), len(names)).index_add_(1, idx, p)

    def ask(self, img, signs, faces):
        from PIL import Image as PILImage
        h, w = img.shape[:2]
        strips = [(0, 0, w // 2, h), (w // 4, 0, 3 * w // 4, h), (w // 2, 0, w, h)]   # posters, no face needed
        faces = list(faces) + strips
        crops = [img, img[h // 5:4 * h // 5, w // 5:4 * w // 5]] + \
                [img[int(y1):int(y2), int(x1):int(x2)] for x1, y1, x2, y2 in signs + faces]
        pil = [PILImage.fromarray(cv2.cvtColor(c, cv2.COLOR_BGR2RGB)) for c in crops]
        with self.torch.no_grad():
            im = self._norm(self.model.get_image_features(**self.proc(images=pil, return_tensors='pt')))
        names, pr = self.probs(im[:2], self.banks['ROOMS'])
        pr = pr.mean(0)
        k = int(pr.argmax())
        out = {'scene_type': names[k], 'scene_confidence': float(pr[k]), 'objects': [], 'object_boxes': {},
               'hazard': 'none', 'hazard_box': None, 'survivor': False, 'survivor_box': None, 'evidence': 'clip'}
        names, pl = self.probs(im[1:2], self.banks['LABELS'])
        k = int(pl[0].argmax())
        if names[k] != 'none' and float(pl[0, k]) > 0.8:
            out['objects'] = [names[k]]
        if signs:
            names, ph = self.probs(im[2:2 + len(signs)], self.banks['HAZARDS'])
            i, k = divmod(int(ph.argmax()), ph.shape[1])
            if names[k] != 'other' and float(ph[i, k]) > 0.55:
                x1, y1, x2, y2 = signs[i]
                out['hazard'], out['hazard_box'] = names[k], [x1 / w, y1 / h, x2 / w, y2 / h]
        if faces:   # always true: face boxes + the three strips
            names, pp = self.probs(im[2 + len(signs):], self.banks['PERSON'])
            paper = pp[:, names.index('paper')]
            i = int(paper.argmax())
            if float(paper[i]) > 0.6:
                x1, y1, x2, y2 = faces[i]
                out['survivor'], out['survivor_box'] = True, [x1 / w, y1 / h, x2 / w, y2 / h]
                out['survivor_p'] = float(paper[i])
        return out


# ---------------- reporter ----------------
class Reporter:
    """Keeps the latest wanted payload per task; a worker thread sends it until the server answers."""
    def __init__(self, node):
        self.node, self.lock, self.wake = node, threading.Lock(), threading.Event()
        self.want, self.sent, self.info = {}, {}, {t: {'status': 'waiting'} for t in TASKS}
        self.moving = {}                    # integration: task -> (new payload key, since) waiting to settle
        threading.Thread(target=self.run, daemon=True).start()

    def submit(self, task_id, scene_type='', label='', pos=None, message='', why=''):
        if pos is None and TASKS[task_id] != 'qr':
            # no position at all: the server needs two numbers, and label + scene_type still score without a
            # right pos -> the last cell seen with a good pose, else the start cell
            pos = self.node.last_good_cell or (0.0, 0.0)
            why += f', pos {list(pos)} only a placeholder'
        p = {'group_id': GROUP_ID or 'group14_XXXX', 'task_id': task_id, 'task_type': TASKS[task_id],
             'scene_type': scene_type, 'label': label, 'pos': list(pos) if pos is not None else None,
             'message': message}
        err = validate(p, check_group=not DRY_RUN)
        with self.lock:
            if err:
                if self.info[task_id]['status'] == 'waiting':
                    self.info[task_id]['note'] = err
                return
            key = json.dumps({k: v for k, v in p.items() if k != 'group_id'}, sort_keys=True)
            if self.want.get(task_id, (None,))[0] == key:
                self.moving.pop(task_id, None)
                return
            # integration (real dog 25 Nov: M05 accepted 4 times at 4 positions): only the latest report counts,
            # so a flicker (cell, or a room vote see-sawing) can replace a good answer. A task already wanted
            # changes only once the new answer held POS_SETTLE_S (update_tasks runs every second).
            if task_id in self.want:
                cand = self.moving.get(task_id)
                if cand is None or cand[0] != key:
                    self.moving[task_id] = (key, time.time())
                    return
                if time.time() - cand[1] < POS_SETTLE_S:
                    return
                why += f', changed after holding {POS_SETTLE_S:.0f} s'
            self.moving.pop(task_id, None)
            self.want[task_id] = (key, p, why)
        self.wake.set()

    def run(self):
        while True:
            self.wake.wait(1.0)
            self.wake.clear()
            with self.lock:
                todo = [(t, k, p, why) for t, (k, p, why) in self.want.items()
                        if self.sent.get(t, (None, 0))[0] != k and time.time() - self.sent.get(t, (None, 0))[1] > MIN_RESEND_S]
            for tid, key, p, why in todo:
                res = {'status': 'dry-run'} if DRY_RUN else self.post(p)
                st = str(res.get('status', 'error'))
                if no_slot(res):
                    st = 'pending'
                with self.lock:
                    if st == 'error':
                        self.sent[tid] = (None, time.time())          # retry after MIN_RESEND_S
                    elif st == 'pending':
                        # real dog 26 Nov: "No active competition slot" before the slot opened lost
                        # M02-M04. Not done: send again in about NO_SLOT_RETRY_S
                        self.sent[tid] = (None, time.time() - MIN_RESEND_S + NO_SLOT_RETRY_S)
                    else:
                        self.sent[tid] = (key, time.time())           # accepted/rejected: resend only if it changes
                    self.info[tid] = {'status': st, 'payload': p, 'reply': res, 'why': why,
                                      'time': time.strftime('%H:%M:%S')}
                try:
                    with open(REPORT_LOG, 'a') as f:
                        f.write(json.dumps({'time': time.strftime('%H:%M:%S'), 'sent': p, 'reply': res}) + '\n')
                except OSError:
                    pass
                what = ' '.join(str(v) for v in (p['scene_type'], p['label'], p['pos'] if p['pos'] else '',
                                                 repr(p['message']) if p['message'] else '') if v != '')
                ev = eval_text(res)
                why_txt = res.get('reason') or ''
                self.node.event('REPORT', f'{tid} {p["task_type"]}: {what} -> {st.upper()}'
                                + (f'  [{ev}]' if ev else '') + (f' ({why_txt})' if why_txt else ''))
                wrong = arena_mismatch(res)
                if wrong:
                    self.node.event('WARN', f'!!! REPORTS ARE GOING TO ARENA {wrong}, EXPECTED {EXPECT_ARENA}: '
                                            f'restart the slot on arena {EXPECT_ARENA} !!!')

    @staticmethod
    def post(p):
        err = ''
        for attempt in range(3):
            try:
                req = urllib.request.Request(REPORT_URL, data=json.dumps(p).encode(), method='POST',
                                             headers={'Content-Type': 'application/json'})
                with urllib.request.urlopen(req, timeout=3.0) as r:
                    return json.loads(r.read().decode() or '{}')
            except urllib.error.HTTPError as e:
                try:
                    return json.loads(e.read().decode())
                except Exception:
                    return {'status': 'error', 'reason': f'HTTP {e.code}'}
            except Exception as e:
                err = str(e)
                time.sleep(0.5 * (attempt + 1))
        return {'status': 'error', 'reason': err}

    def snapshot(self):
        with self.lock:
            return json.loads(json.dumps(self.info))


# ---------------- the node ----------------
class SceneNew(Node):
    def __init__(self):
        super().__init__('scene_new5', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, SIM_TIME)])
        self.lock = threading.RLock()
        self.tf_buffer = Buffer(cache_time=Duration(seconds=30))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.img_msg = self.qr_msg = None
        self.scans = deque(maxlen=40)       # (stamp s, LaserScan) of the last ~4 s (10 Hz)
        self.scan_rx_t = None               # wall time of the last scan received (health warning)
        self.scan_cache = {}                # id(scan msg) -> scan in the arena frame (see scan_arena)
        self.Kc = None
        self.cam_frame = 'camera_color_optical_frame'
        self.qr_det = cv2.QRCodeDetector()
        self.qr_det2 = cv2.QRCodeDetectorAruco() if hasattr(cv2, 'QRCodeDetectorAruco') else None
        # integration (dog test 25 Nov): apt's OpenCV 4.5.4 on the VC is built without QUIRC, so
        # QRCodeDetector finds codes but never decodes them. pyzbar (libzbar0 + pip pyzbar) decodes
        # whenever OpenCV returns no text. Missing -> one warning, QR text stays OpenCV-only.
        self.zbar = qr_zbar_reader()           # None: warned once in publish_status
        # integration: apt's python3-opencv has no cv2.data (pip's has): look in /usr/share too
        _hc = [os.path.join(getattr(getattr(cv2, 'data', None), 'haarcascades', ''), 'haarcascade_frontalface_default.xml'),
               '/usr/share/opencv4/haarcascades/haarcascade_frontalface_default.xml',
               '/usr/share/opencv/haarcascades/haarcascade_frontalface_default.xml']
        self.face_det = cv2.CascadeClassifier(next((f for f in _hc if os.path.isfile(f)), _hc[0]))

        # state (guarded by self.lock)
        self.cells = {}                     # arena cell -> Counter(room -> score)
        self.survivors, self.hazards, self.objects = Things('survivor'), Things('hazard'), Things('object')
        self.signs = Things('sign')         # every warning sign (the 5 labels AND 'other', e.g. '!')
        self.sign_slot = None               # zoomed sign crop waiting for the VLM (served before views)
        self.sign_queried = {}              # sign cell -> wall time of its last zoom query
        self.qr_paired = set()              # (qr text, survivor id) already announced
        self.cur_room = None                # room the camera currently looks into (for 'ROOM a -> b')
        self.room_hist = deque(maxlen=60)   # (wall t, room, weight) of every room answer (rooms without TF)
        self.last_good_cell = None          # last cell looked into with a good pose (pos guess when TF is bad)
        self.qr_hits = deque(maxlen=200)    # (wall t, text) of every QR read (same-moment survivor pairing)
        self.pose_ok = None                 # last frame had a usable position (for 'position lost/back' events)
        self.cam_z0 = None                  # camera height at the first pose (pose sanity check)
        self.start_set = not START_AUTO     # arena origin known (auto: taken from the first robot pose)
        self.panel_stats = Counter()        # wall-panel measurements: used / why not
        self.range_stats = Counter()        # box ranges: scan / why not
        self.t_start = time.time()
        self.print_lock = threading.Lock()
        self.tty = sys.stdout.isatty()
        self.status_shown, self.status_t = '', 0.0
        self.qrs = {}                       # text -> {'xy','n','first','last'}
        self.events = deque(maxlen=200)
        self.view = {}                      # what the camera currently shows (for overlay)
        self.last_brain = None              # (time, mode, answer, cell)
        self.queried = {}                   # (cell, heading bin) -> (wall time, thumbnail) of last brain query
        self.task_why = {}

        # loop bookkeeping
        self.last_pose = None               # (wall t, yaw) of the camera at the last analysed frame
        self.frame_no, self.n_skipped = 0, Counter()
        self.qr_t = self.survivor_seen_t = self.qr_seen_t = 0.0
        self.qr_draw = []
        self.last_query_thumb = None
        self.ros_t_last = None
        self.stats = {'loop_ms': 0.0, 'brain_ms': 0.0, 'brain_n': 0, 'brain_err': 0}

        # brain thread: gets the newest candidate view only
        self.brain_mode = 'none'
        self.brain_slot, self.brain_cv = None, threading.Condition()
        self.backlog = deque()              # views pushed out of brain_slot before the VLM saw them (BACKLOG_N)
        self.clip = None
        self.reporter = Reporter(self)

        # raw=True: keep the serialized bytes and deserialize only the frames we actually use (30 Hz colour)
        self.create_subscription(CompressedImage, IMAGE_TOPIC, self.on_image,
                                 qos_profile_sensor_data, raw=True)
        # NO depth image (~147 Mbit/s per subscriber over the NUC link): ranges come from the LiDAR scan,
        # which main makes on the group computer itself
        self.create_subscription(LaserScan, SCAN_TOPIC, self.on_scan, qos_profile_sensor_data)
        # camera_info: read once, then unsubscribe (intrinsics don't change)
        self.cinfo_sub = self.create_subscription(CameraInfo, CINFO_TOPIC, self.on_cinfo,
                                                  qos_profile_sensor_data, raw=True)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.dbg_pub = self.create_publisher(Image, '/scene/debug_image', 1)
        self.dbgc_pub = self.create_publisher(CompressedImage, '/scene/debug_image/compressed', 1)
        self.marker_pub = self.create_publisher(MarkerArray, '/scene/markers', latched)
        self.status_pub = self.create_publisher(String, '/scene/status', latched)
        self.event_pub = self.create_publisher(String, '/scene/events', 20)
        self.qr_pub = self.create_publisher(String, '/scene/qr', 10)
        # integration: frame share, VLM hold, look requests (see the top of the file)
        self.frame_pub = self.create_publisher(CompressedImage, '/scene/frame', qos_profile_sensor_data)
        self.frame_t = 0.0
        self.judged_pub = self.create_publisher(String, '/scene/judged', 20)
        self.vlm_hold_until = 0.0
        self.look = None                    # {'id', 't' (wall time asked)} until a frame is judged for it
        self.img_rx_t = 0.0
        from std_msgs.msg import Float32
        self.create_subscription(Float32, '/scene/vlm_hold', self.on_vlm_hold, 10)
        self.create_subscription(String, '/scene/look', self.on_look, 10)

        threading.Thread(target=self.loop, daemon=True).start()
        threading.Thread(target=self.qr_loop, daemon=True).start()
        threading.Thread(target=self.brain_loop, daemon=True).start()
        self.create_timer(1.0, self.publish_status)
        self.create_timer(2.0, self.publish_markers)
        mode = 'DRY RUN (nothing sent to the scoring server)' if DRY_RUN else f'REPORTING to {REPORT_URL} as {GROUP_ID}'
        self.event('INFO', f'scene_new5 up: {mode}; brain={BRAIN_MODE}; m01={M01_LABEL or "any"}, '
                           f'm03 room={M03_ROOM or "any"}; frame={ARENA_FRAME}; ranges from {SCAN_TOPIC} (no depth image)'
                           + (' [bag/sim time]' if BAG else '')
                           + (f'; arena {EXPECT_ARENA} expected' if EXPECT_ARENA else ''))

    # ---------- inputs ----------
    def on_image(self, raw):
        self.img_msg = raw          # serialized CompressedImage
        self.qr_msg = raw
        now = time.time()
        self.img_rx_t = now
        # integration: the mission's photos / curtain check read this copy (no second pull over the link)
        if FRAME_HZ > 0 and now - self.frame_t >= 1.0 / FRAME_HZ and self.frame_pub.get_subscription_count():
            self.frame_t = now
            self.frame_pub.publish(raw)

    def on_vlm_hold(self, m):
        # integration: another VLM user (the curtain check) wants the gateway
        self.vlm_hold_until = time.time() + max(0.0, min(30.0, float(m.data)))

    def on_look(self, m):
        # integration: the mission stands square at a room: judge the next steady frame first
        try:
            d = json.loads(m.data)
        except ValueError:
            d = {'id': m.data}
        self.look = {'id': d.get('id'), 't': time.time()}
        self.event('INFO', f'room photo asked: "{self.look["id"]}"')
        if self.brain_mode == 'none':       # nobody to ask: say so at once, the mission does not wait
            self.publish_judged({'look': self.look['id'], 'brain': 'none'})
            self.look = None

    def gap_sleep(self, left, dt):
        """The pause between VLM queries, cut short to LOOK_GAP_S after the last query began
        while the mission waits for a room photo (real dog 26 Nov full6: 9 room photos, none
        answered within the mission's 8 s)."""
        end = time.monotonic() + max(0.0, left)
        start = time.monotonic() - dt
        while time.monotonic() < end:
            if (self.look is not None or (self.brain_slot or {}).get('look') is not None) and \
                    time.monotonic() - start >= LOOK_GAP_S:
                return
            time.sleep(0.1)

    def publish_judged(self, d):
        try:
            self.judged_pub.publish(String(data=json.dumps(d)))
        except Exception:
            pass

    def on_scan(self, msg):
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.scans and st < self.scans[-1][0] - 1.0:     # bag restarted: old scans are from the future
            self.scans.clear()
        self.scans.append((st, msg))
        self.scan_rx_t = time.time()

    def on_cinfo(self, raw):
        if self.Kc is not None:
            return
        m = deserialize_message(raw, CameraInfo)
        self.Kc = (m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height)
        if m.header.frame_id:
            self.cam_frame = m.header.frame_id

    # ---------- events ----------
    def event(self, kind, msg):
        t = time.time() - getattr(self, 't_start', time.time())
        e = {'t': f'{int(t // 60):02d}:{t % 60:04.1f}', 'clock': time.strftime('%H:%M:%S'), 'kind': kind, 'msg': msg}
        with self.lock:
            self.events.append(e)
        line = f'{e["t"]}  {kind:<8} {msg}'
        with self.print_lock:
            print(('\r\033[K' if getattr(self, 'tty', False) else '') + line, flush=True)
            self.status_shown, self.status_t = '', 0.0
        self.event_pub.publish(String(data=json.dumps(e)))
        try:
            with open(HISTORY_LOG, 'a') as f:
                f.write(json.dumps(e) + '\n')
        except OSError:
            pass
        self.show_status()

    def status_text(self):
        with self.lock:
            room = self.cur_room or 'unknown'
            qr = '-'
            recent = [(q.get('last', 0), k) for k, q in self.qrs.items() if time.time() - q.get('last', 0) < 3.0]
            if recent:
                qr = f'"{max(recent)[1][:40]}"'
            surv = 'YES' if time.time() - self.survivor_seen_t < 3.0 else '-'
            sign = '-'
            near = [t for t in self.signs.items if time.time() - t.last < 3.0]
            if near:
                t = max(near, key=lambda t: t.last)
                sign = t.label + (f" '{t.symbol}'" if t.symbol and t.label == 'other' else '')
            info = self.reporter.snapshot()
        sent = ' '.join(t + ('!' if info[t]['status'] == 'rejected' else '') for t in TASKS
                        if info[t]['status'] in ('accepted', 'dry-run', 'rejected')) or '-'
        return f'ROOM {room} | QR {qr} | SURVIVOR {surv} | SIGN {sign} | SENT {sent}'

    def show_status(self):
        if not getattr(self, 'tty', False) or not hasattr(self, 'reporter'):
            return
        n_surv = len([t for t in self.survivors.items if t.announced])
        totals = (f'   [survivors {n_surv}, QR codes {len(self.qrs)}, signs {len(self.signs.items)}, '
                  f'{self.brain_mode} {self.stats["brain_ms"] / 1000:.1f}s x{self.stats["brain_n"]}, '
                  f'loop {self.stats["loop_ms"]:.0f}ms]')
        line = '> ' + self.status_text() + totals
        width = shutil.get_terminal_size((100, 20)).columns
        line = line[:max(width - 1, 10)]
        now = time.time()
        with self.print_lock:
            if line == self.status_shown or now - self.status_t < 0.25:
                return
            self.status_shown, self.status_t = line, now
            sys.stdout.write('\r\033[K' + line)
            sys.stdout.flush()

    # ---------- geometry ----------
    def ensure_start(self, stamp):
        """--start=auto: the arena origin is the robot's pose the first time TF has one (start of the bag / run).
        Returns False while it is not known yet (no positions until then)."""
        if self.start_set:
            return True
        with self.lock:
            if self.start_set:
                return True
            tr = None
            for t in (self.tf_oldest('base_link'), Time.from_msg(stamp), Time()):
                if t is None:
                    continue
                try:
                    tr = self.tf_buffer.lookup_transform(ARENA_FRAME, 'base_link', t)
                    break
                except Exception:
                    tr = None
            if tr is None:
                return False
            R, p = tf_matrix(tr)
            START[:] = [float(p[0]), float(p[1]), math.atan2(R[1, 0], R[0, 0])]
            self.start_set = True
            self.scan_cache.clear()                     # scans placed with the old origin
            self.event('INFO', f'arena origin = robot pose at start: {ARENA_FRAME} ({START[0]:.2f}, {START[1]:.2f}), '
                               f'facing {math.degrees(START[2]):.0f} deg (--start=map to use the map frame as is)')
            return True

    def tf_oldest(self, frame):
        """Earliest time at which the whole chain ARENA_FRAME <- frame is in the TF buffer (= start of the bag /
        run), or None. The pose at the first processed frame was up to ~0.5 s later, with the dog already walking
        (upd_room: the origin then varied by 0.3 m between replays)."""
        try:
            import yaml
            frames = yaml.safe_load(self.tf_buffer.all_frames_as_yaml()) or {}
        except Exception:
            return None
        t, f = 0.0, frame
        for _ in range(10):
            info = frames.get(f)
            if not info:
                break
            t = max(t, float(info.get('oldest_transform', 0.0) or 0.0))
            f = info.get('parent')
            if f == ARENA_FRAME:
                return Time(seconds=t + 0.01, clock_type=self.get_clock().clock_type) if t > 0 else None
        return None

    def cam_tf(self, stamp, frame=None):
        """(R, t) camera->arena frame at the image time (falls back to latest), or None."""
        frame = frame or self.cam_frame
        try:
            tr = self.tf_buffer.lookup_transform(ARENA_FRAME, frame, Time.from_msg(stamp))
        except Exception:
            try:
                tr = self.tf_buffer.lookup_transform(ARENA_FRAME, frame, Time())
            except Exception:
                return None
        return tf_matrix(tr)

    # ---------- ranges from the LiDAR scan (scene_new5: no depth image) ----------
    def scan_at(self, stamp):
        """The scan nearest in time to an image stamp, in the arena frame (scan_arena), or None. Each is placed
        with TF at its own time, so a 10 Hz scan pairs with any camera frame up to SCAN_MAX_DT away."""
        scans = list(self.scans)
        if not scans:
            return None
        ts = stamp.sec + stamp.nanosec * 1e-9
        st, msg = min(scans, key=lambda s: abs(s[0] - ts))
        if abs(st - ts) > SCAN_MAX_DT:
            self.range_stats['scan too far in time'] += 1
            return None
        return self.scan_arena(msg)

    def scan_arena(self, msg):
        """LaserScan -> {'P': (N, 2) arena x, y of every beam's hit (NaN = no hit), 'open': (N,) beam with no
        return within range_max (open space), 'o': arena x, y of the scanner, 'n': N}, beams in scan (angle)
        order. Cached per message; None without TF at the scan's time."""
        hit = self.scan_cache.get(id(msg))
        if hit is not None and hit[0] is msg:
            return hit[1]
        try:
            tr = self.tf_buffer.lookup_transform(ARENA_FRAME, msg.header.frame_id, Time.from_msg(msg.header.stamp))
        except Exception as e:
            self.range_stats['no TF for the scan'] += 1
            if time.time() - getattr(self, '_scan_tf_warn_t', 0) > 10.0:
                self._scan_tf_warn_t = time.time()
                self.event('WARN', f'no TF {ARENA_FRAME} <- {msg.header.frame_id or "?"} at the scan time '
                                   f'({type(e).__name__}): no ranges for this scan')
            return None
        R, t = tf_matrix(tr)
        r = np.asarray(msg.ranges, np.float32)
        a = msg.angle_min + msg.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r >= max(msg.range_min, 0.05)) & (r <= msg.range_max)
        rr = np.where(ok, r, np.nan)
        pts = (np.stack([rr * np.cos(a), rr * np.sin(a), np.zeros_like(rr)], 1) @ R.T + t)[:, :2]
        c, s = math.cos(START[2]), math.sin(START[2])
        dx, dy = pts[:, 0] - START[0], pts[:, 1] - START[1]
        out = {'P': np.stack([c * dx + s * dy, -s * dx + c * dy], 1), 'open': np.isposinf(r),
               'o': np.array(map_to_arena(float(t[0]), float(t[1]))), 'n': len(r)}
        if len(self.scan_cache) > 8:
            self.scan_cache.clear()
        self.scan_cache[id(msg)] = (msg, out)
        return out

    def Kcolor(self, w, h):
        if self.Kc and self.Kc[4] == w and self.Kc[5] == h:
            return self.Kc[:4]
        k = w / 640.0                           # no camera_info (dog_2026-11-23): the Lite3's Gemini 335 values
        return tuple(v * k for v in K_COLOR_640)

    @staticmethod
    def cam_arena(pose):
        """Camera position (arena x, y) and rotation camera -> arena frame, from a map-frame pose."""
        R, t = pose
        c, s = math.cos(START[2]), math.sin(START[2])
        Rz = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])
        return np.array(map_to_arena(float(t[0]), float(t[1]))), Rz @ R

    def box_geom(self, pose, box, w, h, shrink=0.0):
        """(camera arena x, y; bearing of the box middle; half its width) in radians, at the box's middle row.
        shrink: drop this fraction of the box width at each side. None if the box looks (nearly) straight down."""
        c, Ra = self.cam_arena(pose)
        fx, fy, cx, cy = self.Kcolor(w, h)
        x1, y1, x2, y2 = box
        m, v = (x2 - x1) * shrink, (y1 + y2) / 2
        bs = []
        for u in (x1 + m, (x1 + x2) / 2, x2 - m):
            r = Ra @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
            if math.hypot(r[0], r[1]) < 0.2:
                return None
            bs.append(math.atan2(r[1], r[0]))
        wrap = lambda x: (x + math.pi) % (2 * math.pi) - math.pi
        half = max(abs(wrap(bs[0] - bs[1])), abs(wrap(bs[2] - bs[1])), math.radians(SCAN_MIN_WIDTH_DEG) / 2)
        return c, bs[1], half

    @staticmethod
    def beams_in(scan, c, bm, half, maxd=None):
        """Scan hits whose bearing from the camera (c) is within half of bm: (indices, horizontal distances)."""
        D = scan['P'] - c
        with np.errstate(invalid='ignore'):
            dist = np.hypot(D[:, 0], D[:, 1])
            rel = (np.arctan2(D[:, 1], D[:, 0]) - bm + np.pi) % (2 * np.pi) - np.pi
            sel = np.isfinite(dist) & (np.abs(rel) <= half) & (dist > 0.1)
            if maxd:
                sel &= dist <= maxd
        idx = np.nonzero(sel)[0]
        return idx, dist[idx]

    def box_range(self, pose, scan, box, w, h, near=False):
        """Horizontal distance (m) from the camera to what is in a colour-pixel box: scan beams under the middle
        half of the box. near: the nearer part (a sign in front of a wall - its box also shows the wall behind).
        None without pose / scan / beams."""
        if pose is None or scan is None or box is None:
            return None
        g = self.box_geom(pose, box, w, h, shrink=0.25)
        if g is None:
            return None
        idx, d = self.beams_in(scan, *g)
        if len(d) < 2:
            self.range_stats['no beams under the box'] += 1
            return None
        self.range_stats['scan'] += 1
        return float(np.percentile(d, 25) if near else np.median(d))

    def pose_sane(self, pose):
        """A walking dog's camera stays near its start height and roughly level. Odometry that drifts away
        (dog_2026-11-23: 1 m below the floor after 14 s, long before the 8 m arena guard) fails this."""
        R, t = pose
        if self.cam_z0 is None:
            self.cam_z0 = float(t[2])
        bad = None
        if abs(float(t[2]) - self.cam_z0) > POSE_Z_MAX:
            bad = f'camera height {float(t[2]) - self.cam_z0:+.2f} m from the start'
        elif abs(float(R[2, 2])) > POSE_TILT_MAX:
            bad = f'camera tilted {math.degrees(math.asin(min(1.0, abs(float(R[2, 2]))))):.0f} deg'
        if bad and time.time() - getattr(self, '_jump_warn_t', 0) > 10.0:
            self._jump_warn_t = time.time()
            self.event('WARN', f'{bad}: SLAM/odometry drifted? positions ignored until it is back')
        return bad is None

    def scan_panel(self, pose, scan, box, w, h):
        """The wall panel behind a colour-pixel box, from the scan (arena frame). The hits under the box are
        fitted with a line, which is grown beam by beam along the scan until it is left: a beam passing BEHIND
        the line (or with no return) = the gap at the panel end ('edge'), one hitting something in front =
        'near'. The LiDAR sees all round, so panel ends outside the camera's view are found too.
        Returns {'ends', 'kinds', 'length', 'dir', 'dist'} (arena frame) or None."""
        g = self.box_geom(pose, box, w, h)
        if g is None:
            return None
        c, bm, half = g
        idx, d = self.beams_in(scan, c, bm, half, PANEL_MAX_M)
        if len(idx) < SCAN_MIN_BEAMS:
            return None
        PA, opn, N, o = scan['P'], scan['open'], scan['n'], scan['o']
        P = PA[idx]
        for _ in range(2):                                      # line fit, dropping outliers (a prop in front)
            cen = P.mean(0)
            nvec = np.linalg.svd(P - cen)[2][1]
            r = np.abs((P - cen) @ nvec)
            keep = r < max(PANEL_TOL, np.percentile(r, 70))
            P, idx = P[keep], idx[keep]
            if len(P) < SCAN_MIN_BEAMS:
                return None

        def fit(P):
            cen = P.mean(0)
            _, _, vt = np.linalg.svd(P - cen)
            return cen, vt[0], vt[1], cen @ vt[1]

        cen, dvec, nvec, cn = fit(P)

        def grow(i, step):
            last, miss, noret = None, 0, False
            for k in range(N // 2):
                j = (i + step * k) % N
                p = PA[j]
                if np.isfinite(p[0]):
                    noret = False
                    if abs(p @ nvec - cn) < PANEL_TOL:
                        last, miss = j, 0
                        continue
                    u = p - o
                    rng = float(np.hypot(*u))
                    den = (u / max(rng, 1e-6)) @ nvec
                    s = (cn - o @ nvec) / den if abs(den) > 1e-6 else np.inf
                    if s <= 0 or rng > s + PANEL_JUMP:
                        return last, 'edge'                     # the beam passes the line: gap / open
                    if rng < s - PANEL_JUMP:
                        return last, 'near'                     # something in front of the panel
                else:
                    noret = bool(opn[j])                        # no return = open beyond; else too close
                miss += 1
                if miss > PANEL_MAX_MISS:
                    return last, ('edge' if noret else 'near')
            return last, 'border'

        # seeds in scan order (the scan wraps at +-180 deg): grow from the first and last one, refit on
        # everything found, grow again
        rel = (idx - idx[0] + N // 2) % N - N // 2
        lo, hi = int(idx[0] + rel.min()) % N, int(idx[0] + rel.max()) % N
        for _ in range(3):
            (ul, kl), (ur, kr) = grow(lo, -1), grow(hi, +1)
            if ul is None or ur is None:
                return None
            span = (ur - ul) % N
            cols = (ul + np.arange(span + 1)) % N
            Q = PA[cols]
            Q = Q[np.isfinite(Q[:, 0])]
            Q = Q[np.abs(Q @ nvec - cn) < PANEL_TOL]
            if len(Q) < SCAN_MIN_BEAMS:
                return None
            c2, d2, n2, cn2 = fit(Q)
            if abs(cn2 - cn) < 0.005 and abs(d2 @ dvec) > 0.9999:
                break
            cen, dvec, nvec, cn = c2, d2, n2, cn2
            lo, hi = ul, ur
        ends = [cen + ((PA[j] - cen) @ dvec) * dvec for j in (ul, ur)]
        return {'ends': ends, 'kinds': (kl, kr), 'length': float(np.linalg.norm(ends[1] - ends[0])),
                'dir': dvec, 'dist': float(abs(c @ nvec - cn))}

    def wall_cell(self, pose, scan, box, w, h, what='', old=None):
        """Cell of something on a wall panel, from the panel's centre and direction (from the scan), or None.
        The panel centre is snapped to the middle of the nearest cell edge (panels lie along the arena axes,
        posts every CELL); the thing is in the cell on the camera's side."""
        if box is None:
            return None
        info = {'what': what, 'old': cell_of(old) if old is not None else None}
        if pose is None or not self.pose_sane(pose):
            return self.panel_note(info, 'no pose')
        if scan is None:
            return self.panel_note(info, 'no scan')
        p = self.scan_panel(pose, scan, box, w, h)
        if p is None:
            return self.panel_note(info, 'no panel')
        info.update(length=round(p['length'], 2), kinds=p['kinds'], dist=round(p['dist'], 2))
        e0, e1 = p['ends']
        k0, k1 = p['kinds']
        if k0 == 'edge' and k1 == 'edge':
            if not (PANEL_LEN_OK[0] <= p['length'] <= PANEL_LEN_OK[1]):
                return self.panel_note(info, 'length')
            centre = 0.5 * (e0 + e1)
        elif k0 == 'edge' or k1 == 'edge':
            if not (PANEL_ONE_END_MIN <= p['length'] <= PANEL_LEN_OK[1]):
                return self.panel_note(info, 'length')
            a, b = (e0, e1) if k0 == 'edge' else (e1, e0)         # a = the end at a gap
            centre = a + (b - a) / max(np.linalg.norm(b - a), 1e-6) * (PANEL_LEN / 2)
        else:
            return self.panel_note(info, 'no gap seen')
        cam = self.cam_arena(pose)[0]
        along = p['dir']
        ang = math.degrees(math.atan2(along[1], along[0])) % 180.0
        off = min(ang, abs(ang - 90.0), 180.0 - ang)
        info.update(axis_err=round(off, 1))
        if off > PANEL_AXIS_TOL:
            return self.panel_note(info, 'not on an axis')
        if abs(ang - 90.0) < 45.0:                              # panel along arena y: on a line x = (i+0.5)*CELL
            ex, ey = (round(centre[0] / CELL - 0.5) + 0.5) * CELL, round(centre[1] / CELL) * CELL
            cell = (ex + math.copysign(CELL / 2, cam[0] - ex), ey)
        else:                                                   # along arena x: on a line y = (j+0.5)*CELL
            ex, ey = round(centre[0] / CELL) * CELL, (round(centre[1] / CELL - 0.5) + 0.5) * CELL
            cell = (ex, ey + math.copysign(CELL / 2, cam[1] - ey))
        resid = float(np.hypot(centre[0] - ex, centre[1] - ey))
        info.update(resid=round(resid, 2))
        if abs(centre[0] - ex) > PANEL_SNAP_TOL or abs(centre[1] - ey) > PANEL_SNAP_TOL:
            return self.panel_note(info, 'off the grid')
        cell = (round(cell[0], 2) + 0.0, round(cell[1], 2) + 0.0)
        info['cell'] = cell
        self.panel_note(info, 'used')
        return cell

    def panel_note(self, info, why):
        self.panel_stats[why] += 1
        if PANEL_LOG:
            try:
                with open(PANEL_LOG, 'a') as f:
                    f.write(json.dumps(dict(info, result=why, t=round(time.time(), 2)), default=str) + '\n')
            except OSError:
                pass
        return None

    def locate(self, pose, scan, box, w, h, lo=0.15, hi=NEAR_M, near=False):
        """Arena (x, y) of what is inside a colour-pixel box, pulled back off the wall; None without TF.
        Range from the scan along the box's bearing (DEFAULT_M without one)."""
        if pose is None or not self.pose_sane(pose):
            return None
        g = self.box_geom(pose, box, w, h)
        if g is None:
            return None
        c, bm, _ = g
        d = self.box_range(pose, scan, box, w, h, near)
        d = DEFAULT_M if d is None else min(max(d, lo), hi)
        d -= min(PULLBACK_M, 0.5 * d)
        a = (float(c[0] + d * math.cos(bm)), float(c[1] + d * math.sin(bm)))
        if max(abs(a[0]), abs(a[1])) > ARENA_MAX_M:      # odometry/SLAM jumped: don't place anything
            if time.time() - getattr(self, '_jump_warn_t', 0) > 10.0:
                self._jump_warn_t = time.time()
                self.event('WARN', f'position {a[0]:.1f},{a[1]:.1f} is outside the arena (> {ARENA_MAX_M} m from start): '
                                   'SLAM/odometry jumped? positions ignored until it is back')
            return None
        return a

    def locate_m(self, pose, scan, box, w, h, near=False):
        """integration (real dog 25 Nov: M05 sent at 4 positions): (xy, guess). xy only when the scan gave the
        range; a position on the 1 m default range is only a guess (its cell), so it never outvotes or moves a
        measured one."""
        xy = self.locate(pose, scan, box, w, h, near=near)
        if xy is None:
            return None, None
        if self.box_range(pose, scan, box, w, h, near) is None:
            self.range_stats['default range: guess only'] += 1
            return None, cell_of(xy)
        return xy, None

    def column_near(self, pose, scan, W, H, n):
        """(n,) bool per image column band: the scan's nearest hit along it is within NEAR_M (not lab clutter
        beyond the walls). None without hits."""
        c, Ra = self.cam_arena(pose)
        fx, fy, cx, cy = self.Kcolor(W, H)
        us = (np.arange(n) + 0.5) * W / n
        rays = Ra @ np.stack([(us - cx) / fx, np.zeros(n), np.ones(n)])
        bc = np.arctan2(rays[1], rays[0])
        D = scan['P'] - c
        ok = np.isfinite(D[:, 0])
        if not ok.any():
            return None
        D = D[ok]
        bear, dist = np.arctan2(D[:, 1], D[:, 0]), np.hypot(D[:, 0], D[:, 1])
        half = max(0.5 * (W / n) / fx, math.radians(0.4))
        rel = (bear[None, :] - bc[:, None] + np.pi) % (2 * np.pi) - np.pi
        dmin = np.where(np.abs(rel) <= half, dist[None, :], np.inf).min(1)
        return (dmin > 0.1) & (dmin < NEAR_M)

    @staticmethod
    def cam_yaw(pose):
        R, _ = pose
        z = R[:, 2]                         # optical axis in the arena frame
        return math.degrees(math.atan2(z[1], z[0]))

    # ---------- local loop ----------
    def loop(self):
        period = 1.0 / HZ
        while rclpy.ok():
            t0 = time.monotonic()
            try:
                self.analyse()
            except Exception as e:
                self.event('ERROR', f'analyse: {type(e).__name__}: {e}')
            self.stats['loop_ms'] = 0.9 * self.stats['loop_ms'] + 0.1 * (time.monotonic() - t0) * 1000
            time.sleep(max(0.05, period - (time.monotonic() - t0)))

    def check_time_jump(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.ros_t_last is not None and now < self.ros_t_last - 1.0:
            self.tf_buffer.clear()
            self.scan_cache.clear()
            self.last_pose = None
            self.event('INFO', f'time jumped back {self.ros_t_last - now:.0f} s - bag restarted/looped? '
                               'TF buffer cleared (tracks and reports kept)')
        self.ros_t_last = now

    def analyse(self):
        raw, self.img_msg = self.img_msg, None
        if raw is None:
            return
        msg = deserialize_message(raw, CompressedImage)
        self.check_time_jump()
        if msg.header.frame_id:
            self.cam_frame = msg.header.frame_id
        pose = self.cam_tf(msg.header.stamp) if self.ensure_start(msg.header.stamp) else None
        now = time.time()
        stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # (1) motion gate BEFORE decoding: turning fast = blurred view + wrong cell
        turn = 0.0
        if pose is not None:
            yaw = self.cam_yaw(pose)
            if self.last_pose is not None and stamp_s - self.last_pose[0] > 1e-3:
                dyaw = (yaw - self.last_pose[1] + 180) % 360 - 180
                turn = abs(dyaw) / (stamp_s - self.last_pose[0])
            self.last_pose = (stamp_s, yaw)
        look = self.look if self.look is not None and self.img_rx_t >= self.look['t'] else None
        if turn > TURN_MAX_DPS and not (look and now - look['t'] > LOOK_MAX_S):
            self.n_skipped['turning'] += 1
            return
        # (2) half-size decode (cheap), full size only when it goes to the brain
        small = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
        if small is None:
            return
        self.frame_no += 1
        sh, sw = small.shape[:2]
        W, H = sw * 2, sh * 2
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        sharp = cv2.Laplacian(gray, cv2.CV_32F).var()
        scan = self.scan_at(msg.header.stamp)

        # (3) cheap cues (pixel boxes in full-resolution coordinates)
        signs = self.sign_boxes(small)
        faces = self.faces(gray) if self.frame_no % FACE_EVERY == 0 or now - self.survivor_seen_t < 5 else []
        props = self.prop_score(small, pose, scan, W, H)
        centre = (W * 0.3, H * 0.25, W * 0.7, H * 0.75)
        cd = self.box_range(pose, scan, centre, W, H)
        view_xy = self.locate(pose, scan, centre, W, H, VIEW_MIN_M, VIEW_MAX_M)
        view_cell = cell_of(view_xy) if view_xy is not None else None
        heading = None if pose is None else int(((self.cam_yaw(pose) - math.degrees(START[2])) % 360) // HEADING_BIN)
        if faces:
            self.survivor_seen_t = now
        ok = view_cell is not None
        if ok != self.pose_ok:
            if self.pose_ok is not None:
                self.event('INFO', 'position back: things are placed again' if ok else
                           'no usable position: still reporting labels/rooms; pos = last good cell '
                           f'{cell_txt(self.last_good_cell)} (a guess)')
            self.pose_ok = ok
        with self.lock:
            if ok:
                self.last_good_cell = view_cell
            self.view = {'cell': view_cell, 'props': props, 'sharp': sharp, 'range': cd, 'signs': signs,
                         'faces': faces, 'room': self.cell_room(view_cell)[0] if view_cell else self.recent_room(now)}
            self.track_room(view_cell)

        # (3b) warning sign in view: zoom it and ask the VLM about it alone (small stickers are unreadable
        #      in the full view). Once per sign cell per SIGN_REQUERY_S; without a position at most every
        #      SIGN_REQUERY_NOPOS_S.
        if signs and self.brain_mode == 'vlm':
            box = max(signs, key=lambda b: (b[2] - b[0]) * (b[3] - b[1]))
            sxy = self.locate(pose, scan, box, W, H)
            skey = cell_of(sxy) if sxy is not None else 'nopos'
            gap = SIGN_REQUERY_S if sxy is not None else SIGN_REQUERY_NOPOS_S
            if now - self.sign_queried.get(skey, -1e9) > gap and self.sign_slot is None:
                full = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
                x1, y1, x2, y2 = box
                pw, ph = 0.8 * (x2 - x1), 0.8 * (y2 - y1)
                crop = full[int(max(0, y1 - ph)):int(min(H, y2 + ph)), int(max(0, x1 - pw)):int(min(W, x2 + pw))]
                if crop.size:
                    f = max(1.0, 256.0 / max(crop.shape[:2]))
                    crop = cv2.resize(crop, None, fx=f, fy=f, interpolation=cv2.INTER_CUBIC)
                    self.sign_queried[skey] = now
                    wall = self.wall_cell(pose, scan, box, W, H, 'sign', sxy)
                    with self.brain_cv:
                        self.sign_slot = {'crop': crop, 'xy': sxy, 'key': skey, 't': now, 'wall': wall,
                                          'guess': self.last_good_cell, 'room': self.recent_room(now)}
                        self.brain_cv.notify()

        # (4) brain candidate: a new, sharp view (or one with strong cues)
        thumb = cv2.resize(gray, (32, 24), interpolation=cv2.INTER_AREA).astype(np.int16)
        cues = props > 0.04 or bool(signs) or bool(faces)
        new_view = (self.last_query_thumb is None or np.abs(thumb - self.last_query_thumb).mean() > SAME_VIEW_DIFF)
        key = (view_cell, heading if view_cell is not None else None)
        qt, qthumb = self.queried.get(key, (-1e9, None))
        revisit = REVISIT_S if view_cell is not None else NOPOS_REVISIT_S   # no position: limit by time + picture
        fresh = (now - qt > (revisit / (2 if cues else 1)) or qthumb is None
                 or np.abs(thumb - qthumb).mean() > OTHER_VIEW_DIFF)        # same cell, but a different picture
        reason = None
        flat = float(thumb.std()) < FLAT_STD   # integration: one flat colour (wall / floor point-blank)
        if sharp < BLUR_MIN and not cues:
            self.n_skipped['blank/blurry'] += 1
        elif flat and not cues:
            self.n_skipped['flat colour'] += 1
        elif cd is not None and cd < 0.25 and not cues:
            self.n_skipped['too close'] += 1
        elif not new_view:
            self.n_skipped['same view'] += 1
        elif not fresh:
            self.n_skipped['cell seen'] += 1
        else:
            reason = 'cues' if cues else 'new view'
        if look is not None and flat and not cues:
            # integration: the mission asked, but the camera sees one flat colour: say so at once (no VLM time)
            self.publish_judged({'look': look['id'], 'error': 'flat colour frame (wall or floor point-blank)'})
            self.look = None
            look = None
        if look is not None:                # integration: the mission asked for this view (a room photo)
            reason = 'look'
        if reason and self.brain_mode != 'none':
            full = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            with self.brain_cv:
                prio = (3 if look is not None else 2 if cues else 1, props)
                held_look = self.brain_slot is not None and self.brain_slot.get('look') is not None \
                    and look is None        # integration: a room photo slot is never bumped by a passing view
                if not held_look and (self.brain_slot is None or prio >= self.brain_slot['prio'] or
                                      now - self.brain_slot['t'] > 1.0):
                    old = self.brain_slot
                    if old is not None:                 # an unjudged view is replaced: keep it for later (upd_room:
                        self.keep_backlog(old)          # the kitchen survivor was in view 2-3 s during a VLM stall)
                    self.brain_slot = {'img': full, 'stamp': stamp_s, 'stamp_msg': msg.header.stamp, 'pose': pose, 'scan': scan, 'key': key, 'thumb': thumb,
                                       'signs': signs, 'faces': faces, 'prio': prio, 't': now, 'reason': reason,
                                       'guess': self.last_good_cell,
                                       'look': look['id'] if look is not None else None}
                    if look is not None:
                        self.look = None
                    self.brain_cv.notify()

        self.draw_debug(small, signs, faces)
        self.show_status()

    def track_room(self, cell):
        """'ROOM a -> b' when the room the camera looks into changes (decided cells only; lock held)."""
        if cell is None or cell not in self.cells:
            return
        r, _ = self.cell_room(cell)
        if r is None:
            top = self.cells[cell].most_common(1)
            if not top or top[0][0] != 'none' or top[0][1] < 0.9:
                return                                          # undecided: keep showing the last room
            r = 'none'
        if r != (self.cur_room or 'none'):
            self.event('ROOM', f'{self.cur_room or "none"} -> {r}  (cell {list(cell)})')
        self.cur_room = r

    def prop_score(self, small, pose, scan, W, H):
        """Fraction of NEAR pixels that look like coloured props (not OSB, not grey board, not floor)."""
        hsv = cv2.cvtColor(cv2.resize(small, (80, 60), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2HSV)
        hh, s, v = hsv[..., 0].astype(np.int16), hsv[..., 1], hsv[..., 2]
        osb = (hh >= 8) & (hh <= 30) & (s < 170)               # tan chipboard
        colourful = (s > 90) & (v > 60) & ~osb
        if pose is not None and scan is not None:
            near = self.column_near(pose, scan, W, H, 80)       # per column: the scan's hit along it
            if near is not None:
                colourful &= near[None, :]                      # far = lab clutter over the walls
        return float(colourful.mean())

    @staticmethod
    def sign_boxes(small):
        """Yellow warning triangles (the 5 official signs: yellow, black border, black pictogram), pointing up.
        Strict path (= scene_new2): solid yellow triangle with a dark pictogram inside.
        Relaxed path, for big pictograms that cut into the yellow (radiation trefoil): the yellow hull is a clean
        triangle, yellow + pictogram fill it, and all three sides have a dark border just outside.
        Returns full-resolution boxes. Bags: same hits as scene_new2 plus the radioactive sign in
        dog_2026-11-23 (50-57 s); elsewhere only 1 extra frame (samplelayout_inside 133 s)."""
        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        m = cv2.inRange(hsv, (15, 60, 90), (35, 255, 255))
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        H, W = m.shape
        out = []
        for c in sorted(cnts, key=cv2.contourArea, reverse=True):
            a = cv2.contourArea(c)
            if a < 60:
                break
            x, y, bw, bh = cv2.boundingRect(c)
            if not (0.7 < bw / bh < 1.6) or max(bw, bh) < SIGN_MIN_PX:
                continue
            tri_a, tri = cv2.minEnclosingTriangle(c.astype(np.float32))   # integration: OpenCV 4.5 wants float32
            if tri_a <= 0:
                continue
            ys = np.sort(tri[:, 0, 1])
            if ys[1] - ys[0] < 0.5 * bh:                                # warning triangles point UP
                continue
            g = gray[y:y + bh, x:x + bw]
            fill = m[y:y + bh, x:x + bw] > 0
            ref = np.median(g[fill])
            dark = g < 0.6 * ref
            inner = dark[bh // 3:5 * bh // 6, bw // 3:2 * bw // 3]
            if inner.size == 0 or inner.mean() < 0.04:                  # needs a dark pictogram inside
                continue
            hull = cv2.convexHull(c)
            ha = max(cv2.contourArea(hull), 1)
            if not (a / tri_a >= 0.7 and a / ha >= 0.85):               # strict path failed: try the relaxed one
                if ha / tri_a < 0.92:
                    continue
                hm = np.zeros((bh, bw), np.uint8)
                cv2.drawContours(hm, [(hull - [x, y]).astype(np.int32)], -1, 1, -1)   # integration: int32 for OpenCV 4.5
                hm = hm > 0
                if ((fill | dark) & hm).sum() / hm.sum() < 0.88:
                    continue
                k = max(2, int(0.12 * max(bw, bh)))
                inside = np.zeros((H, W), np.uint8)
                cv2.drawContours(inside, [hull], -1, 1, -1)
                ring = (cv2.dilate(inside, np.ones((2 * k + 1, 2 * k + 1), np.uint8)) > 0) & (inside == 0)
                T = tri[:, 0, :]
                ok = True
                for i in range(3):                                      # each side: dark border outside
                    side = np.zeros((H, W), np.uint8)
                    cv2.line(side, tuple(int(v) for v in T[i]), tuple(int(v) for v in T[(i + 1) % 3]), 1, 2 * k + 1)
                    r = ring & (side > 0)
                    if not r.any() or (gray[r] < 0.6 * ref).mean() < 0.4:
                        ok = False
                        break
                if not ok:
                    continue
            out.append((2 * x, 2 * y, 2 * (x + bw), 2 * (y + bh)))
            if len(out) >= 5:
                break
        return out

    def faces(self, gray):
        if self.face_det.empty():           # integration: no cascade file found
            return []
        fs = self.face_det.detectMultiScale(gray, scaleFactor=1.2, minNeighbors=5, minSize=(14, 14))
        out = []
        for x, y, w, h in (fs if len(fs) else []):
            # poster = face + shoulders below it: widen the box (2x full-res coordinates)
            out.append((2 * max(x - w, 0), 2 * max(y - h // 2, 0), 2 * min(x + 2 * w, gray.shape[1]),
                        2 * min(y + 4 * h, gray.shape[0])))
        return out[:3]

    # ---------- QR ----------
    def qr_loop(self):
        while rclpy.ok():
            now = time.time()
            active = now - self.survivor_seen_t < QR_ACTIVE_S or now - self.qr_seen_t < QR_ACTIVE_S
            time.sleep(1.0 / (QR_HZ_ACTIVE if active else QR_HZ))
            raw, self.qr_msg = self.qr_msg, None
            if raw is None:
                continue
            try:
                self.read_qr(deserialize_message(raw, CompressedImage))
            except Exception as e:
                self.event('ERROR', f'qr: {type(e).__name__}: {e}')

    def read_qr(self, msg):
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        if img is None:
            return
        found = []
        for det in filter(None, (self.qr_det, self.qr_det2)):
            ok, texts, pts, _ = det.detectAndDecodeMulti(img)
            if ok and pts is not None:
                self.qr_seen_t = time.time()
                found = [(t, p) for t, p in zip(texts, pts) if t]
                if found:
                    break
                for p in pts:                                  # located but unreadable: zoom + sharpen
                    x, y, bw, bh = cv2.boundingRect(p.astype(np.float32))
                    m = int(0.2 * max(bw, bh))
                    roi = img[max(y - m, 0):y + bh + m, max(x - m, 0):x + bw + m]
                    if roi.size == 0:
                        continue
                    g = cv2.resize(roi, None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC)
                    g = cv2.addWeighted(g, 1.8, cv2.GaussianBlur(g, (0, 0), 3), -0.8, 0)
                    t, _, _ = self.qr_det.detectAndDecode(g)
                    if t:
                        found.append((t, p))
                if found:
                    break
        if not found and self.zbar is not None:      # integration: OpenCV without QUIRC decodes nothing
            found = self.zbar(img)
            if not found:                             # far code (~60-120 px): whole frame 2x + sharpen (~20 ms)
                g = cv2.resize(img, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
                g = cv2.addWeighted(g, 1.8, cv2.GaussianBlur(g, (0, 0), 3), -0.8, 0)
                found = [(t, q / 2.0) for t, q in self.zbar(g)]
            if not found:                             # smaller still: zoom + sharpen what OpenCV located
                ok, pts = self.qr_det.detectMulti(img)
                for p in (pts if ok and pts is not None else []):
                    x, y, bw, bh = cv2.boundingRect(p.astype(np.float32))
                    m = int(0.2 * max(bw, bh))
                    x0, y0 = max(x - m, 0), max(y - m, 0)
                    roi = img[y0:y + bh + m, x0:x + bw + m]
                    if roi.size == 0:
                        continue
                    g = cv2.resize(roi, None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC)
                    g = cv2.addWeighted(g, 1.8, cv2.GaussianBlur(g, (0, 0), 3), -0.8, 0)
                    for t, _q in self.zbar(g):
                        found.append((t, p))
            if found:
                self.qr_seen_t = time.time()
        if not found:
            return
        H, W = img.shape[:2]
        pose = self.cam_tf(msg.header.stamp) if self.ensure_start(msg.header.stamp) else None
        scan = self.scan_at(msg.header.stamp)
        now = time.time()
        for text, p in found:
            x1, y1 = p.min(axis=0)
            x2, y2 = p.max(axis=0)
            xy, qg = self.locate_m(pose, scan, (x1, y1, x2, y2), W, H)
            wall = self.wall_cell(pose, scan, (x1, y1, x2, y2), W, H, f'qr {text[:30]}', xy)
            self.qr_draw = [(p / 2.0, text, now)] + [d for d in self.qr_draw if now - d[2] < 1.5][:3]
            with self.lock:
                self.qr_hits.append((now, text))
                q = self.qrs.get(text)
                new = q is None
                if new:
                    q = self.qrs[text] = {'pts': [], 'n': 0, 'first': now, 'rooms': Counter(), 'wall': Counter()}
                    self.qr_pub.publish(String(data=text))
                if wall is not None:
                    q['wall'][wall] += 1
                if xy is not None:
                    q['pts'] = (q['pts'] + [xy])[-20:]
                elif q.get('guess') is None:
                    q['guess'] = qg or self.last_good_cell
                rr = self.recent_room(now)
                if rr:
                    q['rooms'][rr] += 1
                # same moment: the survivor poster seen within QR_SAME_TIME_S carries this QR (only one; one the
                # VLM saw without a QR only if there is no other)
                cand = [t for t in self.survivors.items if abs(now - t.last) <= QR_SAME_TIME_S]
                if cand:
                    t = max(cand, key=lambda t: (t.label != 'noqr', t.last))
                    if t.qr != text:
                        self.attach_qr(t, text, 'same moment')
                if new:
                    near = [t for t in self.confirmed(self.survivors) if t.qr == text or self.qr_near(t) == text]
                    self.event('QR', f'"{text}" ' + (f'next to survivor #{near[0].id}' if near else
                                                     '(no survivor poster recognised nearby yet)'))
                    for t in near:
                        self.qr_paired.add((text, t.id))
                q['n'] += 1
                q['last'] = now
                self.update_tasks()

    # ---------- brain ----------
    def choose_brain(self):
        if BRAIN_MODE == 'none':
            return 'none'
        if BRAIN_MODE in ('vlm', 'auto') and GROUP_RE.fullmatch(GROUP_ID) and vlm_health():
            return 'vlm'
        if BRAIN_MODE == 'vlm':
            return 'vlm'                                       # forced: keep trying
        if BRAIN_MODE == 'clip' or BAG:
            return 'clip'                                      # local CLIP only when asked, or replaying a bag
        return 'none'                                          # on the robot: never load PyTorch next to Nav2/SLAM

    def brain_loop(self):
        checked, backoff = 0.0, 2.5
        while rclpy.ok():
            if time.time() - checked > 30.0:
                mode = self.choose_brain()
                checked = time.time()
                if mode != self.brain_mode:
                    why = '' if mode == 'vlm' else (' (no valid --group)' if not GROUP_RE.fullmatch(GROUP_ID)
                                                     else f' ({VLM_URL} unreachable)')
                    if mode == 'none':
                        why += ' - QR/cues only, VLM re-checked every 30 s'
                    self.event('INFO', f'brain: {mode}{why}')
                    self.brain_mode = mode
            if self.brain_mode == 'none':
                time.sleep(1.0)
                continue
            if time.time() < self.vlm_hold_until:   # integration: the curtain check has the gateway
                time.sleep(0.2)
                continue
            with self.brain_cv:
                if self.brain_slot is None and self.sign_slot is None and not self.backlog:
                    self.brain_cv.wait(1.0)
                # integration: a room photo the mission waits for goes before a sign crop
                look_wait = self.look is not None or (self.brain_slot is not None and
                                                      self.brain_slot.get('look') is not None)
                if look_wait:
                    sjob = None
                else:
                    sjob, self.sign_slot = self.sign_slot, None
                job = None
                if sjob is None:
                    # alternate new views and the backlog (new views alone would starve it while the dog moves)
                    look_first = self.brain_slot is not None and self.brain_slot.get('look') is not None
                    if self.backlog and not look_first and (self.brain_slot is None or getattr(self, '_last_live', False)):
                        while job is None and self.backlog:
                            old = self.backlog.popleft()
                            if time.time() - old['t'] <= BACKLOG_MAX_S:
                                job = old
                                job['reason'] = 'backlog'
                    if job is None:
                        job, self.brain_slot = self.brain_slot, None
                    self._last_live = job is not None and job.get('reason') != 'backlog'
            if sjob is not None:
                if self.brain_mode == 'vlm':
                    backoff = self.ask_sign(sjob, backoff)
                continue
            if job is None:
                continue
            mode = self.brain_mode
            t0 = time.monotonic()
            try:
                if mode == 'vlm':
                    img = job['img']
                    ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])
                    ans = vlm_ask(jpg.tobytes())
                else:
                    if self.clip is None:
                        self.event('INFO', 'loading local CLIP fallback (first use)...')
                        self.clip = ClipBrain()
                        self.event('INFO', 'CLIP ready')
                    ans = self.clip.ask(job['img'], job['signs'], job['faces'])
            except Exception as e:
                self.stats['brain_err'] += 1
                msg = str(e)
                if job.get('look') is not None:   # integration: the mission is waiting for this one
                    self.publish_judged({'look': job['look'], 'error': msg[:80]})
                if job['prio'][0] >= 2 and not job.get('retried'):  # a view with cues: try it once more later
                    job['retried'] = True
                    with self.brain_cv:
                        self.backlog.appendleft(job)
                if '429' in msg:                               # rate limited: back off (honour retry-after)
                    m = re.search(r'retry-after (\d+(?:\.\d+)?)', msg)
                    backoff = float(m.group(1)) if m else min(30.0, max(5.0, 2 * backoff))
                    self.event('WARN', f'VLM rate limit (HTTP 429): pausing queries {backoff:.0f} s')
                    time.sleep(backoff)
                    continue
                self.event('WARN', f'{mode} query failed: {msg}')
                if mode == 'vlm' and BRAIN_MODE == 'auto':
                    checked = 0.0                              # re-check health
                time.sleep(2.0)
                continue
            backoff = 2.5
            dt = time.monotonic() - t0
            self.stats['brain_ms'] = 1000 * dt if self.stats['brain_n'] == 0 else 0.8 * self.stats['brain_ms'] + 200 * dt
            self.stats['brain_n'] += 1
            self.last_query_thumb = job['thumb']
            self.queried[job['key']] = (time.time(), job['thumb'])
            try:
                self.digest(job, ans, mode)
            except Exception as e:
                self.event('ERROR', f'digest: {type(e).__name__}: {e} in {str(ans)[:120]}')
            # integration: what this view showed, for the mission (room photo wait, skip side looks)
            self.publish_judged({'look': job.get('look'), 'reason': job.get('reason'), 'stamp': job.get('stamp'),
                                 'brain': mode, 'scene_type': ans.get('scene_type'),
                                 'scene_confidence': ans.get('scene_confidence'),
                                 'objects': ans.get('objects') or [], 'hazard': ans.get('hazard'),
                                 'survivor': bool(ans.get('survivor')),
                                 'survivor_qr': ans.get('survivor_qr'), 'dt': round(dt, 2)})
            if job.get('look') is not None:
                self.event('INFO', f'room photo "{job["look"]}" judged in {dt:.1f} s: '
                                   f'{ans.get("scene_type")}')
            self.gap_sleep((VLM_MIN_GAP_S if mode == 'vlm' else CLIP_MIN_GAP_S) - dt, dt)

    def near_w(self, pose, scan, box, w, h):
        """Weight of a view's room vote for a thing in it: the view's scene_type is the room around the camera,
        so a thing far away (likely in the next cell) gets a weak vote (upd_room: the market sign seen from inside
        the kitchen at 1.3 m -> 'kitchen')."""
        d = self.box_range(pose, scan, box, w, h, near=True)
        return 1.0 if d is None or d <= 1.2 else 0.3

    def keep_backlog(self, job):
        """Keep an unjudged view for later: one per BACKLOG_GAP_S of camera time, cue views kept over plain ones
        when full. brain_cv held."""
        if self.backlog and abs(job['stamp'] - self.backlog[-1]['stamp']) < BACKLOG_GAP_S:
            if (job['prio'][0], float(job['prio'][1])) > (self.backlog[-1]['prio'][0], float(self.backlog[-1]['prio'][1])):
                self.backlog[-1] = job          # same moment: keep the one with more cues
            return
        self.backlog.append(job)
        while len(self.backlog) > BACKLOG_N:
            plain = [i for i, j in enumerate(self.backlog) if j['prio'][0] < 2]
            del self.backlog[plain[0] if plain else 0]          # by index: the jobs hold numpy arrays

    def ask_sign(self, job, backoff):
        """Zoomed warning-sign crop -> VLM -> signs (+ hazards for the 5 M02 labels). Returns the new backoff."""
        t0 = time.monotonic()
        try:
            ok, jpg = cv2.imencode('.jpg', job['crop'], [cv2.IMWRITE_JPEG_QUALITY, 90])
            ans = vlm_ask(jpg.tobytes(), SIGN_PROMPT)
        except Exception as e:
            msg = str(e)
            if '429' in msg:
                m = re.search(r'retry-after (\d+(?:\.\d+)?)', msg)
                backoff = float(m.group(1)) if m else min(30.0, max(5.0, 2 * backoff))
                self.event('WARN', f'VLM rate limit (HTTP 429): pausing queries {backoff:.0f} s')
                self.sign_queried.pop(job['key'], None)        # try this sign again later
                time.sleep(backoff)
            else:
                self.event('WARN', f'sign query failed: {msg}')
                time.sleep(2.0)
            return backoff
        if VERBOSE:
            self.event('BRAIN', f'vlm sign at {job["key"]}: {json.dumps(ans)[:200]}')
        is_sign = ans.get('is_warning_sign') in (True, 'true', 'yes', 1)
        hz = str(ans.get('hazard', 'none')).strip().lower().replace(' ', '_')
        sym = str(ans.get('symbol') or '').strip()[:30]
        try:
            conf = max(0.0, min(1.0, float(ans.get('confidence', 0.7))))
        except (TypeError, ValueError):
            conf = 0.7
        if is_sign and hz != 'none':
            now = time.time()
            self.add_sign(hz if hz in HAZARD_LABELS else 'other', sym, job['xy'], conf, now, 'zoom',
                          None, job.get('guess'), job.get('wall'))       # a crop shows no room: room_around() decides
        time.sleep(max(0.0, VLM_MIN_GAP_S - (time.monotonic() - t0)))
        return 2.5

    def add_sign(self, label, symbol, xy, weight, now, how, room=None, guess=None, wall=None, room_w=None):
        """Every warning sign goes to self.signs; the 5 official labels also to self.hazards (M02). Lock-safe.
        xy None = no position: still counted (label + room score), pos = guess."""
        with self.lock:
            t = self.signs.add(label, xy, weight, now, room, guess, wall=wall, room_w=room_w)
            if symbol:
                t.symbol = symbol
            room = self.room_of(t)[0]
            if label in HAZARD_LABELS:
                self.hazards.add(label, xy, weight, now, room, guess, wall=wall, room_w=room_w)
            if not t.announced:
                t.announced = True
                what = (f'{label} sign' if label in HAZARD_LABELS else
                        f"warning sign '{symbol or '?'}' (not one of the 5 M02 labels - shown, not reported)")
                self.event('HAZARD', f'{what} at {self.where(t)} (room {room or "?"}, {how})')
            self.update_tasks()

    def recent_room(self, now, window=ROOM_WINDOW_S):
        """Room of the last few seconds of answers (for things seen without a position, or close-ups that
        show no room). Weighted, newer answers count more. None if no room is clearly ahead."""
        votes = Counter()
        for t, r, w in self.room_hist:
            age = now - t
            if 0 <= age <= window and r != 'none':
                votes[r] += w * (1.0 - 0.5 * age / window)
        if not votes:
            return None
        top = votes.most_common(2)
        r, s = top[0]
        s2 = top[1][1] if len(top) > 1 else 0.0
        return r if s >= ROOM_RECENT_MIN and s > 1.5 * s2 else None

    def survivor_kind(self, ans, job):
        """'qr' (M03) / 'noqr' (M05) / 'unk' for a survivor poster in this view, and the QR text if one was
        read at the same moment."""
        text = None
        t_view = job['t']
        hits = [(abs(t - t_view), q) for t, q in self.qr_hits if abs(t - t_view) <= QR_SAME_TIME_S]
        if hits:
            text = min(hits)[1]
        sq = ans.get('survivor_qr')
        if text or sq in (True, 'true', 'yes', 1):
            return 'qr', text
        if sq in (False, 'false', 'no', 0):
            return 'noqr', None
        return 'unk', None              # can't tell (far / CLIP): own track, decided by a QR read or later

    def attach_qr(self, t, text, how):
        """A QR belongs to survivor t: it is the M03 survivor. A 'noqr' track becomes 'qr' (merged into an
        existing 'qr' track of the same poster). Lock held."""
        t.qr = text
        if t.label == 'qr':
            return t
        others = [o for o in self.survivors.items if o is not t and o.label == 'qr'
                  and (o.qr in (None, text)) and
                  (not o.pts or not t.pts or math.dist(o.xy(), t.xy()) < MERGE_M)]
        if others:
            o = max(others, key=lambda o: o.score)
            o.pts = (o.pts + t.pts)[-40:]
            o.n += t.n
            o.score += t.score
            o.rooms.update(t.rooms)
            o.last = max(o.last, t.last)
            o.qr = text
            o.guess = o.guess or t.guess
            o.announced = o.announced or t.announced
            self.survivors.items.remove(t)
            t = o
        else:
            t.label = 'qr'
        self.event('SURVIVOR', f'#{t.id} has QR "{text[:40]}" ({how}) -> conscious survivor (M03)')
        return t

    def digest(self, job, ans, mode):
        """Turn one brain answer into votes and sightings."""
        img, pose, scan = job['img'], job['pose'], job['scan']
        H, W = img.shape[:2]
        wgt = VLM_WEIGHT if mode == 'vlm' else CLIP_WEIGHT
        room = str(ans.get('scene_type', 'none')).strip().lower().replace(' ', '_')
        room = room if room in SCENE_TYPES else 'none'
        try:
            conf = max(0.0, min(1.0, float(ans.get('scene_confidence', 0.5))))
        except (TypeError, ValueError):
            conf = 0.5
        now = time.time()
        cell = job['key'][0]
        if VERBOSE:
            self.event('BRAIN', f'{mode} {job["reason"]} t={job["stamp"]:.1f} cell={cell}: {json.dumps(ans)[:300]}')
        guess = job.get('guess')
        with self.lock:
            self.last_brain = (now, mode, ans, cell)
            self.room_hist.append((job['t'], room, wgt * conf))
            if cell is not None:
                c = self.cells.setdefault(cell, Counter())
                before = self.cell_room(cell)[0]
                c[room] += wgt * conf * (0.5 if room == 'none' else 1.0)   # 'none' votes are weaker
                after = self.cell_room(cell)[0]
                if after != before and after:
                    self.event('ROOM', f'cell {list(cell)} is a {after}  '
                                       f'({", ".join(f"{k} {v:.1f}" for k, v in c.most_common(2))})')
                self.track_room(cell)
            else:
                # no position: the room is the vote of the last few seconds of answers
                r = self.recent_room(now)
                if r and r != self.cur_room:
                    self.event('ROOM', f'{self.cur_room or "none"} -> {r}  (no position: last {ROOM_WINDOW_S:.0f} s of views)')
                    self.cur_room = r
            # room for things in this view: this answer's room, else the last few seconds' room
            seen_room = room if room != 'none' else None    # direct evidence only; else room_around() later
            # objects
            boxes = ans.get('object_boxes') or {}
            for lb in ans.get('objects') or []:
                lb = str(lb).strip().lower().replace(' ', '_')
                if lb not in OBJECT_LABELS:
                    continue
                b = norm_box(boxes.get(lb), W, H) if isinstance(boxes, dict) else None
                bb = b or (W * .3, H * .3, W * .7, H * .7)
                xy, g2 = self.locate_m(pose, scan, bb, W, H, near=True)
                t = self.objects.add(lb, xy, wgt, now, seen_room, g2 or guess,
                                     room_w=wgt * conf * self.near_w(pose, scan, bb, W, H))
                if t.n == CONFIRM_N[mode]:
                    self.event('OBJECT', f'{lb} confirmed at {self.where(t)}'
                               + f' (room {self.room_of(t)[0] or "?"})')
            # hazard sign
            hz = str(ans.get('hazard', 'none')).strip().lower().replace(' ', '_')
            if hz in HAZARD_LABELS or hz == 'other':
                b = norm_box(ans.get('hazard_box'), W, H) or (job['signs'][0] if job['signs'] else None)
                bb = b or (W * .3, H * .3, W * .7, H * .7)
                xy, g2 = self.locate_m(pose, scan, bb, W, H, near=True)
                wall = self.wall_cell(pose, scan, b, W, H, f'hazard {hz}', xy) if b else None
                self.add_sign(hz, str(ans.get('hazard_symbol') or '')[:30], xy, wgt, now, 'view', seen_room, g2 or guess, wall,
                              room_w=wgt * conf * self.near_w(pose, scan, bb, W, H))
            # survivor poster: with a QR = M03 ('qr'), without = M05 ('noqr')
            if ans.get('survivor') in (True, 'true', 'yes', 1):
                b = norm_box(ans.get('survivor_box'), W, H) or (job['faces'][0] if job['faces'] else None)
                xy, g2 = self.locate_m(pose, scan, b or (W * .3, H * .2, W * .7, H * .8), W, H)
                wall = self.wall_cell(pose, scan, b, W, H, 'survivor', xy) if b else None
                kind, text = self.survivor_kind(ans, job)
                try:
                    sp = float(ans.get('survivor_p', wgt))
                except (TypeError, ValueError):
                    sp = wgt
                # 'qr' / 'noqr': one target each, so same label = same survivor. 'unk' only within one look.
                t = self.survivors.add(kind, xy, sp, now, seen_room, g2 or guess, room_w=wgt * conf,
                                       nopos_merge_s=5.0 if kind == 'unk' else None, wall=wall)
                self.survivor_seen_t = now
                if text and t.qr != text:
                    t = self.attach_qr(t, text, 'same moment')
                if not t.announced and (t.n >= CONFIRM_N[mode] or t.score >= CONFIRM_SCORE):
                    t.announced = True
                    p = ans.get('survivor_p')
                    what = {'qr': 'with QR (conscious, M03)', 'noqr': 'without QR (M05)'}.get(
                        t.label, '(QR not judged yet)')
                    self.event('SURVIVOR', f'#{t.id} poster {what}' + (f' (paper {p:.2f})' if isinstance(p, float) else '')
                                           + f' at {self.where(t)}'
                                           + f' (room {self.room_of(t)[0] or "?"})')
            found = bool(ans.get('objects')) or hz in HAZARD_LABELS or ans.get('survivor') in (True, 'true', 'yes', 1)
            if found and mode != 'vlm':
                self.queried[job['key']] = (now - REVISIT_S + 3.0, None)   # look again soon to confirm it
            self.update_tasks()

    # ---------- reasoning ----------
    def cell_room(self, cell):
        """(room, score) of an arena cell if confirmed, else (None, 0)."""
        c = self.cells.get(cell)
        if not c:
            return None, 0.0
        rooms = sorted(((v, k) for k, v in c.items() if k != 'none'), reverse=True)
        if not rooms:
            return None, c.get('none', 0.0)
        s, r = rooms[0]
        s2 = rooms[1][0] if len(rooms) > 1 else 0.0
        # 'none' views (a wall of the room, a bad angle) only undo a room if they clearly dominate
        if s >= ROOM_ENTER and s - s2 >= ROOM_MARGIN and c.get('none', 0.0) < 2.0 * s:
            return r, s
        return None, s

    def room_of(self, thing):
        cell = thing.cell()
        if cell is not None:
            r, _ = self.cell_room(cell)
            if r:
                return r, 'cell vote'
            if thing.kind in ('hazard', 'object') and time.time() - thing.first < OWN_CELL_WAIT_S:
                # integration (real dog 26 Nov full3: radioactive at [0,-1.02] sent as 'clinic', the room
                # in view at [2.04,0]): a sign / object with a cell waits for that cell's own vote first
                return None, ''
        if thing.rooms:
            return thing.rooms.most_common(1)[0][0], 'seen with'
        r = self.room_around(thing.first, thing.last)
        if r:
            return r, 'views around it'
        if thing.kind == 'object' and thing.label in LABEL_ROOM_HINT:
            return LABEL_ROOM_HINT[thing.label], 'label hint'
        r = self.room_before(thing.first)
        if r:
            return r, 'last room before'
        # integration (real dog 26 Nov full2: survivor #2 seen at 1:09 and never reported, M05 'waiting' all run):
        # after ROOM_GUESS_S with no room from any view, the nearest decided room cell, so it is sent at all (a
        # better answer later replaces it)
        if thing.kind == 'survivor' and time.time() - thing.first > ROOM_GUESS_S and thing.xy() is not None:
            best, bd = None, ROOM_GUESS_M
            for c in list(self.cells):
                rc, _ = self.cell_room(c)
                d = math.dist(c, thing.xy())
                if rc and d < bd:
                    best, bd = rc, d
            if best:
                return best, f'nearest room cell {bd:.1f} m (guess)'
        return None, ''

    def room_around(self, t1, t2, pad=ROOM_WINDOW_S / 2):
        """Room voted by the answers from pad s before the first to pad s after the last sighting (later
        answers count too: the robot usually turns from a close-up to the room). Lock held."""
        votes = Counter()
        for t, r, w in self.room_hist:
            if t1 - pad <= t <= t2 + pad and r != 'none':
                votes[r] += w
        if not votes:
            return None
        top = votes.most_common(2)
        s, s2 = top[0][1], (top[1][1] if len(top) > 1 else 0.0)
        return top[0][0] if s >= ROOM_RECENT_MIN and s > 1.5 * s2 else None

    def room_before(self, t0):
        """Last room any answer named up to t0 (+2 s) - a guess for close-ups that show no room. Lock held."""
        for t, r, w in reversed(self.room_hist):
            if t <= t0 + 2.0 and r != 'none' and w >= 0.3:
                return r
        return None

    def confirmed(self, things):
        """Seen often/surely enough. A position is NOT required: label + scene_type score on their own."""
        need = CONFIRM_N.get(self.brain_mode, 2)
        return [t for t in things.items if t.n >= need or t.score >= CONFIRM_SCORE]

    @staticmethod
    def pick(things):
        """Best target; at a similar score one with a measured position beats one with only a guess."""
        return max(things, key=lambda t: t.score + (0.5 if t.measured() else 0.0))

    @staticmethod
    def where(t):
        c = t.cell()
        return 'pos unknown' if c is None else cell_txt(c) + ('' if t.measured() else ' (pos guessed)')

    @staticmethod
    def why_pos(t):
        return '' if t.measured() else (', pos guessed' if t.cell() is not None else ', no pos')

    def qr_near(self, thing):
        tc = thing.xy()
        best, bd = None, QR_PAIR_M
        for text, q in self.qrs.items():
            if q['pts'] and tc is not None:
                qc = np.median(np.array(q['pts']), axis=0)
                d = math.hypot(qc[0] - tc[0], qc[1] - tc[1])
                if d < bd:
                    best, bd = text, d
        return best

    def update_tasks(self):
        rp = self.reporter
        # M01 object
        # Missions may come in any order: each is (re)sent as soon as its target is known; only the latest valid
        # submission per task counts, so a better answer later simply replaces it.
        # M01 object (always hand_tools)
        objs = [t for t in self.confirmed(self.objects) if not M01_LABEL or t.label == M01_LABEL]
        if objs:
            t = self.pick(objs)
            r, src = self.room_of(t)
            rp.submit('M01', r or '', t.label, t.cell(),
                      why=f'{t.label} #{t.id} seen {t.n}x, room by {src}{self.why_pos(t)}')
        # M02 hazard
        hz = self.confirmed(self.hazards)
        if hz:
            t = self.pick(hz)
            r, src = self.room_of(t)
            rp.submit('M02', r or '', t.label, t.cell(),
                      why=f'{t.label} #{t.id} seen {t.n}x, room by {src}{self.why_pos(t)}')
        # survivors: a QR-less one found by map distance to a QR read earlier/later is the M03 survivor too
        for t in list(self.survivors.items):
            if t.label in ('noqr', 'unk'):
                text = self.qr_near(t)
                if text:
                    self.attach_qr(t, text, 'next to it on the map')
                elif t.label == 'unk':
                    # integration (real dog 26 Nov full3: the clinic poster with the QR, 'unk' at 01:09, went
                    # out as M05): a QR read within 30 s of an undecided poster's sightings is its QR
                    for text_, q_ in list(self.qrs.items()):
                        if abs(q_['first'] - t.first) < 30.0 or abs(q_['first'] - t.last) < 30.0:
                            self.attach_qr(t, text_, 'read within 30 s of it')
                            break
        sv = self.confirmed(self.survivors)
        # M03: the conscious survivor = the one with a QR code
        with_qr = [t for t in sv if t.label == 'qr']
        m03 = None
        if with_qr:
            in_room = [t for t in with_qr if M03_ROOM and self.room_of(t)[0] == M03_ROOM]
            m03 = max(with_qr, key=lambda t: (t.measured(), t in in_room, t.score))   # measured pos first
            r, src = self.room_of(m03)
            rp.submit('M03', r or '', '', m03.cell(),
                      why=f'survivor #{m03.id} with QR, room by {src}{self.why_pos(m03)}')
        # M04 QR: the M03 survivor's QR, else the first one read
        qr_text = (m03.qr if m03 is not None and m03.qr else
                   (min(self.qrs, key=lambda k: self.qrs[k]['first']) if self.qrs else None))
        if qr_text:
            q = self.qrs[qr_text]
            qcell = (q['wall'].most_common(1)[0][0] if q.get('wall') else
                     cell_of(np.median(np.array(q['pts']), axis=0)) if q['pts'] else None)
            qroom = (self.cell_room(qcell)[0] if qcell else None) or (
                q['rooms'].most_common(1)[0][0] if q.get('rooms') else None)
            rp.submit('M04', qroom or (self.room_of(m03)[0] if m03 is not None else '') or '', '', None, qr_text,
                      why='QR of the M03 survivor' if m03 is not None and m03.qr == qr_text else 'first QR read')
            if m03 is None:
                # the QR is beside the conscious survivor: until the poster itself is recognised, report M03
                # at the QR (same cell, same room)
                qroom = qroom or self.room_before(q['first']) or self.room_around(q['first'], q['first'])
                if not qroom and qcell is not None:
                    # integration (full3: M03 never sent, 'scene_type not known yet'): the nearest decided room
                    near_ = sorted((math.dist(c, qcell), self.cell_room(c)[0]) for c in list(self.cells)
                                   if self.cell_room(c)[0])
                    qroom = near_[0][1] if near_ and near_[0][0] < ROOM_GUESS_M else None
                rp.submit('M03', qroom or '', '', qcell or q.get('guess'),
                          why=f'at QR "{qr_text[:30]}" (poster not recognised yet)'
                              + ('' if qcell else (', pos guessed' if q.get('guess') else ', no pos')))
        # M05: the survivor WITHOUT a QR code. The QR message says nothing about where it is (rules 2026-11-24).
        # There is exactly one such target, so every QR-less track ('noqr', and 'unk' once a QR had its chance to
        # be read) is that one survivor seen several times. dog_2026-11-23: measured at 20 s (good odometry, no
        # room in view), seen again by the toy stove at 45 s ('kitchen', odometry broken, position only guessed).
        # -> pos from the best measured sighting, room from the views that showed the poster with its room.
        # (integration, full3: and 20 s after it was first seen, the QR's chance to be read and paired)
        unk = [t for t in sv if t.label == 'unk' and time.time() - t.last > QR_SAME_TIME_S + 1.0 and
               time.time() - t.first > 20.0]
        noqr = [t for t in sv if t.label == 'noqr'] + unk
        hint_ = None
        if QR_HINT_M05:
            for text in sorted(self.qrs, key=lambda k: self.qrs[k]['first']):
                hint_ = qr_room_hint(text)
                if hint_:
                    break
        if noqr:
            t = max(noqr, key=lambda t: (t.measured(), t.label == 'noqr', t.score))   # measured pos first
            seen = Counter()
            for o in noqr:
                seen.update(o.rooms)                    # direct evidence: rooms named in views showing the poster
            if seen:
                r, src = seen.most_common(1)[0][0], 'seen with' + (f' (over {len(noqr)} tracks)' if len(noqr) > 1 else '')
            else:
                r, src = self.room_of(t)
            if hint_:
                r, src = hint_, 'the QR hint'      # integration: the organisers' hint beats a view's room
            rp.submit('M05', r or '', '', t.cell(),
                      why=f'survivor #{t.id} without QR, room by {src}{self.why_pos(t)}')
        elif hint_:
            # integration: no QR-less poster seen: the room a QR names ("My friend is in the market."). Its pos
            # is that room's decided cell, else fixed at the first send (full3: 9 M05 sends as the
            # placeholder followed the dog)
            cells_ = [c for c in list(self.cells) if self.cell_room(c)[0] == hint_]
            pos = cells_[0] if cells_ else getattr(self, 'hint_m05_pos', None)
            if pos is None:
                pos = self.hint_m05_pos = tuple(self.last_good_cell or (0.0, 0.0))
            rp.submit('M05', hint_, '', pos,
                      why=f'room named by the QR (poster not seen)' + ('' if cells_ else ', pos a placeholder'))

    # ---------- outputs ----------
    def draw_debug(self, small, signs, faces):
        if self.dbg_pub.get_subscription_count() == 0 and self.dbgc_pub.get_subscription_count() == 0:
            return
        img = cv2.resize(small, (480, 360))
        k = 480 / (small.shape[1] * 2)
        F = cv2.FONT_HERSHEY_SIMPLEX
        for x1, y1, x2, y2 in signs:
            cv2.rectangle(img, (int(x1 * k), int(y1 * k)), (int(x2 * k), int(y2 * k)), (0, 220, 255), 2)
        for x1, y1, x2, y2 in faces:
            cv2.rectangle(img, (int(x1 * k), int(y1 * k)), (int(x2 * k), int(y2 * k)), (0, 255, 0), 2)
        now = time.time()
        for pts, text, t in self.qr_draw:
            if now - t < 1.5:
                p = (pts * 2 * k).astype(np.int32)
                cv2.polylines(img, [p], True, (255, 0, 255), 2)
                cv2.putText(img, text[:40], tuple(p[0]), F, 0.45, (255, 0, 255), 2)
        with self.lock:
            v, lb = dict(self.view), self.last_brain
            info = self.reporter.snapshot()
        cell = v.get('cell')
        room = v.get('room') or '?'
        top = f'cell {list(cell) if cell else "?"}  room: {room}'
        cv2.rectangle(img, (0, 0), (480, 44), (0, 0, 0), -1)
        cv2.putText(img, top, (5, 18), F, 0.55, (255, 255, 255), 1)
        if lb and now - lb[0] < 8:
            a = lb[2]
            try:
                cf = f'{float(a.get("scene_confidence")):.2f}'
            except (TypeError, ValueError):
                cf = ''
            s = f'{lb[1]}: {a.get("scene_type")} {cf}'
            if a.get('survivor') in (True, 'true'):
                s += ' SURVIVOR'
            if str(a.get('hazard', 'none')) not in ('none', 'None', ''):
                s += f' hazard={a.get("hazard")}'
            if a.get('objects'):
                s += ' ' + ','.join(map(str, a['objects']))
            cv2.putText(img, s[:70], (5, 38), F, 0.45, (0, 255, 255), 1)
        else:
            cv2.putText(img, f'props {v.get("props", 0):.2f}  sharp {v.get("sharp", 0):.0f}  brain {self.brain_mode}',
                        (5, 38), F, 0.45, (180, 180, 180), 1)
        cv2.rectangle(img, (0, 360 - 16 * len(TASKS) - 4), (480, 360), (0, 0, 0), -1)
        for i, tid in enumerate(TASKS):
            d = info.get(tid, {})
            p = d.get('payload') or {}
            st = d.get('status', 'waiting')
            col = {'accepted': (0, 255, 0), 'dry-run': (0, 200, 255), 'rejected': (0, 0, 255)}.get(st, (160, 160, 160))
            body = ' '.join(str(x) for x in (p.get('scene_type'), p.get('label'), p.get('pos') or '',
                                              repr(p['message'])[:30] if p.get('message') else '') if x)
            ev = eval_text(d.get('reply'))
            cv2.putText(img, f'{tid} {st[:8]:8s} {body}' + (f' [{ev}]' if ev else ''),
                        (5, 360 - 16 * (len(TASKS) - i) + 8), F, 0.40, col, 1)
        if self.dbg_pub.get_subscription_count():
            m = Image(height=360, width=480, encoding='bgr8', step=480 * 3, data=img.tobytes())
            m.header.frame_id = self.cam_frame
            self.dbg_pub.publish(m)
        if self.dbgc_pub.get_subscription_count():
            ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
            m = CompressedImage(format='jpeg', data=jpg.tobytes())
            m.header.frame_id = self.cam_frame
            self.dbgc_pub.publish(m)

    def publish_markers(self):
        ma = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        yaw = START[2]
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)

        def mk(ns, mid, typ, ax, ay, z, sx, sy, sz, rgba, text=''):
            m = Marker()
            m.header.frame_id, m.header.stamp = ARENA_FRAME, stamp
            m.ns, m.id, m.type, m.action = ns, mid, typ, Marker.ADD
            x, y = arena_to_map(ax, ay)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
            m.pose.orientation.z, m.pose.orientation.w = qz, qw
            m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(sz)
            m.color.r, m.color.g, m.color.b, m.color.a = (float(c) for c in rgba)
            m.text = text
            ma.markers.append(m)
            return m

        clear = Marker()
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)
        with self.lock:
            cells = {c: self.cell_room(c) for c in self.cells}
            raw = {c: dict(v.most_common(2)) for c, v in self.cells.items()}
            groups = [(n, list(g.items)) for n, g in (('survivor', self.survivors), ('hazard', self.signs),
                                                      ('object', self.objects))]
            qrs = {k: dict(v) for k, v in self.qrs.items()}
            vcell = self.view.get('cell')
            info = self.reporter.snapshot()
            need = CONFIRM_N.get(self.brain_mode, 2)
            conf_ids = {id(t) for _, items in groups for t in items
                        if t.n >= need or t.score >= CONFIRM_SCORE or (t.kind == 'sign' and t.announced)}
            rooms = {id(t): self.room_of(t)[0] for _, items in groups for t in items}
        i = 0
        for c, (r, s) in cells.items():
            i += 1
            col = ROOM_COLORS.get(r or 'none')
            mk('cells', i, Marker.CUBE, c[0], c[1], 0.01, 0.98, 0.98, 0.02, (*col, 0.45 if r else 0.12))
            best = ', '.join(f'{k} {v:.1f}' for k, v in raw[c].items())
            mk('cell_text', i, Marker.TEXT_VIEW_FACING, c[0], c[1], 0.35, 0, 0, 0.16,
               (1, 1, 1, 1) if r else (0.7, 0.7, 0.7, 0.8), (r.upper() if r else '') + f'\n{best}')
        if vcell:
            mk('view', 0, Marker.CUBE, vcell[0], vcell[1], 0.02, 1.0, 1.0, 0.01, (1, 1, 0, 0.25))
        # arena grid around everything seen
        allc = list(cells) + ([vcell] if vcell else []) + [(0.0, 0.0)]
        xs, ys = [c[0] for c in allc], [c[1] for c in allc]
        x0, x1 = min(xs) - 1.5 * CELL, max(xs) + 1.5 * CELL
        y0, y1 = min(ys) - 1.5 * CELL, max(ys) + 1.5 * CELL
        g = mk('grid', 0, Marker.LINE_LIST, 0, 0, 0, 0.01, 0, 0, (0.6, 0.6, 0.6, 0.6))
        g.pose.position.x, g.pose.position.y = 0.0, 0.0
        g.pose.orientation.z, g.pose.orientation.w = 0.0, 1.0
        k = math.floor(x0 / CELL - 0.5)
        while (k + 0.5) * CELL <= x1:
            for a, b in (((k + 0.5) * CELL, y0), ((k + 0.5) * CELL, y1)):
                mx, my = arena_to_map(a, b)
                g.points.append(Point(x=float(mx), y=float(my), z=0.0))
            k += 1
        k = math.floor(y0 / CELL - 0.5)
        while (k + 0.5) * CELL <= y1:
            for a, b in ((x0, (k + 0.5) * CELL), (x1, (k + 0.5) * CELL)):
                mx, my = arena_to_map(a, b)
                g.points.append(Point(x=float(mx), y=float(my), z=0.0))
            k += 1
        mk('start', 0, Marker.TEXT_VIEW_FACING, 0, 0, 0.1, 0, 0, 0.15, (0.4, 1, 0.4, 1), 'START (0,0)')
        # things
        style = {'survivor': (Marker.CYLINDER, (0.1, 1.0, 0.1)), 'hazard': (Marker.CUBE, (1.0, 0.85, 0.0)),
                 'object': (Marker.SPHERE, (0.2, 0.5, 1.0))}
        tasks_of = {}
        for tid, d in info.items():
            p = d.get('payload')
            if p and p.get('pos'):
                tasks_of.setdefault((p['task_type'], tuple(p['pos'])), []).append(tid)
        for name, items in groups:
            typ, col = style[name]
            for t in items:
                xy = t.xy()
                if xy is None:
                    continue
                ok = id(t) in conf_ids
                i += 1
                mk(name, i, typ, xy[0], xy[1], 0.25, 0.2, 0.2, 0.5 if name == 'survivor' else 0.2, (*col, 1.0 if ok else 0.35))
                c = t.cell()
                tids = tasks_of.get((name, tuple(c)), []) if c else []
                lbl = ('SURVIVOR+QR' if t.label == 'qr' else 'SURVIVOR') if name == 'survivor' else (
                    f"WARNING '{t.symbol or '?'}'" if t.label == 'other' else t.label)
                txt = f'{lbl} #{t.id} x{t.n}\n{rooms.get(id(t)) or "?"} {list(c)}'
                if tids:
                    txt += '\n' + ' '.join(tids)
                if t.qr:
                    txt += f'\nQR: {t.qr[:40]}'
                mk(name + '_text', i, Marker.TEXT_VIEW_FACING, xy[0], xy[1], 0.75, 0, 0, 0.13, (*col, 1.0), txt)
        for text, q in qrs.items():
            if q['pts']:
                i += 1
                qc = np.median(np.array(q['pts']), axis=0)
                mk('qr', i, Marker.CUBE, qc[0], qc[1], 0.4, 0.12, 0.12, 0.12, (1, 0, 1, 1))
                mk('qr_text', i, Marker.TEXT_VIEW_FACING, qc[0], qc[1], 1.0, 0, 0, 0.12, (1, 0.4, 1, 1), f'QR: {text[:50]}')
        # mission report board next to the start cell (latest report per mission, status, server evaluation)
        lines = ['MISSION REPORTS  (' + ('DRY RUN' if DRY_RUN else 'REPORTING') + ')']
        for tid in TASKS:
            d = info.get(tid, {})
            p = d.get('payload') or {}
            st = d.get('status', 'waiting')
            if p:
                body = ' '.join(str(x) for x in (p.get('scene_type'), p.get('label'), p.get('pos') or '',
                                                  repr(p['message'])[:34] if p.get('message') else '') if x)
                ev = eval_text(d.get('reply'))
                lines.append(f'{tid} {TASKS[tid]:8s} {st.upper():8s} {body}' + (f'  [{ev}]' if ev else '')
                             + f'  @{d.get("time", "")}')
            else:
                lines.append(f'{tid} {TASKS[tid]:8s} waiting' + (f' ({d["note"]})' if d.get('note') else ''))
        mk('reports', 0, Marker.TEXT_VIEW_FACING, -1.6 * CELL, 0, 0.5, 0, 0, 0.13, (1, 1, 1, 1), '\n'.join(lines))
        self.marker_pub.publish(ma)

    def publish_status(self):
        if self.zbar is None and not getattr(self, '_zbar_warned', False):
            self._zbar_warned = True        # integration: see qr_zbar_reader
            self.event('WARN', 'pyzbar/libzbar0 missing: QR text only from OpenCV (no QUIRC on the VC = '
                               'none). Install: sudo apt install libzbar0 && pip3 install --user pyzbar')
        if self.Kc is not None and getattr(self, 'cinfo_sub', None) is not None:
            self.destroy_subscription(self.cinfo_sub)
            self.cinfo_sub = None
        # no scan = every range is the 1 m default and no wall-panel cells: say so (every 30 s at most)
        quiet = time.time() - (self.scan_rx_t or self.t_start)
        # integration: robot.launch.py starts navigation (/scan) nav_delay s after this node: 15 s grace first
        if quiet > (5.0 if self.scan_rx_t else 15.0) and time.time() - getattr(self, '_scan_warn_t', 0) > 30.0:
            self._scan_warn_t = time.time()
            self.event('WARN', f'no {SCAN_TOPIC} for {quiet:.0f} s: ranges use the {DEFAULT_M:.0f} m default, no '
                               'wall-panel cells (is main\'s navigation launch running? --scan=... for another topic)')
        with self.lock:
            self.update_tasks()             # time-based decisions too (a QR-less 'unk' survivor becomes M05)
            st = {
                'time': time.strftime('%H:%M:%S'), 'dry_run': DRY_RUN, 'group': GROUP_ID, 'brain': self.brain_mode,
                'tasks': self.reporter.snapshot(),
                'cells': {f'{c[0]:.2f},{c[1]:.2f}': {'room': self.cell_room(c)[0],
                                                       'votes': {k: round(v, 2) for k, v in self.cells[c].most_common(3)}}
                          for c in self.cells},
                'survivors': [{'id': t.id, 'cell': t.cell(), 'n': t.n, 'room': self.room_of(t)[0], 'qr': t.qr}
                              for t in self.survivors.items],
                'hazards': [{'id': t.id, 'label': t.label, 'cell': t.cell(), 'n': t.n, 'room': self.room_of(t)[0]}
                            for t in self.hazards.items],
                'signs': [{'id': t.id, 'label': t.label, 'symbol': t.symbol, 'cell': t.cell(), 'n': t.n,
                           'room': self.room_of(t)[0]} for t in self.signs.items],
                'objects': [{'id': t.id, 'label': t.label, 'cell': t.cell(), 'n': t.n, 'room': self.room_of(t)[0]}
                            for t in self.objects.items],
                'qr': {k: {'n': v['n'], 'cell': cell_of(np.median(np.array(v['pts']), axis=0)) if v['pts'] else None} for k, v in self.qrs.items()},
                'events': list(self.events)[-40:],
                'stats': {'loop_ms': round(self.stats['loop_ms'], 1), 'brain_ms': round(self.stats['brain_ms']),
                          'brain_n': self.stats['brain_n'], 'brain_err': self.stats['brain_err'],
                          'frames': self.frame_no, 'skipped': dict(self.n_skipped),
                          'panel': dict(self.panel_stats), 'ranges': dict(self.range_stats)},
            }
        if rclpy.ok():
            self.status_pub.publish(String(data=json.dumps(st)))


# ---------------- history viewer (another terminal / the laptop) ----------------
RVIZ_CFG = """Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Displays:
    - Class: rviz_default_plugins/Grid
      Name: Grid
      Enabled: true
      Cell Size: 1.0
    - Class: rviz_default_plugins/Map
      Name: Map
      Enabled: true
      Topic:
        Value: /map
        Durability Policy: Transient Local
    - Class: rviz_default_plugins/TF
      Name: TF
      Enabled: false
    - Class: rviz_default_plugins/MarkerArray
      Name: Scene
      Enabled: true
      Topic:
        Value: /scene/markers
        Durability Policy: Transient Local
    - Class: rviz_default_plugins/Image
      Name: Scene camera
      Enabled: true
      Topic:
        Value: /scene/debug_image
      Transport Hint: compressed
  Global Options:
    Fixed Frame: map
  Tools:
    - Class: rviz_default_plugins/MoveCamera
  Views:
    Current:
      Class: rviz_default_plugins/TopDownOrtho
      Scale: 120
      X: 1.5
      Y: 1.0
Window Geometry:
  Width: 1400
  Height: 900
"""


class Viewer(Node):
    def __init__(self):
        super().__init__('scene_new_viewer')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/scene/status', self.on_status, latched)
        self.last = time.time()
        self.create_timer(3.0, self.check)
        print('waiting for /scene/status ...', flush=True)

    def check(self):
        if time.time() - self.last > 5.0:
            print(f'\r(no status for {time.time() - self.last:.0f} s - is scene_new.py running on this ROS domain?)',
                  end='', flush=True)

    def on_status(self, m):
        self.last = time.time()
        s = json.loads(m.data)
        out = ['\033[2J\033[H']
        mode = 'DRY RUN' if s['dry_run'] else f'REPORTING as {s["group"]}'
        st = s['stats']
        out.append(f'scene_new4  {s["time"]}  {mode}  brain={s["brain"]}  loop {st["loop_ms"]} ms  '
                   f'brain {st["brain_ms"]} ms x{st["brain_n"]} (err {st["brain_err"]})  frames {st["frames"]}')
        out.append('skipped: ' + ', '.join(f'{k} {v}' for k, v in st['skipped'].items()))
        if st.get('panel'):
            out.append('wall panels: ' + ', '.join(f'{k} {v}' for k, v in st['panel'].items()))
        out.append('')
        out.append('TASK  STATUS     SCENE_TYPE     LABEL         POS            MESSAGE / WHY')
        for tid in TASKS:
            d = s['tasks'].get(tid, {})
            p = d.get('payload') or {}
            pos = p.get('pos')
            out.append(f'{tid}   {d.get("status", "waiting")[:9]:10s} {p.get("scene_type", "") or "-":14s} '
                       f'{p.get("label", "") or "-":13s} {str(pos) if pos else "-":14s} '
                       f'{(repr(p["message"]) if p.get("message") else d.get("why") or d.get("note") or "")[:60]}')
            rep = d.get('reply')
            if rep and d.get('status') not in ('dry-run',):
                ev = eval_text(rep)
                out.append(f'        server ({d.get("time")}): {rep.get("status")}' + (f'  [{ev}]' if ev else '')
                           + (f'  {rep["reason"]}' if rep.get('reason') else ''))
        out.append('')
        cells = s['cells']
        out.append('ROOMS PER CELL: ' + ('  '.join(f'[{k}] {v["room"] or "?"}({",".join(f"{a}:{b}" for a, b in v["votes"].items())})'
                                                  for k, v in cells.items() if v['room']) or '-'))
        out.append('SURVIVORS: ' + ('  '.join(f'#{x["id"]} {x["cell"]} {x["room"] or "?"} x{x["n"]}' + (f' qr' if x['qr'] else '')
                                             for x in s['survivors']) or '-'))
        out.append('HAZARDS:   ' + ('  '.join(f'{x["label"]} {x["cell"]} {x["room"] or "?"} x{x["n"]}' for x in s['hazards']) or '-'))
        out.append('SIGNS:     ' + ('  '.join(f'{x["label"]}' + (f" '{x['symbol']}'" if x.get('symbol') else '')
                                             + f' {x["cell"]} {x["room"] or "?"} x{x["n"]}' for x in s.get('signs', [])) or '-'))
        out.append('OBJECTS:   ' + ('  '.join(f'{x["label"]} {x["cell"]} {x["room"] or "?"} x{x["n"]}' for x in s['objects']) or '-'))
        out.append('QR:        ' + ('  '.join(f'"{k}" {v["cell"]}'
                                             for k, v in s['qr'].items()) or '-'))
        out.append('')
        out.append('HISTORY (newest last):')
        for e in s['events'][-22:]:
            out.append(f'  {e["t"]} {e["kind"]:8s} {e["msg"][:150]}')
        print('\n'.join(out), flush=True)


def main():
    import signal
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))   # kill -> clean summary
    rclpy.init()
    if _flag('viewer'):
        rv = None
        if _flag('rviz'):
            path = '/tmp/scene_new.rviz'
            with open(path, 'w') as f:
                f.write(RVIZ_CFG)
            rv = subprocess.Popen(['rviz2', '-d', path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        node = Viewer()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            if rv:
                rv.terminate()
        return
    node = SceneNew()
    ex = SingleThreadedExecutor()     # callbacks only store data; the work runs in the node's own threads
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        print('\nfinal task state:')
        for tid, d in node.reporter.snapshot().items():
            p = d.get('payload') or {}
            print(f'  {tid} {d.get("status")}: {json.dumps({k: v for k, v in p.items() if k != "group_id"})}')


if __name__ == '__main__':
    main()
