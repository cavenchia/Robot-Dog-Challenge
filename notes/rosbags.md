# Rosbag log

> Names (6 Nov 2026): the detector types `block_field` and `terrain_box` below are now `terrain_blocks` and `terrain_triangles`. Name new bags `<MMDD>_<thing>_<what>_<take>`, see [docs/NAMING.md](../docs/NAMING.md).

Bags live on caven's laptop under `C:\Users\caven\Documents\Robot dog challenge\bags\` (not in git: too big).
All were recorded on the group computer with the explicit topic list (depth image, colour compressed, both camera_info, /livox/points, /imu/data, /tf, /tf_static, /map).
No /odom topic: odometry is only in /tf. Replay with `ros2 bag play <bag> --clock` and `use_sim_time:=true`.
In RViz (`rviz2 --ros-args -p use_sim_time:=true`, start it before the bag): Fixed Frame `odom`, and set
Reliability Policy to Best Effort on `/livox/points` (Reliable gets 0 messages). Play the bag folder, not
the .db3: renamed folders keep the old file names.

## stairs1 (2026-11-03)

- 123.9 s, 2.54 GiB, 24,249 messages. Walk-up to the stairs at speed 0.3.

## cells1 (2026-11-04, 09:13:31 UTC)

- 80.6 s, 1.8 GiB, 17,275 messages. Depth/colour ~28 Hz, LiDAR ~10 Hz, IMU ~34 Hz.
- Gait: rug General the whole time.
- Sequence (times are rough; check against /tf):
  1. Start on the terrain-triangles cell, back aligned with the 1.5 m mark from the centre of the terrain-blocks cell. Camera view is very tilted here.
  2. Move to the centre of terrain-triangles, stand still ~5 s.
  3. Move to the front edge of terrain-triangles, stand still ~5 s.
  4. Move to the centre of terrain-blocks, stand still ~5 s.
  5. Turn ~95 deg anticlockwise to face the stairs.
- Use: tune the block (H-Step) detector; steps 2-3 give the approach view, step 4 the on-top view, step 5 a stairs view from the blocks.

## Detector replay results (2026-11-04)

Offline replay of both bags through the obstacle detector (`tools/bag_replay/`, see its README).
Plots and full logs: `/mnt/project-files/rosbag_replay/`. Extracted .npz files: `bags\_replay\` on the laptop.

**stairs1: works.**
- Stairs found 2.8 s in from ~2.2 m, confirmed at 4.4 s. Entry spot (2.17, -0.10) in odom, facing -1 deg,
  face width 0.95 m. Over 110 s of walking around in front of it the distance to the face stays within
  about 5 cm; the entry slides sideways along the 1 m face by up to 15 cm.
- First riser measured 14-15 cm from 1.5 m or closer (profile: 15 / 11 / 12 cm risers). Type stairs,
  gait rug_h_step.
- From ~2.1 m the first riser reads only 9-11 cm (noisy depth off the checker plate at that range), so
  it votes "unknown" until the dog is within ~1.5 m. Fine with nav_standoff 1.1 m.
- 4 extra "unknown" tracks from the LiDAR only, 3-4.5 m away outside the course (lab furniture that
  looks like a hanging panel ~0.3 m above the floor). The mission would drive over to look at them.
  Watch for this in the walled arena.

**cells1: the odometry was tilted.**
- FAST-LIO was started with the dog standing tilted on the triangles cell (IMU: pitch 8.2, roll -8.6 deg),
  and odom keeps that as level: odom is 11.6 deg off gravity for the whole bag. Uncorrected, the blocks
  came out as block_field (H-Step), but only because of the tilt.
- With odom levelled by the IMU: the triangles cell is never seen (the dog starts on it). The blocks
  seen from the triangles are about level with the triangle tops; only the last ~40 cm before the far
  wall stand ~10 cm higher, found as terrain_cell (rug_general) at (1.52, -0.03), facing 1 deg. Not
  block_field: entry 10 cm, inner height 10 cm and 1-4 edge steps are all below its ranges. The near
  front row of blocks is at the bottom edge of the camera view.
- Stairs from the blocks (end of the bag): entry (1.25, 0.72), facing 93 deg, width 0.94 m. The first
  riser is only 11-12 cm above the block tops, so the type is "unknown"; the generic rule still picks
  rug_h_step.
- So cells1 can't tell whether the block field / triangles are classified right from the cell floor.
  Needed: a bag standing 1.1-1.5 m in front of each cell on the flat cell floor (nav_standoff), with
  FAST-LIO started on flat ground.

**Lab SLAM map frame:** map->odom jumps in 3D (cells1: 17 deg pitch at 40 s, then 7.7 deg; stairs1: z
-22 to -32 cm). Never feed the lab's map frame to the detector. Cause (2026-11-05): slam_toolbox
pushes its 2D pose through the full 3D odom -> base_link, so the body's tilt and height at each scan
go into map -> odom. Our slam_toolbox would do the same; it now tracks base_flat (level, on odom
z = 0) instead, see docs/ROBOT_BRINGUP.md. odom -> base_link is a direct /tf transform at 10 Hz and
starts at z = 0 (stairs1 -0.02, samplelayout_inside2 -0.00).

**Rule:** start the lab launch (FAST-LIO) only with the dog on flat floor. `tools/robot_check.py` now
checks it: odom vs gravity from /imu/data, WARN at 3 deg, FAIL at 6 (stairs1 reads 0.4-1.3, cells1 11.8).

## samplelayout_outside, samplelayout_inside, samplelayout_inside2 (2026-11-05)

Recorded on the lab sample layout: a flat cell on the ~10 cm course base, open to the lab floor, with a
trough cell behind it, a triangles cell and a blocks cell beyond, a market (kitchen) scene, and the stairs.
All start level (odom 0.1-0.6 deg off gravity). IMU ~170-200 Hz. Extracts: `bags\_replay\<name>.npz`,
camera frames used to check the results: `bags\_replay\frames\`. Positions are in each bag's own odom.

The folders were renamed (samplelayoutfull -> samplelayout_outside, samplelayoutfullinside ->
samplelayout_inside). The db3 files inside keep their old names. The samplelayout_inside folder now holds a
newer 313 s recording (07:41 file); the 52 s walk-in replayed earlier the same morning survives only as
the extract `bags\_replay\samplelayout_inside_first52s.npz`.

Replays below are with the course_step type and the stop-and-look (see the end of this section).

- **samplelayout_outside** (107 s, walk round the outside): course edge at (2.10, -0.14) = course_step
  (46 votes, terrain_cell 19). Stairs at (2.15, 1.73) facing +x, stairs / rug_h_step, confirmed at 29 s
  (riser 11.5-12.5 cm from 1.7-1.9 m reads "unknown", 13.5-15 cm from 1.5 m or closer).
- **samplelayout_inside, first 52 s version**: course edge at (1.60, -0.04) = course_step (90 votes).
  Trough cell at (2.72, 0.00) = terrain_cell (8) / terrain_box (7), both General. Close up, the trough
  cell's front rim (a 3-5 cm strip with a level top) showed as its own candidate and voted course_step
  until course_step got a minimum visible depth of 8 cm.
- **samplelayout_inside** (313 s, a whole run): edge, flat cell, troughs forward, turn left, triangles,
  look at the blocks, market scene with a full spin, then down the stairs and out.
  - Course edge at (1.26, -0.10): course_step (75 / terrain_cell 26).
  - Trough cell at (2.45, -0.09): terrain_cell (67), General.
  - Triangles cell at (2.97, 0.50) facing +y: terrain_cell (7 of 27), General. Seen little.
  - Blocks cell at (2.58, 1.47) facing +y: terrain_cell (28), General. **Wrong: it should be block_field
    (H-Step).** From 0.65 m the blocks show edge_roughness 0.045-0.049 (block_field needs 0.025, OK) but
    only 2-3 edge_steps (needs 4) and inner_height 0.10 (needs 0.12). Fixed, see "Blocks fix" below.
  - Stairs at (1.87, 1.76) facing -x, stairs / rug_h_step, from the top at 272 s.
- **samplelayout_inside2** (105 s): edge, flat cell, turn 90 deg left, troughs **sideways**, triangles,
  blocks seen, ends facing the market (kitchen) scene.
  - Course edge at (0.69, -0.07): course_step (30 named votes of 40; 37 unknown from far away).
  - Trough cell at (1.88, -0.10): terrain_box (10) / terrain_cell (6), General. The rim strip in front
    of it (1.77, depth 0.03) now reads unknown.
  - Triangles: only 4 views, from 0.45 m, never a confirmed track (the dog ended the trough crossing
    0.5 m from them; too close for the camera to see their front).
  - Blocks at (2.05-2.15, 1.2-1.5): terrain_cell (7) / block_field (1) -> terrain_cell. Same problem. Fixed.
  - Stairs at (1.65, 2.02) facing -x, stairs / rug_h_step (5 of 8), seen while turning to the market.
  - A false **curtain** at (2.70, 1.52): one curtain vote on a track of wall views. Open.

### Sideways vs forward over the troughs

| | forward (samplelayout_inside 47-52 s) | sideways (inside2 58.5-64.5 s) |
|---|---|---|
| distance, time | 1.1 m in 5 s (0.22 m/s) | 1.0 m in 6 s (0.17 m/s), heading 92-96 deg, strafing |
| IMU pitch (vs standing) | -7 to +10 deg, rms 3.9 | -4 to +15 deg, rms 5.8 |
| IMU roll | -5 to +4 deg, rms 1.8 | -4 to +7 deg, rms 2.2 |
| bumps (\|acc\| std) | 3.3 m/s2 | 3.3 m/s2 |
| straight after | nose at the far wall, held 9 deg pitch + 9 deg roll for 3 s, then a 90 deg turn with wobble up to 15 deg | stopped level at once, already facing the next cell (triangles) |

The tilt during the crossing itself is about the same (slightly more sideways). What is clearly better
sideways is the end: no run into the end wall and no turn while the back feet are still on the troughs.
Costs: the camera faces the side wall during the crossing (LiDAR still sees ahead), and it ends 0.5 m from
the next cell, too close to classify it. The crossing code only drives straight forward now; a sideways
option (turn 90 deg on the flat, strafe with vy) is possible but not written.

### Changes from these bags

- New obstacle type `course_step` (config/obstacles.yaml): the course base edge seen from the lab floor.
  Level (top_spread <= 4.5 cm), even edge (roughness <= 1.5 cm), no gaps (holes <= 0.1), top level with
  the edge (inner_rise within 3 cm: slat, diagonal-slat and pipe cells rise 4-10 cm), at least 8 cm of
  top visible (cell rims show 3-6 cm), and only classified from closer than 1.6 m (from 2-2.7 m the trough
  cell looked the same). It is crossed in General only far enough to get the whole dog onto the base
  (max_depth 0: 0.45 + 0.305 + 0.25 m), so it no longer drives on into the next cell.
- New state LOOK in the crossing manager: after every crossing the dog stands still for `look_time`
  (3 s) before the mission moves on, so SLAM catches up, the legs settle and the detector and scene
  understanding get a steady view.
- Open: false curtain from wall views; a real slat cell has not been seen yet.

### Blocks fix (2026-11-05)

The block_field rule asked for 4+ height changes along the front edge and 12 cm inner height, which
the synthetic (solid) block field had but the real cell doesn't show from 0.5-0.7 m. What the real cell
does show is gaps: empty slots let the floor through (holes 0.29-0.38; the course edge shows 0-0.05
and the trough cell's front edge is even). New rule: entry step 9-22 cm, uneven edge
(roughness >= 0.025), holes >= 0.15, top_spread <= 0.12, inner height 0.09-0.20, face >= 0.65 m. The
unit test's synthetic block field now has empty slots (30 %, front row whole) like the real one.

Replayed with it (same bags):
- samplelayout_inside blocks (2.58, 1.47): block_field 28 / terrain_cell 2 -> **H-Step** (was General).
- samplelayout_inside2 blocks (2.05, 1.24): block_field 5 / terrain_cell 3 -> **H-Step**.
- cells1 blocks strip seen from the triangles (1.52, -0.03): block_field 24 / terrain_cell 23 -> H-Step
  (narrow).
- **Triangles** (samplelayout_inside 2.97, 0.50): block_field 6 / terrain_cell 2 -> H-Step too. Their
  front edge reads like the blocks (step 11-12 cm, roughness 0.04-0.08, holes 0.3-0.4) and can't be told
  apart in these views. 11-12 cm is at General's 12 cm rating, so H-Step is the safer of the two;
  check on the robot that H-Step walks the ramps well.
- Unchanged: course edge course_step, trough cell terrain_cell / terrain_box (General), stairs.

## Curtain takes (2026-11-20, real dog, today's course)

Four takes of the real curtain (beige cloth, two panels with a centre split, on an aluminium
frame, hem ~0.2 m above the floor). Walls around it are now a mix of grey corrugated PP board,
open aluminium frames with dark panels, and OSB boxes. Folders keep their recorded names; the
names below follow `<MMDD>_<thing>_<what>_<take>`. Same topic list as before. Recorded 15:43-15:50
local (SGT). Extracts (.npz) are in WSL
`~/curtain_replay/`, labelled camera frames for the VLM test in `bags\_replay\curtain_vlm\`.

| Name | Folder (db3) | Length, size, msgs | What the dog does |
|---|---|---|---|
| 1120_curtain_approach_1 | curtain1 (curtainil1_0.db3) | 94.3 s, 2.3 GB, 33,510 | Stands 15 s 2.5 m off at an angle, walks in along the PP board/QR panel, stands ~1 m in front of the curtain (40-64 s), turns, pushes through (~76-84 s), ends facing the trough cell. |
| 1120_curtain_approach_2 | curtain2 (curtain2_0.db3) | 19.7 s, 476 MB, 6,411 | Starts 1.65 m in front, walks straight through (~9-12 s), ends at the trough cell. |
| 1120_curtain_approach_3 | curtain3 (curtain3_0.db3) | 41.6 s, 1.0 GB, 12,039 | Starts squarely at the line-up spot (1.05 m), stands 7.5 s, pushes through, then crosses the trough cell (pitch up to 15 deg at the end). |
| 1120_curtain_approach_4 | curtain4 (curtain4_0.db3) | 23.4 s, 576 MB, 6,592 | Starts at an angle beside the hazard poster panel, pushes through (~10-15 s), ends facing the stairs. **Odometry broken from the start** (see below). |

### Detector replay (obstacle_detector offline, code of 2026-11-18)

`tools/bag_replay/bag_replay.py`, default `--frame level`.

- **approach_1: works.** Curtain from the first frame at 2.5 m, confirmed at 0.8 s, 77 of 77 votes
  curtain, never another type. Entry (2.67, -0.16), width 1.04 m, `clear` 0.21-0.22 m.
  The dog then crossed at x = 2.58-2.69, so the track sits on the real opening (within ~10 cm). Lost
  only when the dog stood side-on to it (34-38 s, 66-72 s). Measured top falls with distance
  (0.88 m from 2.5 m, 0.62 m from 1 m: the camera stops seeing the bar).
- **approach_2: works.** Curtain at 1.5-1.7 m, 14 of 14 votes, confirmed at 0.6 s, entry (1.64, -0.13),
  width 1.06 m. No more views once the dog turned in (camera at the floor/cloth).
- **approach_3: works.** At the line-up spot (1.0-1.1 m) every cloud is a curtain: 35 of 35 votes,
  confirmed at 1.2 s, width 0.95 m, `clear` 0.21 m. The steady case CURTAIN_CHECK relies on.
- **approach_4: the odometry, not the detector.** odom starts at roll -10 deg, z -0.27 m although the
  IMU says the dog stood level (0.5 deg), and from 6 s on it runs away (100 m in 16 s). FAST-LIO was
  not restarted after take 3, which ended with the dog pitched 15 deg on the trough cell. Levelled
  by the IMU, the curtain gets 1 vote and is typed terrain_triangles/blocks; with `--frame odom` the
  first 6 s give a curtain (6 of 7 votes) at (1.70, -0.09). **Restart FAST-LIO on flat floor before
  each take** (`tools/robot_check.py` would flag it).
- No false curtain on the new PP board, aluminium frame or OSB walls in any take.

### VLM yes/no (CURTAIN_CHECK), run 2026-11-20 on RI_network

`curtain.PROMPT` on 8 saved frames (`bags\_replay\curtain_vlm\`, name ends in the expected answer),
POST `/analyze` as `group14_a141`:

| Frame | Expected | VLM | Time |
|---|---|---|---|
| approach_3, line-up spot 1.05 m, square on | yes | **yes** | 2.1 s |
| approach_1, in front at 1.0 m | yes | **yes** | 1.5 s |
| approach_2, in front at 1.65 m | yes | **yes** | 1.6 s |
| approach_4, at an angle beside the hazard panel | yes | **yes** | 1.5 s |
| approach_1, at an angle from 2.5 m (curtain small, top right) | yes | no | 2.1 s |
| approach_1, PP board close-up, curtain beside it | either | yes | 2.0 s |
| approach_3, OSB wall | no | **no** | 1.2 s |
| approach_4, stairs | no | **no** | 2.6 s |

- Every line-up-type view (1.0-1.65 m, roughly facing it) says yes, and both non-curtain views say
  no. The 2.5 m "no" is fine: the prompt asks about "directly ahead, about one metre away", and
  CURTAIN_CHECK only asks from the line-up spot.
- The PP board view said yes because the curtain is in the right half of the frame. The real check
  is squared up on the curtain track, so this shouldn't come up; a false curtain track in front of
  a PP board with the real curtain beside it could pass, though.
- Gateway answers in 1.2-2.6 s. **Fixes (branch claude/vlm-analyze-endpoint):** the client posted to
  `/query`, which is a 404, and as `group14`, which gets 422 invalid_group, so on the dog every check
  would have returned None (cross on the LiDAR verdict). Now `/analyze` and `group14_a141`.
- The group was busy (HTTP 429 group_busy) for up to 32 s while this ran: another client was
  using group14 at the same time. The client now retries a 429 until `vlm_timeout` (8 s).
