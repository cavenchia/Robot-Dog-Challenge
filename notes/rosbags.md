# Rosbag log

Bags live on caven's laptop under `C:\Users\caven\Documents\Robot dog challenge\bags\` (not in git: too big).
All were recorded on the group computer with the explicit topic list (depth image, colour compressed, both camera_info, /livox/points, /imu/data, /tf, /tf_static, /map).
No /odom topic: odometry is only in /tf. Replay with `ros2 bag play <bag> --clock` and `use_sim_time:=true`.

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
-22 to -32 cm). Never feed the lab's map frame to the detector; our slam_toolbox map is 2D.

**Rule:** start the lab launch (FAST-LIO) only with the dog on flat floor. `tools/robot_check.py` now
checks it: odom vs gravity from /imu/data, WARN at 3 deg, FAIL at 6 (stairs1 reads 0.4-1.3, cells1 11.8).

## samplelayoutfull and samplelayoutfullinside (2026-11-05)

Recorded on the lab sample layout: a flat cell on the ~10 cm course base, open to the lab floor, with a
trough cell behind it, more cells beside it, and the stairs against the cell row. Both start level
(odom 0.1-0.6 deg off gravity). IMU now at ~190 Hz. Extracts: `bags\_replay\samplelayoutfull*.npz`,
camera frames used to check the results: `bags\_replay\frames\`.

- **samplelayoutfull** (107 s, walk round the outside): stairs track at (2.15, 1.73) facing +x, type stairs,
  rug_h_step, confirmed at 29 s. Riser reads 11.5-12.5 cm from 1.7-1.9 m ("unknown" votes), 13.5-15 cm
  from 1.5 m or closer ("stairs"). The flat cell's 8-10 cm lip at (2.10, -0.14) is a track too:
  terrain_cell, rug_general. Two LiDAR-only "unknown" tracks out in the lab again.
- **samplelayoutfullinside** (52 s, walks in): the lip again at (1.60, -0.04), terrain_cell / rug_general.
  From the flat cell, the trough cell at (2.72, 0.00) facing +x, step 10 cm, width 1.1 m:
  terrain_cell (11 votes) / terrain_box (7, all from 0.7 m) / unknown (33). Both types cross in
  rug_general, which is what troughs should get.
- **Problem: the course lip is taken for a terrain cell.** The crossing then drives min_depth 1.1 m +
  0.65 m past the lip in General, which in this layout ends ~0.6 m inside the trough cell without
  stopping to look. If the next cell were the block field it would enter it in General.
