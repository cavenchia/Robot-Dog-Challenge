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
