# Offline rosbag replay for the obstacle detector

Runs the obstacle detector's per-cloud steps (`geometry.detect_obstacles`, the `obstacles.yaml`
classification and the Tracker, at 5 Hz) on a recorded bag **without ROS**. Needs python3 + numpy
(+ pyyaml for the replay, matplotlib for the plot).

```
# 1. pull the clouds, TF and IMU out of the bag (laptop, WSL or the group computer; ~40 s)
python3 tools/bag_replay/bag_extract.py ~/bags/stairs1/stairs1_0.db3 stairs1.npz
# 2. replay (~2 min for stairs1)
python3 tools/bag_replay/bag_replay.py stairs1.npz --out out/stairs1
# try a parameter
python3 tools/bag_replay/bag_replay.py cells1.npz --out out/cells1_rough --param max_rough_entry_step=0.22
```

Output: `out/stairs1.txt` (final tracks, path with roll/pitch, every candidate), `.json`, `.png`
(top view: heights, path, tracks with their entry spot and direction).

What it does like the node, and what not:

- Primary cloud: made from `/camera/depth/image_raw` + `camera_info` (our bags have no
  `/camera/depth/points`), every 2nd pixel, then 30k random points like `cloud_to_xyz`.
  Secondary: `/livox/points`. Parameters from `config/robot_params.yaml`.
- TF at each cloud's own stamp, interpolated from the bag's `/tf`.
- `--frame level` (default): FAST-LIO's `odom`, turned so that gravity from `/imu/data` points
  straight down. FAST-LIO takes the attitude the dog had at start-up as level: cells1 was started
  with the dog tilted on the triangles cell, and its odom is 11.6 deg off. `--frame odom` uses odom
  as recorded, `--frame map` the bag's `map` (the lab SLAM, which jumps in 3D).
- No crossing_manager (never paused), no camera hints, no footprints.
- `/imu/data` on unit 07 is stamped with the dog's own clock, not ROS time; the extractor keeps the
  bag receive time too.

## Preview video

Camera on the left, the detector's map, path, candidates and tracks on the right.

1. On the laptop (needs ffmpeg, the raw .db3 is too big to copy):
   `python3 vidframes.py <bag.db3> <dir>/frames 10`, then
   `ffmpeg -framerate 10 -i <dir>/frames/f%05d.jpg -c:v libx264 -crf 20 -pix_fmt yuv420p <dir>/camera_10fps.mp4`
2. `python3 tools/bag_replay/bag_replay.py <npz> --out <prefix> --dump` (also writes
   `<prefix>_timeline.json` and `<prefix>_clouds.npz`).
3. `python3 tools/bag_replay/preview_video.py <dir>/camera_10fps.mp4 <dir>/frames/times.txt <prefix> <npz> out.mp4 --speed 2`
   (needs matplotlib and ffmpeg; about 0.2 s per frame).
