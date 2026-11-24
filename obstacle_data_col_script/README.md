# obstacle_data_col_script

`capture.py` saves the dog's colour-camera frames (one per Enter) into `~/obstacle_pictures/`,
with one row per photo in `manifest.csv`. It only subscribes to
`/camera/color/image_raw/compressed` and sends nothing to the robot.

Run on the dog with ROS sourced (do not prefix it with `PYTHONPATH=.`, that removes `rclpy`):

```bash
export ROS_DOMAIN_ID=14; source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
python3 capture.py --label troughs --view floor --dist 0.5 --lighting lamps_on --location lab
```

Enter saves a photo. Commands: `l <label>`, `v <floor|base>`, `d <dist_m>`, `y <yaw_deg>`,
`g <lighting>`, `w <location>`, `s <reference|test|calibration|measure>`, `n <notes>`, `?`, `q`.

Folders under `~/obstacle_pictures/`: `reference/<label>/<view>/`, `test/<label>/<view>/`,
`calibration/`, `measure/`. Keep the photos and bags out of git: copy them to the laptop with
`rsync` after each session and commit only the CSV files.

Tested with a stubbed ROS only, not yet on the dog.
