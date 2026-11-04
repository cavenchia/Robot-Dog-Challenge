# Sim preview videos

Record a Gazebo run and turn it into a video: a top-down map (true path coloured by gait, the
detector's obstacles as they appear, approach spots, the planner costmap) next to two Gazebo
cameras that `record_run.py` spawns into the world (a chase camera behind the dog and an
overview of the course). Works headless, so it also runs on the group computer or in Docker.

```bash
source install/setup.bash
ros2 run lite3_gazebo_sim random_layout --seed 1003 --out /tmp/layout_1003.yaml
python3 tools/sim_preview/record_run.py /tmp/layout_1003.yaml /tmp/rec_1003            # nav:=live
python3 tools/sim_preview/record_run.py /tmp/arena_3.yaml /tmp/rec_a3 --nav nav2 --timeout 1800
# needs python3-matplotlib python3-pil ffmpeg
python3 tools/sim_preview/compose.py /tmp/rec_1003 /tmp/layout_1003 "Random layout 1003"
```

`compose.py` writes `<prefix>.mp4` (5x real time), `<prefix>.gif` (smaller, 10x) and
`<prefix>_summary.png` (last frame with the score). The run is scored the same way as
`practice` (approach spots against the ground truth the robot never sees).

The cameras have no visuals of their own, so the dog's sensors never see them. They do cost
rendering time: on a 4-core machine without a GPU, record one run at a time.
