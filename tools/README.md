# tools: laptop setup, deploy and preflight

Everything here runs on caven's laptop (WSL2 Ubuntu 22.04) except `robot_check.py`, which
runs wherever ROS can see the robot. In daily use on the real dog since 20 Nov (deploy over the
wired link or Wi-Fi; see docs/ROBOT_BRINGUP.md for the current launch line and network budget).

| File | What it does |
|---|---|
| `laptop/windows_setup.ps1` | Windows side, once, PowerShell as admin: Ubuntu-22.04 on WSL2, `networkingMode=mirrored`, Hyper-V firewall rule. Safe to re-run. |
| `laptop/setup_wsl_humble.sh` | WSL side, once: ROS 2 Humble + tools, workspace copied to `~/lite3_ws` and built, SSH key and `lite3` / `lite3-hotspot` hosts, `~/.bashrc` block with `ROS_DOMAIN_ID=14` and shortcuts. `--copy-key` installs your key on the group computer. Safe to re-run. |
| `deploy.sh` | Copies the workspace to the group computer (`LITE3_HOST`, default `user@192.168.10.84` on RI_network; `user@192.168.1.84` on the wired link), builds it there, optionally runs the preflight and launches it detached (tmux if the VC has it, otherwise `setsid` with a log in `~/ros2_ws/lite3_logs/`). `--stop` ends the launch and only clears orphaned processes, never a teammate's launch. Keeps the last 5 versions for `--rollback`. |
| `bag_replay/` | Replays a rosbag through the obstacle detector offline, no ROS needed (extract to .npz, then replay; see its README). |
| `robot_check.py` | Preflight, listen-only: topic names/types/rates, `/cmd_vel` QoS match, who else publishes `/cmd_vel`, TF chain and camera mount, odom level against the IMU (FAIL at 6 deg: restart the lab launch with the dog on flat floor), Nav2 action server. `--save report.md`. |

## Typical day

```bash
# laptop (WSL), on RI_network. After switching Wi-Fi: `wsl --shutdown` in Windows first.
cd ~/lite3_ws
lite3_deploy --check                 # copy + build (~15 s) + preflight
lite3_deploy --launch dry            # detector + crossing manager, gait switches not sent
lite3_deploy --attach                # watch it (tmux: Ctrl-b d to detach; no tmux: Ctrl-C stops watching only)
lite3_deploy --stop
lite3_deploy --launch mission:src/lite3_obstacle_crossing/config/mission_example.yaml
# wired link, as run on 24 Nov (the launch defaults are the real-dog settings):
LITE3_HOST=user@192.168.1.84 tools/deploy.sh --robot --launch mission:notes/box_test/box_one.yaml \
  --launch-args "floor_level:=false depth_snapshot:=false"
lite3_deploy --status | --logs | --rollback | --shell
lite3_deploy --hotspot ...           # on the robot's own Wi-Fi (192.168.1.84)
```

First deploy only: if the group computer has no `transfer_interfaces`, add
`--transfer-interfaces` (copies DEEP's package from `test_support`). The real `nav2_msgs` must
come from the robot's Nav2 install; the stand-in in `test_support` is never copied.

The launch runs detached on the group computer (tmux or setsid), so a Wi-Fi drop doesn't kill it.
After a mission completes or an e-stop, start a fresh launch: g only works while the mission waits at READY. **That also
means losing the laptop doesn't stop the dog: the remote (manual mode) is the stop button.**

## Recording a real-dog run, and depth on vs off offline

Record in a **VC** terminal while the launch runs (`depth_snapshot:=true` in the launch args, so
the relay publishes a depth cloud at each cell stop). Name each bag with `-o`:

```bash
cd ~ && ros2 bag record -o run1 /tf /tf_static /odom /obstacles /lite3_nav/relay/livox \
  /lite3_nav/relay/camera /lite3_nav/depth_snapshot /imu/data /cmd_vel /rosout \
  /scene/events /scene/status /mission/grid /obstacles/footprints /scene/debug_image/compressed
```

Copy it to the laptop (WSL): `scp -r user@192.168.1.84:~/run1 ~/d/`. Then replay it through the
detector twice, LiDAR only and LiDAR + depth snapshots, and see what depth changed:

```bash
source /opt/ros/humble/setup.bash && source ~/lite3_ws/install/setup.bash
LITE3_GRID_SNAP=true python3 ~/lite3_ws/tools/bag_replay/depth_compare.py ~/d/run1
```

It uses the detector from `src/` (the code the dog runs after a deploy) and prints each mode's
tracks (type, cell from the start, step, height, votes, what the depth snapshots voted), the
cells where the two differ, and the "tall terrain" tracks (a terrain type over 0.35 m: the
wall-end / furniture phantoms of 25 Nov). About 2 minutes per 3 minutes of bag.
`REPLAY_SECONDS=60` stops after the first minute.

## Shortcuts added to `~/.bashrc`

`lite3_ssh`, `lite3_deploy`, `lite3_check`, `lite3_lab` / `lite3_hotspot` (pick network),
`lite3_auto` / `lite3_manual` (mode switch from the laptop), `lite3_teleop` (keyboard, 0.2 m/s).

## Known gaps

- ROS install from `packages.ros.org` could not be exercised in the cloud test (network
  blocked); everything after the apt step was tested.
- `crossing_manager` `dry_run:=true` still drives the full crossing in the current gait. Only
  use dry runs to watch detections; never send a `CrossObstacle` goal at a real obstacle with
  dry run on.
