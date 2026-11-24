# Getting started (for teammates)

This gets you from zero to a working copy of the code, a passing test run, and your first pull
request. Allow about an hour, most of it the ROS install. Ask caven if anything here is wrong,
and fix this file in a pull request when you find out why.

## 1. What this repo is

Group 14's code for the Legged Robot Challenge 2026 (SUTD 30.119, with the drone side from
30.114). The dog is a DEEP Robotics Lite3 (unit 07, shared with group 13) with a Livox Mid-360
LiDAR and an Orbbec Gemini 335 depth camera. The mission and scoring are summarised in
[notes/challenge-docs/challenge-summary.md](../notes/challenge-docs/challenge-summary.md).
The mission's confirmed behaviour rules are in [CONFIRMED_RULES.md](CONFIRMED_RULES.md), and
running it on the dog in [ROBOT_BRINGUP.md](ROBOT_BRINGUP.md) and [AUTO_RUN.md](AUTO_RUN.md).

The repo root is a ROS 2 Humble colcon workspace:

| Folder | What's there | Owner |
|---|---|---|
| `src/lite3_obstacle_msgs` | Messages and the `CrossObstacle` action | shared |
| `src/lite3_obstacle_crossing` | `obstacle_detector`, `crossing_manager`, `mission_runner`, `teleop_override`, `gait_check`; obstacle sizes in `config/obstacles.yaml` | stairs (Iyaad), terrain (Rithika), curtains and mission (caven) |
| `src/lite3_navigation` | Online SLAM (slam_toolbox) and Nav2 params; replaces the lab's Nav2 | navigation (caven) |
| `src/lite3_crossing_sim` | Fast headless test sim (fake dog, fake Nav2) | sim and testing (everyone, caven leads) |
| `src/lite3_gazebo_sim` | Gazebo Fortress practice worlds, random layouts, scoring | sim and testing (everyone, caven leads) |
| `test_support/` | Dockerfiles and scripts for the tests. Never build these on the robot. | sim and testing (everyone, caven leads) |
| `tools/` | Laptop setup, `deploy.sh`, `robot_check.py` preflight | caven |
| `notes/` | Measurements, Lite3 docs, the booklet, lab summaries | everyone |

Read the top-level [README.md](../README.md) next: it explains how detection, crossing, the
mission and the manual override work.

## 2. Get access

1. Send caven your GitHub username. You'll get an email invite to the private repo; accept it.
2. For the robot you need to be on **RI_network** (the lab Wi-Fi). The course VLM gateway and
   the group computer are only reachable from there.
3. The group computer is `user@192.168.10.84` (ROS_DOMAIN_ID 14). Ask caven for the password.
   **Never commit passwords, tokens or keys to this repo.**

## 3. Set up your laptop

You need Ubuntu 22.04 with ROS 2 Humble. Pick the row that fits you:

| You have | Do this |
|---|---|
| Windows 10/11 | WSL2 with Ubuntu 22.04, using our scripts (below) |
| Ubuntu 22.04 | Install ROS 2 Humble, then the same WSL script works (it skips the Windows-only parts) |
| macOS, or anything else | Use Docker for the tests (step 5), and SSH to the group computer for robot work. A native ROS install on macOS isn't worth the time. |

### Windows (WSL2)

1. In PowerShell **as Administrator**, from wherever you cloned or downloaded the repo:

   ```powershell
   Set-ExecutionPolicy -Scope Process Bypass
   & ".\tools\laptop\windows_setup.ps1"
   ```

   It installs Ubuntu-22.04 under WSL2, switches WSL to mirrored networking (so ROS 2 can see the
   robot over Wi-Fi) and adds a firewall rule. Restart WSL when it tells you to (`wsl --shutdown`).
   If `wsl` opens the wrong distro, run `wsl --set-default Ubuntu-22.04`.

2. Inside Ubuntu, clone the repo **into the Linux file system** (not `/mnt/c`, which is slow and
   loses the executable bits on scripts):

   ```bash
   sudo apt update && sudo apt install -y git
   git clone https://github.com/cavenchia/Robot-Dog-Challenge.git ~/lite3_ws
   cd ~/lite3_ws
   bash tools/laptop/setup_wsl_humble.sh            # add --minimal to skip RViz
   ```

   GitHub will ask you to sign in: use a personal access token or `gh auth login`, not your
   password.

   The script installs ROS 2 Humble and the tools, builds the workspace, sets up the SSH aliases
   `lite3` (192.168.10.84) and `lite3-hotspot` (192.168.1.84), and adds a block to `~/.bashrc`
   with `ROS_DOMAIN_ID=14`, CycloneDDS as the ROS middleware, and shortcuts (`lite3_deploy`, `lite3_check`, `lite3_teleop`, ...).
   It's safe to re-run. `--copy-key` also installs your SSH key on the group computer, so you
   aren't asked for the password every time.

3. Open a new terminal and check: `ros2 --help` works, `echo $ROS_DOMAIN_ID` prints 14 and
   `echo $RMW_IMPLEMENTATION` prints `rmw_cyclonedds_cpp`. With the default Fast DDS, programs
   inside WSL may not see each other's topics (a bag plays but RViz shows nothing). The robot
   probably runs Fast DDS; the two normally talk fine, but if robot topics misbehave from your
   laptop, run `unset RMW_IMPLEMENTATION` in that terminal.

### Important: simulations and the real dog

On RI_network with `ROS_DOMAIN_ID=14`, everything you run on your laptop shares topics with
the real dog. A simulator publishing `/cmd_vel` could make it move. For any sim or test work,
first run:

```bash
export ROS_DOMAIN_ID=99
```

Only go back to 14 when you mean to talk to the robot. (`ROS_LOCALHOST_ONLY=1` is meant to do
the same, but on caven's WSL it also stopped local programs from seeing each other.)

## 4. Build

```bash
cd ~/lite3_ws
colcon build --symlink-install
source install/setup.bash
```

Build only what you work on with `--packages-select <pkg>` (or `--packages-up-to`). `build/`,
`install/` and `log/` are ignored by git.

`lite3_gazebo_sim` builds without Gazebo, but then prints a CMake warning that it skipped its
Gazebo plugin, and the Gazebo sim won't run. To run the sim, install Gazebo Fortress for ROS
(`sudo apt install ros-humble-ros-gz`), then rebuild that package with
`colcon build --symlink-install --packages-select lite3_gazebo_sim --cmake-clean-cache`.

Build in the Ubuntu home folder (`~/lite3_ws`, prompt `caven@caven:~$`), not under
`/mnt/c/...` (the Windows drive). The Windows drive is reachable from WSL, but it is slow, and
file permissions and symlinks (`--symlink-install`) don't behave there.

## 5. Run the tests

Quick check, no ROS needed (about 10 s; the geometry, detector and Nav2-params tests):

```bash
pip install numpy pyyaml pytest
PYTHONPATH=src/lite3_obstacle_crossing:src/lite3_navigation \
  python3 -m pytest -q src/lite3_obstacle_crossing/test src/lite3_navigation/test
```

Full headless suite, in Docker (any OS, a few minutes the first time). This runs the unit
tests and end-to-end runs against the simulated dog: the course, a shuffled layout, stalls,
Nav2 failures and the manual override:

```bash
docker build -t lite3-humble-test test_support
docker run --rm -v $PWD:/ws lite3-humble-test /ws/test_support/run_tests.sh
```

Running more than one test container at once? Give each its own `-e ROS_DOMAIN_ID=<n>`.

Gazebo practice with the real SLAM + Nav2 stack: see
[src/lite3_gazebo_sim/README.md](../src/lite3_gazebo_sim/README.md). On a laptop you need
`ros-humble-desktop-full` (for Gazebo Fortress) plus
`sudo apt install ros-humble-navigation2 ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan`. Then:

```bash
export ROS_DOMAIN_ID=99
ros2 launch lite3_gazebo_sim gazebo_scenario.launch.py gui:=true
ros2 run lite3_gazebo_sim practice --count 3 --nav nav2
```

## 6. How we use GitHub

`main` must always build and deploy: there is one robot and one group computer for the whole
team. So nobody pushes straight to `main`.

1. Pick or open an issue and assign yourself. Labels say which area it belongs to
   (`stairs`, `terrain`, `nav`, `curtain`, `perception`, `drone`, `sim`), and
   `robot-needed` marks work that can only be tested on the dog.
2. Branch from an up-to-date `main`:

   ```bash
   git switch main && git pull
   git switch -c <yourname>/<topic>        # e.g. iyaad/stairs-entry
   ```

3. Commit small and push early. Open a **draft** pull request on day one so others can see
   what you're doing.
4. Before you ask for review: the tests in step 5 pass, and the pull request says how you
   tested it (unit test, sim, rosbag, or robot) and what you saw.
5. Mark it ready and tell caven. **Only caven merges to `main`.** After a merge, everyone
   merges `main` into their own branch (`git pull origin main`) so nobody drifts far.
6. If you use Claude for code, have it push to your branch and open a pull request too,
   never to `main`.

Other rules:

- Changing a topic name, message or action that someone else's code uses? Tag them on the
  pull request.
- Stairs, terrain and curtains share `obstacle_detector`, `geometry.py`, `crossing_manager`
  and `config/obstacles.yaml`. Keep changes to the shared parts small, and keep your own
  numbers in your obstacle's entry in `obstacles.yaml`.
- Measurements (obstacle sizes, sensor mounts, gait results) go in `notes/obstacles.md` or the
  relevant config, through a pull request, so there is one place to look.
- Never commit rosbags, `build/`, `install/`, `log/`, passwords or tokens. Rosbags go in
  Agnes's OneDrive folder (the link is in the team group chat; keep it out of the repo).
- After a robot session that went well, tag what you ran, for example
  `git tag robot-ok-2026-11-13 && git push --tags`.

## 7. Working on the robot

**Your first session:** learn to connect to the dog and to switch between manual and auto
mode (`lite3_manual` / `lite3_auto`), with caven or someone who has done it before.

Read [tools/README.md](../tools/README.md) first. A normal session, from the laptop on
RI_network:

```bash
cd ~/lite3_ws
git status                      # deploy.sh copies your working folder, not GitHub
lite3_deploy --check            # copy, build on the group computer, run the preflight
lite3_deploy --launch dry       # detector + crossing manager, no gait switches
lite3_deploy --attach           # watch it (Ctrl-b d to detach)
lite3_deploy --stop
```

The lab base layer (drivers, FAST-LIO odometry, `twist_mux`) comes from the lab's
`lite3_launcher lite3.launch.py`. We start it through `ros2 launch lite3_navigation robot.launch.py`
(`lite3_deploy --launch nav`), which drops the lab's SLAM and Nav2 and runs ours instead. See
[ROBOT_BRINGUP.md](ROBOT_BRINGUP.md) for how, and for the test steps.

Safety rules, every time:

- **Book the robot** in the shared Google calendar (shared with the other team on Lite3 07).
  One person deploys per session: a second deploy replaces the first one's code on the group
  computer. Say in the team chat if you deploy anything other than `main`.
- **Two people per slot:** one controls the dog, one manages the laptop (deploy, launch,
  rosbag, teleop).
- **The controller holds the Lite3 remote** the whole time. It is the emergency stop (switch to
  manual). The launch runs in tmux on the group computer, so closing your laptop does **not**
  stop the dog.
- Run `ros2 run lite3_obstacle_crossing teleop_override` in its own terminal. Space takes over
  and stops; see the README for the other keys.
- A spotter stands beside the dog for any crossing.
- `crossing_manager dry_run:=true` still drives the crossing (it only skips the gait
  switches). Never send a crossing goal at a real obstacle in dry run.
- Record a rosbag of what you tested, and write three lines in the issue: what worked, what
  failed, what you measured.

## 8. Where to ask

- The team chat for quick questions and "I'm deploying".
- A GitHub issue for anything that needs a decision or will take more than a day.
- The owner of an area: caven (navigation, exploration, curtains, drone, sim and testing,
  merging), Rithika (uneven terrain), Iyaad (stairs), Agnes (survivor search, scene
  understanding), Daryl (drone control).
