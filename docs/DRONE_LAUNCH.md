# Drone launch in the final cell

`drone_launch` turns the dog to face the drone target once it is in the final cell (the Drone
Launch Area), then sends the launch command to the drone RPi.

## Bring-up

On the RPi (no ROS needed):

```bash
python3 tools/drone_rpi_listener.py --port 8080 --cmd "python3 /home/pi/launch_drone.py"
# or pulse a pin:  --gpio 17 --pulse 0.5      test only:  --dry-run
curl http://<rpi ip>:8080/health                       # from the laptop: {"armed": true}
```

On the dog, add to the usual launch:

```bash
ros2 launch lite3_navigation robot.launch.py crossing:=true mission:=... \
    drone:=true drone_url:=http://<rpi ip>:8080/launch
```

| argument | default | meaning |
|---|---|---|
| `drone_finder` | `open_side` | `open_side`: aim through the final cell's missing wall (LiDAR only). `aruco` / `colour`: also look for the target with the colour camera |
| `drone_trigger` | `http` | `http` (RPi listener), `topic` (`std_msgs/String` "launch" on `/drone/launch`), `none` (aim only, never launch) |
| `drone_confirm` | `true` | wait for teleop **y** before launching (the booklet says the launch is triggered manually) |

## Teleop keys

- **l** LAUNCH NOW. Use after teleoping the dog into the final cell. It ends the mission (so it
  doesn't walk off again), then the dog looks for the target, aims and waits.
- **y** FIRE once the status shows `drone: CONFIRM`.
- **z** cancel. Taking over with any drive key cancels as well.

The status line shows `drone: <state>`: LOOKING, AIMING, AIMED, CONFIRM, LAUNCHING, LAUNCHED,
CANCELLED or FAILED:<why>.

## What it does

1. After the mission reaches COMPLETE (it stopped in the final cell) it waits 3 s, so the stop
   counts. After **l** it starts at once.
2. Reads `/scan`: the open side with the longest clear view is the missing wall.
3. Looks along straight ahead (after the mission), then the open side, then 30° steps either
   side of it, checking the camera at each stop (when `drone_finder` is aruco or colour).
4. Turns to the target (rechecking with the camera up to 3 times, within 2°). No target
   seen: aims at the open side.
5. Stands still, waits for **y** (if `drone_confirm`), sends the launch, done.

The camera is subscribed only while aiming, so it doesn't load the NUC link during the run.
The listener refuses a second launch until `POST /arm`.

## Test without the drone

`drone_trigger:=none` (or the listener with `--dry-run`), put the dog in a cell with one side
open, press **l**: it should turn to the open side and say CONFIRM.

Not tested on the dog or in a ROS sim yet; the aiming maths and the listener have unit tests
(`test/test_drone_aim.py`).
