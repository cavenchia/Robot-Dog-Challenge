# Drone launch in the final cell

`drone_launch` turns the dog to face the drone target once it is in the final cell (the launch
box), launches the drone through the RPi on the dog, and lets the operator fire by hand too.

The target (caven, 22 Nov): a ball about 1.5 m across, its bottom 2 m above the floor, lit in a
colour we choose, about 15 m out from the launch box over the scoring field. Up to 3 launches
per run; best 2 of 3 count. A human flight command after launch scores 0.

## Wiring

The RPi rides on the dog. Plug it into a free port (3 or 4) of the switch on the dog and give it
a static address on the wired subnet, e.g. 192.168.1.205/24, no gateway. The dog talks to it by
plain HTTP; the RPi needs no ROS. Not USB to the NUC (that's the lab's Proxmox box), not Wi-Fi
(drops, and DDS traffic on a shared link is what made FAST-LIO drift on 20 Nov).

Group 13 shares unit 07's wired network, so the listener only fires with our token.

## Bring-up

Make a token once and put the same file on the VC and the RPi (not in git):

```bash
python3 -c "import secrets; print(secrets.token_hex(16))" > ~/drone_token
```

On the RPi:

```bash
python3 tools/drone_rpi_listener.py --token-file ~/drone_token --cmd "python3 /home/pi/launch_drone.py"
# or pulse a pin:  --gpio 17 --pulse 0.5      test only:  --dry-run
curl http://192.168.1.205:8080/health          # {"launches": 0, "max": 3, ...}
```

The listener fires at most 3 times until `POST /arm` (with the token), never twice for the same
launch id, and not twice within 3 s.

On the dog, add to the usual launch:

```bash
ros2 launch lite3_navigation robot.launch.py crossing:=true mission:=... \
    drone:=true drone_url:=http://192.168.1.205:8080/launch \
    drone_image_topic:=<front camera topic> drone_colour:=<h,s,v,h,s,v>
```

| argument | default | meaning |
|---|---|---|
| `drone_finder` | `auto` | `auto`: the lit ball by colour in the front camera when in view, else the hanging ball in the LiDAR cloud. Also `lidar`, `colour`, `open_side` (through the final cell's missing wall only), `aruco` |
| `drone_image_topic` | `''` | the dog's own front camera (level). Not the Orbbec: it looks 20° down and can't see the ball. `''` = LiDAR only |
| `drone_colour` | red | the ball's colour as OpenCV HSV ranges, `h0,s0,v0,h1,s1,v1;...` (H 0-179) |
| `drone_trigger` | `http` | `http` (RPi listener), `topic` (JSON on `/drone/launch`), `none` (aim only, never launch) |
| `drone_confirm` | `false` | `true`: aim, then wait for **f** instead of launching on its own |
| `drone_token_file` | `~/drone_token` | the listener's token |

## Teleop keys

- **l** LAUNCH NOW. After teleoping the dog into the final cell. Ends the mission (so it doesn't
  walk off again), then the dog finds the ball, aims and launches.
- **f** FIRE by hand, at any time (also for the 2nd and 3rd launch). If the dog is still aiming,
  it stops where it is and launches.
- **c** cancel the aim. Taking over with any drive key cancels as well.

The status line shows `drone: <state>`: LOOKING, AIMING, AIMED, CONFIRM, LAUNCHING, LAUNCHED,
CANCELLED or FAILED:<why>.

## What it does

1. After the mission reaches COMPLETE (it stopped in the final cell) it waits 3 s, so the stop
   counts. After **l** it starts at once.
2. Reads `/scan`: the open side with the longest clear view is the missing wall, a hint for where
   the ball is (within 70°).
2b. After the mission's stop only: one short slow step (0.25 m at 0.10 m/s) straight towards
   the open side, so the final cell's side walls are not in the drone's way. Skipped when the
   open side is more than 30° off the heading; stops at once if /scan shows anything within
   0.6 m ahead. `step_forward:=0.0` turns it off.
3. Looks for the ball: the camera (blob of the ball's colour in the top half of the picture) and
   the LiDAR (a 0.5-2.4 m lump 1.6-3.9 m above the floor, nothing under it, nothing above it,
   4-30 m away, nearest 15 m). The LiDAR sees all round, so with LiDAR only it looks at most 3
   times; with a camera it turns in 30° steps round the open side.
4. Turns to the ball, rechecks up to 3 times, within 2°. Ball not seen: aims at the open side.
5. Stands still 1.5 s, then launches (or waits for **f** with `drone_confirm:=true`).

Sensors are subscribed only while aiming, so nothing extra crosses the NUC link during the run.

## Test without the drone

`drone_trigger:=none` (or the listener with `--dry-run`), put the dog in a cell with one side
open, press **l**: it should turn to the open side (or the ball) and say LAUNCHED.

Not yet run under ROS or on the dog. The aiming maths, the LiDAR ball finder (synthetic hall with
pillar, wall, balcony and a person) and the listener have unit tests (`test/test_drone_aim.py`).
