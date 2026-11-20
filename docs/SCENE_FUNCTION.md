# The SCENE function

Owner: Agnes (survivor search and scene understanding). Asked for by caven, 2026-11-13.

Navigation finds each item: a QR code, a survivor, or a scene room. It walks to a spot about a
metre in front of the item, turns square on and stands still. One function then reads what the
item is: `SCENE(view)` in
[`src/lite3_obstacle_crossing/lite3_obstacle_crossing/scene.py`](../src/lite3_obstacle_crossing/lite3_obstacle_crossing/scene.py).
That file is yours: change `SCENE` and add helpers next to it (QR decoder, VLM client). The rest of
the stack doesn't need to change.

## Where it sits

```
mission_runner (exploring, or on the way out)
  scan_convenient(): an item seen nearby, not scanned yet
    1. Nav2 to its scan spot (about 1 m out, square on), face it
    2. do_scan(): stand still scan_hold = 3 s, checking it stays in view
    3. SCENE(view)                    <── your function, the dog still standing there
    4. publish the location report (/mission/location_report, docs/LOCATION_REPORT.md)
  walk on
```

## The contract

**When `SCENE(view)` is called**

- The dog has stood still and square on to the item for 3 s, and is still standing.
- The item was in the camera's view all along, near the middle, less than 1.9 m away.
- Each item is read at most once per run.

**What it must do**

- Return within about **1 second**, because the dog waits for it. It can return:
  - the content as a string, if you have it now (for example the decoded QR text), or
  - `None`, then send the slow part to the background with
    `view.in_background(fn, ...)`. Inside `fn`, call `view.publish_result(answer)` when the VLM
    replies. The dog walks on in the meantime.
- Only one background job runs at a time, because of the VLM server's limit.
  `in_background` returns False and skips the job while the last one is still running.
- Never raise. If it does, the mission logs it and carries on with no content.

**After it returns** the mission publishes the location report, with your content if you
returned some. It then walks on. `publish_result` sends the same report again, with the
answer filled in.

## What `view` gives you

| Call | What it does |
|---|---|
| `view.image(max_age=1.0)` | The latest camera image (`sensor_msgs/Image`, topic set by the `scene_image_topic` parameter, default `/camera/color/image_raw`). Returns None if none is fresh. Check the topic name on the dog (`ros2 topic list`). |
| `view.kind()` | What navigation thinks the item is: `qr_code`, `survivor` or `room_<type>`. |
| `view.name()` | Its label in the logs (`QR-2`, `Survivor-1`, `Room-3`). |
| `view.x`, `view.y` | Where the item is, in the map frame (m). This goes in the report. |
| `view.robot_pose()` | `(x, y, yaw)` of the dog. |
| `view.team()` | The group id (`team_id` parameter). |
| `view.publish_result(content, kind=None)` | Re-publish the report with `content`, and with `kind` if you know better (for example `room_kitchen`). |
| `view.in_background(fn, *args)` | Run `fn` on a thread, one at a time. |
| `view.runner` | The whole mission node, if you need more. Read from it, but don't rewire it. |

## On the dog (2026-11-16)

`scene_reader:=dog` (robot.launch.py `scene:=true`) switches SCENE to `dog_scene`: the QR text
from the live spotter or a decode of the still frame, otherwise one VLM query in the background
asking for the booklet's scene_type / objects / hazards. The live spotter (`scene_spotter`)
publishes `/objectives/seen` from the camera. Why it is split that way, the CPU numbers and how
to run it: [SCENE_ON_DOG.md](SCENE_ON_DOG.md).

## The default (today, in the sim)

`default_scene(view)` returns None. The sim has no QR or VLM reading: the practice scorer
credits a scan when the dog held still and square on to the item for 3 s, as the TAs' rule
says. Every training round so far has used this default, and nothing changes until you edit
`SCENE`.

A typical reader:

```python
def SCENE(view):
    img = view.image()
    if img is None:
        return None
    if view.kind() == 'qr_code':
        text = decode_qr(img)            # OpenCV QRCodeDetector, a few tries
        return text
    view.in_background(ask_vlm, view, img)
    return None

def ask_vlm(view, img):
    answer = vlm_client.ask(img, question_for(view.kind()))   # the booklet's VLM server
    view.publish_result(answer)
```

## What still has to come from the TAs

The scoring topics and their message formats are not published yet. When they are, only
`location_report.py` changes (see docs/LOCATION_REPORT.md), along with the predefined
answer lists for room types and objects. Keep the VLM's answers to those lists.

## Testing it

1. **Unit tests, no ROS:** `python3 -m pytest src/lite3_obstacle_crossing/test/test_scene.py`.
   Test your decoder and VLM client on saved images, for example camera frames from a rosbag.
2. **Sim:** `ros2 run lite3_gazebo_sim practice --scenario
   /mnt/project-files/sim_batches/challenge/4x6q/seeds/challenge_540.yaml --nav nav2`. The
   new seeds have QR codes and survivors on the side walls of 4-6 scene rooms. Watch for
   `SCAN:` and `LOCATION REPORT` in the log. The sim publishes no colour image, so
   `view.image()` is None there. The sim tests when and where `SCENE` runs, not your reader.
3. **On the dog:** check the image topic name. Then record rosbags of the camera in front of
   a printed QR code and the sample QR code the TAs put up in the Dyson Lab next week, and test
   your reader on the frames.

## Workflow

Push to your own branch (for example `agnes/scene`) and open a PR. caven merges. Keep your
changes inside `scene.py` and its helpers (plus tests), so they don't clash with the navigation
work in `mission_runner.py`.
