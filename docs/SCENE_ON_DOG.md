# Scene recognition on the dog

caven asked (2026-11-16): can Agnes's scene recognition run alongside our mission code, in
parallel, or what is the compromise? And get it started on the robot with a pretend AI server.

## The short answer

**Not all of it in parallel. Split it in two.** Agnes's full node
(`tools/scene_tests/scene_node6.py`, branch `agnestct/scene-tests`) runs YOLOv8n, YOLO-World and
CLIP on every frame twice a second plus a QR reader 15 times a second. On a 4-core Xeon in the
cloud that costs about **2.8 CPU cores and 1.6 GB of RAM**. The group computer is a container on
the NUC with no GPU, about 8 cores and 4 GB, already running SLAM, Nav2 and our mission. It
would probably keep up, but a heavy model eating whole cores while SLAM and Nav2 need them is the
failure we can't afford in a 5-minute run, and 1.6 GB is a lot of 4 GB.

What the mission needs while walking is much less: *something worth scanning is over there*
(type, range, bearing, which way it faces). The real reading only happens at the 3 s scan stop,
and the booklet's scoring wants the course VLM's kind of answer there anyway (scene type, label).

So:

| when | what | cost (cloud Xeon, CPU time) |
|---|---|---|
| **while walking** (`scene_spotter`) | QR codes (OpenCV, Agnes's reader) 5 Hz on full-size frames, hazard warning triangles (colour + shape) on the same frames, survivor posters (YOLOv8n people at 320 px) 2 Hz | **about 0.3 of a core**, ~1.1 GB RAM (PyTorch) |
| optional while walking | room guess with CLIP ViT-B/32 on the whole frame, 1 Hz (`room_model:=clip`) | +0.17 core |
| **at the 3 s stop** (`SCENE` in scene.py) | QR: the spotter's text, or decode the still frame on the dog. Rooms, survivors, hazards: one query to the course VLM in the background, the dog walks on | ~0 on the dog, 3-8 s on the server |

Measured per call (`tools`-free benchmark on random 1280x800 frames, PyTorch 2 threads):

| step | wall | CPU |
|---|---|---|
| JPEG decode 1280x800 | 4 ms | 4 ms |
| QR detect + decode, 1280x800, two detectors | 35 ms | 34 ms |
| hazard triangles, 1280x800 | 2 ms | 2 ms |
| YOLOv8n people, 320 px | 14 ms | 43 ms |
| YOLOv8n people, 640 px | 27 ms | 81 ms |
| YOLO-World v2-s, 640 px (node6) | 100 ms | 261 ms |
| CLIP ViT-B/32, 1 image | 56 ms | 167 ms |
| CLIP ViT-B/32, 7 crops (one node6 frame) | 195 ms | 581 ms |

The NUC 13 Pro's cores are faster than this 2.1 GHz cloud Xeon, so the dog should do better.
The spotter prints its own CPU use every 10 s, which is the number to check on the dog.

**Agnes's work is kept, not dropped:** her QR reader (two detectors, zoomed retry) is the one the
spotter and the stop use, and her poster-versus-real-person idea is done with depth instead of
CLIP (a poster is flat and on an arena wall, under 0.85 m from the floor; a real person outside
is tall). Her YOLO-World + CLIP room voting is the right tool if the VLM is slow or down: it can
run at the stop (one frame, ~0.4 s) as a fallback. That is a next step, not in this change.

## How it fits the mission

```
camera ──► scene_spotter ──► /objectives/seen ──► mission_runner (walks to it, 3 s square stop)
                                                        │
                                                        ▼
                                  SCENE(view) in scene.py, scene_reader:=dog
                                    QR: text now  |  room/survivor/hazard: VLM in background
                                                        │
                                                        ▼
                         location report ──► task report (POST :8001/task_report, PR #18)
```

- `/objectives/seen` is the same message the sim's objective_camera sends, so the mission code
  doesn't change. New item type `hazard` (a warning triangle); the mission scans it like any other
  item.
- The VLM prompt (scene.py `PROMPT`) asks for JSON with the booklet's words only: `scene_type`,
  `objects`, `hazards`, `survivor`, `qr_text`. It tells the VLM which symbol is which
  (lightning bolt = high_voltage, trefoil = radioactive, biohazard = biological, flame =
  flammable, flask/skull/three-circle = chemical) and to leave out the other triangles from the
  organisers' sheet (magnet, laser, wave, sun, radio mast, "!").
- One VLM query at a time; a second scan waits up to 15 s for the first instead of being dropped.
- The sim keeps `scene_reader: none`, so training rounds are unchanged.

## Run it on the dog now

On the group computer (VC), after `git pull` and a build:

```bash
cd ~/ros2_ws && colcon build --packages-select lite3_obstacle_crossing lite3_navigation \
  --symlink-install && source install/setup.bash
export ROS_DOMAIN_ID=14
pip3 install --user ultralytics      # once; needs internet (yolov8n.pt downloads on first run)
```

**1. Camera topics** (with the lab base layer running):

```bash
ros2 topic list | grep -i camera
ros2 topic hz /camera/color/image_raw/compressed
```

If the names differ, pass them: `image_topic:=... depth_topic:=... camera_info_topic:=...`.

**2. Spotter + mock servers on their own** (second terminal, nothing moves):

```bash
ros2 launch lite3_obstacle_crossing scene.launch.py
ros2 topic echo /objectives/seen      # third terminal
```

Hold a printed QR code, a hazard sign and a survivor picture 1-2 m in front of the camera. Each
gives a `SEEN` line, and `/objectives/seen` lists it with range, bearing and facing. Note the
`CPU ...% of one core` line.

**3. One scan by hand** (still nothing moves):

```bash
ros2 run lite3_obstacle_crossing scene_check --report M02 --pos 1.02,0
```

It grabs a frame, decodes QR on the dog, asks the (mock) VLM the mission's question, and sends a
task report to the (mock) scoring server, which answers accepted/rejected and true/false per
field like the practice server. `curl localhost:8001/results` shows what it has.

**4. The whole mission with it:**

> Network warning (24 Nov): with `scene:=true` the spotter holds the raw depth image
> (~150 Mbit/s) and the colour stream (~19 Mbit/s) for the whole run. The NUC to VC link tops out
> around 92 Mbit/s and the driving stack already uses ~35, so this starves the IMU and FAST-LIO
> drifts. Don't drive with it until the spotter subscribes only around photo stops.

```bash
ros2 launch lite3_navigation robot.launch.py lab_drop:=nav2_container cmd_vel_out:=/nav_cmd_vel \
  crossing:=true mission:=$HOME/ros2_ws/install/lite3_obstacle_crossing/share/lite3_obstacle_crossing/config/mission_auto.yaml \
  scene:=true mock_ai:=true
```

`scene:=true` starts the spotter and makes SCENE read at scan stops; `mock_ai:=true` starts the
mock servers on the VC and points the mission at them. Look for `SCAN:`, `SCENE:` and
`LOCATION REPORT` lines.

**5. The real servers** (on RI_network): drop `mock_ai:=true`. Check them first:

```bash
curl http://192.168.10.141:8000/health
curl http://192.168.10.141:8000/openapi.json | head -c 600    # the real query path + fields
ros2 run lite3_obstacle_crossing scene_check --server http://192.168.10.141:8000/query
```

The query path and form fields (`/query`, `group_id`, `prompt`, `image`) are still guesses: the
lab's `client.py` wasn't in the project. If the guess gets 404/405/422, the client reads
`/openapi.json` and switches to what the server lists, and says so in the log.

## Mock servers

`ros2 run lite3_obstacle_crossing mock_ai_server` (or `python3 -m
lite3_obstacle_crossing.mock_ai_server`, no ROS needed, also works on the laptop):

- `:8000` VLM: `GET /health`, `POST` any path, multipart. 3-5 s per answer, one per group at a
  time (HTTP 429), images over 1024x768 rejected (HTTP 413, the lab's error). Curtain questions
  get "yes"; QR questions the booklet's QR text; everything else cycles through plausible scenes
  (clinic + medical_kit, kitchen + high_voltage, kitchen survivor, market survivor, workshop,
  nothing). `--answers file.json` sets your own list, `--delay 4`, `--curtain-no 0.1`.
- `:8001` task report: checks the booklet's vocabularies and `group##_XXXX`, answers
  `accepted`/`rejected` like the booklet, and (practice mode) true/false per evaluated field
  against the booklet's example missions. The real practice reply's field names aren't
  published, so `evaluation` is our guess.

## Parameters worth knowing

| node | parameter | default | |
|---|---|---|---|
| scene_spotter | `qr_hz` / `people_hz` / `room_hz` | 5 / 2 / 1 | |
| | `people_px` | 320 | YOLO input size |
| | `room_model` | off | `clip` downloads CLIP from Hugging Face |
| | `torch_threads` | 2 | also OMP_NUM_THREADS; the node runs at `nice 10` |
| | `base_height` | 0.30 | base_link above the floor (poster height test) |
| | `debug_image` | false | `/scene/debug_image/compressed` with boxes |
| mission_runner | `scene_reader` | none | `dog` = QR + VLM at stops |
| | `scene_image_topic` | /camera/color/image_raw | robot.launch scene:=true uses `.../compressed` |
| | `vlm_url`, `vlm_group`, `vlm_timeout` | lab URL, team_id, 10 s | |

## Not done yet

- Not run under ROS yet: the nodes were checked with stubbed ROS in the cloud (QR + hazard on a
  synthetic frame came out on `/objectives/seen` with the right range and facing). The first dog
  run is the real test.
- The depth image and colour image are matched by angle, not registered. Fine at 0.5-3.5 m;
  if the Gemini driver offers `depth_registration`, turn it on.
- Rooms are only spotted live with `room_model:=clip`. Without it, a room is still read when the
  dog stops for a survivor, QR code or hazard sign in it (the VLM answer has the scene type).
- The 4-character PIN: `group14_a141` is in our notes as the registered id (booklet v5); check
  it matches what the organisers gave.
