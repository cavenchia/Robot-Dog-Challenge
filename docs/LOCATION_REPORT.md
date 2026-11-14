# Location reports and competition task reports (booklet v5)

Booklet v5 (2026-11-14) defined the reporting: results go by HTTP POST to the scoring server as
fixed missions M01-M05. Everything lives in
`src/lite3_obstacle_crossing/lite3_obstacle_crossing/location_report.py`.

## When a report is made

Only for a **successful scan**, the first time per item:

1. The camera's recogniser sees the item (QR code, survivor or room) at a distance.
2. The dog walks to a spot about 1 m out, square on (`mission_runner.scan_spot`).
3. It stops, faces the item and says so: log line
   `SCAN: <name> (<type>) in view: holding still 3 s, sending the image to the VLM server`,
   and `/mission/scan` gets `{"event": "sending", ...}`.
4. It holds still for `scan_hold` (3 s) with the item in view the whole time.
5. `/mission/scan` gets `{"event": "scanned", ...}` and the location report goes out.

The sim scorer (`practice.scanned_objectives`) and the videos credit an item only when
steps 3-5 happened with the dog really facing it. Items are scanned when they are convenient:
the scan spot within `scan_detour` (1.2 m) of the dog, at least `scan_spare` (60 s) on top of
the exit reserve and at most `scan_budget` (25 s) of scan detours a run; once the stairs and
the curtain are done only within 1.0 m, and on the way out only within 1.2 m with 60 s left.

## Our location report (topic and log)

Published on `/mission/location_report` (std_msgs/String, JSON) for every scan, and again when
an answer (QR text, VLM reply) comes in later:

```json
{"format": "booklet-v5-2026-11-14", "team": "group14_a141", "item": "survivor", "name": "S-1",
 "x": 2.1, "y": 0.51, "cell": [2, 1], "pos": [2.04, 1.02], "scene_type": "kitchen",
 "label": "", "t": 120.4, "content": null, "tasks": [ ...results sent, below... ]}
```

| field | meaning |
|---|---|
| x, y | the item in the SLAM map frame |
| cell, pos | the arena cell and its centre (booklet arena frame, below) |
| scene_type, label | official words found in the room name / VLM answer ('' if none) |
| tasks | the task results this report produced and sent |

## Arena frame

Origin at the centre of the start cell, +x the dog's forward direction at the start, +y to its
left, cell centres every 1.02 m (`report_cell`). The map is turned into it with the dog's pose
when the mission starts exploring (`start_pose`), so **put the dog down at the centre of the
marked start cell, facing the marked direction**. A wall item is placed in the cell the dog
was looking into (0.4 m from the item towards the dog), then snapped to the cell centre. A
position counts if within 0.5 m of the true centre in x and y.

## Task results (scoring server)

`TaskReporter` POSTs to `report_url` (robot_params.yaml:
`http://192.168.10.141:8001/task_report`; empty in the sim, which only logs `TASK REPORT |`).
One request per result, in a background thread with retries; only the latest per task counts.

| task | from | fields |
|---|---|---|
| M01 object | a room scan whose answer names medical_kit, hand_tools, food, water or utensils | scene_type, label, pos |
| M02 hazard | ... high_voltage, radioactive, chemical, biological or flammable | scene_type, label, pos |
| M03 / M05 survivor | survivor scans; the one in the room the mission sheet names, else first found = M03 | scene_type, pos |
| M04 qr | QR text | message (its room type names the M05 room) |

Room types: kitchen, market, workshop, clinic, cleaning_room. A survivor's room type comes
from its own answer, a room scan in the same cell, or the mission hints.

`mission_hints` (robot_params.yaml), typed in from the mission sheet before the run:
`M01=clinic:medical_kit M02=:high_voltage M03=kitchen M05=market`. With a label hint, only that
label is reported for M01/M02; without one, the first one found is kept.

## On the robot

In the sim, `lite3_gazebo_sim/objective_camera` stands in for the recogniser and publishes
`/objectives/seen` (JSON list of `{id, type, name, range, bearing_deg, face_deg}`, relative to
the dog). On the robot the QR decoder / VLM front end must publish the same message.
