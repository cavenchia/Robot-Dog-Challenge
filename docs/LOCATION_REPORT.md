# Location reports (placeholder format)

caven, 2026-11-12: the organisers have not published the reporting format yet. This is our
stand-in so the rest of the stack is ready; swap it when the real one comes out.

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

## The format

All of it lives in `src/lite3_obstacle_crossing/lite3_obstacle_crossing/location_report.py`
(`FORMAT_VERSION`, `make_report()`, `to_text()`). Change that file only.

Published on `/mission/location_report` (std_msgs/String, JSON):

```json
{"format": "placeholder-2026-11-12", "team": "group14", "item": "qr_code",
 "name": "QR-2", "x": 3.96, "y": 4.5, "cell": [4, 4], "t": 120.4, "content": null}
```

and logged as

```
LOCATION REPORT | group14 | qr_code | QR-2 | x=3.96 m y=4.50 m (map frame), cell (4, 4) | t=120.4 s
```

| field | meaning |
|---|---|
| team | `team_id` parameter (group14; the VLM server may want group14_a141) |
| item | qr_code, survivor or room |
| name | what the recogniser called it (QR text on the robot, `QR-2` in the sim) |
| x, y | the item's position in metres in the SLAM map frame. On the robot SLAM starts where the dog stands, so this is the start frame (x ahead at the start, y to its left); in the sim it is the course's world frame |
| cell | course cell (col, row) from the start cell, `report_cell` m cells (1.1 on the real course) |
| t | seconds since the mission started |
| content | QR text or the VLM answer, once there is one |

## On the robot

In the sim, `lite3_gazebo_sim/objective_camera` stands in for the recogniser and publishes
`/objectives/seen` (JSON list of `{id, type, name, range, bearing_deg, face_deg}`, relative to
the dog). On the robot the QR decoder / VLM front end must publish the same message.
