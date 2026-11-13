# Scene tests (Agnes)

Standalone ROS 2 nodes for testing scene understanding on rosbags, before the logic goes into
`SCENE(view)` ([docs/SCENE_FUNCTION.md](../../docs/SCENE_FUNCTION.md)). They read the colour
camera and print what they see. They don't take part in the mission yet.

Room and survivor names follow [docs/NAMING.md](../../docs/NAMING.md) (`room_market`, survivors
numbered in the order found, QR text reported with its survivor).

## Files

| File | What it does |
|---|---|
| `scene_node6.py` | **Latest.** Room type, QR text and survivors. Prints a live status line plus a history that lists only new detections, and publishes it on `/scene/events`. |
| `scene_node5.py` | Same detection as 6, but prints every frame. Use for tuning. |
| `scene_node.py` … `scene_node4.py` | Earlier versions, kept for comparison. |
| `detect_test.py`, `room_test.py` | First tests on still photos. |

## How scene_node6 decides

- **Room:** CLIP (`openai/clip-vit-base-patch32`) scores the whole image against one description
  per room. YOLO-World proposes object boxes, and CLIP checks each crop for key objects (for
  example a toy shopping trolley means `room_market`). Blurry frames are skipped. Scores build up
  over time, and a room is shown only after 2 frames in a row agree.
- **Survivors:** YOLO finds people. CLIP then decides whether each one is a printed poster
  (a survivor) or a real person outside the maze (ignored).
- **QR codes:** read 15 times a second in their own thread. A code that can't be read is zoomed
  3x and retried. A code read within 5 s of a survivor is paired with it, and the same code seen
  again marks a repeat sighting of that survivor.

## Run against a bag

Use three terminals:

```bash
python3 tools/scene_tests/scene_node6.py            # add --verbose for per-frame details
ros2 bag play <bag> --loop
ros2 run rqt_image_view rqt_image_view /scene/debug_image
```

Inputs are `/camera/color/image_raw/compressed` and, optionally, `/camera/depth/image_raw` (used
to spot close-ups). The weights (`yolov8n.pt`, `yolov8s-worldv2.pt`) and the CLIP model
download on the first run. Versions 1–4 look for the weights in the current folder, so run
those from this folder.

## Tested on

- **Phone video of the market corner (44 s):** market found, no false rooms, both QR codes
  (`I`, `J`) read, and posters told apart from real people.
- **Lab rosbags `scenetest` and `samplelayout_inside`:** the survivor poster and QR `I` were
  found. Some problems remain:
  - Some real office people are taken for survivors.
  - A shelf in the office is read as `room_medical`.
  - Small QR codes are often missed.

  The thresholds were tuned on phone video, and the robot camera needs its own values:
  `BLUR_MIN` about 150, `PAPER_MIN` about 0.7. That's the next step.
