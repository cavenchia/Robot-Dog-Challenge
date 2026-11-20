# The CURTAIN functions

Owner: caven (navigation, exploration and curtains). Added 2026-11-13.

To the LiDAR, a curtain is a wall with a gap under it. On the real dog (2026-11-13) something
that was not a curtain was taken for one, and pushing into a real wall wastes the run's time.
So before pushing through, the dog now checks with the camera. Both functions are in
[`src/lite3_obstacle_crossing/lite3_obstacle_crossing/curtain.py`](../src/lite3_obstacle_crossing/lite3_obstacle_crossing/curtain.py):

- `CURTAIN_CHECK(view)` asks: **is this really a curtain?** It returns `True` (cross it),
  `False` (not a curtain: give it up and explore on) or `None` (can't tell: the LiDAR verdict
  stands, so it crosses).
- `CURTAIN(run)` does **the crossing itself**, with the same contract as STAIRS
  ([STAIRS_FUNCTION.md](STAIRS_FUNCTION.md#the-contract)).

This is separate from SCENE (Agnes's). SCENE is fire-and-forget: the dog walks on while the VLM
answers. The curtain check is a blocking decision, because the dog has to know before it
pushes.

## Where it sits

```
mission_runner  (LiDAR sees a curtain track, explore picks it)
  └─ /cross_obstacle ─> crossing_manager.attempt()
        1. Nav2 to the line-up spot in front of the curtain
        2. square-up on the curtain track, dog stands still
        2b. CURTAIN_CHECK(view)   <── once per curtain spot (answers are remembered)
            False → result "not a curtain: did not give way": the mission drops that track
        3. walk in to the crossing start
        4. CURTAIN(run)           <── the crossing (default: the obstacles.yaml plan)
        5. stand, flat gait, SLAM back on
```

## The default check

`crossing_manager` parameter `curtain_check`:

| Value | What the check does |
|---|---|
| `vlm` (default, the dog) | Takes the latest camera image (`curtain_image_topic`, default `/camera/color/image_raw`) and asks the course VLM gateway a yes/no question (`curtain.PROMPT`). It blocks for up to `vlm_timeout` (8 s), usually 3-8 s. No image, no answer, or no clear yes/no → `None`, so the dog crosses on the LiDAR verdict. |
| `sim` (Gazebo and the kinematic sim) | The sim has no camera picture, so it answers from the scenario's real curtains (`curtain_truth` = the scenario yaml). It stands still `curtain_check_time` s (5 s in Gazebo) and is wrong `curtain_check_error` (5 %) of the time, the same spots each run. |
| `off` | No check: the LiDAR verdict, as before. |

`view` gives `image()`, `ask_vlm(prompt)`, `distance()` (to the curtain line), `entry()`,
`robot_pose()`, `mode()`, `hold(s)`, `log`, and in the sim `truth()`.

**The VLM client (checked against the gateway 2026-11-20).**
[`vlm.py`](../src/lite3_obstacle_crossing/lite3_obstacle_crossing/vlm.py) posts multipart
`group_id`, `prompt` and `image` (JPEG, shrunk to fit 1024x768) to `vlm_url`
(`http://192.168.10.141:8000/analyze`) and reads `result` from the JSON reply (the gateway's
OpenAPI lists only `/health` and `/analyze`; `/query` is a 404). A 429 `group_busy` (another query
of the group running) is retried until `vlm_timeout`.
`vlm_group` is `group14_a141` (plain `group14` gets 422 invalid_group). On the 2026-11-20 curtain bag frames it said yes at the line-up spot in all 4 takes and no to an
OSB wall and the stairs (notes/rosbags.md). Test it on the laptop on RI_network with a saved photo:

```bash
python3 -c "from lite3_obstacle_crossing import vlm, curtain; \
  print(vlm.ask('http://192.168.10.141:8000/analyze', 'group14_a141', curtain.PROMPT, \
                jpeg=open('curtain.jpg','rb').read()))"
```

`vlm.py` keeps one query at a time (the gateway's limit) and can be shared with SCENE.

## Testing

1. **Unit tests:** `python3 -m pytest src/lite3_obstacle_crossing/test/test_curtain.py`. These
   cover the sim stand-in, the yes/no parsing, and a round trip to a local fake gateway.
2. **Gazebo:** the practice runs use `curtain_check: sim`. Look for `CURTAIN_CHECK (sim):` and
   `CURTAIN_CHECK: curtain N confirmed` in the log. A false curtain track (the tilted cell has
   been one) now ends in `not a curtain` after 5 s, instead of a failed push.
3. **On the dog:** stop it 1-1.5 m in front of the curtain and in front of a plain wall
   section, and check that the answers come back as yes and no. Then do a full crossing.

## Changing it

Ideas: two images (left and right of the gap), a stricter prompt with JSON
(`{"answer": "yes", "confidence": 0.8}`, which `vlm.yes_no` already reads), or a local
detector instead of the VLM to save the 3-8 s.
