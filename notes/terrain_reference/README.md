# Terrain reference copies

Read-only copies of the files that decide how the dog crosses each terrain cell, taken from
`main` at commit 42755d1 (Caven's version). They are NOT used by the build: this folder has no
package.xml, so colcon ignores it. The originals under `src/lite3_obstacle_crossing/` are untouched.

| Copy | Original | What it holds |
| --- | --- | --- |
| obstacles.yaml | src/lite3_obstacle_crossing/config/obstacles.yaml | gait codes and the gait + speed per obstacle type (`segments:`) |
| crossing_manager.py | src/lite3_obstacle_crossing/lite3_obstacle_crossing/crossing_manager.py | the crossing state machine: pre-stage, square-up, approach, gait switch, cross |
| names.py | src/lite3_obstacle_crossing/lite3_obstacle_crossing/names.py | thing names and `DETECTED_AS` (which detector types map to which cell) |

If real-dog testing shows a better gait or speed, change the real `obstacles.yaml` in a pull
request for Caven to merge, not these copies.
