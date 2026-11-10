# Grid course sim rounds (no curtains)

Courses from `ros2 run lite3_gazebo_sim grid_course --seed N`: 3 x 5 cells of 1.2 m side by side,
troughs / triangles / blocks (measured 10-16 cm, no empty slots) / stairs, explore + exit with the
real Nav2 stack. Two runs at a time in the cloud container (4 cores). Scored by `practice`.

| Round | Code | Seeds | Passed | What went wrong | Change for the next round |
|---|---|---|---|---|---|
| 1 | PR #12 head | 1, 2 | 0/2 | 1: the first frontier was across the troughs right beside the start cell; Nav2 drove on before the camera had seen them (fall 10 cm in flat gait). 2: stairs fine, then the troughs after a corner: the 1.1 m pre-stage pose put the tail in the wall of the corner cell and square-up waited for a track it never saw again (3 x 3 tries, then the blocks loop to the timeout). | Full look-around before the first goal; face the first 0.8 m of the plan before each frontier goal; nav_standoff / gateway_standoff 1.1 -> 0.85 m. |
| 2 | ffb3c7a | 1, 2 | 0/2 | Both now get past the start: 1 crossed troughs and blocks, 2 crossed stairs, troughs and blocks. 1: fell on a 16 cm block edge in H-Step (sim limit 16 cm). 2: a false 15 cm "stairs" at the foot of the outer wall; square-up waited 3 x 25 s twice for a track it never saw again, then the run hit the 1100 s harness timeout (explore allows 1500 s). Troughs still labelled course_step / stairs some of the time. | Square-up gives up after 8 s if the track is never seen from the pre-stage pose; sim blocks 10-15 cm (measured ~14); harness timeout 1800 s. |
| 3 | (uncommitted) | 2, 3 | 0/2 | 2: stairs and troughs crossed, then a frontier goal (1.9, 4.2) lay on the unseen blocks cell; the dog walked onto it in the flat gait (10 cm edge). 3: blocks right after the start cell stayed `unknown` (step 0.15, no holes: the sim blocks had no empty slots, which is what tells blocks apart in the real bags); the 1.6 m inspect spot was inside a wall, so explore ended after 105 s with nothing found. | Frontier goals stop when a not-yet-crossed track (any type, even unconfirmed) is within 0.9 m ahead; inspect spot falls back to 1.2 / 0.9 m; sim blocks get 30 % empty slots again (front row whole), matching the bags. |
| 4 | 85dcf92 | 2, 3 | 0/2 | 3: the blocks after the start are now classified and crossed in H-Step, but the next frontier (in the corner cell beside the triangles) had no Nav2 plan and explore ended after 148 s. 2: stairs and troughs crossed; the blocks seen side-on put their entry 0.6 m out, so the line-up spot was outside the arena and Nav2 tried it 3 x 120 s per crossing; another 5 cm deep wall-foot "stairs" ate the rest of the 1800 s. | Look round after every crossing; a frontier with no plan tries spots 0.3 / 0.6 m nearer; a gateway whose line-up spot is not free SLAM floor waits for a better view; stairs need 10 cm depth; Nav2 pre-stage timeout 120 -> 60 s. |
| 5 | e0a5fb0 | 2, 3 | 0/2 | 2: stairs, troughs and blocks all crossed (3 of 4); the 1.1 m triangles cell stayed `unknown`: the type wanted a face at least 1.2 m wide (the old 1.6 m box). 3: blocks crossed, then the triangles face was never seen square-on: wall looks only tried 1.2-2.3 m back, which doesn't fit in a 1.2 m cell. | Triangles face_width from 0.9 m; wall looks also try 0.9 m back, blocked-space looks 1.0 m. |
| 6 | 2b398f4 | 2, 3 | 0/2 | 2: Nav2 not active within 90 s on a cold start with two sims at once (harness, not the code). 3: the blocks beside the start stayed `unknown` this time; the inspect spot was picked at (-0.4, 0.7), outside the arena (unknown space passed the costmap check), so it never got a better look. | Inspect spot must be free SLAM floor (1.6 / 1.2 / 0.9 / 0.7 m), else turn to face it where the dog stands and look 2.5 s; Nav2 wait 180 s. |
| 7 | 233fb3f | 2, 3 | 0/2 | 3: blocks crossed and the triangles now classified, but from the pre-stage pose 0.85 m in front the detector gave no detection at all, so square-up gave up (2 x 3 tries). 2: stairs, troughs and blocks crossed again; the triangles beside the last corner cell were never seen square-on: the frontier goal on them timed out and the dog moved on. 2 wall touches. | Square-up on a confirmed track that isn't in view lines up on where it was last seen (SLAM is paused); after a frontier goal stops short, face the frontier and look 2 s. |
| 8 | fb1da39 | 2, 3 | 0/2 | 2: 3 of 4 again; a 6 cm deep wall-foot "unknown" at the left wall drew an inspection and stopped a frontier goal, and the triangles were never detected even from 0.4 m. 3: blocks crossed; the triangles were not detected at all this time. The sim triangles cell is a ramp half and a 20 cm ledge half, so in a 1.1 m cell the ramp entry is ~0.5 m wide, right at min_entry_width 0.50: found only now and then. | min_entry_width 0.45 (dog 0.37 m); unknown tracks under 10 cm deep are ignored by inspections and the frontier guard. |
| 9 | 68132e3 | 2, 3 | 0/2 | 2: the triangles are now classified (terrain_triangles, step 12-13 cm), but the line-up spot was tight against the wall of the corner cell before them: Nav2 couldn't get there, and each retry moved the spot 30 cm further back into the wall (2 x 400 s). 3: the blocks beside the start stayed `unknown` after the inspection and explore ended: an unknown is never crossed. | Nav2 retries line up 15 cm nearer (0.85 / 0.70 / 0.55 m), and square-up and approach use the distance Nav2 reached; an inspected unknown at least 40 cm deep with a gait for its step height (unknown_obstacles_by_step) is crossed as a last resort. |
| 10 | 658845a | 2, 3 | 0/2 | 3: the blocks stayed `unknown` again, and this time the last-resort crossing took them in H-Step from the right spot. Then Nav2 made no progress in the 1.2 m column beside the triangles (three 40-45 s timeouts) and 2 wall touches. 2: stairs, troughs and blocks crossed, then the dog didn't get to the triangles' line-up spot in the corner cell. | Open, see below. |

## Where it stands after 10 rounds

Per obstacle: the stairs, troughs and blocks are now crossed reliably from the right spot in the
right gait (seed 2 three runs in a row, the blocks on seed 3 twice). No falls since round 3. The
course itself is not finished yet: every failure in rounds 7-10 is the dog not getting to, or
lining up in front of, the last cell after a corner.

Open, in order:
1. **Nav2 in 1.2 m cells.** Corner cells and 1.2 m corridors give many 40-45 s "no progress"
   timeouts. The costmaps inflate 0.40 m round a 0.66 x 0.40 m footprint, which leaves almost
   nothing free in a 1.2 m cell. Next: try inflation 0.25-0.30, a footprint check on the line-up
   spot, and an in-place turn before Nav2 when the goal is behind the dog.
2. **Triangles from close up.** In a 1.1 m cell the ramp half is ~0.5 m wide. The detector
   now finds it (min_entry_width 0.45), but not from every pose.
3. **Troughs are labelled course_step / stairs** at times by the scorer's matching (crossed in the
   right gait, so harmless here).
4. The cloud sim runs two at a time on 4 cores ("Control loop missed", Nav2 cold-start flakes).

# Tight grid courses (2026-11-10, second set of 10 rounds)

caven asked for less turning on the spot (a misstep on uneven terrain can tip the dog) and for
courses where uneven terrain runs back to back. Changes before round 1: no 360 deg look-around
before driving (`explore_look_around` false, the dog only turns as far as the next goal needs);
10 made-up terrain cells in `lite3_crossing_sim/terrain_cells.py` (gravel, stones, ramp, hurdles,
logs, washboard, tilted board, checker, platform, rubble, all <= 11 cm so General gait walks
them); `grid_course --tight` (4 x 5 cells, 7 terrain cells in runs of up to 3 back to back);
crossing_manager crosses a deep track as one multi-cell crossing in H-Step and carries on over a
next cell that starts right where the last one ends ("chain"). fake_lite3 reports how much the
dog turned in total and while a foot was on terrain.

| Round | Code | Seeds | Passed | What went wrong | Change for the next round |
|---|---|---|---|---|---|
| 1 | 401146b | 1, 2 | 0/2 | 2: gravel crossed, then the chain over the next cell stalled against a wall, backed out 1.3 m over the cells and switched to the flat gait while still on one; the next Nav2 try fell off a 4 cm edge. 1: stairs crossed, then each shallow terrain track took 3 attempts x 3 Nav2 tries (over the mission's 400 s); during one, Nav2 drove the flat gait into a 10 cm edge after its recovery had wiped the global costmap. | Flat gait only once the dog is off every track; a stalled chain stays put (the cell it came for is crossed); chain capped at a wall on the map; one goal stops retrying after 360 s; Nav2 BT without the Spin recovery and without wiping the global costmap. |
| 2 | 5c39a9a | 1, 2 | 0/2 | 1: stairs and troughs crossed (approach spots within 4 cm), then explore ended at 208 s right beside the next cell (a tilted board): the dog never faced it, and the frontiers behind had no plan. 2: gravel+logs and a stones+hurdles run crossed in one go each, but the chain stopped on the third cell of the run (a ramp the detector had not typed), the dog went to the flat gait and fell off its 6 cm far edge. | Between crossings the dog walks in General gait on tight courses (`walk_gait: rug_general`, mission step `gait: rug_general`): Nav2 can drive onto cells the detector hasn't typed, General takes 12 cm, flat only 4 cm. A frontier with no plan and no spot to look from is faced from where the dog stands. Scorer only records the gait switched to after the approach. |
| 3 | 3c68ff1 | 1, 2 | 0/2 | No falls, no collisions. 1: stairs and troughs crossed, 2: gravel+logs and stones+hurdles+ramp crossed, then both explores ended with "no plan" to anything: the global costmap had lethal ghosts in open floor next to the cells (drawn from the tilted clouds while the dog was on them), boxing the dog into the cell it had just reached. | Clear both Nav2 costmaps after every crossing (the clear service was never configured before), and clear the global costmap before explore's "looking again" retry. |
| 4 | c327334 | 1, 2 | 0/2 | No falls. Both explores still ended next to a cell they never faced. Check on its own: each of the 10 new cells in a corridor, seen head-on from 1.2 m: all 10 detected (`terrain_cell`) and crossed in General, approach spots within 7 cm (rubble 15 cm sideways). So detection is fine; the dog just never looks at the next cell: in a tight cell the "look at it from" spot is 20 cm away or deep in the inflation, Nav2 times out turning there, and walls with no free spot to look from were skipped. | Look spots within 0.5 m, or ones Nav2 fails to reach, become a turn on the spot towards the target (only as far as needed); a never-faced wall within 2.5 m with no spot is faced from where the dog stands. Scorer knows the new cells' footprints. |
