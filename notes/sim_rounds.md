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
| 5 | e0ba35f | 1, 2 | 0/2 (first try at two at once starved the CPU: TF extrapolation errors, the dog never left the start; reran one at a time, as from now on) | 2: **mission complete**: gravel+logs, stones+hurdles+ramp, stairs, troughs+rubble all crossed and out through the exit. The scorer failed it on two false curtains: the outer wall and a cell wall seen over a terrain cell's 45 cm side board looked like panels hanging at 36 cm. 1: stairs, troughs, tilted crossed (3 of 7), then a frontier goal stopped 0.6 m short of an `unknown` and explore ended. Batch D seed 4000 saw the same false curtain on a platform cell. | Hanging only if nothing raised is in front of it within 1.2 m on the sensor's line (a curtain hangs in a doorway with clear floor in front). |
| 6 | 156cb01 | 1, 2 | 0/2 (first try crashed: obstacle_detector didn't declare the new parameter; now a test checks every detector parameter is declared) | 1: stairs, troughs, tilted crossed (3 of 7), no false curtains, then explore ran out of goals in the middle of the course. 2: gravel crossed, then explore ended 1 cell later, 1 wall touch. The batch threads (seeds 1000-1009, 4000-4001) show the same main pattern in 7 of 10 runs: explore ends with goals Nav2 has no plan to, because the way on is a cell the detector never typed and Nav2 treats it as a wall; two falls on 15 cm block edges in General gait. | Explore's last resort: walk straight at the nearest unreached goal in H-Step when the SLAM map (walls only) is clear that way, turning only as needed; stops at a typed obstacle ahead so it is crossed the proper way. Tight courses walk in H-Step between crossings (15 cm). |
| 7 | 32af11d | 1, 2 | 0/2 | 2: **every obstacle crossed** (gravel+logs, stones+hurdles+ramp, stairs, troughs+rubble, approach spots within 10 cm), then the exit failed: the gap was 1.3 m ahead but Nav2 had no plan through it. 1: stairs, troughs, tilted crossed, 1 wall touch; then explore ended: the cells left were already free on the SLAM map (the LiDAR sees over them), so no frontier or goal pointed at them and the walk never started. Scorer labels: troughs read as course_step, some cells as stairs (crossed in the right gait anyway). | Walk-through also aims at low things the costmap blocks where the SLAM map is free (untyped cells), walking 0.8 m past them, skipping cells already crossed. Exit: clear the global costmap and replan, then walk straight out through the nearest seen gap. |
| 8 | 0cd2d43 | 2, 1 | 0/2 | **Both crossed every obstacle on the course** (2: 8 cells in 5 crossings; 1: all 7 incl. stairs, the walk-through got it past the cells nothing pointed at), then both failed at the exit. 1: Nav2 found plans out, but MPPI failed every time ("Optimizer fail to compute path"): the dog stood at the far edge of the last cell, inside its inflation. 2: no plan out, and the straight walk to the exit points clipped the wall end of the gap. 2 also walked 2.5 m back over crossed cells to an old goal, and 1 crossed the triangles 4 times from the far side. Batch E seed 5000: General gait fell on 15 cm blocks right behind hurdles (the crossing runs 0.6 m past a cell). | Exit: walk straight out through the nearest side first, then at the exit points. Walk-through skips goals where the dog has already been. Tight courses cross in H-Step too (the run-on past a cell lands on whatever is next), and chains go in H-Step. |
| 9 | 02ac69e | 1, 2, 4004 | 1/3 (2 counts as a pass under the label rule below) | 4004 (batch D: explore used to end at 142 s): **PASS**, all 6 obstacles in H-Step, walked out through the exit. 2: mission complete, all crossed, out through the exit; failed only on a label (troughs read as `course_step`). 1: 4 of 7 crossed, then pinned against a wall (4 collisions) with every walk goal behind it. Batch threads: 6002, 5003 also mission complete (label-only fails); 6000/6003: the pre-stage spot of a cell unreachable for Nav2, cell dropped, course stuck behind it; 5002/3001: the straight walks "stalled at 0.00": the sim dog, once touching a side board, refused every move, even away from it. | Crossing manager drives to the pre-stage spot itself when Nav2 can't and the line is clear (up to 2.5 m). Sim: a move that gets out of a touch is allowed. Scorer: on H-Step courses a wrong label is a note, not a failure (it doesn't change the gait). Mixed course set added (sizes up to 5 x 6 cells, objectives). |
| 10 | 119f324 -> 41a853a | mixed 4 (5x6), 18, 26 + workers | see below | 5x6 course stopped at 97 s: the 0.85 m line-up spot was in the wall of a 1.0 m cell entered round a corner | see the mixed-course section |

# Mixed courses (2026-11-10, 30 seeds over 6 workers, then reruns)

`grid_course --mixed --seed N`: 3x4 (1.2 m cells) up to 5x6 (1.0 m cells, 30 cells), unique /
repeated / mixed terrain, exactly one stairs, QR codes and survivor scenes on walls (the scorer
wants each faced from within 2 m, inside 35 deg of the heading). One sim at a time per box.

First pass (seeds 0-29, mostly 119f324): 3 PASS (2, 15, 25), 14/30 finished the mission, 1 fall
(seed 18, 33 deg roll turning half on a cell). Main failures: explore stopped early on 5x5/5x6
(line-up spot in the wall), left through the side past the exit corner, missed wall objectives,
turning on cells.

| Fix | Commit | Seeds |
|---|---|---|
| Line-up distance fitted to the wall behind (down to 0.55 m); such a cell stays a last-resort target | 5baadf0 | 4, 8, 14, 28 |
| No turn over 30 deg while on a tracked cell; walk off its end first | 4140bd9 | 4 |
| Bounds.outward: the side a point is furthest past; objectives only in cells reachable without stepping off a cell | 4140bd9 | 5, 17, 19, 26 |
| Same turn guard when the body is raised > 4 cm or leans > 6 deg on a cell nobody tracked | 08a31a4 | 18, 14 |
| SLAM laser slice from 0.30 m (was 0.20): the triangles' ridge drew a wall across a run of cells | 08b5119 | 0, 18 |
| Exit from where the plan crosses the outline; walls scanned in 0.6 m pieces | 41a853a | 27, 28, 16, 30 |

After the fixes (08a31a4 and later, reruns plus fresh seeds 30-43): most courses finish the
mission with no falls; what is left is mostly a missed wall objective, a 0.2-0.3 m long approach
spot on logs/hurdles (the first log is taken as the entry), an occasional wall touch, and a few
5x5 courses where every goal left is 0.4-0.65 m from a wall. Mixed course 4 (5x6) on 41a853a:
every cell type crossed, 29/30 cells, out through the exit in 791 s
(/mnt/project-files/sim_previews/mixed/mixed4_5x6.mp4; record_run.py does not log views, so its
objective count reads 0). Full report: https://claude.ai/artifact/NVkH3o29TCtEcEEtFMMbDx

## Five-minute challenge courses (2026-11-10)

`challenge_course --seed N`: 5x6 cells of 1.0 m, about 20 obstacles (terrain cells, one stairs,
one curtain with its top bar at 0.90 m), every other cell a 10 cm wooden platform, the cells
before and after the stairs and the curtain cell flat, 3 QR codes + 3 survivor scenes, 5 minutes.
Scored with the booklet points (TBC: survivor 10, QR 5, terrain 5, stairs 20, curtain 10,
collision -10). A run passes on the must-dos: stairs, curtain, out through the exit in 300 s, no
fall. A QR code or scene counts only after a 3 s held view (decode on the dog / VLM photo).
Protocol (caven): the same 10 seeds each round over 5 sims, 20 fresh seeds every 3-4 rounds.

| Round | Commit | Seeds | Pass | Out | Falls | Avg points | Main fix after it |
|---|---|---|---|---|---|---|---|
| 1 | dfad1e1 | 0-9 | 0/10 | 0/10 | 1 (8) | 12 | A* route on the SLAM map when Nav2 has none (terrain cells block its costmap), curtain not next to the start |
| 2 | 17f918f | 0-9 | 0/10 | 0/10 | 0 | 20 | a stall in the last 35 cm of a cell counts as crossed (3 runs waited out the clock for a person), 90 s cap per crossing, look round instead of ending explore with no exit seen |
| 3 | d9f63ef | 0-9 | 0/10 | 0/10 | 0 | 6 | map edge counts as a frontier (explore ended with cells unseen), route legs ≤1.2 m and checked against the map (one run: 12 wall hits, -105), exit sooner, curtain cloth raised to 55 cm (it merged with the side boards) |
| 4 | dbcb088 | 0-9 | 0/10 | 0/10 | 0 | 2 | first curtain crossed (seed 9), stairs in 2 runs; but 26 wall hits in all. Fixes: walks that never get going stop after 2.5 s and that direction is skipped, terrain stalls under the clock carry on instead of waiting for a person, a timed-out crossing isn't retried, the exit route must leave through a seen gap (3 runs headed for open floor past a side wall), turn off a stuck cell in 30 deg steps on the way out |
| 5 | a90257f | 0-9 | 0/10 | 0/10 | 0 | -11 | 41 wall hits: the dog pinned 2 cm off the top wall at the end of a column (half the runs, and 5 of 20 fresh seeds), unable to turn. Fixes: refuse a cell with the wall at its far edge, back off before turning, don't walk while facing the wrong way, look round in 30 deg steps from a cell instead of ending explore (local seed 3: -80 to 60). Fresh-seed check (200-219, dbcb088): 0/20, 3 falls, all curtain crossings in flat_slow stepping onto the next cell: on terrain courses the curtain is now crossed in the walk gait (seed 210 local: no fall, curtain crossed) |
| 6 | 7a9a197 | 0-9 | 0/10 | 1/10 | 0 | 20 | first exit (seed 0, 227 s); wall hits 41 -> 10. Fixes: a 'wall' at the far edge that is really the curtain cloth no longer blocks a crossing (seed 1 refused its first cell), side-step out of a corner with no room behind, 60 s cap per crossing on the clock (seed 9 lost 2 x 90 s). Still: the real exit is rarely seen (coverage 5-10 of 30 cells) |
| 7 | 9d72213 | 0-9 | 0/10 | 1/10 | 0 | 16 | seed 0 out again; 16 wall hits, mostly two corner runs. Fixes: an exit route whose leave point is half seen free with no wall there is tried after the fully seen ones (seeds 8, 9 rejected every route out at the top), stepping off a cell needs room for the nose (a cornered dog walked back into the wall after each back-off) |
| 8 | 7d200f0 | 0-9 | 0/10 | 0/10 | 0 | 20 | 8 wall hits (corner runs fixed); seed 3 crossed the stairs for the first time. Fixes: the far-edge wall refusal only for untyped tracks (seed 1 refused its first cell: the 'wall' was the curtain), forced turns on cells capped at 360 deg a run and one look-round per cell (two runs turned 850-950 deg on terrain), a 'stairs' stall with the body level carries on under the clock (seed 9: a platform read as stairs) |
| 9 | 3a28ce0 | 0-9 | 0/10 | 0/10 | 0 | 28 | best average yet, 5 wall hits; no run reaches the exit gap in time (coverage 6-9 of 30). Fresh check 220-239 (7d200f0): 0/20, 0 falls, 0 out, avg 23, stairs 7/20, curtain 5/20. Fixes: a wall right at the leave point is what rules an exit gap out (not its edges 0.3 m off), routes skip tracks explore already gave up on (seed 3 retried the stairs it timed out on) |
| 10 | 1ade0b1 | 0-9 | 0/10 | 0/10 | 0 | 17 | end of the 5x6 set. 10 rounds: 0 passes, 2 exits (seed 0, rounds 6-7), falls 1 -> 0 since round 5, wall hits 41 -> 10. What still stops a pass: coverage 5-9 of 30 cells in 300 s (crossings ~40 s each plus 60 s timeouts), the exit gap is rarely seen, and detector labels (checker/blocks/ramps read as stairs or curtain every round) |

Before round 1: terrain cells flush with the platforms were invisible (the floor estimate took the
next cell's ledge, 10 cm up, as the floor), fixed in e750aba; unknown tracks (wall feet) froze
turns in corner cells, fixed in dfad1e1.


### 3 m x 6 m maze (3x6 cells, ~12 obstacles, seeds 100-109)

| Round | Commit | Seeds | Pass | Out | Falls | Avg points | Main fix after it |
|---|---|---|---|---|---|---|---|
| 11 | aeb8402 | 100-109 | 0/10 | 1/10 | 0 | 26 | seed 106 out (through a gap 67% seen free); stairs in 3 runs. Explore ended at 122-178 s in 4 runs with a cell just ahead never crossed: now a last-resort crossing of the nearest typed track first. An exit leg stopped 8 times in front of a track it met side-on: now it crosses that track once, then gives the route up |
| 12 | 77935ab | 100-109 | **1/10** | 2/10 | 0 | 31 | first pass (seed 100: stairs, curtain, out in 230 s, 70 points); stairs in 6 runs. Curtain missed in 8: right after a terrain cell the dog stops ~0.6 m from it, where the camera (20 deg down) sees nothing above ~45 cm and the cloth starts at 45 cm, so it stays a wall on the map (seed 104 checked locally; a lower cloth in the sim didn't get it detected either). Fix: when looking at a never-faced wall from where it stands, step back to ~1 m first |
| 13 | 2070d08 | 100-109 | 0/10 | - | 0 | ~33 | mislabels (stairs as course_step, a phantom step in the exit gap) blocked the way out; curtain sightings dropped before confirmed: now kept 60 s, 3 to confirm, a look square on at a tentative one, at most 3 look-turns per spot |
| 14 | d626727 | 100-109 | 0/10 | 0/10 | 0 | 22 | best 85 (seed 100); curtain crossed 3 times. Three seeds stopped ~0.5 m before a curtain never seen: the sim LiDAR was upright (real one 15 deg down) and never saw the floor under the cloth. Sim mounts now from the robot's /tf_static; LiDAR hanging panels typed and kept in camera view |
| 15 | ced29e4 | 100-109 | **1/10** | 1/10 | 0 | 18 | not directly comparable with 11-14 (sensor mounts). Line-up in tight cells timed out (seed 104 stuck in the start cell all run): in line from 0.15 m, spot behind pulled in to fit, must-do bonus off while a track is in the way |
| 16 | e60f123 | 100-109 | **2/10** | 2/10 | 0 | 31 | passes: 100, 104; curtain crossed in 6. Runs still lost to 30-60 s crossing timeouts in tight cells and to stairs labelled course_step. Exit only counts once 0.35 m out; scorer now credits a curtain walked through and an exit gap passed (seed 105 went out, then walked along the side) |
| 17 | e4e5446 | 100-109 | **2/10** | 2/10 | 0 | ~22 | passes: 102, 109 (100 failed this time: 4 wall hits, extra stairs tracks). The curtain was tried first from the start with a cell in between (Nav2 can't get there): must-do bonus now off while anything raised is in the way. A dog 0.1 m from the curtain never saw it: now steps back to look. A guessed exit reserve stopped exploring at 158 s left: the time check now needs a planned exit. Two first runs never moved (sim start hiccup) |
| 18 | d0a744e | 100-109 | 1/10 | 1/10 | 0 | ~27 | pass: 101 (first time). Curtain crossed in 9 of 10 (was 3-6). Stairs only in 4: often labelled course_step or troughs/triangles labelled stairs. Out of the arena the 10 cm lower lab floor counted as a raised cell (fixed); frontier goals now time out by distance on the clock |
| 19 | a9fb9e9 | 100-109 | **3/10** | 3/10 | 1 | 38 | best maze round: passes 100, 101, 102; curtain crossed in 10/10, stairs in 6. One fall (seed 109): square-up switched to a re-detected track 0.75 m to the side and walked off an edge, now refused. Exit decided too late in 3 runs (8-24 s left): exit now 30 s earlier. No second try at a curtain once one is crossed |

Maze summary (rounds 11-19, seeds 100-109): passes per round 0, 1, 0, 0, 1, 2, 2, 1, 3; falls 0 until round 19 (1). The curtain went from ~1 crossing per round to 10/10 once the LiDAR typed it from close range (round 15 on, with the real sensor mounts). The stairs are the weak must-do now (labelled course_step, or other cells labelled stairs). Rounds from 20 use the corrected course rule (terrain in turn cells too, caven 2026-11-11) on 4x5 with 14 obstacles: not comparable with the maze rounds.

### 4 m x 5 m grid (4x5 cells, 14 obstacles incl. stairs and curtain, terrain in turns too, seeds 300-309)

| Round | Commit | Seeds | Pass | Out | Falls | Avg points | Main fix after it |
|---|---|---|---|---|---|---|---|
| 20 | 1fd0caf | 300-309 | 0/10 | 0/10 | 0 | 0 | 1-3 of 14 crossed per run. Five runs stuck on a terrain cell in a 90 deg turn (crossed into the wall, then refused to turn on terrain, "walk stalled" every 5 s); seed 309 never left the start (the first cell is round a corner and Nav2 can't line up in a 1 m cell). Now: a crossing whose far edge meets a wall stops mid-cell and the dog turns there in 30 deg steps; in line but side-on, it turns on the spot instead of Nav2. Open: cells after the turn not typed from on top of a terrain cell (309: triangles left as a wall line), exits with "0 ways out", curtain crossings timing out |
| 21 | 9ae5244 | 300-309 | 0/10 | 0/10 | 0 | ~7 | Turning mid-cell worked (no falls) but led nowhere: the sim's terrain cells kept both 45 cm side walls (triangles 60 cm) in turn cells, so the way on was walled off and rounds 20-21 were mostly impassable. Sim fixed in d48d059 (open_sides per cell). Also: a square-up right after a turn cell held a 0.22 m lateral error until it timed out (seed 309, local) |
| 22 | d48d059 | 300-309 | 0/10 | 1/10 | 1 | ~8 | First round on passable turn cells: seed 300 got out in 213 s (stairs missed), seed 302 left the start column. Most time lost to crossings whose line-up spot lay in the next cell ("not free floor", then 60 s timeouts); fall on 309 turning on an uncrossed triangles cell. Also found: route_walk crashed the mission node when a leg stalled at a typed track (latent since round 11). Fixed in 4e5d6ce/761b519: crash, nearer line-up spots, no blind back-up over 0.35 m |

Maze fresh-seed check (F, seeds 120-139, e4e5446): 2/20 passes (133, 139), 4/20 out, 0 falls, curtain 18/20, stairs 11/20, avg 40 points. Main losses: stairs never crossed (9, four of them a terrain cell taken for stairs) and out of time after stairs and curtain (9).
| 23 | 761b519 | 300-309 | **2/10** | 2/10 | 1 | ~22 | first 4x5 passes: 305 (288 s), 306 (216 s); 302 best yet (55 points). No mission crashes. Fall again on 309 (walked straight onto uncrossed triangles). Exits: "0 ways out through a seen gap", then "exploring again" handed straight back to the exit on the time reserve (no-op, 3-4 times per run). Now re-explore runs until a new way out is seen or 20 s are left |
