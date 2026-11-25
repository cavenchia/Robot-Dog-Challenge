# Confirmed rules (caven)

The mission's behaviour as caven (team captain) has confirmed it. **Any review or critique of the
code checks it against this sheet**: a code path that breaks a rule here is a finding, and a
rule here wins over a code comment, a sim-tuned patch or an old memory. Section E lists
assumptions caven has removed: code that brings one back is a finding too.

Keep this sheet current: add a rule when caven confirms one, with the date, and move a rule to E
when caven drops it. Rules only proposed and not yet confirmed go in F, not above.

Last updated 2026-11-22.

## A. Mission order and time

1. Order: curtain first, then the stairs, then the exit (final cell), with room scans along the
   way. The planner owns this order (`curtain_policy: first`). (14, 15, 21 Nov)
2. Runs default to explore mode `plan`, curtain policy `first`, extras `simple` on the real dog,
   without extra launch arguments. (21 Nov)
3. Time-short endgame (time left < walk out + 30 s): exit seen and stairs crossed → exit; exit
   and stairs seen with > 45 s left → stairs; ≤ 45 s left or stairs unseen → exit; stairs seen
   and no exit → cross the stairs; nothing seen → explore. The 45 s cut is confirmed. (12, 14 Nov)
   "Exit seen" = a way out through a gap whose floor the LiDAR has seen (the exit step's own
   test). Ways out open only where no wall was seen don't count, nor set the reserve when a
   seen one exists; with none, explore on, out whatever under 20 s. (22 Nov, sim t1 619/603)
4. No exit gap seen and stairs never seen → keep exploring, whatever the time. Don't head for
   the exit with no exit gap seen and the stairs unseen. (12 Nov)
5. Time limit 300 s from pressing g in teleop_override (`wait_for_start: true`). (14 Nov)
6. Exit reserve = max(walk to the nearest seen exit ÷ walk-out speed, cells on that walk × 8 s)
   + 20 s (0 while no exit is seen). The walk-out speed follows the walking speed
   (`walk_speed` × 0.5); 8 s is the planner's visited-cell cost (centre to centre, a turn per
   cell). `exit_by_cells`, on by default; measure the real dog's s per cell next week. (21, 22 Nov)
7. Spare time for a scan: time left > reserve + 30 s × (stairs and curtain still to do). (21 Nov)
8. Stairs and curtain done and the exit reached (walked out through the exit gap): stop in the
   final cell. No walking back in for room scans still to do, whatever the time left
   (`LITE3_SCAN_BACK_IN`, now off by default). (25 Nov, caven card: all 4 trial-2 sim runs
   that went back in lost ~100 s finding the exit again)
   The final cell on the real course is one more cell OUTSIDE the 3x5 maze, past the exit gap
   (caven 25 Nov): after the stop just inside the gap, the dog walks on through it to that
   cell's middle (`final_outside: true` on the exit step in mission_auto.yaml, or
   `LITE3_FINAL_OUTSIDE=true`; off in the sims until their courses have that cell).

## B. Exploration and backtracking

1. Be decisive: one target at a time, kept until reached or failed. No glimpse chasing. (12, 15 Nov)
2. Depth-first by cells: remember visited cells and tried junction branches. At a dead end,
   backtrack at once to the last junction with an untried branch, even back through the
   curtain. Never return to a proven dead end. (12, 14 Nov)
3. A curtain that leads back into explored area: cross, turn 180°, cross again, carry on. (14 Nov)
4. At a junction the pull is toward the cell further from the start by straight-line
   distance, not by rows. (21 Nov)
5. Backtracking is bad by default. Cut confusion time with these (21 Nov):
   - one 30 s look budget for stairs/unknown leads past the curtain, nearest lead first, then
     walk unvisited cells (no per-lead look counts);
   - no expiring blacklists: a cell blocked from one side stays blocked from that side, and is
     retried only from a different neighbouring cell (no "try the blocked cells again");
   - one curtain line-up rule: square up from the cell on its axis; if that cell isn't reached
     in one go, cross from where the dog stands;
   - prefer straight ahead: a route that starts straight on wins a near tie over a turn;
   - one `DECISION` log line per decision, so the time each rule costs can be measured.
6. Mission logic stays a Python state machine (with a priority list per cell). No RL, no
   behaviour tree rewrite. (14 Nov, 21 Nov)
7. Stand still ~2 s on first entering each floor cell, so the LiDAR can see the junction and any
   room opening (`cell_stop_s`, on by default since the sim A/B). (21 Nov)
8. Don't spin for the sake of it. The LiDAR sees openness; the camera only turns toward a
   specific LiDAR candidate or a wall with a camera job. (15 Nov)
9. Planner cell costs are walking time: a new cell ~10 s (with its cell stop), a visited cell
   the same minus the stop, a terrain cell ~15 s (settle, walk, settle). Params `cell_new_s`,
   `terrain_cell_s`. (22 Nov)
10. Drive cell centre to centre, one cell per step, turning only in a cell's middle (90°
    legs, no corner cutting, also when backtracking). `cell_centres`, on by default; an A/B
    that shows it losing goes to caven before it is turned off. (22 Nov)

## C. Obstacles and safety

1. Height changes: pause on flat before, cross in one committed move, pause after. Never stop
   straddling an edge. (21 Nov, flip lesson)
   Exception: a plain-floor plan step whose nose pitches up 8 deg+ in its first 0.6 m stops,
   then one straight step back at 0.20 m/s (as far as it came + 5 cm, 0.65 m at most, map
   checked behind). `LITE3_STEP_BACK_PITCH=0` turns it off. (25 Nov, caven card "Yes, stop and
   step back"; window 0.3 -> 0.6 m, caven card "Yes, first 0.6 m")
   Hind legs caught in a gap (leaning 10-18 deg, nose up 5+ deg, rolled under 12, the map clear
   0.5 m past the nose, no measured step edge within 0.3 m past it): one slow 0.30 m walk on at
   0.20 m/s in the box gait, once per spot. `LITE3_GAP_WALK_ON=false` turns it off. (25 Nov,
   caven card "Yes, one slow 0.30 m walk on", real troughs run 2)
   A Nav2 leg from plain floor (not raised, no tracked tile under the dog) whose nose pitches
   up 5 deg+ stops and does the same step back, and that goal ends (instead of the settle and
   0.4 m walk on). `LITE3_NAV_STEP_BACK_PITCH=0` turns it off. (25 Nov, caven card "Yes, stop
   and step back", D tr464 t2)
   No crossing onto a terrain tile (stairs and curtain excepted) whose cell, or the unvisited
   cell just past it, has walls seen on its other three sides: a tile dead end only visits a
   cell, and the dog can't turn back out between the walls. An outer side counts as a wall
   unless a way out was seen there. (25 Nov, caven card "Yes, skip tile dead ends"; trial 1's
   (2, 1): D tr485, K tr483, F tr489)
   The stuck-twice fallback (walk to a neighbour cell) never walks back into a visited cell
   holding a tile the dog already crossed; it tries other moves, then the teleop handover.
   (25 Nov, caven card "Yes, not back onto them"; L tr501 t2 climbed the crossed pipe's 19 cm
   edge to tilt 33)
2. Turning on terrain only in bouts of ≤ 30° with a settle pause between them. (21 Nov)
3. Stairs: never more than 30° of turning in total on the stairs. (21 Nov)
4. Terrain gaits: per-type gaits (troughs General, blocks/triangles H-Step). H-Step between
   obstacles. Turns on terrain only in a cell's middle, in ≤ 30° bouts (C10). (14, 21 Nov)
5. AI gait only for the stairs: Enter AI at most 1 cell before, Exit AI at most 1 cell after,
   switched by command (0x21010528 / 0x2101052B), low cmd_vel, no jumps or other AI sub-modes.
   No waiting on the stairs in AI gait. (TA 17 Nov, caven 21 Nov)
6. Teleop is allowed to get unstuck: a takeover costs a penalty, but a stuck dog costs more.
   Teleop, then resume auto. Teleop keys t / u tell the mission the stairs / curtain are done;
   i / o = AI gait on / off for the stairs (hand-back always leaves AI). The final-cell
   finish key belongs to the drone launch (PR #31: l start, f fire, c cancel). (21 Nov)
7. On the stairs the dog keeps square: heading held within ±5° of the line-up, corrected
   while walking, never a turn on the spot. (21 Nov)
8. With the AI stairs gait on there is no H-Step stairs crossing and none of its stall or
   wait-for-a-person conditions. (21 Nov)
9. No run-wide turn budget on terrain. Minimal turning when stepping up onto terrain. (21 Nov)
10. ~~Terrain cells are a label, not a crossing~~: `terrain_cells` is OFF by default since 22 Nov
    (caven, after 3 sim A/Bs: on 11/66 vs off 16/65, off more points and fewer collisions each
    time). Terrain is crossed by the crossing manager (square-up, one committed move).
    `LITE3_TERRAIN_CELLS=true` brings the terrain step back: walk centre to centre, settle,
    the cell's gait, one straight move to its middle, settle, ≤ 30° bouts. (21, 22 Nov)
11. Give-ups: `not_cells` (a misread wall foot is never walked onto) and `no_guard` (walks
    don't brake again for a ruled-out obstacle) stay. `gave_up` holds only from the cells it
    failed from: one more go from each other side. No curtain or stairs "suspect" tries.
    (21 Nov)

12. Real test mazes (caven 22 Nov): 3 × 5 cells of 1.02 m, cells on the hall floor, most terrain
    tiles on ~20 cm boxes stepped up onto from the floor (triangles, troughs, blocks, and a
    free-spinning pipe: caven 23 Nov, a 10 cm wooden platform with the pipe 24 cm tall on it,
    its top 34 cm above the floor). Tiles up to 25 cm are crossable (detector
    `max_entry_step` 0.24, `terrain_triangles` takes a box tile, unknown up to 25 cm stepped up
    onto). Step-up onto a box tile (entry over 15 cm): rugged General, as the other teams do (less
    chance of falling over), at 0.20 m/s (was at most 0.10; caven 24 Nov "do more momentum. increase min speed to 0.2m/s for all terrains"), and patient: 20 s without progress before it
    counts as stalled (8 s elsewhere). Blocks too: one step-up gait for every tile, standardised for
    now (caven 22 Nov). `LITE3_STEPUP_GAIT=rug_h_step`
    switches back. Steps of 10-15 cm are never in General. (22 Nov)
    Every terrain-typed tile, and a course_step (22 Nov: the real course has no base edge, and
    the 20 cm pipe box read as one was stepped up onto in H-Step and fell in sim, D real_703),
    counts as on a box (`LITE3_BOX_TILES`, on by default): the measured
    entry step is not trusted, because a troughs box read 5 cm from the floor and the dog fell at
    its 20 cm edge in sim. A terrain tile is never walked over with Nav2 at walk speed. It is
    crossed in the step-up gait at 0.20 m/s. (22 Nov, from caven's "many tiles are 20 cm step ups")
    Under the same switch the walking gait is rugged General as well, in both the mission and the
    crossing manager (instead of H-Step). Every H-Step fall in the sim trials of the real mazes
    was at a 19-20 cm box edge. (22 Nov)
    Exception: a course_step shaped like the stairs (sides 0.60 m up to handrail height, 0.88 m,
    over the floor, a 0.6-1.0 m face, no confirmed curtain within 0.75 m) is crossed as the
    stairs, with the stairs plan in H-Step, not as a box in rugged General. No tile stands that
    tall, so it is measured, not a label. (25 Nov, caven card "Yes, H-Step when stairs-shaped")
    Widened to any tile-like type (terrain types and unknown, same shape test) (25 Nov, caven
    card "Yes, any tile-like type"). Height floor 0.55 m, was 0.60 (25 Nov, caven card "Yes,
    0.55 m"). With an 18 cm+ entry step the floor is 0.50 m (25 Nov, caven card
    "Yes, 0.50 m"; H tr539 t2's real stairs read h 0.54, step 0.19).
    Never stairs-shaped with a first step over 22 cm (25 Nov, caven card "Yes, not over 22 cm";
    B tr608 t2 crossed the troughs/pipe at step 0.24 in H-Step and fell; real stairs read
    0.14-0.19). `LITE3_STAIRS_SHAPED_MAX_STEP` sets it.
13. A terrain tile can sit right behind the curtain (both test mazes: blocks or pipe on a box).
    The curtain is crossed with the cloth and the step-up in one committed move in the walking
    gait (H-Step on the dog, `walk_gait`), ending fully on the tile, then a pause. (22 Nov)
    Changed under `LITE3_BOX_TILES` (22 Nov): the cross is now in the step-up gait (rugged
    General) at 0.20 m/s, because in sim H-Step fell at the edge of the pipe box behind the cloth.
    A terrain tile can also sit right before the curtain, or on both sides of it (caven 23 Nov).
    Plain cells and rooms are bare hall floor; every terrain tile stands above it (the pipe tile:
    a 10 cm platform with the pipe across its middle, up, over and down in one crossing). (23 Nov)
    Tile to tile is allowed (caven 23 Nov: "the trial maze literally has that"): from one tile
    straight into the next, square on, at 0.20 m/s in rugged General, and through the curtain
    from a tile onto a tile. `LITE3_BOX_TO_BOX=false` brings back the old refusal. (23 Nov)
    A step-up crossing (any tile, or the curtain under LITE3_BOX_TILES) that stalls at 0.20 m/s
    gets one push at 0.3 m/s in the same gait for up to 20 s before giving up (caven 23 Nov: the
    real dog got over the 34 cm pipe only with ~15 s of full forward). `LITE3_STALL_PUSH=0`
    turns it off; another value sets the push speed. (23 Nov)
    No stall push into a wall: when the crossing was cut short to stop at a wall or the course
    outline, a stall in the last 0.45 m of its last step gives up without the push (caven card
    25 Nov). (25 Nov)
    Opt-in two-phase box step-up (`LITE3_HSTEP_FRONT`, `on` = 0.45): H-Step until the body
    centre is 0.45 m past the edge, then on in H-Step 5 cm at a time (up to 0.30 m more) while
    the nose still points up 5 deg+, i.e. fully on the tile; then the full 2 s settle, switch to
    rugged General, on over the top and down (caven 25 Nov: "keep H-step on until the dog is
    fully on the terrain tile"). If the nose drops 5 deg+ or the body slides back 5 cm+ during
    that hold, it drives on at once. (25 Nov, caven "go", after the 0.05 m switch
    point let the front feet slide back off the triangles and the dog fell)
14. Rooms can open off a terrain tile (test maze 1: two rooms off the triangles tile): room
    photos may be taken from a tile. (22 Nov)
    A tile can sit in a junction whose side opening is a room (caven 25 Nov, live test): when
    the tile's cell is a room's outside cell, the crossing stops on top of the tile (whole body
    up, a settle pause), turns up to 30° towards the opening in ≤30° settled steps, takes the
    photos, turns back square and finishes the crossing. Not implemented yet (25 Nov); terrain
    points don't need the stop, only the room scan does.
15. Never back off or side-step while raised, or with a step edge within ~0.5 m behind, beside or
    under the body (box_one test on the dog, 22 Nov: a 0.30 m back-off took it backwards off the
    box). Measured, never keyed off a tile's label ("what if it's labelled incorrectly") or odom z
    alone (z read +0.019 m on top of a 20 cm box): the detector remembers step edges the LiDAR
    measured (`/lite3_nav/step_edges`), and floor never seen that way counts as a possible edge,
    because the Mid-360 can't see low things near the dog (floor the dog itself stood on counts
    as seen). `LITE3_EDGE_GUARD=false` turns it off.
    "Raised" by height means 12 cm+ over the start floor (caven 24 Nov, card: the troughs became
    10 cm ribs, which should not block back-offs and side steps; was 4 cm). Leaning 6+ deg still
    counts as raised. `LITE3_RAISED_MIN_Z` sets it.
    A side step on level floor (not raised) counts only edges on the stepping side, alongside
    the body: an edge behind the tail or on the other side does not refuse it (caven 24 Nov,
    card "Only edges on the stepping side"). Back-offs keep the full check, except:
    on level floor (not raised) a short back-off of up to 0.30 m is allowed when the nearest
    measured edge behind stays 15 cm+ past where the tail stops after it (caven 24 Nov, card
    "Yes, tail stays 15+ cm short").
    On a nearly level box top (raised or on a measured box, tilt and roll 14 deg or less; 10 until caven raised it
    to 14 on 25 Nov, card "Yes, up to 14°") with
    walls blocking every 10 deg turn: one slow move of up to 0.20 m toward the cell's middle,
    only if no measured step edge lies in the body's sweep that way and the map shows no wall
    there; then the turn. Once per spot (caven 24 Nov, card "Yes, one 0.20 m move to centre").
    Widened (caven 25 Nov, card "Yes, both"): it also runs once the 10 deg turns at that spot are
    spent (no turn after it then), and map cells on the tile the dog stands on (its own grid
    cell, 0.12 m+ in from the cell borders) don't count as walls; measured edges still refuse.
    No "walk off forward first" rule on box tops: turns there stay ≤30° steps with settle pauses,
    as on any tile. (22 Nov)
    One exception (caven 22 Nov, "one slow back-off"): frozen on a tile or leaning 10+ deg
    (blocked ahead by a wall, no turn clears it or allowed), one 0.15 m back-off at 0.20 m/s in
    the step-up gait, raised or not, if no measured edge lies under the rear half of the body or
    on its way back to 0.10 m past the tail (the footprint's width, 0.20 m either side with the
    legs) and the floor behind is mostly seen. Never towards an edge; an
    edge beside the body is parallel to the move. At most once per 20 s, 3 times per spot.
    Not under +6 cm over the start floor (tilted on the troughs ribs, barely raised): no slow
    back-off there (caven 25 Nov, card "Yes, skip it under +6 cm").
    Second exception (caven 23 Nov, "Sure"): stuck leaning (~20 deg) on a box with that
    back-off just refused for a step edge behind, one slow walk on (0.20 m/s, the box gait, up
    to 0.40 m as far as the map is clear ahead) to get level, once per spot. It overrides the
    18 deg and raised-untracked no-walk cuts for that one walk; never when rolled 12+ deg to the
    side. `LITE3_FROZEN_WALK_ON=false` turns it off.
    Not under +6 cm over the start floor either (the troughs ribs): no walk on there (25 Nov,
    caven card "Yes, skip it under +6 cm" for the walk-on; G tr537 / E tr543 t1 12 -> 21 deg).
    The hind-legs-in-a-gap walk on (`LITE3_GAP_WALK_ON`) is not run under +6 cm either (caven
    card 25 Nov "Yes, only from 6 cm up"; trial-1 sims F618/F619/E614/L612/G602 12 -> 21 deg).
    `LITE3_GAP_WALK_MIN_Z=0` turns that limit off. (25 Nov)
    Tilted 6+ deg in this cell in the last 15 s (no tile tracked under it, the ribs): the
    30 deg stepped turn is not started while leaning 10+ deg now (caven card 25 Nov "Yes, no
    turn at 10+"; E tr615 t2 turned at tilt 12 and ended rolled 21). (25 Nov)
    The frozen 10 deg stepped turn is not run under +6 cm either (the troughs ribs; caven card
    25 Nov "Yes, skip it under +6 cm"; L tr661 t1 12 -> 21 deg). (25 Nov)
    Exception (caven card 25 Nov "Walk on slowly after 30 s"): frozen 30 s at one spot on the
    ribs under +6 cm with every move refused -> one slow walk forward across them at 0.10 m/s
    in the box gait, as far as the map is clear (0.8 m at most), then the settle; once per
    spot, not towards a stairs hint. `LITE3_RIBS_WALK_S=0` turns it off (E664/K668/F653 t1
    froze to the end). (25 Nov)
    Before that walk, if 20+ deg off the grid: square to the nearest grid axis in 10 deg steps
    with the settle pause, stopping (no walk) if the tilt rises 3+ deg (caven card 25 Nov "Yes,
    turn to the grid first", an exception to the no turn under +6 cm; square walks got loose
    2/2, ~60 deg slants tipped 4/4). (25 Nov)
    The same square-up before every leaning walk on off a tile (level_first's "leaning 10+
    deg: walking 0.40 m straight on first"), on any tile (caven card 25 Nov "Yes, on any tile";
    sim D747 t1 fell walking on 28 deg off the triangles' axis). A spot where the square-up
    raised the tilt gets no walk on again. (25 Nov)
    Furniture: a track 0.40-0.58 m high that is not stairs, course_step, curtain, a stairs hint or (stairs not done) 12 cm+ at its first edge is room
    furniture, a divider end or a post, never a tile: dropped from the mission's obstacle list
    (never a gateway or a box-gait walk on; Nav2's costmap still sees it). Course tiles are
    0.10-0.20 m; the 0.58 m cap keeps the stairs (sims read them 0.62-0.67 m untyped). `LITE3_FURNITURE_H=0`
    turns it off (caven card 25 Nov "Yes, furniture over 0.35 m", raised to 0.40 m by card "Yes, 0.40 m" after a sim blocks tile read 0.36; real dog runs 1 and 3). (25 Nov)
    Dead ends: before a square-on walk into a dead-end cell (no open side but the way in) that
    holds a raised non-stairs track, a photo to the VLM from the line-up; in only if it says no
    room, a room cell never entered; no answer: not in, after two unanswered looks in (caven
    card 25 Nov "Yes, photo and VLM first"; real dog Room 1 furniture walked on). (25 Nov)
    Frozen the same way with a wall at the nose (no walk on possible): a 10 deg stepped turn
    away from the wall with the settle pauses, if the body's sweep clears the map, under 25 deg
    tilt and not rolled 15+, at most 90 deg per spot. Within caven's "stepped turns of 30 deg
    or less stay allowed on box tops" (22 Nov); added 23 Nov (proposed, not yet confirmed).
    The same 10 deg turn also when leaning 10-12 deg with a wall at the nose and no ramp turn
    (raised on an untracked cell), without waiting for a refused back-off (E tr101 t2, 506 s
    frozen at 11.8 deg); added 23 Nov (proposed, not yet confirmed).
    Stepped 30 deg turns on a tile (the ramp-face turn, leaning under 18 deg) and the 10 deg
    frozen turn are allowed rolled up to 15 deg, was 12 (25 Nov, caven card "Yes, up to 15 deg
    roll"; trial 1's blocks behind the curtain hold the dog at roll 13, tilt 16).
    `LITE3_TURN_ROLL_MAX=12` restores the old limit.
    Rolled 12-30 deg on a tile edge with the back-off refused (or no room behind): one slow
    0.15 m side step towards the low side (0.20 m/s, box gait), only where the map is clear
    that side, once per spot. caven 24 Nov chose this on a card ("slow side step down the
    roll"), an exception to the 22 Nov "no side-step near a step edge".
    `LITE3_ROLL_SIDESTEP=false` turns it off.
    Rolled ~20 deg on a tile edge with that side step used: no back-off along the edge; it
    waits for the teleop HANDOVER. caven 24 Nov chose this on a card ("wait for teleop").
    `LITE3_ROLL_BACKOFF=true` brings back the 0.15 m back-off (test only).
    Frozen 18+ deg half up a tile with the nose at a wall and the three 0.15 m back-offs at that
    spot spent: one more slow back-off (0.20 m/s, box gait) that stops as soon as the tilt is
    under 8 deg, up to 0.45 m, only with the measured-edge check clear over that whole way
    back, once per spot. caven 24 Nov chose this on a card ("back off slowly until level").
    `LITE3_BACK_TO_LEVEL=false` turns it off.
    Frozen leaning 10+ deg on a tile (every move refused, e.g. the floor behind never seen)
    for 60 s at one spot: the mission publishes `HANDOVER: ...` on /mission/state and the
    teleop terminal rings; the operator takes over, teleops it loose (manual recovery, -10)
    and hands back with r. Detect only, no automatic move. caven 24 Nov chose this on a card
    ("ask for teleop after 60 s"). `LITE3_HANDOVER_S=0` turns it off.
    The same HANDOVER (detect only) for any stop at one spot (0.3 m) for 150 s while the
    mission runs, level or not: E tr156 t1 sat level on the floor in a pocket for 619 s, every
    move refused (wall 0.28 m left, box behind, floor right never seen), and the leaning one never
    fired. `LITE3_STUCK_HANDOVER_S=0` turns it off. Added 24 Nov (proposed, not yet confirmed).
    Speed on terrain (caven 24 Nov, "do more momentum. increase min speed to 0.2m/s for all
    terrains"): every terrain tile, box step up/down, curtain and the slow frozen moves above go
    at 0.20 m/s (was 0.10), and no non-stairs crossing plan goes slower than 0.20. The stairs keep
    their own speeds. `LITE3_TERRAIN_MIN_SPEED=0.10` restores the old speed.
    A box step-up whose body has not risen (under 0.08 m up and under 6 deg) is never taken as
    crossed on a stall, and the box face is not a "wall at the nose" then: it keeps pushing
    (the stall push). Real dog 24 Nov, blocks 23 cm: two false completes. A test course with
    `stop_when_all_visited` never ends "done" with a cell unvisited: the step fails and waits
    for the operator. (24 Nov)
    "On a box tile" (no Nav2 leg off it, square-on walks only) is measured too: a tile track
    under a dog that is level, not raised and has no measured step edge within 0.6 m of its
    body is floor (a wrong label, D tr171 t1). With no step-edge map it stays a box. (24 Nov,
    from rule 15's "never keyed off a tile's label")
16. The curtain is also found as the one thin sheet standing taller than the walls (a thin line
    0.55-1.4 m long, 0.62-1.15 m above the hall floor in the LiDAR), because between two box
    tiles the hanging-panel test can miss it. On by default (A/B 22 Nov: found 4/4 at 6-35 s
    vs 3/4 at 63-122 s); `LITE3_TALL_CURTAIN=false` turns it off. (caven 22 Nov)

## D. Rooms, scans and reports

1. Rooms open off the main corridor. Floor height is not a room cue. Detect rooms with the
   LiDAR in passing; the room rule runs before stairs classification. (21 Nov)
2. NEVER walk into a room (step-down flip risk). (21 Nov)
3. Room photos, all from the centre of the corridor cell in front of the opening: square up
   facing the room (stepped turns on terrain, settle first), straight photo, ±30° left and
   right photos, turn back, walk on without waiting for the VLM. Store the pose with each
   photo, decode QR on the dog, queue photos to the VLM one at a time. Skip a QR code that
   can't be read from there. Photograph rooms even when the outside cell is terrain. (21 Nov)
4. No explicit "never stop on a cell line" check in code. Photo poses are simply cell
   centres. (21 Nov)
5. A room scan stop never takes longer than 40 s; after that, give up and move on. (14, 21 Nov)
6. One scan rule: spare time (A7), within the 1.2 m detour limit, one try per item, 40 s per
   room. No separate +15 s / +30 s tiers. (21 Nov)
7. A scan counts only after: seen at a distance, walked closer, a 3 s square-on stop, saying
   it is sending the image to the VLM. (12 Nov)
8. Survivor position: photo bearing + LiDAR range. Results go on the TA topics; the location
   report format is a placeholder until the organisers publish theirs. (12, 21 Nov)
9. Room photos (D3) are on by default (`room_photos`, LITE3_ROOM_PHOTOS). (22 Nov)

## E. Removed assumptions: do not reintroduce

1. ~~The exit is in the far wall~~ / ~~never through a side wall~~. The exit can be in any outer
   wall, even behind the start (−x, −y), the start cell's own included. If the
   course on the day has its final cell in the far wall, `LITE3_EXIT_FAR_WALL=true` turns the
   old rule back on. (21 Nov)
   One exclusion (caven 25 Nov, card "Yes, rule them out"): a side wall (not the wall the dog
   started facing) of the cell just past a crossed curtain is not an exit or final-cell side;
   the cloth hides the tile there and its wall reads open (D tr477 t1).
2. ~~The exit is never in the start half~~ / ~~never behind the start~~. (21 Nov)
3. ~~The stairs are never in the start cell or the first 2 rows~~. Curtain first is the planner's
   job instead. (21 Nov)
4. ~~The stairs sit near the far end~~ / ~~the start is in a corner and the exit in the far short
   wall~~. `CellMap.ahead()` only means "the side of the start with the most cells"; a tie (for
   example a start in a T-junction) goes to the start heading, then left, right, behind. (21 Nov)
5. ~~Exact planner ties go to the cell nearer the start's column~~. Ties go to straight on, then
   the nearer cell. (21 Nov)
6. ~~Room props are never walked over~~ (`in_seen_room`) removed. (21 Nov)
7. ~~No turning on a cell more than 13 cm up~~ removed. (21 Nov)
8. Stairs no-turn rule: the "cornered" forced-turn exception line removed. (21 Nov)
9. ~~Stairs look-round scans~~ removed. (21 Nov)
10. Scan rules removed: the 40 s run-wide scan budget, 2 tries per item, the 30 s cooldown, no
   scan from the curtain line-up cell, no scan off the planned route. (21 Nov)
11. ~~1440° turn budget on terrain~~; ~~60 s scan spare and 60 s exit margin~~ (now 0 and 20 s);
    ~~45 s per must-do~~ (now 30 s). (21 Nov)
12. The real competition layout changes on the morning of 27 Nov and can't be pre-mapped: no
    rule may depend on one fixed course.
13. ~~The cell behind the curtain is flat floor~~ / ~~the curtain hangs mid-cell~~. It hangs on a
    cell edge and a raised tile can be right behind it. (22 Nov)
14. ~~Moving out of a touch is always allowed~~: no back-off or side step near a box edge (C15).
    Frontiers outside the explore bounds never trigger a revisit. (22 Nov)

## F. Proposed, waiting for caven

- Exit replaced by a drone launch step: being built in its own thread.
