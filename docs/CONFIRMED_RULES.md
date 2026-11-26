# Confirmed rules (caven)

The mission's behaviour as caven (team captain) has confirmed it. **Any review or critique of the
code checks it against this sheet**: a code path that breaks a rule here is a finding, and a
rule here wins over a code comment, a sim-tuned patch or an old memory. Section E lists
assumptions caven has removed: code that brings one back is a finding too.

Keep this sheet current: add a rule when caven confirms one, with the date, and move a rule to E
when caven drops it. Rules only proposed and not yet confirmed go in F, not above.

Last updated 2026-11-25 (simplification: caven card "All five cuts").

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
   Exception: walking on plain floor (a plan step or a Nav2 leg) and the nose pitches up
   6 deg+ (an unseen tile): stop, one straight step back at 0.20 m/s (as far as it came + 5 cm,
   0.65 m at most, map checked behind), and that goal ends. One rule for both since 25 Nov
   (were 8 and 5 deg under two flags). `LITE3_STEP_BACK_PITCH=0` turns it off. (25 Nov)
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
    With the AI stairs gait on (`stairs_ai`), a stairs-shaped track is crossed in the AI gait,
    whatever its label, with the same level and 1-cell checks (caven 25 Nov card "Yes, AI when
    stairs-shaped"). A track typed stairs passes the AI check with a first step up to 22 cm.
    The mission never cancels an AI stairs crossing (crossing timeout or the time-up stop);
    stairs.py's own 2.3 m / 60 s caps and the manager's AI guard bound it. (25 Nov)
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
    Turning more than 30° up on a tile top (not stairs, not leaning 10+): walk straight off first
    (forward along the tile if the map is clear past its end, else straight back if the
    measured-edge guard allows) and turn on the floor. No way off, or tried at that spot in the
    last minute: the ≤30° settled steps on the tile as before, so it never freezes there.
    (caven 26 Nov card "Yes, walk off first, turn on floor" and "sure make the changes u need";
    replaces the 22 Nov "no walk off forward first" rule. Sim trial 1 tipped turning on the
    triangles top, partly a legless-sim artefact; `tile_walk_off`)
    Stuck on a tile: ONE rule (caven 25 Nov, card "All five cuts"; replaces the frozen
    0.15 m back-offs, the frozen walk on, the gap and ribs walk-ons, the 10 deg frozen turns,
    the grid square-up, the box-centre move, the roll side step, the back-off until level and
    the furniture filter). Leaning 10+ deg (14 on a tracked terrain ramp) before a goal or
    turn, or walled in on a tile: settle 2 s in the box gait, then one straight move at
    0.20 m/s until level (under 8 deg) or 0.45 m: forward if the map is clear and no stairs
    hint or course outline is ahead, else backward if the measured-edge guard above allows it.
    It stops if the tilt rises 8 deg. At any roll (caven card 26 Nov "Yes, at any roll";
    the old no-move-while-rolled-12+ rule left the dog frozen). Two tries per
    spot (0.3 m), then it waits for the operator. (`tile_recover`)
    No blind walk into a cell: when Nav2 has no way into the next cell and no tracked tile is
    there to cross, that cell counts as blocked from this side (marked like a wall hit), not
    walked into square-on blind. A Nav2 leg or another neighbouring cell may still reach it
    (B5). (caven card 26 Nov "Yes, cell blocked instead"; blind walks went onto the stairs'
    side or a blocks tile and froze)
    HANDOVER: any stop at one spot (0.3 m) for 60 s while the mission runs, level or leaning:
    `HANDOVER: ...` on /mission/state and the teleop bell; the operator teleops it loose and
    hands back with r. Detect only. One alarm since 25 Nov (was 60 s leaning / 150 s any; 60 s,
    not the card's 45 s, because a room scan may hold one spot up to 40 s).
    `LITE3_STUCK_HANDOVER_S=0` turns it off.
    Dead ends: before a square-on walk into a dead-end cell (no open side but the way in) that
    holds a raised non-stairs track, a photo to the VLM from the line-up; in only if it says no
    room, a room cell never entered; no answer: not in, after two unanswered looks in (caven
    card 25 Nov "Yes, photo and VLM first"; real dog Room 1 furniture walked on). Kept on
    25 Nov as the one room-furniture guard now the furniture filter is gone; it only runs with
    the scene node (real dog), so the sims don't pay for it. (25 Nov)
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

- Stairs credit from a walk: a square-on walk that rose 0.12-0.17 m (level body) over a
  stairs-shaped track (face 0.6-1.0 m, sides 0.55 m+) and ended level on the floor past it
  along its axis counts the stairs done, the same test as crossings (caven card 26 Nov "Yes,
  same test as crossings"; H tr951/tr952 t2). (26 Nov)

- 26 Nov 2026 (card "Yes, slow back-off over the edge"): up on a tile, a turn over 30 deg wanted, the
  walk off ahead refused: the straight back-off may go over the measured step edge behind (the
  tile's own edge, the way down), once a spot, slowly in the box gait, until off. Exception to C15's
  back-off edge check, in this case and in tile_recover (card "Yes, same back-off there").
  OFF by default since 26 Nov 06:40Z (LITE3_EDGE_BACKOFF=true): the edge map can't tell the way
  down from a ledge up; K tr1033b backed up the triangles' 21 cm ledge. Needs a step-down check first.

- 26 Nov 2026 (card "Yes, over 22 cm ok if 0.75 m+ tall"): the 22 cm first-step limit on stairs-shaped
  tracks becomes 25 cm when the track is 0.75 m+ tall (the real stairs read step 0.23, h 0.86).
- 26 Nov 2026 (caven): explore run dry with the stairs not done: one more go at each given-up
  stairs-like track (typed/ever stairs, or h 0.6+ on a 0.6-1.0 m face), once a track.

- 26 Nov 2026 07:31Z (card "Yes, switch it off"): the earlier 26 Nov rule "no blind square-on walk
  into a cell Nav2 can't reach (marked blocked from that side only)" is OFF by default
  (LITE3_BLOCKED_MARK=true turns it on). Trial 2 A/B: 3/6 both ways, all 0-point opening freezes with it on.

- 26 Nov 2026 (card "Yes, slow sideways walk off"): up on a tile top, the next cell 60-120 deg to
  the side and no straight walk off: one slow sideways walk (0.10 m/s, box gait, up to 0.6 m, map
  clear that side, until off), once a spot, before the stepped turns (LITE3_SIDE_WALK_OFF).
  REVERSED 26 Nov 2026 10:57Z (card "Yes, switch it off", after the sim A/B): default OFF;
  LITE3_SIDE_WALK_OFF=true turns it back on.
- 26 Nov 2026 11:06Z (card "Yes, walk on"): nose down 15+ deg on a tile (front legs off the
  far edge): up to 0.35 m slowly forward in a narrow map-clear strip until level, instead of a
  back-off up onto the tile (full6 296-310 s).
- 26 Nov 2026 ~11:10Z (caven, live testing): "if the terrain tile is in a junction, it should look
  around instead. to fill the map and spot any unseen stuff. it should not prioritise going
  straight off." Level on a terrain tile with 3+ open sides, once a cell: stepped turns (30 deg
  max) to face up to 3 open sides not stood in, ~4 s each (VLM frame); pass-through tiles,
  leaning 8+ deg or under 60 s over the reserve keep walk-straight-off (LITE3_JUNCTION_LOOK).

- 26 Nov 2026 (caven, scoring rule): the final stop counts only after 3 s standing still in the
  final cell with all four feet inside and clear of the frame. The mission holds 4 s
  (LITE3_FINAL_HOLD_S) and, out in the final cell, walks on / backs off so the feet (about
  +-0.20 m along, +-0.15 m across the body centre) stay 0.12 m+ inside the frame, logging the
  smallest foot-to-frame clearance. The drone's 0.25 m step out comes only after the hold.

- 26 Nov 2026 (caven card "Yes, one crossing back"): once crossed, no route back over the stairs,
  EXCEPT one crossing back when the exit row was swept with no way to the final cell from that
  side (60 s+ left): as the stairs, from the far-side track, credit kept (stairs_cross_back,
  LITE3_STAIRS_RECROSS).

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
6. One scan rule: spare time (A7), within the 1.2 m detour limit, one try per item (26 Nov 21:50Z caven card: plus one second try after a failed one, before stairs+curtain are both done), 40 s per
   room. No separate +15 s / +30 s tiers. (21 Nov)
7. A scan counts only after: seen at a distance, walked closer, a 3 s square-on stop, saying
   it is sending the image to the VLM. (12 Nov)
8. Survivor position: photo bearing + LiDAR range. Results go on the TA topics; the location
   report format is a placeholder until the organisers publish theirs. (12, 21 Nov)
9. Room photos (D3) are on by default (`room_photos`, LITE3_ROOM_PHOTOS). (22 Nov)
11. STAIRS_CHECK (stairs_check.py, real dog only): a borderline track (0.40 m+ tall, not
    stairs-shaped) gets a VLM photo from the line-up spot with a broad OR prompt (steps, shiny
    metal, tread/drain-cover plate, cross patterns, rails). Yes: stairs plan + stairs credit test;
    two "no"s drop only a detector-typed 'stairs'; a clear shape fit is never asked, so a "no"
    never stops it (LITE3_STAIRS_CHECK). (caven 26 Nov "yes sure", relayed with his message)
    SUPERSEDED 26 Nov ~11:48Z (caven, see the dated entries below): every stairs candidate is
    checked, a clear "no" twice is not climbed.
10. M05 from the QR hint: with no QR-less survivor poster seen, M05 is sent with the room the QR
    message names ("My friend is in the market." -> market); a seen poster always replaces it
    (scene_agnes, SCENE_QR_HINT_M05, default on). (caven card 26 Nov "Yes, use the QR's room")
    REVERSED 26 Nov 2026 ~12:40Z (caven, via live testing, c426981): the QR text never decides
    the M03 or M05 room or position; it is only for M04. M05 is sent only once a QR-less poster
    is seen, with the room from its views. Do not reintroduce the hint.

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

15. Removed 25 Nov (caven card "All five cuts", troughs and pipe off the course): the ribs
    rules (slow ribs walk-on after 30 s, every "+6 cm" limit, no turn at 10+ after leaning 6+
    in the cell, the mid-cell rib mark, low-cell joins), the hind-legs-in-a-gap walk on, the
    frozen 0.15 m back-offs, the frozen walk on, the 10 deg frozen turns, the grid square-up
    before a walk on, the box-centre move, the roll side step, the back-off until level, the
    separate leaning HANDOVER and the furniture filter (it dropped real tiles and the stairs
    in most flat sim runs). Flags gone: LITE3_RIBS_WALK_S, LITE3_GAP_WALK_ON,
    LITE3_GAP_WALK_MIN_Z, LITE3_RIB_MARK, LITE3_LOW_JOIN_M, LITE3_FROZEN_WALK_ON,
    LITE3_ROLL_SIDESTEP, LITE3_ROLL_BACKOFF, LITE3_BACK_TO_LEVEL, LITE3_BOX_CENTRE_MAX_TILT,
    LITE3_TURN_ROLL_MAX, LITE3_HANDOVER_S, LITE3_NAV_STEP_BACK_PITCH, LITE3_FURNITURE_H.
    Process (25 Nov): no new rule from a single sim run; a cap or a removal beats a new
    exception.

## F. Proposed, waiting for caven

- Stairs crossed away from the exit: allow recrossing them when it is the only route to the
  final cell (card 25 Nov said yes; not built yet: it needs a proper re-cross in the stairs
  gait, more code, so held until a sim round shows the case on the real-like courses).

- Exit replaced by a drone launch step: being built in its own thread.
- 26 Nov 2026 11:28Z (card "Yes, rise + next cell"): any walk (plan step, square-on walk,
  crossing) that rises 0.12 m+ over the start floor and comes down in another cell gives the stairs
  credit once a confirmed stairs or stairs-shaped track lies on its path, even one tracked later
  (climb_watch).
- 26 Nov 2026 ~11:48Z (caven, live testing): "so anything that is tall is the stairs, but take a
  photo to confirm that its stairs, and take a photo to confirm majority of the image is stairs
  (metallic shiny) to know that the dog is in front of the stairs". STAIRS_CHECK on every stairs
  candidate at the line-up: a clear "no" (twice) is not climbed; "yes" not filling the frame gets
  one more square-up and the question again, then climbs; no answer climbs on shape.
- 26 Nov 2026 12:03Z (card "Yes, once, straight ahead"): leaning 10-15 deg on a tile with the next
  cell straight ahead (within 20 deg; the final cell or unvisited, no wall on the map between): one
  slow walk into it (box gait, until off, tilt-rise stop), once a spot (lean_walk_ahead).
- 26 Nov 2026 12:46Z (card "Yes, one shuffle"): level (under 8 deg) on a tile top with the turn's
  body sweep blocked both ways: one slow 0.05-0.25 m move on or back to where the turn clears, once a
  spot, then the turn (LITE3_TURN_SHUFFLE).
- 26 Nov 2026 13:00Z (card "Yes, stepped turns"): leaning 10-15 deg on a tile (not the stairs), the
  next cell 30+ deg to the side: turns in 30 deg steps with the settle pause, stopping if the tilt
  rises 5 deg or reaches 15 or a step stalls, once a spot; then the straight walk in (lean_turn).
- 26 Nov 2026 13:20Z (caven, live run full8: "after every 90deg it recentres itself, or constantly keep
  centre"): turning on a tile (stepped turns, junction look, lean turn), after each step, level under
  10 deg and 0.08+ m off the middle of the tracked tile under it: one slow 0.08 m/s move towards that
  middle, at most 0.10 m (was 0.15 m to the cell middle until B tr1326 tipped to 19 deg), once a spot a
  minute, only as far as the map is clear; a tilt rise of 3 deg stops it and backs it out the way it
  came. Not on the stairs, not on an untracked tile (LITE3_TURN_RECENTRE).
  26 Nov 13:55Z: DEFAULT OFF for now (sim R144: 4 of 6 re-centres tipped the dog 19-25 deg, E tr1336,
  B tr1326). caven card 14:14Z "Keep it off": OFF, do not re-propose.
- 26 Nov 2026 13:20Z (caven via live testing): DEPTH_STAIRS next to STAIRS_CHECK, never instead: one
  depth snapshot at the stairs line-up. Stairs-like (first step <= 0.25 m high, 2+ rising treads) agrees;
  a first face over 0.35 m is furniture and is not climbed unless STAIRS_CHECK gives a clear yes;
  unclear leaves STAIRS_CHECK alone. Stairs-like with the centre 0.06+ m off: one slow sideways move by
  it (at most 0.15 m) before the climb (LITE3_DEPTH_STAIRS).
- 26 Nov 2026 14:16Z (caven: "can u use the lidar to tell that its a dead end? and then to not walk into
  that room?" and "a clump of dots in a cell indicates it might be a room"): never walk into a room. Any
  one signal keeps the dog out of a cell: (1) dead-end geometry on the SLAM map, 3 of 4 sides seen as wall
  (log "dead end (r, c): not entering (lidar)", LITE3_MAP_DEAD_ENDS; 14:58Z: outline cells only, never
  beside a confirmed track, whose faces read as walls); (2) a LiDAR room clump (rooms.py),
  sticky once flagged; (3) a VLM room answer, a late one included; (4) a dead-end photo still unanswered
  (no walk in without a "no room"; after 3 unanswered looks it stays unvisited). Not the start cell, the
  stairs' or the curtain's cells, or a cell holding a 0.60 m+ track. Photographed from the opening; room
  cells count as covered for "all cells visited". Room/dead-end photo wait 12 s (was 8).
  14:18Z (caven "what if stuff is wrongly identified as room?"): every room signal blocks dead ends
  only: never a cell seen open on 2+ sides (an open outline side counts), the start, stairs or curtain
  cells, so a false room can never cut a route. 14:19Z caven: no QR or signs in a non-room dead end:
  no wall scans of dead-end walls (rooms are photographed from the opening).
- 26 Nov 2026 14:37Z (card "Yes, once, straight ahead"): the 12:03Z lean walk extends to 15-25 deg: leaning
  10-25 deg on a tile with the next cell (unvisited or final) straight ahead within 20 deg: one slow walk
  in, once a spot, tilt-rise stop, never onto a stairs / 0.60 m+ track footprint (lean_walk_ahead, also
  tried first in tile_recover at 15-25 deg).
- 26 Nov 2026 15:02Z (caven: "regardless of whether the other side is free, can the dog cross? once in ai
  mode ... the dog will make it across as long as the approach was square"): once squared up at the stairs,
  commit to the AI climb. No far-side check; the "not the stairs" exit only after 1.2 m of REAL odometry
  with no pitch-up; AI first step range 0.08-0.28 m; with no odometry progress the AI speed steps up to
  the 0.20 m/s cap. The operator override and the TA one-cell caps (by odometry) still stop it.
- 26 Nov 2026 15:08Z (card "Yes, one slow back-off"): on a tile top with ~180 deg (150+) to turn and the
  map clear behind (0.15 m+): one slow straight back-off off the tile's edge, once a spot, the tilt-rise
  stop, before any forward walk-off or stepped turn (EDGE_BACKOFF stays off for other cases). AI stairs
  speed 0.20 m/s from the start (stairs1: 0.12 under-executed).
- 26 Nov 2026 15:12Z (caven: "you can do faster than 0.2 also ... like 1m/s is fine too"): AI stairs start
  at 0.40 m/s, +0.10 every 3 s with no odometry progress, hard cap 1.0 m/s (replaces the 0.20 above).
- 26 Nov 2026 ~15:25Z (caven at the stairs, fitted to the real stairs measured in 4 runs: h 0.65-0.66, step
  0.11-0.15, w 0.89-0.92): on the real dog a tile-like/unknown track 0.55-0.88 m tall with a 0.08-0.25 m
  first step and a 0.6-1.0 m face is the stairs (LITE3_TALL_STAIRS_H 0.55 set by robot.launch.py; sims keep
  0.70), crossed as the stairs, never a wall between cells. STAIRS_CHECK yes or DEPTH_STAIRS stairs-like
  (no clear VLM no) retypes any track stairs and takes the AI path. A tall track not in view at the line-up
  gets the camera checks before any blind refusal; tall tracks line up 0.9 m out (straight back-off).
- 26 Nov 2026 15:57Z (caven card "Turn up to 12°"): stepped turns on a tile are allowed up to 12° tilt or
  roll (was 8°); above that the dog backs or walks off first. LITE3_TURN_TILT_MAX.
- 26 Nov 2026 16:20Z (caven card "Off in sims only"): the slow back-off off a tile before a ~180° turn runs on
  the real dog only (robot.launch.py sets LITE3_TURN_BACKOFF=true; code default false for sims).

- 26 Nov 2026 18:21Z (caven card): AI walk-off past the stairs is 0.45 m (LITE3_AI_EXIT_M default, was 0.5; fullA_1804 stopped ~5 cm too far).
- 26 Nov 2026 18:27Z (caven card): once stairs and curtain are done, scans only from the dog's own cell (no scan walk out of a likely final cell).
- 26 Nov 2026 21:06Z (caven card): a needed survivor or QR seen up to 2.4 m away gets one detour of up to 2 cells to scan it, once per target, only when level, with spare time, and not after stairs+curtain (own-cell rule above wins). LITE3_SCAN_PENDING default on.
- 26 Nov 2026 21:15Z (caven card "Back out through the cloth"): stuck on a tile just past the crossed curtain, first (before any walk on; also when no room either way), one slow back-off the way it came through the cloth until off the tile (≤0.35 m past the cloth, ≤1.2 m), once per spot, within 120 s of the crossing. LITE3_CURTAIN_BACKOUT default on.
- 26 Nov 2026 23:09Z (caven card "Yes, count the climb"): a walk that climbs nose up 25°+, rises 0.12 m+ and comes down level (<6°) in another cell counts the stairs done, with no stairs track needed. LITE3_CLIMB_CREDIT_ANY default on.
- 26 Nov 2026 19:15Z (caven card): the outline cell straight off the stairs' far side (first level cell after the stairs), with stairs and curtain done, is the final cell: settle and stop there (LITE3_STAIRS_FAR_FINAL).
  - 26 Nov 2026 20:50Z refinement (sim J tr1550c): that landing cell must be walled, with at most one inner side seen open (the way the stairs came in).
