# Challenge obstacles (photos from caven, 2026-10-29)

> Names (6 Nov 2026): this file uses older names. The wedge/ramp box is now `terrain_triangles`, the block field `terrain_blocks`, the trough cell `terrain_troughs` and the market room `room_kitchen`. See [docs/NAMING.md](../docs/NAMING.md).

Gait limits (see lite3-capabilities.md): RUG General <=12 cm steps / 30 deg, H-Step <=15 cm, Grip <=40 deg slopes, AI gait 18 cm (probably locked). Lite3 is ~61 cm long, 37 cm wide.

## 1. Aluminium stair platform (on locking casters)
- Step 1: ~15 cm high, ~18 cm deep. Exactly at the H-Step limit.
- Step 2: ~10 cm high (fine in General/H-Step).
- Top step: ~14 cm deep and narrow, between handrail uprights. Need to measure the clear width vs the dog's 37 cm.
- Symmetric, so likely up one side and down the other. Descending 15 cm also needs testing.
- The dog (61 cm) is longer than any tread, so it straddles steps; that's normal but the narrow top is the risk.
- LiDAR: thin aluminium rails/uprights may only partly show up; Nav2 will treat the platform as blocked.

## 2. OSB wood box ("uneven terrain")
- Two tall side walls, internal ramps at different angles.
- Outer rim step ~10 cm from the floor; the ledge on top is ~20 cm from the floor (so ~10 cm above the rim).
- The rim looks only a few cm deep (about one or two board thicknesses). A foot can't really land on it, so at the front-right the dog effectively faces a 20 cm step. That is above H-Step (15) and AI gait (18).
- Better entry: the front-left, where the ramp surface comes down to about rim height (~10 cm step, fine in General/H-Step), then up the ramps in General or Grip.
- Measured by caven: rim is 2 boards, ~3 cm deep in total, so it can't be stood on: the right side is effectively a 20 cm step (avoid). Ramps are ~15-20 deg, fine in RUG General (<=30 deg). Still to measure: the floor-to-edge height where the front-left ramp starts.
- LiDAR: side walls show as solid walls (good for mapping); ramps/ledges show as blocked.

## Approach (draft)
Treat each climbable obstacle as a scripted "skill": Nav2 drives to a staging pose square in front, stop, switch gait, wait ~1 s, drive straight slowly with /cmd_vel for a set distance (odometry/IMU check), switch back to flat gait, resume Nav2.
Answered: the dog must find the staging spots itself on challenge day (no hand-marking).
Detection idea: (1) find the obstacle: YOLO trained on photos of the two obstacles (distinctive aluminium stairs / OSB box), run on CPU onboard with a small model or on the laptop; or segment raised areas from the LiDAR/depth point cloud. (2) locate the face: fit a plane/edge to the front face in the Gemini 335 depth cloud to get its pose and normal. (3) staging pose = face centre minus a fixed offset along the normal; Nav2 drives there, then a short visual-servo step squares up before crossing.
caven's idea: always start each crossing from the same pose relative to the obstacle, standing still, so the gait starts the same way each time.

## Sensor note (unit 07, corrected 2026-10-29)
LiDAR is a Livox Mid-360 (vertical FOV about -7 to +52 deg), so it can miss low obstacles near the feet such as step edges and ramp lips. Use the Orbbec Gemini 335 depth camera (point cloud into a Nav2 voxel/obstacle layer) to cover the near-field, and use it to square up at the staging spot. The NUC 13 Pro has no NVIDIA GPU, so any YOLO onboard runs on CPU: use a small model, low imgsz, or run it on the laptop (RTX 4060) over the network.

## Update from the official booklet (2026-11-02)
See notes/challenge-docs/challenge-summary.md and figures/.
- Uneven terrain is scored per **cell** (5 each). The booklet photo shows OSB cells with transverse slats/bars, a white pipe lying across, and diagonal slats over a mat, not only the ramp box above.
- Stairs (20 pts) are the same aluminium platform.
- New: **curtains** (10 each): cloth panels on a rod in doorways, hanging to about the dog's body height with clear floor below. Seen as a wall by LiDAR/depth; the dog must decide it is passable and push through.
- No pre-mapping allowed: obstacles must be found during autonomous exploration.

## Sample course layout (photos from caven, 2026-11-03)
Nine photos of a sample layout in the lab. caven says it is not the full size of the course. Sizes below are estimated from the photos: **measure them in practice week**.

What it is built from:
- **Modular OSB cells about 1.2 m square**, in a grid (here 2 rows x 3 cells, plus the stairs). Each cell has its own OSB floor on a base frame. Walls are OSB panels about 60 cm high with hand-hold slots. Neighbouring cells open into each other where a wall panel is left out. So the course is a walk from cell to cell, and an obstacle cell is entered from one neighbour and left into another. That may be straight on or round a corner, and the far side of a cell may be a wall.
- **The whole course floor sits on a base about 5 cm above the lab floor.** From the lab floor there is a ~5 cm lip into the course.
- **Stairs:** the aluminium checker-plate platform with handrails (3 risers, top landing, the same unit as in section 1). The tread width between the handrails looks about 0.9 m. It stands outside the cell grid, next to it.
- **Block field (new):** about 7 x 8 OSB cubes, roughly 15 cm across, of different heights, filling one cell. The heights look like about 10 to 20 cm. Next to each other the tops differ by a few cm to about 10 cm.
- **Wedge cell:** two wedges sloping in opposite directions, plus low flat boxes in front. It looks like the ramp box from section 2, rebuilt as a cell.
- **Trough/slat cell:** a raised frame with 4 sunken troughs about 25 cm wide, with slats about 6 cm wide between them. The rim looks roughly 10 cm above the cell floor.
- **Flat cell:** an empty OSB floor.
- **Market room:** a cell walled on three sides, with a toy market stall (about 1 m tall) and a red shopping trolley. Most likely a search or look target, not something to cross.

What this means for our detector and crossings:
1. **Stairs handrails could have been taken for a curtain (fixed 2026-11-03).** Seen from the side, a side rail is a thin bar at ~0.85 m between two uprights, with floor beyond it. That passed every curtain test, and its height was inside the curtain clearance range. A curtain now has to hang at least 12 cm top to bottom (`curtain_min_panel_height`), with a test for a rail between posts.
2. **Shiny checker plate.** The Gemini 335 is an active IR stereo camera. Bright reflections off the aluminium under ceiling lights can leave holes or wrong depth on the treads, right where the step heights are measured. Record depth and LiDAR clouds of the stairs from 1-2 m on the first robot day, and check the entry step comes out at 13-18 cm.
3. **Block field has no type of its own yet.** Depending on the front row it would become `terrain_box` or `unknown`, both crossed in RUG General, which is rated for steps up to 12 cm. Measure the block heights and the largest height difference between neighbours. If neighbours differ by more than ~10 cm, give it its own type with H-Step.
4. **Crossing length vs cell size.** `terrain_cell` and `terrain_box` use `min_depth: 1.6`, so a crossing drives at least 1.6 m + half the dog + 0.35 m past the entry. A single 1.2 m cell with a wall or a turn behind it would put the dog into that wall. Set `min_depth` from the measured cell length. A crossing also needs to stop in the next cell when the way on turns a corner (not handled yet).
5. **Floor height at the start.** If the dog starts on the lab floor, the course floor 5 cm higher is above the detector's 4 cm `min_raise`. The first cells could then look like one big low obstacle until the dog is inside. Check where the start area is.
6. **Troughs:** the Lite3's feet will step down into the 25 cm troughs. RUG General should cope with a ~10 cm rim, but this needs a real test. `terrain_cell` (entry 3-12 cm, inside under 19 cm) should match it.
7. **Walls:** at 60 cm they are well above `tall_height` (40 cm), so they are walls to the detector. The hand-hold slots only make small gaps in the LiDAR scan.

Measured on unit 07 day (2026-11-03): terrain cells are 1.04-1.12 m inside floor, wall to wall; `min_depth` is now 1.1 for terrain_cell and terrain_box (point 4).

Still to measure: cell width, base height above the lab floor, block heights, trough rim height and width, wedge heights, stairs riser heights and handrail spacing, and where the start and exit are.

## Measured on 2026-11-03 (caven, ruler photos)
- Course base (the flat wood the cells sit on): **~10 cm above the lab floor** (not 5 cm). A dog starting on the lab floor faces a 10 cm step up onto the course.
- Cell walls: ~45 cm above the base, so ~55 cm above the lab floor. Still above `tall_height` (40 cm), so walls to the detector.
- Cell inside length: 1.04-1.12 m wall to wall (min_depth set to 1.1 in aa12f24).
- Trough cell: trough openings ~17 cm wide, **10 cm deep** (not 25). A Lite3 foot fits in a trough; 10 cm is within RUG General.
- Block field: blocks ~13 cm square on top, average ~14 cm above the cell floor, neighbours differ by 2.5-10 cm. 14 cm is above RUG General (12 cm) and inside H-Step (15 cm): use H-Step for the block field.
- Joint between neighbouring cells: ~6-8 cm of board edges, roughly flush with the cell floors.
- Stairs stand flush against the cell row; only a ~1-3 cm slot between the aluminium side and the wooden wall.
Still to measure: stair riser heights (photo estimate ~15 / ~10 cm).

### Checked against the code (2026-11-03)
- **Walls (45 cm above the base, 55 cm above the lab floor):** fine. Both are above `tall_height` (40 cm), inside terrain_box `max_height` (0.3-1.5), and under Nav2's `max_obstacle_height` (0.80), so walls stay walls in the detector and lethal in the costmaps.
- **Floor on the base:** the detector used to take the lowest floor in view. Standing on the base near its edge, that is the lab floor beyond it, and the whole base would turn into a 10 cm obstacle. Now it takes the floor just ahead of the dog's feet (`estimate_floor_near`; tests in test_course_base.py).
- **Starting on the lab floor (if the start is off the course):** the 10 cm step is above `min_raise` (4 cm) and below `max_entry_step` (16 cm), and it is inside the terrain_cell (3-12 cm) and terrain_box (5-13 cm) entry ranges. But a wide base edge with walls behind it comes out as `unknown` (10.4 cm step, 3 m wide, flat top), and the mission only crosses `unknown` when a step names it. The unknown plan would also drive the whole visible depth (2 m+). If the dog starts on the lab floor, it needs its own short "step up onto the course" crossing. Decide once we know where the start is.
- **Leaving the course:** a 10 cm step down. The sim counts a 10 cm edge in flat_slow as a fall. Matters only if the exit is off the base.
- **Nav2 heights are fixed in odom z** (`odom_floor_z`). If odom -> base_link z follows the dog up onto the base, the base floor sits 10 cm above the configured floor and the camera (5 cm) and Mid-360 (8 cm) layers would mark the whole base as obstacles. Check on the robot: `ros2 run tf2_ros tf2_echo odom base_link` on the lab floor, then standing on a 10 cm board. If z changes by ~10 cm, measure `odom_floor_z` with the dog on the base, or the start must be on the base.
- **Block field (heights from caven: ~14 cm average, neighbours 2.5-10 cm apart):** new `block_field` type, crossed in **RUG H-Step** at 0.08 m/s (RUG General is rated for 12 cm, H-Step for 15). It is told apart from stairs and boxes by its front edge: uneven across the entry (`edge_roughness` >= 2.5 cm) and changing height at least 4 times along the face (`edge_steps`; a cell of blocks gives 6-7, a box with a ramp half and a ledge half gives 1).
  - **Catch:** the entry is the tallest block across 0.5 m of the front row. In 20 random fields made to these numbers it was 14.5-19.3 cm, so with the normal 16 cm entry limit only 3 of 20 fields get an entry at all. The rest are treated as walls to go round.
  - `max_rough_entry_step` (robot_params.yaml) lets uneven edges up to that height in. At 0.22 all 20 test fields are found, but in Gazebo it also turned the ramp-and-ledge box, seen from some angles, into a 20 cm "block field", so it is **0.16 (off)** for now.
  - **Practice week:** drive the dog onto the real field in H-Step by hand. If it climbs the tall front blocks, set `max_rough_entry_step: 0.22`. If it stalls, the fallbacks are the AI gait (18 cm, needs activation) or going round.
- **Trough cell (10 cm deep, ~17 cm wide, rim and slats ~10 cm above the cell floor):** classified `terrain_cell`, crossed in RUG General. Stepping down 10 cm into a trough and back up is inside General's 12 cm, with only 2 cm to spare. If the feet catch on the slats, switch terrain_cell to H-Step.
