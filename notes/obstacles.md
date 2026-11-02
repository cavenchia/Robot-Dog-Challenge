# Challenge obstacles (photos from caven, 2026-10-29)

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
