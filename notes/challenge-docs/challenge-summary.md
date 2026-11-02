# Legged Robot Challenge 2026: what the new documents say

Sources (copied into this folder, read 2026-11-02): challenge booklet (9 pp, scoring still "TBC"), proposal submission slide, ROS Lab Session 6 (scene understanding), ROS Lab 6 Part 2 (project support slides). Figures from the booklet are in `figures/`.

The Lite3 DingTalk guide could not be opened online, but caven saved screenshots of it; see ../lite3-official-docs/lite3-docs-summary.md.

## 1. The mission is much bigger than obstacle crossing
Theme: post-earthquake search and rescue in a damaged "shopping mall". The dog starts in a Start Area, explores with **no pre-built map**, crosses terrain, does scene-understanding tasks, finds survivors, leaves the arena and goes to the **Drone Launch Area**, where the team launches a drone at a distant target.

Components: (1) autonomous exploration and navigation, (2) uneven terrain cells, (3) stairs, (4) movable obstacles (curtains), (5) scene understanding, (6) survivor search and localisation, (7) exit and drone launch.

## 2. Scoring (TBC)
| Task | Points |
|---|---|
| Detect and localise each survivor | 10 |
| Decode and report QR code info | 5 |
| Correctly identify each room type and location | 10 |
| Autonomously pass each uneven-terrain cell | 5 |
| Autonomously cross the stairs | 20 |
| Identify the correct hazard | 10 |
| Autonomously pass each movable obstacle (curtain) | 10 |
| Drone component (TBC) | 20 |

Bonuses: fastest completion +20, 2nd +10, 3rd +5; drone bullseye +20 (TBC). Penalty: major collision −10. "Completion" = through the arena to the Drone Launch Area and drone launched.

Takeaway: perception (survivors, rooms, hazard, QR) is worth more than crossing. Stairs are the single biggest crossing item. Terrain cells are only 5 each.

## 3. Rules that matter
- Pre-mapping the arena is **not allowed**; autonomous exploration during the attempt is compulsory.
- Layout is changed on the morning of competition day.
- Mission tasks are given before the start and may name a room type or describe objects, not coordinates.
- Manual teleop past an obstacle is allowed, but that obstacle scores 0. Only the team Captain decides, and must involve the Marshal both when switching to manual and back to autonomous. Fast mode switching is encouraged (our teleop_override fits).
- Team roles: Captain (decisions, talks to marshal), robot operator (holds controller, ready to STOP).
- Avoid hitting walls, props, people. Only report a room/object/survivor/hazard when sensor data supports it. Recover gracefully if the scene-understanding service is slow or returns garbage.
- Design hints: trigger VLM queries on interesting observations, not every frame; treat answers as uncertain and cross-check; expect slow/unreliable actions, use retries and timeouts.

## 4. Arena (booklet Figure 1, illustrative only)
- In SUTD Campus Centre, next to a Preparation Area. Drone flight path goes from the arena exit across the atrium.
- Grid of roughly 3 columns × 5 rows of cells with walls. Example: Start bottom-left; toy rooms (kitchen, workbench/tool bench, market stall with shopping cart, medical/cleaning station with wet-floor sign); stairs across a left-column corridor cell; uneven-terrain cells in the middle column and top-right; two curtains across doorways on the right; exit at the top to the Drone Launch Area.
- Objects are toy props, printed pictures, or simulated features: interpret them as the real thing.

## 5. Obstacles as pictured
- **Stairs:** same aluminium treadplate platform on casters with handrails as in our notes; up one side, down the other.
- **Uneven terrain:** the booklet photo shows OSB **cells** with different fillings: a row of transverse slats/bars, a white pipe (log) lying across, and a cell with diagonal slats over a pale mat. This is different from the ramp box caven measured; expect several kinds of cells, each worth 5.
- **Curtain:** two cloth panels on a rod between wooden posts in a doorway. It hangs from above head height down to roughly the dog's body height, with clear floor below. LiDAR/depth will see it as a wall; the dog must classify it as passable and push through.
- **Survivor:** a printed photo of a person on a wall, with a QR code next to it (kitchen-room example).

## 6. Scene understanding server (Lab 6)
- Gateway at `http://192.168.10.141:8000` (health: `/health`), only on **RI_network**. Model: "GPT-6.1-terra" cloud VLM via the course gateway.
- Group ID string: `group14` (groups are group01 to group16).
- Images must fit within **1024×768** or you get HTTP 413 `image_dimensions_exceeded`.
- **One query at a time per group**; rate limited; latency ~3–4 s per query.
- Response: `success`, `group_id`, `request_id`, `result` (a string; JSON if the prompt asks for it, parse with json.loads), `processing_time_s`.
- Sample client: `client.py --server --group --image --prompt/--prompt-file` (Python + httpx). Lab files are on Google Drive (blocked from the cloud container; download on the laptop).
- Suggested structured output: scene_description, relevant_to_mission, evidence, confidence; add room_type, robot_actions etc.
- Lab deliverable: screenshot of a successful Exercise III response, submitted on eDimension.

## 7. Project support slides (Lab 6 Part 2)
- Robot hotspots interfere when many robots are close; use RI_network. Per-user limit **35 Mbps** (local + internet). Group VC is at 192.168.10.(70 + group) = .84 for us. Use low-res RDP; prefer SSH + tmux and VS Code SSH.
- Compute: robot has limited CPU and no GPU. Class workstation (our group VC): 8 cores, 4 GB RAM, ask staff for more; a shared RTX 5060 GPU is available on request.
- Advice: local detectors (YOLO/OpenCV/CLIP) for fast simple detection, cloud VLM for scene understanding.
- Object localisation: pixel → depth (aligned point cloud) → camera frame → map via TF.
- Exploration: frontier exploration is the simple baseline, but the slides ask: what happens at stairs, uneven terrain, and curtains in the occupancy grid, and does exploring everything finish the mission?
- Suggested architecture: YOLO node, cloud VLM gateway node, mission controller, exploration node + Nav2. Record ROS bags to develop in parallel without the robot.
- Lite3 command reference = the DingTalk "Motion Host Communication Interface" doc.

## 8. Proposal (both courses 30.114 and 30.119)
- Due **Fri 6 Nov 2026**. One per group. Unlocks a **$1,500** budget for both courses.
- Must cover: system architecture; dog algorithms (navigation, exploration); how reasoning is done; drone design and launching mechanism; controller to guide the drone. Staff will give feedback; the final design may differ.

## 9. Schedule
- 23–26 Nov: testing in the Preparation Area and practice arena (practice ground arena + aerial target).
- 27 Nov 09:00–11:30 preliminary rounds; 13:00–14:00 final for top 4 (tentative); TL@SUTD programme after 14:00.
- Still TBC: cut-off time for robot work (26 Nov 23:59 or 27 Nov 07:00), network (likely RI_network, needed for VLM and scoring), arena size, slots, attempt length and restart rules, allowed intervention, tie-breakers, drone rules.
