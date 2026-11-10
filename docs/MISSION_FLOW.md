# Mission flow and who owns what

How the dog decides what to do, drawn from the code on `main`, and how the team splits and
merges work along those lines. Read [GETTING_STARTED.md](GETTING_STARTED.md) first for setup
and the GitHub rules.

Colour key used in every diagram:

| Colour | Owner | Area |
|---|---|---|
| blue | caven | mission, exploration, navigation, curtains, integration |
| green | Rithika | uneven terrain cells |
| orange | Iyaad | stairs |
| purple | Agnes | survivor search, rooms, QR, hazard (VLM) |
| grey | Daryl | drone |
| white | shared | everyone touches it, keep changes small |

## 1. The three layers

Our "behaviour tree" is three layers of plain Python. Arrows point from the user to the thing
it uses. Each box only talks to others through a ROS topic, action or the YAML, so each can be
tested alone.

```mermaid
flowchart TB
  subgraph L1["Layer 1: mission (what next?)"]
    MR["mission_runner.py<br/>steps from a mission YAML<br/>explore / cross / exit / goto"]
  end
  subgraph L2["Layer 2: skills (how?)"]
    CM["crossing_manager.py<br/>CrossObstacle action<br/>one obstacle, start to finish"]
    NAV["Nav2 + SLAM<br/>lite3_navigation"]
    SS["survivor search node<br/>(not written yet)"]
  end
  subgraph L3["Layer 3: perception (what is there?)"]
    DET["obstacle_detector.py + geometry.py<br/>types from obstacles.yaml"]
    YOLO["camera labels<br/>/obstacle_hints (nobody publishes yet)"]
  end
  subgraph CFG["config/obstacles.yaml: one entry per type"]
    STA["stairs entry"]
    TER["terrain entries"]
    CUR["curtain entry"]
  end
  DRONE["drone controller<br/>(separate system)"]

  MR -- "NavigateToPose goals" --> NAV
  MR -- "CrossObstacle goal" --> CM
  MR -. "/mission/state" .-> SS
  MR -. "/mission/state = COMPLETE" .-> DRONE
  CM -- "Nav2 to pre-stage" --> NAV
  MR -- "reads /obstacles, /obstacles/unexplored" --> DET
  CM -- "reads /obstacles" --> DET
  NAV -- "reads /obstacles/footprints" --> DET
  DET -- "reads /obstacle_hints" --> YOLO
  CM -- "tells it /obstacle_crossed" --> DET
  DET -- "how to recognise each type" --> CFG
  CM -- "how to cross each type" --> CFG

  classDef caven fill:#cfe2ff,stroke:#0d6efd,color:#000
  classDef agnes fill:#e2d9f3,stroke:#6f42c1,color:#000
  classDef daryl fill:#e9ecef,stroke:#6c757d,color:#000
  classDef shared fill:#fff,stroke:#333,color:#000
  classDef rithika fill:#d1e7dd,stroke:#198754,color:#000
  classDef iyaad fill:#ffe5d0,stroke:#fd7e14,color:#000
  class MR,NAV,CUR caven
  class TER rithika
  class STA iyaad
  class SS,YOLO agnes
  class DRONE daryl
  class CM,DET shared
```

`crossing_manager` and `obstacle_detector` are shared: stairs, terrain and curtains all run
through them. Each person's own numbers live in **their entry in
`config/obstacles.yaml`** (section 3).

## 2. Layer 1: the mission state machine

`mission_runner` runs the steps of a mission YAML in order and publishes where it is on
`/mission/state`. For the competition the mission is just:

```yaml
on_fail: operator
wait_for_start: true          # stand still until the teleop's g key
steps:
  - auto_mode: true
  - explore: {bounds: [-1.0, 12.0, -6.0, 6.0], timeout: 900}   # measured on the day
  - exit: {timeout: 120}
```

That file is `config/mission_auto.yaml`; [AUTO_RUN.md](AUTO_RUN.md) says how to start it.

Inside `explore`, every loop picks the cheapest target (frontier, obstacle to cross, unknown
thing to look at) by Nav2 plan length and goes there. The state names below are the exact
strings on `/mission/state`.

```mermaid
flowchart TD
  START([start]) --> WAIT["wait for Nav2 active"]
  WAIT -- "not active" --> FAILED([FAILED])
  WAIT --> GO["WAITING_START<br/>(wait_for_start: teleop g)"]
  GO --> STEP["STEP:i/n:kind<br/>next step from the YAML"]
  STEP -- explore --> EXPLORE
  STEP -- exit --> EXIT["EXIT<br/>leave through a gap seen while exploring"]
  STEP -- "cross / goto / gait / wait" --> OTHER["single step<br/>(testing missions)"]

  subgraph EXPLORE["EXPLORE (explore.py + mission_runner.do_explore)"]
    PICK{"pick cheapest target<br/>inside the bounds"}
    PICK -- "obstacle with an entry" --> XCROSS["EXPLORE:CROSS:type<br/>send CrossObstacle"]
    PICK -- "unknown obstacle" --> INSPECT["EXPLORE:INSPECT<br/>drive up, look 1.5 s"]
    PICK -- "open frontier" --> FRONT["EXPLORE:FRONTIER<br/>drive there, look 1 s"]
    PICK -- "frontier Nav2 can't reach" --> LOOK["EXPLORE:LOOK<br/>look at it from 1.3-2.4 m<br/>(finds curtains)"]
    PICK -- "nothing else: wall with unknown<br/>behind, never faced" --> WALL["EXPLORE:LOOK_WALL<br/>face it from 1.5 m<br/>(finds curtains passed side-on)"]
    WALL --> PICK
    XCROSS --> PICK
    INSPECT --> PICK
    FRONT --> PICK
    LOOK --> PICK
  end

  PICK -- "nothing left or timeout" --> STEP
  EXIT --> STEP
  OTHER --> STEP
  STEP -- "all steps done" --> DONE([COMPLETE])

  classDef caven fill:#cfe2ff,stroke:#0d6efd,color:#000
  classDef shared fill:#fff,stroke:#333,color:#000
  class WAIT,GO,STEP,EXIT,OTHER,PICK,INSPECT,FRONT,LOOK,WALL caven
  class XCROSS shared
```

### Recovery (wraps every step)

```mermaid
flowchart LR
  RUN["run step"] -- ok --> NEXT([next step])
  RUN -- failed --> R{"retries left?"}
  R -- yes --> RUN
  R -- no --> F{"on_fail"}
  F -- skip --> NEXT
  F -- stop --> FAILED([FAILED])
  F -- operator --> WO["WAITING_OPERATOR<br/>teleop r / n / k"]
  RUN -- "/manual_override true" --> P["PAUSED<br/>person drives"]
  RUN -- "stuck part-way up" --> WO
  P -- "handed back" --> WO
  WO -- "r retry" --> RUN
  WO -- "n skip" --> NEXT
  WO -- "k abort" --> FAILED
```

Inside `explore`, a failed crossing does not fail the step: that obstacle is tried twice,
then marked blocked and exploring goes on. Only "needs a person" (the dog stopped on the
obstacle) or the manual override stops the mission.

## 3. Layer 2: crossing one obstacle

`crossing_manager` runs the same phases for every obstacle type. **What differs per type
is data, not code:** the gait, speed, standoffs and segments in that type's entry in
`config/obstacles.yaml`. States are on `/crossing_manager/state`.

```mermaid
flowchart LR
  NP["NAV_TO_PRESTAGE<br/>Nav2 to ~1 m in front"] --> SQ["SQUARE_UP<br/>centre on the entry"]
  SQ --> AP["APPROACH<br/>straight to the edge"]
  AP --> S1["SETTLE"] --> SG["SWITCH_GAIT<br/>type's gait"]
  SG --> CR["CROSS<br/>segments, slow"]
  CR --> S2["SETTLE"] --> SB["SWITCH_BACK<br/>flat gait"]
  SB --> LK["LOOK<br/>stand 3 s"] --> D([DONE])
  AP -- "stall, little way on" --> BO["BACK_OUT"]
  CR -- "stall, little way on" --> BO
  BO --> NP
  CR -- "far on / too much tilt" --> NP2([stop: needs a person])
```

Type entries and owners in `config/obstacles.yaml`:

| Type | Gait | Owner |
|---|---|---|
| `stairs` | `rug_h_step` | Iyaad |
| `terrain_cell`, `terrain_triangles`, `terrain_blocks` | `rug_general` / `rug_h_step` | Rithika |
| `curtain` | `flat_slow`, push through | caven |
| `course_step` (the course base edge) | `rug_general` | caven |

## 4. Dividing the work

Split along the arrows in section 1: each person owns a box and agrees the **interface**
(topic, message, YAML key or function) with whoever is on the other end of each arrow. Inside
the box they can change anything.

| Person | Owns (change freely) | Interface they must keep working | Tested with |
|---|---|---|---|
| caven | `mission_runner.py`, `explore.py`, `lite3_navigation/`, curtain entry | `/mission/state` strings, mission YAML step names | Gazebo practice, sim scenarios |
| Rithika | the terrain entries in `obstacles.yaml` (sizes, thresholds, gait, segments) | the `Obstacle` message fields: `type`, `entry_pose`, `depth` | `test_course_base.py`, `test_arena_geometry.py`, bag replay of a cell recording |
| Iyaad | the `stairs` entry in `obstacles.yaml` (sizes, thresholds, gait, segments) | same `Obstacle` fields | `test_geometry.py`, bag replay of `stairs1` |
| Agnes | a new package, e.g. `lite3_scene` (survivor / room / QR / hazard via the VLM) and any YOLO node | reads `/mission/state` and the camera; publishes `/obstacle_hints` (exists) and a findings topic (to agree) | bag replay of camera frames, VLM server |
| Daryl | drone controller, its own repo folder or package | starts when `/mission/state` is `COMPLETE` (to agree) | drone bench tests |

Rules of thumb:

- **Shared files** (`crossing_manager.py`, `obstacle_detector.py`, the shared parts of
  `geometry.py`): small changes only, and tag caven on the PR. A new behaviour for one type
  should be a new YAML field with a default that keeps the other types as they are.
- **New topics or message fields:** write the proposal in the PR description first, and tag
  everyone on the other end of the arrow.
- **Agnes's hook in:** the mission already stops to look in `LOOK` (after each crossing),
  `EXPLORE:INSPECT`, `EXPLORE:LOOK` and after each `EXPLORE:FRONTIER`. A scene node can
  watch `/mission/state` and grab a frame each time one of these starts. No mission change
  is needed for a first version. If it later needs the dog to go to a spot (a room door),
  that becomes a new explore target kind (section 6).

## 5. Merging the work

1. Everyone works on `<name>/<topic>` branches and opens a **draft PR** on day one
   ([GETTING_STARTED.md section 6](GETTING_STARTED.md#6-how-we-use-github)).
2. Before marking it ready, the author runs and pastes into the PR:
   - the quick tests: `PYTHONPATH=src/lite3_obstacle_crossing:src/lite3_navigation python3 -m pytest -q src/lite3_obstacle_crossing/test src/lite3_navigation/test`
   - for detector or `obstacles.yaml` changes: a bag replay before and after
     (`tools/bag_replay/`), with the `.png` top view attached
   - for mission or crossing changes: the Docker suite (`test_support/run_tests.sh`) or a
     Gazebo practice run
3. caven reviews. A teammate whose interface is touched reviews too.
4. caven merges, **one PR at a time**, and re-runs the quick tests on `main` after each.
   Then everyone runs `git pull origin main` into their branch.
5. Robot time tests `main` plus at most one branch. If a branch works on the dog, merge it
   that day and tag `main` (`robot-ok-<date>`), so there is always a known-good version to
   fall back to.
6. From the practice week (23 Nov) on, only fixes merge. No new features after 25 Nov.

## 6. Changing the decision hierarchy

Think of it as three levels, each a different place in the code:

| Level | Question | Where to change it |
|---|---|---|
| Mission phases | in what order? (explore, then exit) | the mission YAML, no code |
| Sub-tasks | what to do next inside a phase? | `mission_runner.explore_targets` (what counts as a target) and the cost in `do_explore` (which wins) |
| Recovery | what if it fails? | `retries` / `on_fail` in the YAML; per-obstacle back-out in `crossing_manager` and `obstacles.yaml` |

Examples:

- **Add a phase** (say, "go to the drone launch area"): add a `goto` or `exit` step to the
  mission YAML. For a new kind of step, add a `do_<kind>` method and one line in
  `run_step`. It gets retries, override and `on_fail` for free from `run_with_recovery`.
- **Add a sub-task** (say, "visit each room door so the VLM can look in"): return a new
  target kind from `explore_targets`, give it a cost (like `gateway_bonus` does for
  obstacles), and handle it in the `if kind == ...` chain in `do_explore` with its own
  `set_state('EXPLORE:<NAME>')`.
- **Change priorities** (say, "survivors before obstacles"): change the costs, not the
  structure. `gateway_bonus` in the explore step already makes obstacles cheaper than
  frontiers.
- **Change recovery:** first try the YAML (`retries`, `on_fail`, `cross_attempts`,
  `backout_max_dist`). Code only if a new kind of failure needs a new reaction.

Then update the diagrams here in the same PR, so this page always matches `main`.

## 7. Why not a behaviour tree (BehaviorTree.CPP / Groot)?

The structure above already is a small behaviour tree written in Python: a sequence of
steps, a selector that picks a target, and retry/fallback around each step. Rewriting it in
BehaviorTree.CPP three weeks before the competition would throw away the tested code and
the sim scenarios.

Groot and Nav2 on our ROS 2 version: we run **ROS 2 Humble**. Humble's Nav2 uses its own
behaviour tree (inside `bt_navigator`, for "plan, follow, recover") built on
BehaviorTree.CPP v3. Groot 2 targets BehaviorTree.CPP v4, which Nav2 moved to only in later
ROS 2 releases, and live Groot 2 monitoring was added to Nav2 later still. So on Humble,
Groot can open Nav2's tree XML to look at it, but cannot watch it run live. Our own mission
logic isn't a BehaviorTree.CPP tree, so Groot can't show it either: watch
`/mission/state` and `/crossing_manager/state` instead (`ros2 topic echo`).
