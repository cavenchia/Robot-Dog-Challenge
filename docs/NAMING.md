# Names for things on the course

Each thing on the course has one name. We use the same name for Gazebo models, rosbags, notes,
RViz labels and scene-understanding reports. Names are lowercase, with words joined by
underscores. The list lives in code in
[`lite3_obstacle_crossing/names.py`](../src/lite3_obstacle_crossing/lite3_obstacle_crossing/names.py),
and `test_names.py` checks it against `obstacles.yaml`.

## Things the dog crosses

| Name | What it is | Detector type it should get (gait) |
|---|---|---|
| `terrain_blocks` | ~13 cm square blocks at mixed heights (the lab's block cell) | `terrain_blocks` (H-Step) |
| `terrain_triangles` | ramps ("triangles") and a ledge (the lab's ramp cell) | `terrain_triangles` (General). The real cell reads as `terrain_blocks` from the front (H-Step) |
| `terrain_troughs` | 4 sunken troughs, 17 cm wide and 10 cm deep, across the way | `terrain_cell` (General) |
| `terrain_slats` | booklet cell: slats across the floor (not seen in the lab yet) | `terrain_cell` (General) |
| `terrain_pipe` | booklet cell: a pipe lying across (not seen yet) | `terrain_cell` (General) |
| `terrain_diagonal` | booklet cell: diagonal slats over a mat (not seen yet) | `terrain_cell` (General) |
| `stairs` | the aluminium platform with handrails | `stairs` (H-Step) |
| `curtain` | cloth panels hanging in a doorway | `curtain` (flat, pushed through) |
| `course_step` | the ~10 cm edge of the course base, seen from the lab floor | `course_step` (General, short) |

A new kind of cell gets the name `terrain_<what is in it>`.

**Thing name vs detector type.** A thing name says what is physically there. A detector type
(`config/obstacles.yaml`, the `type` in `/obstacles`) says how the dog will cross it. When a
detector rule is made for one cell, it uses that cell's name: `terrain_blocks`,
`terrain_triangles`, `stairs` and `curtain`. `terrain_cell` is the general type for low cells
crossed in General. The table above shows which detector types count as right for each thing
(`names.DETECTED_AS`). The Gazebo practice scorer uses that table too.

## Scene understanding

A report names two things: **where** (the room) and **what** (the things found in it).

- **Rooms:** `room_<type>`: `room_kitchen`, `room_market`, `room_medical`, `room_workshop`,
  `room_electrical`. The booklet scores "room type and location", and its mission tasks name
  rooms by type ("the room for food preparation" is `room_kitchen`). Add new types in the same
  pattern.
- **Survivors:** `survivor`, numbered in reports in the order they are found: `survivor_1`,
  `survivor_2`.
- **QR codes:** `qr_code`, the cue next to a survivor. Report the decoded text with it.
- **Hazards:** `hazard_<sign>`: `hazard_electrical`, `hazard_wet_floor`, `hazard_fire`. Use
  the sign's name from the list the marshals hand out on the day.
- **Objects:** plain names for what they are: `first_aid_kit`, `shopping_trolley`,
  `fire_extinguisher`.

So a report reads like: `survivor_1 in room_kitchen at (3.2, 1.4)`, or
`hazard_electrical in room_electrical at (5.0, 0.8)`. Ask the VLM for JSON with these names as
values (`room_type: room_kitchen`), and check what it returns against the list.

## Rosbags

`<MMDD>_<thing>_<what>_<take>`, all lowercase, with no spaces. Examples:

- `1106_terrain_troughs_approach_1`: walking up to the trough cell, first take.
- `1106_stairs_cross_2`
- `1106_room_kitchen_spin_1`
- `1106_samplelayout_run_1`: for a whole course, use `samplelayout` (the lab layout) or
  `arena` (the competition arena) in the thing's place.

Write one line per bag in [`notes/rosbags.md`](../notes/rosbags.md).

## Gazebo

Scenario files use thing names as the obstacle `type`, and each Gazebo model is called
`<thing>_<index>` (for example `terrain_troughs_3`). `terrain_blocks` and `terrain_troughs` are
built to the lab's measurements (`terrain_blocks` takes a `seed` for its block heights). Random
arenas use the booklet cells by default. To get the lab cells, run
`random_arena --terrain-kinds terrain_blocks terrain_troughs`. Expect the blocks to be walked
round rather than crossed until `max_rough_entry_step` is raised (see notes/obstacles.md).

## Old names (before 6 Nov 2026)

| Old | New |
|---|---|
| `block_field` (detector type) | `terrain_blocks` |
| `terrain_box` (detector type and sim model) | `terrain_triangles` |
| sim `terrain_cell` with `fill: slats / pipe / diag` | `terrain_slats` / `terrain_pipe` / `terrain_diagonal` |
| "wedge cell", "ramp box", "OSB box" (notes) | `terrain_triangles` |
| "trough/slat cell" (notes) | `terrain_troughs` |
| "market room", "market (kitchen) scene" (notes) | `room_kitchen` |

The older notes and bag logs still use the old names. Scenario files that use the old names
still load.
