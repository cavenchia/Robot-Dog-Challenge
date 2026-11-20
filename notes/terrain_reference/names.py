"""One name for each thing on the course (see docs/NAMING.md).

The same names are used for the Gazebo models, rosbag names, notes and scene-understanding
reports. Lowercase, words joined by underscores.

Two kinds of name:
  * thing names say what is physically there (terrain_troughs, stairs, room_kitchen, ...),
  * detector types (obstacles.yaml) say how to cross it. A type tuned for one cell carries that
    cell's name; terrain_cell is the general low cell crossed in General, course_step the edge
    of the course base. DETECTED_AS lists which types are a right answer for each thing.
"""

# Terrain cells. The first three are the lab's real cells (2026-11-03 sample layout); the last
# three are the booklet's photo, not seen in the lab yet.
TERRAIN = ('terrain_blocks', 'terrain_triangles', 'terrain_troughs',
           'terrain_slats', 'terrain_pipe', 'terrain_diagonal')
# Made-up cells for the Gazebo grid courses (lite3_crossing_sim/terrain_cells.py, 2026-11-10):
# not seen on the real course, only there to test the code on terrain it wasn't tuned for.
SIM_TERRAIN = ('terrain_gravel', 'terrain_stones', 'terrain_ramp', 'terrain_hurdles',
               'terrain_logs', 'terrain_washboard', 'terrain_tilted', 'terrain_checker',
               'terrain_platform', 'terrain_rubble')
TERRAIN = TERRAIN + SIM_TERRAIN
# Everything the dog crosses: the terrain cells, the stairs, curtains, and the edge of the
# course base (about 10 cm above the lab floor).
CROSSINGS = TERRAIN + ('stairs', 'curtain', 'course_step')

# Which detector types (obstacles.yaml) are a right answer for each thing, best first.
# The real triangles cell reads as terrain_blocks from the front (2026-11-05 bags); the trough
# cell sometimes as terrain_triangles (both are crossed in General).
DETECTED_AS = {
    'terrain_blocks': ('terrain_blocks',),
    'terrain_triangles': ('terrain_triangles', 'terrain_blocks', 'terrain_cell'),
    'terrain_troughs': ('terrain_cell', 'terrain_triangles'),
    'terrain_slats': ('terrain_cell', 'terrain_triangles'),
    'terrain_pipe': ('terrain_cell', 'terrain_triangles'),
    'terrain_diagonal': ('terrain_cell', 'terrain_triangles'),
    **{t: ('terrain_cell', 'terrain_triangles', 'terrain_blocks', 'course_step')
       for t in SIM_TERRAIN},
    'stairs': ('stairs',),
    'curtain': ('curtain',),
    'course_step': ('course_step',),
}

# Scene understanding. Rooms say where (the booklet scores "room type and location"); the
# labels below say what is inside one. A report reads like "survivor in room_kitchen at (x, y)".
# Extend the lists as the course shows more; keep the pattern.
ROOM_PREFIX = 'room_'
ROOMS = ('room_kitchen', 'room_market', 'room_medical', 'room_workshop', 'room_electrical')
SURVIVOR = 'survivor'          # one per person found; number them in reports: survivor_1, ...
QR_CODE = 'qr_code'            # the cue next to a survivor
HAZARD_PREFIX = 'hazard_'      # hazard_<sign>: hazard_electrical, hazard_wet_floor, hazard_fire

# Old names, still read from saved scenario files and older bags' notes.
RENAMED = {'terrain_box': 'terrain_triangles', 'block_field': 'terrain_blocks'}
# Gazebo / crossing-sim terrain_cell 'fill' values before 2026-11-06.
CELL_FILLS = {'slats': 'terrain_slats', 'pipe': 'terrain_pipe', 'diag': 'terrain_diagonal'}


def thing_name(o):
    """Thing name of a sim world entry ({'type': ..., ...}), also for files written before the
    2026-11-06 renames (terrain_box, terrain_cell + fill)."""
    t = o['type']
    if t == 'terrain_cell':
        return CELL_FILLS[o.get('fill', 'slats')]
    return RENAMED.get(t, t)
