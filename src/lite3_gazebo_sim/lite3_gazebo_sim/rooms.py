"""Scene rooms for the sim (preview, caven 2026-11-12): a small fixed set of room types, each a
few big props about as wide and tall as a cell wall, reused across courses like the terrain cell
models. A room fills a dead-end cell (one open side): the props stand against the back wall,
facing the way in, and the survivor panel sits on the front of the biggest prop.

Room names follow docs/NAMING.md (room_<type>). Only used when a course is made with rooms
(`challenge_course --shortcut --rooms 3`); courses without the option are unchanged.

Frame of a room: origin on the floor (platform top) at the middle of the back wall's inner face,
u into the cell towards the open side, v to the left looking from the back wall, z up.
"""

# colours (r g b a)
WHITE = '0.95 0.95 0.95 1'
GREY = '0.55 0.57 0.60 1'
DARK = '0.15 0.15 0.15 1'
STEEL = '0.78 0.80 0.83 1'
RED = '0.85 0.10 0.10 1'
BLUE = '0.30 0.55 0.85 1'
PALE_BLUE = '0.70 0.85 0.95 1'
WOOD = '0.72 0.55 0.33 1'
ORANGE = '0.95 0.50 0.10 1'
YELLOW = '0.98 0.82 0.10 1'
GREEN = '0.30 0.65 0.35 1'

# name -> list of (part name, (du, dv, dz) size, (u, v, z) centre, colour). Sizes in metres; the
# cell is 1.0 m with 5 cm walls (0.95 m inside). Heights below are drawn for a 0.5 m wall and
# scaled to the real 0.45 m after the table, so the biggest prop is as large as its wall.
ROOMS = {
    'room_medical': [            # hospital bed along the back wall, red-cross headboard, cabinet
        ('headboard', (0.04, 0.90, 0.50), (0.02, 0.0, 0.25), WHITE),
        ('cross_v', (0.01, 0.10, 0.30), (0.045, 0.0, 0.33), RED),
        ('cross_h', (0.01, 0.30, 0.10), (0.045, 0.0, 0.33), RED),
        ('bed_frame', (0.42, 0.90, 0.22), (0.25, 0.0, 0.11), GREY),
        ('mattress', (0.40, 0.88, 0.10), (0.25, 0.0, 0.27), WHITE),
        ('pillow', (0.30, 0.20, 0.06), (0.25, 0.30, 0.35), PALE_BLUE),
        ('cabinet', (0.25, 0.20, 0.40), (0.60, 0.36, 0.20), WHITE),
        ('cabinet_cross', (0.01, 0.10, 0.10), (0.60, 0.255, 0.30), RED),
    ],
    'room_kitchen': [            # counter with hob and sink, tall fridge in the corner
        ('counter', (0.40, 0.62, 0.42), (0.20, -0.14, 0.21), WOOD),
        ('worktop', (0.42, 0.64, 0.03), (0.21, -0.14, 0.435), DARK),
        ('hob_1', (0.12, 0.12, 0.01), (0.20, -0.32, 0.455), RED),
        ('hob_2', (0.12, 0.12, 0.01), (0.20, -0.16, 0.455), RED),
        ('sink', (0.22, 0.20, 0.01), (0.20, 0.06, 0.455), STEEL),
        ('fridge', (0.40, 0.28, 0.50), (0.20, 0.31, 0.25), STEEL),
        ('fridge_door', (0.01, 0.26, 0.02), (0.405, 0.31, 0.30), DARK),
    ],
    'room_bathroom': [           # bathtub along the back wall, toilet with a mirror above it
        ('tub', (0.42, 0.90, 0.32), (0.21, 0.0, 0.16), WHITE),
        ('water', (0.34, 0.80, 0.01), (0.21, 0.0, 0.325), BLUE),
        ('tiles', (0.02, 0.90, 0.18), (0.01, 0.0, 0.41), PALE_BLUE),
        ('toilet_tank', (0.16, 0.10, 0.30), (0.62, 0.42, 0.15), WHITE),
        ('toilet_bowl', (0.24, 0.18, 0.20), (0.62, 0.30, 0.10), WHITE),
        ('mirror', (0.30, 0.02, 0.18), (0.62, 0.465, 0.40), PALE_BLUE),  # 2026-11-13: off the
        # other side wall, so that wall is clear for a survivor or QR code
    ],
    'room_workshop': [           # workbench, pegboard on the wall, red tool chest
        ('pegboard', (0.03, 0.90, 0.50), (0.015, 0.0, 0.25), WOOD),
        ('bench_top', (0.38, 0.90, 0.05), (0.22, 0.0, 0.33), ORANGE),
        ('bench_legs', (0.34, 0.86, 0.30), (0.22, 0.0, 0.15), DARK),
        ('vice', (0.10, 0.10, 0.08), (0.36, -0.30, 0.395), GREY),
        ('chest', (0.30, 0.25, 0.42), (0.60, -0.33, 0.21), RED),
    ],
    'room_electrical': [         # switchgear cabinets with hazard stripes and a warning sign
        ('cabinets', (0.32, 0.90, 0.50), (0.16, 0.0, 0.25), GREY),
        ('door_gap', (0.01, 0.01, 0.46), (0.325, 0.0, 0.25), DARK),
        ('stripe', (0.01, 0.90, 0.06), (0.325, 0.0, 0.04), YELLOW),
        ('sign', (0.01, 0.16, 0.14), (0.325, -0.22, 0.38), YELLOW),
        ('sign_mark', (0.012, 0.03, 0.08), (0.326, -0.22, 0.38), DARK),
        ('cable_drum', (0.25, 0.25, 0.25), (0.60, 0.33, 0.125), GREEN),
    ],
}
# the props were drawn for walls 0.5 m above the platform; the walls are 0.45 m above the cell
# floor (0.55 m from the ground, caven 2026-11-12), so no prop stands above the wall
WALL_ABOVE_FLOOR = 0.45
ROOMS = {k: [(n, (s[0], s[1], s[2] * 0.9), (c[0], c[1], c[2] * 0.9), col) for n, s, c, col in parts]
         for k, parts in ROOMS.items()}
ROOM_TYPES = tuple(ROOMS)

# where the survivor panel goes: the front face of the room's biggest prop, u from the back wall
PANEL_U = {'room_medical': 0.465, 'room_kitchen': 0.43, 'room_bathroom': 0.43,
           'room_workshop': 0.42, 'room_electrical': 0.33}


def footprint(kind):
    """Depth the room's props take from the back wall (m)."""
    return max(c[0] + s[0] / 2 for _, s, c, _ in ROOMS[kind])
