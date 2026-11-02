"""Builds a Gazebo Fortress world (SDF) for a scenario: the obstacles, optional arena walls and the
Lite3 with a simulated Livox Mid-360 and Orbbec Gemini 335.

The obstacle geometry is the same as the heightfield in lite3_crossing_sim/world.py (which the
kinematic driver uses for foot heights and gait limits), so what the sensors see and what the
feet step on agree. Each obstacle is built in its own frame: x = crossing direction starting at
the entry face, y = left along the face, the model origin at the centre of the face on the floor.
"""

import math

# Sensor mounts on base_link (x, y, z, pitch_down_deg). base_link is the body centre, 0.30 m
# above the feet. Measure these on unit 07 and keep them in step with robot_params.yaml / TF.
GEMINI_MOUNT = (0.30, 0.0, 0.12, 25.0)     # on the head, looking down at the floor ahead
MID360_MOUNT = (0.12, 0.0, 0.15, 0.0)      # caged dome at the front of the back, upright

# Orbbec Gemini 335: 90 x 65 deg depth FOV, 0.26 m minimum range. Real stereo depth noise grows
# with range; a flat 6 mm is about right at 1-2 m where the detector works.
GEMINI = dict(hfov_deg=90.0, width=200, height=127, near=0.26, far=6.0, rate=10, noise=0.006)
# Livox Mid-360: 360 deg x (-7 .. +52 deg), ~200k points/s at 10 Hz, range precision ~2 cm.
# The real scan pattern is non-repetitive; a 1 deg grid gives about the same point density.
MID360 = dict(h_samples=360, v_samples=60, v_min_deg=-7.0, v_max_deg=52.0, near=0.1, far=40.0,
              rate=10, noise=0.01)

OSB = '0.80 0.62 0.38 1'
ALU = '0.78 0.80 0.82 1'


def _f(*v):
    return ' '.join(f'{x:.4f}' for x in v)


def _box(name, size, pose, color, collide=True):
    """A box visual (+ collision); pose = (x, y, z, roll, pitch, yaw) of the box centre."""
    geom = f'<geometry><box><size>{_f(*size)}</size></box></geometry>'
    mat = f'<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>'
    col = f'<collision name="{name}_c"><pose>{_f(*pose)}</pose>{geom}</collision>' if collide else ''
    return f'<visual name="{name}"><pose>{_f(*pose)}</pose>{geom}{mat}</visual>{col}'


def stairs_parts(width=0.80):
    """Aluminium platform: 15 cm step (18 deep), 25 cm top (14 deep), 15 cm step down (18 deep),
    thin handrail uprights at the corners of the top. Matches World.add_stairs."""
    p = []
    p.append(_box('step_up', (0.18, width, 0.15), (0.09, 0, 0.075, 0, 0, 0), ALU))
    p.append(_box('top', (0.14, width, 0.25), (0.25, 0, 0.125, 0, 0, 0), ALU))
    p.append(_box('step_down', (0.18, width, 0.15), (0.41, 0, 0.075, 0, 0, 0), ALU))
    i = 0
    for pu in (0.18, 0.30):
        for pv in (width / 2 + 0.03, -width / 2 - 0.03):
            p.append(_box(f'post{i}', (0.03, 0.03, 1.0), (pu + 0.015, pv, 0.5, 0, 0, 0), ALU))
            i += 1
    return ''.join(p)


def terrain_box_parts(width=1.6, depth=1.6, ramp_deg=15.0):
    """OSB box: 10 cm base/rim (3 cm deep), right half a 20 cm ledge, left half a ramp up from rim
    height to the middle and back down, 60 cm side walls. Matches World.add_terrain_box."""
    rim, wall = 0.03, 0.03
    t = math.radians(ramp_deg)
    p = [_box('base', (depth, width, 0.10), (depth / 2, 0, 0.05, 0, 0, 0), OSB)]
    core_w = width / 2 - wall
    p.append(_box('ledge', (depth - 2 * rim, core_w, 0.20), (depth / 2, -core_w / 2, 0.10, 0, 0, 0),
                  OSB))
    # Two ramp slabs: top surfaces follow 0.10 + tan(t) * distance from the nearer rim.
    run = depth / 2 - rim
    length = run / math.cos(t)
    thick = 0.08
    for name, sign in (('ramp_up', 1.0), ('ramp_down', -1.0)):
        u_mid = rim + run / 2 if sign > 0 else depth - rim - run / 2
        z_top = 0.10 + math.tan(t) * run / 2
        # surface normal (rising along +u for the first ramp, along -u for the second)
        nx, nz = -sign * math.sin(t), math.cos(t)
        cx, cz = u_mid - nx * thick / 2, z_top - nz * thick / 2
        p.append(_box(name, (length, core_w, thick), (cx, core_w / 2, cz, 0, -sign * t, 0), OSB))
    for name, sign in (('wall_left', 1.0), ('wall_right', -1.0)):
        p.append(_box(name, (depth, wall, 0.60), (depth / 2, sign * (width / 2 - wall / 2), 0.30,
                                                   0, 0, 0), OSB))
    return ''.join(p)


def obstacle_model(i, o):
    kind = o['type']
    parts = {'stairs': stairs_parts, 'terrain_box': terrain_box_parts}[kind]()
    yaw = math.radians(o.get('yaw_deg', 0.0))
    return (f'<model name="{kind}_{i}"><static>true</static><pose>{_f(o["x"], o["y"], 0, 0, 0, yaw)}'
            f'</pose><link name="link">{parts}</link></model>')


def arena_model(arena):
    """arena = {xmin, xmax, ymin, ymax, height}: four thin walls around the course."""
    if not arena:
        return ''
    x0, x1, y0, y1 = arena['xmin'], arena['xmax'], arena['ymin'], arena['ymax']
    h, t = arena.get('height', 0.6), 0.05
    cx, cy, lx, ly = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    walls = [
        _box('north', (lx + 2 * t, t, h), (cx, y1 + t / 2, h / 2, 0, 0, 0), '0.6 0.6 0.65 1'),
        _box('south', (lx + 2 * t, t, h), (cx, y0 - t / 2, h / 2, 0, 0, 0), '0.6 0.6 0.65 1'),
        _box('east', (t, ly, h), (x1 + t / 2, cy, h / 2, 0, 0, 0), '0.6 0.6 0.65 1'),
        _box('west', (t, ly, h), (x0 - t / 2, cy, h / 2, 0, 0, 0), '0.6 0.6 0.65 1'),
    ]
    return f'<model name="arena"><static>true</static><link name="link">{"".join(walls)}</link></model>'


def lite3_model(start, body_height=0.30):
    """Lite3 body (visual only, no collisions, no gravity: it is moved by the KinematicPose plugin)
    with the two sensors. Robot visuals carry visibility flag 0x2 and the sensors only see 0x1,
    so the dog does not see its own legs (the real drivers need a self-filter for that)."""
    x, y, yaw_deg = start
    grey, dark = '0.25 0.25 0.28 1', '0.1 0.1 0.1 1'

    def vis(name, size, pose, color):
        return (f'<visual name="{name}"><pose>{_f(*pose)}</pose><geometry><box><size>{_f(*size)}'
                f'</size></box></geometry><material><ambient>{color}</ambient><diffuse>{color}'
                f'</diffuse></material><visibility_flags>2</visibility_flags></visual>')

    body = [vis('trunk', (0.44, 0.22, 0.11), (0, 0, 0, 0, 0, 0), grey),
            vis('head', (0.08, 0.16, 0.08), (0.26, 0, 0.03, 0, 0, 0), dark),
            vis('dome', (0.08, 0.08, 0.07), (MID360_MOUNT[0], 0, 0.09, 0, 0, 0), dark)]
    for i, (fx, fy) in enumerate([(0.24, 0.13), (0.24, -0.13), (-0.24, 0.13), (-0.24, -0.13)]):
        body.append(vis(f'thigh{i}', (0.04, 0.04, 0.16), (fx - 0.03, fy, -0.09, 0, 0.35, 0), dark))
        body.append(vis(f'shin{i}', (0.03, 0.03, 0.17), (fx, fy, -0.22, 0, -0.35, 0), dark))

    gx, gy, gz, gp = GEMINI_MOUNT
    g = GEMINI
    gemini = (
        f'<sensor name="gemini" type="depth_camera"><pose>{_f(gx, gy, gz, 0, math.radians(gp), 0)}'
        f'</pose><topic>lite3/gemini</topic><update_rate>{g["rate"]}</update_rate>'
        f'<camera><horizontal_fov>{math.radians(g["hfov_deg"]):.4f}</horizontal_fov>'
        f'<image><width>{g["width"]}</width><height>{g["height"]}</height><format>R_FLOAT32</format>'
        f'</image><clip><near>{g["near"]}</near><far>{g["far"]}</far></clip>'
        f'<noise><type>gaussian</type><mean>0</mean><stddev>{g["noise"]}</stddev></noise>'
        f'<visibility_mask>1</visibility_mask></camera></sensor>')
    lx, ly, lz, _ = MID360_MOUNT
    m = MID360
    mid360 = (
        f'<sensor name="mid360" type="gpu_lidar"><pose>{_f(lx, ly, lz, 0, 0, 0)}</pose>'
        f'<topic>lite3/mid360</topic><update_rate>{m["rate"]}</update_rate><lidar><scan>'
        f'<horizontal><samples>{m["h_samples"]}</samples><resolution>1</resolution>'
        f'<min_angle>{-math.pi:.5f}</min_angle><max_angle>{math.pi:.5f}</max_angle></horizontal>'
        f'<vertical><samples>{m["v_samples"]}</samples><resolution>1</resolution>'
        f'<min_angle>{math.radians(m["v_min_deg"]):.5f}</min_angle>'
        f'<max_angle>{math.radians(m["v_max_deg"]):.5f}</max_angle></vertical></scan>'
        f'<range><min>{m["near"]}</min><max>{m["far"]}</max><resolution>0.01</resolution></range>'
        f'<noise><type>gaussian</type><mean>0</mean><stddev>{m["noise"]}</stddev></noise>'
        f'<visibility_mask>1</visibility_mask></lidar></sensor>')
    return (
        f'<model name="lite3"><pose>{_f(x, y, body_height, 0, 0, math.radians(yaw_deg))}</pose>'
        f'<link name="base_link"><gravity>false</gravity><inertial><mass>12</mass><inertia>'
        f'<ixx>0.1</ixx><iyy>0.3</iyy><izz>0.3</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>'
        f'</inertial>{"".join(body)}{gemini}{mid360}</link>'
        f'<plugin filename="lite3_kinematic_pose" name="lite3_gazebo_sim::KinematicPose">'
        f'<topic>/model/lite3/set_pose</topic></plugin></model>')


def build_world_sdf(scenario):
    """SDF text for a scenario dict (keys: world, start, optional arena)."""
    obstacles = ''.join(obstacle_model(i, o) for i, o in enumerate(scenario['world']))
    return f'''<?xml version="1.0"?>
<sdf version="1.8">
<world name="course">
  <physics name="kinematic" type="ignored"><max_step_size>0.01</max_step_size>
    <real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
  <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
    <render_engine>ogre2</render_engine></plugin>
  <plugin filename="ignition-gazebo-scene-broadcaster-system"
          name="ignition::gazebo::systems::SceneBroadcaster"/>
  <plugin filename="ignition-gazebo-user-commands-system"
          name="ignition::gazebo::systems::UserCommands"/>
  <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.8 0.85 0.9 1</background></scene>
  <light type="directional" name="sun"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
    <diffuse>0.9 0.9 0.9 1</diffuse><direction>-0.4 0.2 -0.9</direction></light>
  <model name="floor"><static>true</static><link name="link">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry></collision>
    <visual name="v"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
      <material><ambient>0.45 0.45 0.45 1</ambient><diffuse>0.45 0.45 0.45 1</diffuse></material></visual>
  </link></model>
  {arena_model(scenario.get('arena'))}
  {obstacles}
  {lite3_model(scenario['start'])}
</world>
</sdf>
'''
