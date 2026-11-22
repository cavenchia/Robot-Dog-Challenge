"""Turn nav2_params.yaml (heights above the floor) into the frames Nav2 works in.

The costmap voxel layers take z in their global frame (odom for the local costmap, map for the
global one; both share odom's z because slam_toolbox tracks base_flat, see flat_frame.py), the
collision monitor takes z in base_link, and pointcloud_to_laserscan takes z in its target frame
(base_flat, which lies on odom's z = 0 plane). Writing every height "above the
floor" in the YAML and shifting them here means only two numbers change between the sim and the
robot: odom_floor_z (z of the floor in odom) and base_height (base_link above the floor).

No ROS imports, so the tests run anywhere.
"""

import copy

import yaml

VOXEL_LAYER_KEYS = ('origin_z', 'max_obstacle_height')
VOXEL_SOURCE_KEYS = ('min_obstacle_height', 'max_obstacle_height')
CM_SOURCE_KEYS = ('min_height', 'max_height')


def _costmap_params(params, name):
    return params.get(name, {}).get(name, {}).get('ros__parameters', {})


def shift_heights(params, odom_floor_z=0.0, base_height=0.30):
    """Return a copy of a Nav2 params dict with floor-relative heights moved into frame z."""
    out = copy.deepcopy(params)
    for name in ('local_costmap', 'global_costmap'):
        cm = _costmap_params(out, name)
        for plugin in cm.get('plugins', []):
            layer = cm.get(plugin, {})
            if 'VoxelLayer' not in str(layer.get('plugin', '')) and \
                    'ObstacleLayer' not in str(layer.get('plugin', '')):
                continue
            for k in VOXEL_LAYER_KEYS:
                if k in layer:
                    layer[k] = float(layer[k]) + odom_floor_z
            for src in str(layer.get('observation_sources', '')).split():
                s = layer.get(src, {})
                for k in VOXEL_SOURCE_KEYS:
                    if k in s:
                        s[k] = float(s[k]) + odom_floor_z
    cm = out.get('collision_monitor', {}).get('ros__parameters', {})
    for src in cm.get('observation_sources', []):
        s = cm.get(src, {})
        if s.get('type') == 'pointcloud':
            for k in CM_SOURCE_KEYS:
                if k in s:
                    s[k] = float(s[k]) - base_height
    return out


def set_use_sim_time(params, value):
    for node in params.values():
        if isinstance(node, dict):
            if 'ros__parameters' in node:
                node['ros__parameters']['use_sim_time'] = bool(value)
            else:
                set_use_sim_time(node, value)
    return params


def set_cmd_vel_out(params, topic):
    """The topic at the end of the chain (collision_monitor output): what drives the dog."""
    if topic:
        params['collision_monitor']['ros__parameters']['cmd_vel_out_topic'] = topic
    return params


def set_cloud_topics(params, mapping):
    """Point the costmap voxel layers and the collision monitor at other cloud topics
    ({'/livox/points': '/lite3_nav/gated/livox', ...}): terrain_gate's output."""
    if not mapping:
        return params
    for name in ('local_costmap', 'global_costmap'):
        cm = _costmap_params(params, name)
        for plugin in cm.get('plugins', []):
            layer = cm.get(plugin, {})
            for src in str(layer.get('observation_sources', '')).split():
                s = layer.get(src, {})
                if s.get('topic') in mapping:
                    s['topic'] = mapping[s['topic']]
    cm = params.get('collision_monitor', {}).get('ros__parameters', {})
    for src in cm.get('observation_sources', []):
        s = cm.get(src, {})
        if s.get('topic') in mapping:
            s['topic'] = mapping[s['topic']]
    return params


def set_cm_cloud_topics(params, mapping):
    """Point only the collision monitor's sources at other topics (body_crop's output), after
    set_cloud_topics: {'/lite3_nav/gated/livox': '/lite3_nav/cm/livox'}."""
    cm = params.get('collision_monitor', {}).get('ros__parameters', {})
    for src in cm.get('observation_sources', []):
        s = cm.get(src, {})
        if mapping and s.get('topic') in mapping:
            s['topic'] = mapping[s['topic']]
    return params


def cm_topic(params, source):
    """The topic a collision monitor source reads (after the rewrites)."""
    return params['collision_monitor']['ros__parameters'][source]['topic']


def apply_overlay(params, overlay):
    """Merge overlay into params (in place) key by key; returns params.

    A dict in the overlay with `_replace: true` replaces the entry instead of merging into it
    (nav2_lite.yaml swaps MPPI's FollowPath for Regulated Pure Pursuit: none of MPPI's keys may
    survive)."""
    for k, v in (overlay or {}).items():
        if isinstance(v, dict) and v.get('_replace'):
            params[k] = {kk: copy.deepcopy(vv) for kk, vv in v.items() if kk != '_replace'}
        elif isinstance(v, dict) and isinstance(params.get(k), dict):
            apply_overlay(params[k], v)
        else:
            params[k] = copy.deepcopy(v)
    return params


def rewrite(path_in, path_out, odom_floor_z=0.0, base_height=0.30, use_sim_time=False,
            cmd_vel_out=None, cloud_topics=None, cm_topics=None, overlay=None):
    """overlay: a second YAML (nav2_lite.yaml) merged over path_in before anything else."""
    with open(path_in) as f:
        params = yaml.safe_load(f)
    if overlay:
        with open(overlay) as f:
            apply_overlay(params, yaml.safe_load(f))
    params = set_use_sim_time(shift_heights(params, odom_floor_z, base_height), use_sim_time)
    params = set_cmd_vel_out(params, cmd_vel_out)
    params = set_cloud_topics(params, cloud_topics)
    params = set_cm_cloud_topics(params, cm_topics)
    with open(path_out, 'w') as f:
        yaml.safe_dump(params, f, sort_keys=False)
    return params


def scan_slice(odom_floor_z, floor_min=0.30, floor_max=0.42):
    """pointcloud_to_laserscan min/max height in base_flat for a slice floor_min..floor_max above
    the floor: walls and props, not the floor, not the low obstacles (those are the costmap's job).
    0.30, not 0.20: the triangles' 22 cm ridge drew a wall across a run of cells on the SLAM map
    and the dog stopped on it (Gazebo mixed course 18); walls are 45-55 cm.
    0.42, not 0.90: the course walls are 45 cm above the cell floor and the LiDAR about 43 cm,
    so a point higher than the wall beyond it (the hall) was reached by a ray over the wall,
    and SLAM cleared the wall cells under it: open floor "seen" through side walls, exits
    tried through them (4x6b_boards rounds 138-139: "gap 100% seen free" over the boards on
    518, side-wall exits on most seeds). Below the LiDAR, a point beyond a wall is only seen
    through a real opening.

    base_flat is level and on odom's z = 0 plane, so the slice stays level when the body pitches
    (in base_link a 5 deg pitch moves the slice edge 26 cm at 3 m, into the floor or over the
    walls), and the floor is at odom_floor_z in it."""
    return floor_min + odom_floor_z, floor_max + odom_floor_z
