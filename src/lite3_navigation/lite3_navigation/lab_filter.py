"""Run the lab's launch file without its Nav2 and SLAM.

The course's `ros2 launch lite3_launcher lite3.launch.py slam:=True` is the known-good base layer
(drivers, FAST-LIO odometry, twist_mux, ...), but it also starts the lab's SLAM and Nav2, which
fight ours (two map -> odom publishers, two navigate_to_pose servers, two /scan publishers).
We don't control that file, so instead of copying it, `LabLaunch` includes it and walks
everything it starts, dropping the parts that belong to SLAM/Nav2:

  * Nodes (and composable nodes) from packages matching DROP_PACKAGES (nav2_*, slam_toolbox,
    pointcloud_to_laserscan, cartographer, rtabmap, amcl, map server) or `extra_drop` patterns
  * Included launch files whose path matches DROP_INCLUDES (nav2_bringup, slam_toolbox)
  * Containers that would end up empty, ros2 launch / ros2 run commands for the above

Everything else runs exactly as the lab launch would run it, in the same order, with the same
launch arguments. Each decision is logged ("lab: keep ..." / "lab: DROP ..."), and
`ros2 run lite3_navigation lab_launch_report` prints the same list without starting anything.

The rules use regular expressions on package, executable, node name and include path, so they
can be adjusted from the command line (`lab_drop:=...`, `lab_keep:=...`) once we have seen what
the lab file really starts.
"""

import os
import re

DROP_PACKAGES = (
    r'nav2_.*', r'opennav_.*', r'slam_toolbox', r'pointcloud_to_laserscan', r'cartographer.*',
    r'rtabmap.*', r'amcl', r'map_server', r'explore_lite', r'm-explore.*',
)
DROP_INCLUDES = (r'nav2_bringup', r'/slam_toolbox/', r'navigation_launch\.py$',
                 r'slam_launch\.py$', r'localization_launch\.py$', r'bringup_launch\.py$')
DROP_COMMANDS = (r'\bnav2_\w+', r'\bslam_toolbox\b', r'\bpointcloud_to_laserscan\b')


class Rules:
    def __init__(self, extra_drop=(), keep=()):
        self.drop = [re.compile(p) for p in (*DROP_PACKAGES, *extra_drop) if p]
        self.drop_inc = [re.compile(p) for p in (*DROP_INCLUDES, *extra_drop) if p]
        self.drop_cmd = [re.compile(p) for p in (*DROP_COMMANDS, *extra_drop) if p]
        self.keep = [re.compile(p) for p in keep if p]

    @staticmethod
    def split(text):
        """'a, b c' -> ['a', 'b', 'c'] (launch arguments are plain strings)."""
        return [p for p in re.split(r'[,\s]+', text or '') if p]

    def _kept(self, *names):
        return any(k.fullmatch(n) or k.search(n) for k in self.keep for n in names if n)

    def drop_node(self, package, executable='', name=''):
        """Base rules match the package; lab_drop patterns also match executable and node name."""
        if self._kept(package, executable, name):
            return False
        base = self.drop[:len(DROP_PACKAGES)]
        extra = self.drop[len(DROP_PACKAGES):]
        # a plain Node running an (empty) component container for Nav2, e.g. the lab's
        # rclcpp_components/component_container_isolated named nav2_container (unit 07, 2026-11-13)
        if (package or '') == 'rclcpp_components' and 'nav2' in (name or ''):
            return True
        return any(r.fullmatch(package or '') for r in base) or \
            any(r.fullmatch(n) for r in extra for n in (package, executable, name) if n)

    def drop_include(self, path):
        if self._kept(path, os.path.basename(path or '')):
            return False
        return any(r.search(path or '') for r in self.drop_inc)

    def drop_command(self, cmd):
        if self._kept(cmd):
            return False
        return any(r.search(cmd or '') for r in self.drop_cmd)


# ---------------------------------------------------------------------------- launch side
# Everything below needs the ROS 2 launch packages; the Rules above don't (unit tests).

def _launch():
    import launch
    import launch_ros
    return launch, launch_ros


def _text(context, value):
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    if value is None:
        return ''
    if isinstance(value, str):
        return value
    if isinstance(value, (int, float)):
        return str(value)
    try:
        return perform_substitutions(context, normalize_to_list_of_substitutions(value))
    except Exception:  # an unset LaunchConfiguration etc.: decide on what we can read
        return '?'


def _private(obj, cls_name, attr):
    """Read a name-mangled attribute (launch keeps most of its state private)."""
    for klass in type(obj).__mro__:
        v = getattr(obj, f'_{klass.__name__}__{attr}', None)
        if v is not None:
            return v
    return getattr(obj, f'_{cls_name}__{attr}', None)


def _composable(context, desc):
    return (_text(context, _private(desc, 'ComposableNode', 'package')),
            _text(context, _private(desc, 'ComposableNode', 'node_plugin')),
            _text(context, _private(desc, 'ComposableNode', 'node_name')))


def classify(entity, context, rules):
    """('keep' | 'drop' | 'open', label) for one launch entity.

    'open' means: look inside (includes, groups, opaque functions, timers, launch descriptions).
    """
    launch, launch_ros = _launch()
    from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes, Node
    if isinstance(entity, launch.LaunchDescription):
        return 'open', 'launch description'
    if isinstance(entity, launch.actions.IncludeLaunchDescription):
        src = entity.launch_description_source
        raw = getattr(src, '_LaunchDescriptionSource__location', None)
        path = _text(context, raw) if raw is not None else str(src.location)
        if rules.drop_include(path):
            return 'drop', f'include {path}'
        return 'open', f'include {path}'
    if isinstance(entity, ComposableNodeContainer):
        name = _text(context, _private(entity, 'Node', 'node_name'))
        descs = _private(entity, 'ComposableNodeContainer', 'composable_node_descriptions') or []
        nodes = [_composable(context, d) for d in descs]
        dropped = [n for n in nodes if rules.drop_node(*n)]
        if 'nav2' in (name or '') and not rules._kept(name):
            return 'drop', f'container {name}'
        if nodes and len(dropped) == len(nodes):
            return 'drop', f'container {name} ({", ".join(n[0] for n in nodes)})'
        return 'keep', f'container {name}' + (f' minus {[n[0] for n in dropped]}' if dropped else '')
    if isinstance(entity, LoadComposableNodes):
        target = _private(entity, 'LoadComposableNodes', 'target_container')
        tname = _text(context, _private(target, 'Node', 'node_name')
                      if isinstance(target, Node) else target)
        descs = _private(entity, 'LoadComposableNodes', 'composable_node_descriptions') or []
        nodes = [_composable(context, d) for d in descs]
        if ('nav2' in (tname or '') and not rules._kept(tname)) or \
                (nodes and all(rules.drop_node(*n) for n in nodes)):
            return 'drop', f'load into {tname}: {", ".join(n[0] for n in nodes)}'
        return 'keep', f'load into {tname}: {", ".join(n[0] for n in nodes)}'
    if isinstance(entity, Node):
        pkg = _text(context, entity.node_package)
        exe = _text(context, entity.node_executable)
        name = _text(context, _private(entity, 'Node', 'node_name'))
        label = f'node {pkg}/{exe}' + (f' ({name})' if name else '')
        return ('drop' if rules.drop_node(pkg, exe, name) else 'keep'), label
    if isinstance(entity, launch.actions.ExecuteProcess):
        cmd = ' '.join(_text(context, c) for c in (entity.cmd or []))
        return ('drop' if rules.drop_command(cmd) else 'keep'), f'process {cmd}'
    if isinstance(entity, (launch.actions.GroupAction, launch.actions.OpaqueFunction,
                           launch.actions.TimerAction)):
        return 'open', type(entity).__name__
    if isinstance(entity, launch.actions.RegisterEventHandler):
        inside = _described_nodes(entity)
        bad = [n for n in inside if rules.drop_node(n) or rules.drop_command(n)]
        if bad:
            return 'keep', (f'event handler NOT FILTERED, it starts {", ".join(bad)} later: '
                            'stop the lab launch from starting these some other way')
        return 'keep', ('event handler ' + ', '.join(inside)) if inside else None
    return 'keep', None   # declare/set arguments, env vars, parameters, log, event handlers ...


def _described_nodes(entity, depth=0):
    """Package names (or descriptions) of what an event handler would start, best effort."""
    out = []
    if depth > 6:
        return out
    try:
        groups = entity.describe_conditional_sub_entities() or []
    except Exception:
        return out
    for _, subs in groups:
        for e in subs or []:
            pkg = _private(e, 'Node', 'package')
            if pkg is not None:
                out.append(pkg if isinstance(pkg, str) else
                           ''.join(getattr(x, 'text', '?') for x in pkg))
            else:
                out += _described_nodes(e, depth + 1)
    return out


def _trim_container(entity, context, rules):
    """Remove dropped composable nodes from a kept container or LoadComposableNodes."""
    for cls, attr in (('ComposableNodeContainer', 'composable_node_descriptions'),
                      ('LoadComposableNodes', 'composable_node_descriptions')):
        descs = getattr(entity, f'_{cls}__{attr}', None)
        if isinstance(descs, list):
            descs[:] = [d for d in descs if not rules.drop_node(*_composable(context, d))]


def make_filtered(entity, rules, log, depth=0):
    """Wrap one entity of the lab launch so it is filtered when the launch service reaches it."""
    launch, _ = _launch()
    from launch.action import Action

    class Filtered(Action):
        def __init__(self, inner):
            super().__init__(condition=None)
            self.inner = inner

        def describe(self):
            return f'lab-filtered {self.inner.describe()}'

        def execute(self, context):
            return _filter_one(self.inner, context, rules, log, depth)

    if isinstance(entity, launch.actions.TimerAction):
        # keep the timer itself (and its condition), filter what it starts when it fires
        return launch.actions.TimerAction(
            period=entity.period, condition=entity.condition,
            actions=[make_filtered(a, rules, log, depth + 1) for a in entity.actions])
    return Filtered(entity)


def _filter_one(entity, context, rules, log, depth):
    launch, _ = _launch()
    from launch.action import Action
    if isinstance(entity, Action) and entity.condition is not None and \
            not entity.condition.evaluate(context):
        return None
    verdict, label = classify(entity, context, rules)
    pad = '  ' * depth
    if verdict == 'drop':
        log(f'lab: {pad}DROP {label}')
        return None
    if verdict == 'keep':
        if label:
            _trim_container(entity, context, rules)
            log(f'lab: {pad}keep {label}')
        return [entity]
    if label and label.startswith('include'):
        log(f'lab: {pad}open {label}')
    if isinstance(entity, launch.LaunchDescription):
        subs = entity.entities
    else:
        subs = entity.execute(context)  # include -> [set args..., description]; group -> actions
    return [make_filtered(e, rules, log, depth + (1 if label and label.startswith('include') else 0))
            for e in (subs or [])]


SAFE_TO_VISIT = {
    'DeclareLaunchArgument', 'SetLaunchConfiguration', 'UnsetLaunchConfiguration',
    'PushLaunchConfigurations', 'PopLaunchConfigurations', 'ResetLaunchConfigurations',
    'SetEnvironmentVariable', 'UnsetEnvironmentVariable', 'AppendEnvironmentVariable',
    'PushEnvironment', 'PopEnvironment', 'PushRosNamespace', 'SetParameter',
    'SetParametersFromFile', 'SetRemap', 'SetUseSimTime',
}


def walk_dry(entity, context, rules, out, depth=0, note=''):
    """Report what the filtered lab launch would start, without starting anything.

    Appends (verdict, depth, label) to `out`. Context-only actions (arguments, namespaces,
    parameters, environment) are run so later substitutions resolve as in the real launch.
    """
    launch, _ = _launch()
    from launch.action import Action
    if isinstance(entity, Action) and entity.condition is not None:
        try:
            if not entity.condition.evaluate(context):
                return
        except Exception:
            out.append(('?', depth, f'{entity.describe()} (condition unreadable, assumed true)'))
    verdict, label = classify(entity, context, rules)
    if verdict in ('keep', 'drop'):
        if label:
            out.append((verdict, depth, label + note))
        if verdict == 'keep' and label is None and type(entity).__name__ in SAFE_TO_VISIT:
            entity.visit(context)
        return
    if isinstance(entity, launch.actions.TimerAction):
        period = _text(context, entity.period)
        for a in entity.actions:
            walk_dry(a, context, rules, out, depth, note=f'  (after {period} s)')
        return
    is_inc = bool(label and label.startswith('include'))
    if is_inc:
        out.append(('open', depth, label + note))
    subs = entity.entities if isinstance(entity, launch.LaunchDescription) else entity.execute(context)
    for e in subs or []:
        walk_dry(e, context, rules, out, depth + (1 if is_inc else 0), note)


def lab_include(path, launch_arguments, rules, log):
    """An action that runs the lab launch file at `path`, filtered by `rules`."""
    launch, _ = _launch()
    from launch.launch_description_sources import AnyLaunchDescriptionSource
    inc = launch.actions.IncludeLaunchDescription(AnyLaunchDescriptionSource(path),
                                                  launch_arguments=list(launch_arguments))
    return launch.actions.GroupAction([make_filtered(inc, rules, log)], scoped=True)


def parse_args(text):
    """'slam:=True map:=x' -> [('slam', 'True'), ('map', 'x')]."""
    out = []
    for tok in (text or '').split():
        if ':=' not in tok:
            raise ValueError(f'launch argument "{tok}" is not name:=value')
        k, v = tok.split(':=', 1)
        out.append((k, v))
    return out


def resolve_launch_file(spec):
    """'pkg/file.launch.py' (in the package's share/launch) or a path."""
    if os.path.isfile(os.path.expanduser(spec)):
        return os.path.expanduser(spec)
    if '/' in spec and not spec.startswith('/'):
        pkg, rel = spec.split('/', 1)
        from ament_index_python.packages import (PackageNotFoundError,
                                                 get_package_share_directory)
        try:
            share = get_package_share_directory(pkg)
        except PackageNotFoundError:
            raise FileNotFoundError(
                f'package {pkg} not found: source the workspace that has it (on the group computer '
                f'~/ros2_ws/install/setup.bash), or pass the launch file as a path, or '
                f'lab_launch:=none if the lab launch runs on another computer') from None
        for cand in (os.path.join(share, 'launch', rel), os.path.join(share, rel)):
            if os.path.isfile(cand):
                return cand
        raise FileNotFoundError(f'{rel} not found in {share}/launch')
    raise FileNotFoundError(spec)
