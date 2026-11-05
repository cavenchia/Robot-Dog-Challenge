"""Print what robot.launch.py would keep and drop from the lab launch, without starting anything.

  ros2 run lite3_navigation lab_launch_report
  ros2 run lite3_navigation lab_launch_report --args "slam:=True"
  ros2 run lite3_navigation lab_launch_report --launch ~/ros2_ws/src/lite3_launcher/launch/lite3.launch.py
  ros2 run lite3_navigation lab_launch_report --drop "my_slam_pkg" --keep "nav2_map_server"

Safe to run on the group computer at any time (no dog needed): it reads the launch files and
evaluates their arguments, it does not start nodes. Exit code 0 when no SLAM/Nav2 part is kept.
Note: anything the lab file starts from an event handler (e.g. "start Nav2 when X exits") can't be
filtered and is flagged.
"""

import argparse
import sys

from .lab_filter import Rules, parse_args, resolve_launch_file, walk_dry

MARK = {'keep': 'keep', 'drop': 'DROP', 'open': 'open', '?': ' ?? '}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--launch', default='lite3_launcher/lite3.launch.py',
                    help='pkg/file in share/<pkg>/launch, or a path (default %(default)s)')
    ap.add_argument('--args', default='slam:=True', help='launch arguments (default "%(default)s")')
    ap.add_argument('--drop', default='', help='extra regexes to drop (package/executable/name)')
    ap.add_argument('--keep', default='', help='regexes to keep even if a drop rule matches')
    a = ap.parse_args(argv)

    import launch
    try:
        path = resolve_launch_file(a.launch)
    except FileNotFoundError as e:
        print(f'lab launch not found: {e}')
        return 2
    rules = Rules(Rules.split(a.drop), Rules.split(a.keep))
    ctx = launch.LaunchContext()
    # what `ros2 launch` sets up before the first file
    ctx.extend_locals({'current_launch_file_path': path})
    inc = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.AnyLaunchDescriptionSource(path),
        launch_arguments=parse_args(a.args))
    out = []
    walk_dry(inc, ctx, rules, out)
    print(f'lab launch: {path} {a.args}')
    for verdict, depth, label in out:
        print(f'  {MARK[verdict]}  {"  " * depth}{label}')
    kept = [l for v, _, l in out if v == 'keep']
    risky = [l for l in kept if 'NOT FILTERED' in l or any(
        w in l for w in ('nav2', 'slam', 'amcl', 'map_server', 'laserscan'))]
    print()
    print(f'{sum(v == "keep" for v, _, _ in out)} kept, {sum(v == "drop" for v, _, _ in out)} dropped')
    if risky:
        print('CHECK these kept entries, they look like SLAM/Nav2:')
        for l in risky:
            print('  ' + l)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
