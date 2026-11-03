"""End to end: random challenge-day layouts, scored against ground truth.

  headless (fast heightfield sim):  LITE3_RANDOM_LAYOUTS=10 python3 -m pytest -s test_practice.py -k headless
  Gazebo (rendered Mid-360 + Gemini clouds, live-cloud planner):  -k gazebo, LITE3_GZ_LAYOUTS=3
  Walled arenas, explore + exit (needs real Nav2: LITE3_NAV=nav2):  -k arena, LITE3_GZ_ARENAS=2

The robot only gets the mission ("cross the stairs, then the box"); it has to find each obstacle,
pick its entry and stand on the approach spot by itself.
"""

import os
import shutil
import tempfile

import pytest
import yaml

pytest.importorskip('rclpy')
from ament_index_python.packages import get_package_share_directory  # noqa: E402

from lite3_gazebo_sim import arena  # noqa: E402
from lite3_gazebo_sim.layout import generate  # noqa: E402
from lite3_gazebo_sim.practice import run, score  # noqa: E402

N_HEADLESS = int(os.environ.get('LITE3_RANDOM_LAYOUTS', '4'))
N_GZ = int(os.environ.get('LITE3_GZ_LAYOUTS', '2'))
N_ARENA = int(os.environ.get('LITE3_GZ_ARENAS', '0'))
ARENA_SEED = int(os.environ.get('LITE3_ARENA_SEED', '0'))
SEED = int(os.environ.get('LITE3_LAYOUT_SEED', '1000'))
NAV = os.environ.get('LITE3_NAV', 'live')            # live | ground_truth | nav2 (Gazebo runs)
CLOUDS = os.environ.get('LITE3_DETECTOR_CLOUDS', '/camera/depth/points,/livox/points')
OUT = os.environ.get('LITE3_PRACTICE_DIR', tempfile.mkdtemp(prefix='lite3_practice_'))


def _layout(seed):
    path = os.path.join(OUT, f'layout_{seed}.yaml')
    with open(path, 'w') as f:
        yaml.safe_dump(generate(seed), f, sort_keys=False)
    return path


def _check(path, gazebo, timeout=None):
    with open(path) as f:
        sc = yaml.safe_load(f)
    extra = (f'nav:={NAV}', f'detector_clouds:={CLOUDS}') if gazebo else ()
    rep = run(path, gazebo=gazebo, timeout=timeout or (700 if gazebo else 400), extra_args=extra,
              log_path=path.replace('.yaml', '.gz.log' if gazebo else '.headless.log'))
    ok, problems, details = score(sc, rep)
    print(path, 'PASS' if ok else 'FAIL', rep['duration'], 's', details['stagings'],
          details.get('coverage', ''))
    assert ok, f'{problems} (log {rep["log"]})'


@pytest.mark.parametrize('seed', range(SEED, SEED + N_HEADLESS))
def test_random_layout_headless(seed):
    _check(_layout(seed), gazebo=False)


gz = pytest.mark.skipif(shutil.which('ign') is None, reason='Gazebo (ign) not installed')


@gz
def test_course_gazebo():
    _check(os.path.join(get_package_share_directory('lite3_gazebo_sim'), 'config',
                        'scenario_course_gz.yaml'), gazebo=True)


@gz
@pytest.mark.parametrize('seed', range(SEED, SEED + N_GZ))
def test_random_layout_gazebo(seed):
    _check(_layout(seed), gazebo=True)


@gz
@pytest.mark.parametrize('seed', range(ARENA_SEED, ARENA_SEED + N_ARENA))
def test_arena_gazebo(seed):
    path = os.path.join(OUT, f'arena_{seed}.yaml')
    with open(path, 'w') as f:
        yaml.safe_dump(arena.generate(seed), f, sort_keys=False)
    _check(path, gazebo=True, timeout=1800)
