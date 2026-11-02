"""End-to-end headless test: launches the sim scenario and checks the dog crossed both
obstacles in the right gaits without "falling".

Run after building:  python3 -m pytest -s src/lite3_crossing_sim/test/test_scenario.py
"""

import json
import os
import subprocess
import threading
import time

import pytest
import yaml

rclpy = pytest.importorskip('rclpy')
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from std_msgs.msg import String  # noqa: E402

SCENARIOS = ['scenario_course.yaml', 'scenario_shuffled.yaml',
             # failure recovery and manual override
             'scenario_nav_failures.yaml', 'scenario_stall.yaml', 'scenario_override.yaml']


@pytest.mark.parametrize('scenario', SCENARIOS)
def test_scenario(scenario):
    path = os.path.join(get_package_share_directory('lite3_crossing_sim'), 'config', scenario)
    with open(path) as f:
        expect = yaml.safe_load(f).get('expect', {})
    rclpy.init()
    node = rclpy.create_node('scenario_watcher')
    last = {}
    node.create_subscription(String, '/sim/status', lambda m: last.update(json.loads(m.data)), 10)
    stop = threading.Event()
    spinner = threading.Thread(target=lambda: [rclpy.spin_once(node, timeout_sec=0.1)
                                               for _ in iter(stop.is_set, True)], daemon=True)
    spinner.start()
    log_path = os.environ.get('SCENARIO_LOG', '/tmp/scenario') + '_' + scenario + '.log'
    with open(log_path, 'w') as log:
        proc = subprocess.Popen(['ros2', 'launch', 'lite3_crossing_sim', 'sim_scenario.launch.py',
                                 f'scenario:={path}'],
                                stdout=log, stderr=subprocess.STDOUT)
        try:
            proc.wait(timeout=360)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(10)
    stop.set()
    spinner.join(2)
    node.destroy_node()
    rclpy.shutdown()
    text = open(log_path).read()
    print(json.dumps(last, indent=1))
    assert 'MISSION COMPLETE' in text, f'mission did not complete, see {log_path}'
    for needle in expect.get('log_contains', []):
        assert needle in text, f'"{needle}" not in {log_path}'
    if 'override' in expect:
        lines = [ln for ln in text.splitlines() if 'OVERRIDE_SCRIPT_RESULT' in ln]
        assert lines, f'override script did not finish, see {log_path}'
        res = json.loads(lines[-1].split('OVERRIDE_SCRIPT_RESULT', 1)[1])
        print(res)
        ov = expect['override']
        assert res['foreign_cmd_vel'] == ov.get('foreign_cmd_vel', 0), res
        for got, want in zip(res['moves'], ov.get('min_moves', [])):
            assert got['moved'] >= want, res
        for got, want in zip(res['moves'], ov.get('min_turns', [])):
            assert got['turned_deg'] >= want, res
    assert last.get('fault') is None, last.get('fault')
    assert last['gait_log'] == expect.get('gait_log', ['rug_h_step', 'flat_slow',
                                                       'rug_general', 'flat_slow'])
    assert not [w for w in last['warnings'] if 'while moving' in w], last['warnings']
    if 'min_y' in expect or scenario == 'scenario_course.yaml':
        # back feet (0.24 m behind base_link) past the box (y -1.4 .. -3.0)
        assert last['y'] < expect.get('min_y', -3.0 - 0.24)


def test_gait_check_tool():
    """gait_check switches gait, walks, and switches back, against the fake robot."""
    sim = subprocess.Popen(['ros2', 'run', 'lite3_crossing_sim', 'fake_lite3', '--ros-args',
                            '-p', 'start_auto:=true'],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        rclpy.init()
        node = rclpy.create_node('gait_check_watcher')
        last = {}
        node.create_subscription(String, '/sim/status',
                                 lambda m: last.update(json.loads(m.data)), 10)
        time.sleep(2.0)
        run = subprocess.run(['ros2', 'run', 'lite3_obstacle_crossing', 'gait_check',
                              '--ros-args', '-p', 'gait:=rug_h_step', '-p', 'distance:=0.3'],
                             capture_output=True, text=True, timeout=60)
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        rclpy.shutdown()
    finally:
        sim.terminate()
        sim.wait(10)
    assert run.returncode == 0, run.stderr
    assert last['gait_log'] == ['rug_h_step', 'flat_slow']
    assert 0.28 < last['x'] < 0.40
    assert last['fault'] is None
