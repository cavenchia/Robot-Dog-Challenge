#!/bin/bash
# Build and run all tests headless. Usage (from the workspace root, with Docker):
#   docker build -t lite3-humble-test test_support
#   docker run --rm -v $PWD:/ws lite3-humble-test /ws/test_support/run_tests.sh
set -e
/ws/test_support/build.sh
source /ws/.install/setup.bash
cd /ws
python3 -m pytest -q -p no:cacheprovider src/lite3_obstacle_crossing/test
SCENARIO_LOG=/ws/.scenario python3 -m pytest -q -s -p no:cacheprovider src/lite3_crossing_sim/test/test_scenario.py
