#!/bin/bash
# Build and run the Gazebo sim tests headless (CPU rendering). Usage, from the workspace root:
#   docker build -t lite3-gz-test -f test_support/Dockerfile.gazebo test_support
#   docker run --rm -v $PWD:/ws lite3-gz-test /ws/test_support/run_gazebo_tests.sh
# More layouts: -e LITE3_RANDOM_LAYOUTS=20 -e LITE3_GZ_LAYOUTS=5 ; other seeds: -e LITE3_LAYOUT_SEED=7
set -e
source /opt/ros/humble/setup.bash
cd /ws
colcon --log-base /tmp/log build --build-base /tmp/build --install-base /tmp/install \
  --base-paths src test_support --event-handlers console_direct- 2>&1 | tail -3
source /tmp/install/setup.bash
export LITE3_PRACTICE_DIR=${LITE3_PRACTICE_DIR:-/ws/.practice}
mkdir -p "$LITE3_PRACTICE_DIR"
python3 -m pytest -q -p no:cacheprovider src/lite3_gazebo_sim/test/test_layout.py
python3 -m pytest -q -s -p no:cacheprovider src/lite3_gazebo_sim/test/test_practice.py
