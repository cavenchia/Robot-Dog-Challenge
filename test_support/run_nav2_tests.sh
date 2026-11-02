#!/bin/bash
# Gazebo practice with the REAL stack from lite3_navigation (slam_toolbox + Nav2 MPPI/Smac 2D +
# collision monitor) instead of the live_nav2 stand-in. Needs an image with Gazebo Fortress, Nav2,
# slam_toolbox and pointcloud_to_laserscan. On a laptop with apt access:
#   sudo apt install ros-humble-navigation2 ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan
# (In the cloud container packages.ros.org is blocked, so those were built from source into
# /opt/nav2; this script sources it when present.)
#
#   docker run --rm -v $PWD:/ws lite3-nav2-test bash /ws/test_support/run_nav2_tests.sh
#   -e LITE3_GZ_LAYOUTS=3 -e LITE3_LAYOUT_SEED=7 -e LITE3_NAV=live   (compare with the stand-in)
set -e
source /opt/ros/humble/setup.bash
[[ -f /opt/nav2/setup.bash ]] && source /opt/nav2/setup.bash
cd /ws
# the real nav2_msgs comes with Nav2: never build the test_support stand-in over it (the
# lifecycle manager would load the stand-in and die on a missing ManageLifecycleNodes service)
colcon --log-base /tmp/log build --build-base /tmp/build --install-base /tmp/install \
  --base-paths src test_support --packages-skip nav2_msgs --event-handlers console_direct- 2>&1 | tail -3
source /tmp/install/setup.bash
export LITE3_PRACTICE_DIR=${LITE3_PRACTICE_DIR:-/tmp/practice}
export LITE3_NAV=${LITE3_NAV:-nav2}
mkdir -p "$LITE3_PRACTICE_DIR"
python3 -m pytest -q -p no:cacheprovider src/lite3_navigation/test
# LITE3_K=arena LITE3_GZ_ARENAS=2: the walled arenas (explore + exit) instead of the layouts
LITE3_RANDOM_LAYOUTS=0 python3 -m pytest -q -s -p no:cacheprovider \
  src/lite3_gazebo_sim/test/test_practice.py -k "${LITE3_K:-gazebo}"
