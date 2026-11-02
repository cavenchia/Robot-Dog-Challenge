#!/bin/bash
# Build everything (including the test-only nav2_msgs stand-in) inside the Humble image.
set -e
source /opt/ros/humble/setup.bash
cd /ws
colcon --log-base /tmp/log build --build-base /tmp/build --install-base /ws/.install \
  --base-paths src test_support --event-handlers console_direct- 2>&1 | tail -15
