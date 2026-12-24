#!/bin/bash
set -e
source /opt/ros/jazzy/setup.bash
if [ -f /colcon/install/setup.bash ]; then
    source /colcon/install/setup.bash
fi
exec "$@"
