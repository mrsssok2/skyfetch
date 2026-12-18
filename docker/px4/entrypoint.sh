#!/bin/bash
# Source ROS 2, px4_msgs and (if built) our workspace; isolate gz-transport per container; run the command.
set -e
export GZ_PARTITION="${GZ_PARTITION:-$(hostname)}"
source /opt/ros/jazzy/setup.bash
source /opt/px4_ws/install/setup.bash
[ -f "$HOME/skyfetch/ros2_ws/install/setup.bash" ] && source "$HOME/skyfetch/ros2_ws/install/setup.bash"
export PYTHONPATH="$HOME/skyfetch:$HOME/skyfetch/ros2_ws/src/skyfetch_uav:${PYTHONPATH}"
exec "$@"
