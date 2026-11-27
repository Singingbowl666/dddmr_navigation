#!/usr/bin/env bash
# ROS1 listener only: localization starts after /dog/need_odom start_loc.
set -eo pipefail
ros1_ws="${ROS1_WS:-/home/ysc/x30_ws/uav_localization}"
task_gen_ws="${TASK_GEN_WS:-/home/ysc/x30_ws/task_gen_ws}"
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"
source /opt/ros/noetic/setup.bash
source "$ros1_ws/devel/setup.bash"
source "$task_gen_ws/devel/setup.bash" --extend
echo 'Waiting for /dog/need_odom start_loc; localization and navigation use one map ID.'
exec roslaunch x30_localization_control localization_control.launch manage_navigation:="${MANAGE_NAVIGATION:-true}" "$@"
