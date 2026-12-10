#!/bin/bash
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:${ROS_MASTER_PORT:-11572}
export ROS_HOSTNAME=localhost
exec "$@"
