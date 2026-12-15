#!/bin/bash
source /opt/ros/humble/setup.bash
source /root/ros_ws/install/setup.bash
timeout 6 ros2 topic list 2>&1 | grep -E 'tf|sim_tf' | head -12
echo "--- clock"
timeout 4 ros2 topic echo /clock --once 2>&1 | head -4
echo "--- lidar hz"
timeout 5 ros2 topic hz /red_standard_robot1/livox/lidar 2>&1 | head -4
