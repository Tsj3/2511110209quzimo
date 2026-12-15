#!/bin/bash
source /opt/ros/humble/setup.bash
source /root/ros_ws/install/setup.bash
echo "--- nav.log tail"
tail -12 /tmp/nav.log
echo "--- hz sim_tf"
timeout 5 ros2 topic hz /red_standard_robot1/sim_tf 2>&1 | head -4
echo "--- hz tf"
timeout 5 ros2 topic hz /red_standard_robot1/tf 2>&1 | head -4
echo "--- info tf"
timeout 5 ros2 topic info /red_standard_robot1/tf -v 2>&1 | grep -E 'Publisher count|Subscription count|Node name' | head -12
