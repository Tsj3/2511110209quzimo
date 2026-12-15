#!/bin/bash
source /opt/ros/humble/setup.bash
source /root/ros_ws/install/setup.bash
c1=$(timeout 3 ros2 topic echo /clock --once 2>/dev/null | grep sec | head -1 | awk '{print $2}')
w1=$(date +%s.%N)
sleep 3
c2=$(timeout 3 ros2 topic echo /clock --once 2>/dev/null | grep sec | head -1 | awk '{print $2}')
w2=$(date +%s.%N)
echo "sim $c1 -> $c2  wall $w1 -> $w2"
if [ -n "$c1" ] && [ -n "$c2" ]; then python3 -c "print('RTF approx', ($c2-$c1)/($w2-$w1))"; else echo "RTF unavailable (no /clock)"; fi
timeout 5 ros2 topic hz /red_standard_robot1/livox/lidar 2>&1 | head -3
timeout 5 ros2 topic hz /red_standard_robot1/odometry 2>&1 | head -3
