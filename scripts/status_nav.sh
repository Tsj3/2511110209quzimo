#!/bin/bash
source /opt/ros/humble/setup.bash
source /root/ros_ws/install/setup.bash
echo "--- processes"
ps -eo pid,args | grep -E 'tf_gate|ros2 launch|component_container|pointlio' | grep -v grep | cut -c1-110 | head -8
echo "--- gate.log"
tail -5 /tmp/gate.log 2>/dev/null
echo "--- nav.log"
tail -5 /tmp/nav.log 2>/dev/null
echo "--- topics"
timeout 6 ros2 topic list 2>&1 | grep -E 'red_standard_robot1/(tf|sim_tf)'
