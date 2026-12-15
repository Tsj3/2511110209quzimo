#!/bin/bash
# Runs inside the rmu_gazebo_simulator container (optimized software renderer).
export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu:/usr/lib/wsl/lib
export LIBGL_DRIVERS_PATH=/usr/lib/x86_64-linux-gnu/dri
export GALLIUM_DRIVER=llvmpipe
export LIBGL_ALWAYS_SOFTWARE=1
export DISPLAY=:0
source /opt/ros/humble/setup.bash
source /root/ros_ws/install/setup.bash

# Make sure no stale Gazebo/launch process from an earlier attempt survives.
pkill -9 -f 'ign gazebo' 2>/dev/null || true
pkill -9 -f 'ros2 launch rmu_gazebo_simulator' 2>/dev/null || true
sleep 1

ros2 launch rmu_gazebo_simulator bringup_sim.launch.py > /tmp/sim.log 2>&1 &
LAUNCH_PID=$!
trap 'kill $LAUNCH_PID 2>/dev/null || true' EXIT

# Wait for the Gazebo scene to load, then release the start gate (unpause)
# and confirm that simulation time is advancing.
sleep 16
for i in $(seq 1 30); do
  timeout 3 ign service -s /world/default/control \
    --reqtype ignition.msgs.WorldControl --reptype ignition.msgs.Boolean \
    --timeout 1000 --req 'pause: false' >/dev/null 2>&1 || true
  if timeout 3 ign topic -e -t /clock -n 1 2>/dev/null | grep -q 'sec'; then
    echo "simulation running (unpause attempt ${i})"
    break
  fi
  sleep 2
done
wait $LAUNCH_PID
