#!/bin/bash
# Runs inside the pb2025_sentry_nav container.
source /opt/ros/humble/setup.bash
source /root/ros_ws/install/setup.bash
TF_BLOCK="${TF_BLOCK:-}"
python3 /workspace/scripts/tf_gate.py --block "$TF_BLOCK" > /tmp/gate.log 2>&1 &
GATE_PID=$!
trap 'kill $GATE_PID 2>/dev/null || true' EXIT
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2025 slam:=False use_rviz:=False \
  params_file:="${NAV_PARAMS_FILE:-/workspace/config/nav2_params.yaml}" > /tmp/nav.log 2>&1
