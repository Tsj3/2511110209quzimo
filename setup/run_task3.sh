#!/bin/bash
# One-command reproduction of Task 3: normal 4-waypoint route, wall-clock
# timeout sample, sim-clock timeout sample, and Nav2 native failure sample
# (stop_on_failure with an unreachable waypoint inside a map obstacle).
set -euo pipefail
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export NAV_RUN_ID="${NAV_RUN_ID:-$(date +%Y%m%dT%H%M%S)-$$}"
ROUTE="0.5,0.0,0.0;1.5,0.2,0.0;1.2,1.4,0.0;0.8,0.8,0.0"
# Waypoint index 1 (0.0,-1.5) lies on an occupied cell of rmuc_2025.pgm
# (value 0; 153/169 samples in its 0.6 m square neighbourhood are occupied):
# planning fails natively and stop_on_failure=true ends the route there.
# The main nav2_params.yaml itself uses Nav2's stock no-recovery BT, so no
# isolated parameter file is needed.
FAIL_ROUTE="0.5,0.0,0.0;0.0,-1.5,0.0;1.2,1.4,0.0;0.8,0.8,0.0"

run_route() {
  local timeout="$1" clock="$2" route="$3" out="$4" log="$5"
  docker exec -e NAV_RUN_ID="$NAV_RUN_ID" smbu_nav bash -lc "
    set -e
    source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
    python3 /workspace/scripts/nav_task.py --xy-tol 0.15 --yaw-tol 0.15 \
      --timeout $timeout --timeout-clock $clock \
      --out $out waypoints --waypoints \"$route\" > $log 2>&1
    grep -E '\"result\"|\"missed_waypoints\"|\"timed_out_index\"|\"failure_index\"|\"action_status\"|\"elapsed_(sim|wall)_s\"' $log | tail -8"
}

fresh_stack() {
  TF_SOURCE_PRUNE=0 bash "$PROJECT/setup/start_sim_container.sh"
  bash "$PROJECT/setup/start_nav_container.sh" ""
}

echo "=== Task 3: normal 4-waypoint route ==="
fresh_stack
run_route 60 wall "$ROUTE" /workspace/results/task3/run.json /tmp/task3.log

echo "=== Task 3: wall-clock timeout failure test (2 s per waypoint) ==="
fresh_stack
run_route 2.0 wall "$ROUTE" /workspace/results/task3_timeout/run.json /tmp/task3_timeout.log

echo "=== Task 3: sim-clock timeout failure test (2 sim-s per waypoint) ==="
fresh_stack
run_route 2.0 sim "$ROUTE" /workspace/results/task3_timeout_sim/run.json /tmp/task3_timeout_sim.log

echo "=== Task 3: Nav2 native failure test (unreachable waypoint, stop_on_failure) ==="
# Main config uses the stock no-recovery BT (config/nav2_params.yaml).
TF_SOURCE_PRUNE=0 bash "$PROJECT/setup/start_sim_container.sh"
bash "$PROJECT/setup/start_nav_container.sh" ""
run_route 90 wall "$FAIL_ROUTE" /workspace/results/task3_failure/run.json /tmp/task3_failure.log

echo "=== Task 3 done ==="
