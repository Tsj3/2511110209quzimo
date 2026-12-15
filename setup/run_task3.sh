#!/bin/bash
# One-command reproduction of Task 3 (waypoint navigation + timeout/stop-in-place test).
set -euo pipefail
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROUTE="0.5,0.0,0.0;1.5,0.2,0.0;1.2,1.4,0.0;0.8,0.8,0.0"

run_route() {
  local timeout="$1" out="$2" log="$3"
  docker exec smbu_nav bash -lc "
    set -e
    source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
    python3 /workspace/scripts/nav_task.py --xy-tol 0.15 --yaw-tol 0.15 --timeout $timeout \
      --out $out waypoints --waypoints \"$ROUTE\" > $log 2>&1
    grep -E '\"result\"|\"missed_waypoints\"|\"timed_out_index\"|\"failure_index\"|\"action_status\"|\"elapsed_(sim|wall)_s\"' $log | tail -8"
}

echo "=== Task 3: normal 4-waypoint route ==="
bash "$PROJECT/setup/reset_sim.sh"
bash "$PROJECT/setup/start_nav_container.sh" ""
run_route 60 /workspace/results/task3/run.json /tmp/task3.log

echo "=== Task 3: timeout failure test (2 s per waypoint) ==="
bash "$PROJECT/setup/reset_sim.sh"
bash "$PROJECT/setup/start_nav_container.sh" ""
run_route 2.0 /workspace/results/task3_timeout/run.json /tmp/task3_timeout.log

echo "=== Task 3 done ==="
