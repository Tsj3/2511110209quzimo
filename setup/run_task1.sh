#!/bin/bash
# One-command reproduction of Task 1 (single-point navigation + baseline TF tree).
set -euo pipefail
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "=== Task 1: reset simulator, start nav stack (TF passthrough) ==="
bash "$PROJECT/setup/reset_sim.sh"
bash "$PROJECT/setup/start_nav_container.sh" ""

echo "=== Task 1: export baseline TF tree (24 edges) ==="
docker exec smbu_nav bash -lc '
  set -e
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/tf_export.py --duration 2 --static-wait 30 --min-edges 24 \
    --out-prefix /workspace/results/task1/tf_before > /tmp/tf_before.log 2>&1
  grep -E "collecting|^Edges|^Static edges" /tmp/tf_before.log'

echo "=== Task 1: send single goal (1.5, 0.0, yaw 0) ==="
docker exec smbu_nav bash -lc '
  set -e
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/nav_task.py --xy-tol 0.15 --yaw-tol 0.15 --timeout 60 \
    --out /workspace/results/task1/run.json single --goal "1.5,0.0,0.0" \
    > /tmp/task1.log 2>&1
  grep -E "\"position_error_m\"|\"heading_error_rad\"|\"elapsed_(sim|wall)_s\"|\"action_status\"|\"result\"" /tmp/task1.log | tail -6'

echo "=== Task 1 done ==="
