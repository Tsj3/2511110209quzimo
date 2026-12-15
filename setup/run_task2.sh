#!/bin/bash
# One-command reproduction of Task 2 (non-core TF stop + same-goal rerun).
set -euo pipefail
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BLOCK="$(tr -d '\r\n' < "$PROJECT/config/tf_block.txt")"

echo "=== Task 2: reset simulator, start nav stack with TF block list ==="
bash "$PROJECT/setup/reset_sim.sh"
bash "$PROJECT/setup/start_nav_container.sh" "$BLOCK"

echo "=== Task 2: export modified TF tree (8 edges) ==="
docker exec smbu_nav bash -lc '
  set -e
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/tf_export.py --duration 2 --static-wait 30 --min-edges 8 \
    --out-prefix /workspace/results/task2/tf_after > /tmp/tf_after.log 2>&1
  grep -E "collecting|^Edges|^Static edges" /tmp/tf_after.log'

echo "=== Task 2: repeat the Task 1 goal ==="
docker exec smbu_nav bash -lc '
  set -e
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/nav_task.py --xy-tol 0.15 --yaw-tol 0.15 --timeout 60 \
    --out /workspace/results/task2/run.json single --goal "1.5,0.0,0.0" \
    > /tmp/task2.log 2>&1
  grep -E "\"position_error_m\"|\"heading_error_rad\"|\"elapsed_(sim|wall)_s\"|\"action_status\"|\"result\"" /tmp/task2.log | tail -6'

echo "=== Task 2 done ==="
