#!/bin/bash
# One-command reproduction of Task 1 (single-point navigation + baseline TF).
set -euo pipefail
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export NAV_RUN_ID="${NAV_RUN_ID:-$(date +%Y%m%dT%H%M%S)-$$}"

echo "=== Task 1: recreate simulator (TF_SOURCE_PRUNE=0), start nav (TF passthrough) ==="
TF_SOURCE_PRUNE=0 bash "$PROJECT/setup/start_sim_container.sh"
bash "$PROJECT/setup/start_nav_container.sh" ""

echo "=== Task 1: export baseline TF trees (nav 24 edges, sim_tf 21 RSP edges) ==="
docker exec -e NAV_RUN_ID="$NAV_RUN_ID" smbu_nav bash -lc '
  set -e
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/tf_export.py --duration 2 --static-wait 30 --min-edges 24 \
    --out-prefix /workspace/results/task1/tf_before > /tmp/tf_before.log 2>&1
  grep -E "collecting|^Edges|^Static edges" /tmp/tf_before.log
  python3 /workspace/scripts/tf_export.py --duration 2 --static-wait 30 --min-edges 21 \
    --tf-topic /red_standard_robot1/sim_tf \
    --tf-static-topic /red_standard_robot1/sim_tf_static \
    --out-prefix /workspace/results/task1/sim_tf_before > /tmp/sim_tf_before.log 2>&1
  grep -E "collecting|^Edges|^Static edges" /tmp/sim_tf_before.log'

echo "=== Task 1: send single goal (1.5, 0.0, yaw 0) ==="
docker exec -e NAV_RUN_ID="$NAV_RUN_ID" smbu_nav bash -lc '
  set -e
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/nav_task.py --xy-tol 0.15 --yaw-tol 0.15 --timeout 60 \
    --out /workspace/results/task1/run.json single --goal "1.5,0.0,0.0" \
    > /tmp/task1.log 2>&1
  grep -E "\"position_error_m\"|\"heading_error_rad\"|\"elapsed_(sim|wall)_s\"|\"action_status\"|\"result\"" /tmp/task1.log | tail -6'

echo "=== Task 1 done ==="
