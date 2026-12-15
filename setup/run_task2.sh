#!/bin/bash
# One-command reproduction of Task 2 (TF source pruning + same-goal rerun).
# The 16 non-core transforms are stopped at robot_state_publisher itself:
# TF_SOURCE_PRUNE=1 makes spawn_robots.launch.py prune the RSP-only
# robot_description (see setup/patch_sim.py). tf_gate only relays
# sim_tf -> tf with an empty block list in this task.
set -euo pipefail
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export NAV_RUN_ID="${NAV_RUN_ID:-$(date +%Y%m%dT%H%M%S)-$$}"

echo "=== Task 2: recreate simulator (TF_SOURCE_PRUNE=1), start nav (relay only) ==="
TF_SOURCE_PRUNE=1 bash "$PROJECT/setup/start_sim_container.sh"
bash "$PROJECT/setup/start_nav_container.sh" ""

echo "=== Task 2: export TF trees (nav 8 edges, sim_tf 5 core RSP edges) ==="
docker exec -e NAV_RUN_ID="$NAV_RUN_ID" smbu_nav bash -lc '
  set -e
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/tf_export.py --duration 2 --static-wait 30 --min-edges 8 \
    --out-prefix /workspace/results/task2/tf_after > /tmp/tf_after.log 2>&1
  grep -E "collecting|^Edges|^Static edges" /tmp/tf_after.log
  python3 /workspace/scripts/tf_export.py --duration 2 --static-wait 30 --min-edges 5 \
    --tf-topic /red_standard_robot1/sim_tf \
    --tf-static-topic /red_standard_robot1/sim_tf_static \
    --out-prefix /workspace/results/task2/sim_tf_after > /tmp/sim_tf_after.log 2>&1
  grep -E "collecting|^Edges|^Static edges" /tmp/sim_tf_after.log'

echo "=== Task 2: repeat the Task 1 goal ==="
docker exec -e NAV_RUN_ID="$NAV_RUN_ID" smbu_nav bash -lc '
  set -e
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/nav_task.py --xy-tol 0.15 --yaw-tol 0.15 --timeout 60 \
    --out /workspace/results/task2/run.json single --goal "1.5,0.0,0.0" \
    > /tmp/task2.log 2>&1
  grep -E "\"position_error_m\"|\"heading_error_rad\"|\"elapsed_(sim|wall)_s\"|\"action_status\"|\"result\"" /tmp/task2.log | tail -6'

echo "=== Task 2 done ==="
