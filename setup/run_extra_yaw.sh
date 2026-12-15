#!/bin/bash
# Extra test: arbitrary goal yaw (90 deg) with controller rotation enabled.
# Uses config/nav2_params_rotation.yaml (nav2_params.yaml +
# enable_rotation=true and gentler rotation PID/angular caps, generated
# by scripts/make_rotation_params.py) so the main tasks keep the
# upstream rotation-off configuration. The physical chassis pose
# (base_footprint) is the success criterion; see README.
set -euo pipefail
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export NAV_RUN_ID="${NAV_RUN_ID:-$(date +%Y%m%dT%H%M%S)-$$}"

echo "=== Extra yaw: recreate simulator, start nav with rotation params ==="
TF_SOURCE_PRUNE=0 bash "$PROJECT/setup/start_sim_container.sh"
NAV_PARAMS_FILE=/workspace/config/nav2_params_rotation.yaml \
  bash "$PROJECT/setup/start_nav_container.sh" ""

echo "=== Extra yaw: single goal (1.5, 0.0, yaw=1.5708) ==="
docker exec -e NAV_RUN_ID="$NAV_RUN_ID" smbu_nav bash -lc '
  set -e
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/nav_task.py --xy-tol 0.15 --yaw-tol 0.15 --timeout 90 \
    --early-stop-on-tolerance \
    --early-stop-xy-tol 0.06 --early-stop-yaw-tol 0.06 \
    --out /workspace/results/extra_yaw/run.json single --goal "1.5,0.0,1.5708" \
    > /tmp/extra_yaw.log 2>&1
  grep -E "\"position_error_m\"|\"heading_error_rad\"|\"elapsed_(sim|wall)_s\"|\"action_status\"|\"early_stopped|\"result\"" /tmp/extra_yaw.log | tail -7'

echo "=== Extra yaw done ==="
