#!/bin/bash
# Host-side (WSL) helper: (re)create the navigation container.
# Usage: start_nav_container.sh "<comma-separated TF block list or empty>"
set -eu
BLOCK="${1:-}"
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="ghcr.io/smbu-polarbear-robotics-team/pb2025_sentry_nav:1.3.2"
docker rm -f smbu_nav >/dev/null 2>&1 || true
docker run -d --name smbu_nav --restart unless-stopped --network host --ipc host \
  -v "$PROJECT:/workspace" -e TF_BLOCK="$BLOCK" \
  -e NAV_PARAMS_FILE="${NAV_PARAMS_FILE:-/workspace/config/nav2_params.yaml}" "$IMAGE" \
  bash /workspace/setup/start_nav.sh >/dev/null
for i in $(seq 1 45); do
  sleep 2
  if docker exec smbu_nav grep -q "Managed nodes are active" /tmp/nav.log 2>/dev/null; then
    echo "nav stack active after ~$((i * 2))s"
    exit 0
  fi
done
echo "nav stack did not become active"
docker exec smbu_nav tail -20 /tmp/nav.log 2>/dev/null || true
exit 1
