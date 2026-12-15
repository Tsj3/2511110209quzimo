#!/bin/bash
# Host-side (WSL) helper: reset the simulator to the initial pose.
# Uses stop -> short settle -> start (instead of `docker restart`) so that the
# previous Gazebo/Ignition transport processes are fully gone before the new
# server starts; otherwise the new server can attach to stale host-IPC state
# and hang at "Requesting list of world names".
set -eu
if [ "${1:-}" != "--no-restart" ]; then
  docker stop smbu_sim >/dev/null 2>&1 || true
  sleep 2
  docker start smbu_sim >/dev/null
  sleep 22
fi
for i in $(seq 1 45); do
  sleep 2
  if docker exec smbu_sim timeout 3 ign topic -e -t /clock -n 1 2>/dev/null \
      | awk '/sec:/{ if ($2 + 0 >= 2) ok=1 } END { exit ok ? 0 : 1 }'; then
    echo "sim ready after ~$((i * 2))s"
    exit 0
  fi
done
echo "sim did not become ready"
docker logs --tail 30 smbu_sim
exit 1
