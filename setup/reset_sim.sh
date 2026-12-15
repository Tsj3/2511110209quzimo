#!/bin/bash
# Host-side (WSL) helper: restart the simulator container and wait until
# Gazebo is actually stepping (clock > 1 s on the Ignition transport).
set -u
if [ "${1:-}" != "--no-restart" ]; then
  docker restart smbu_sim >/dev/null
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
