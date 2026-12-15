#!/bin/bash
# Host-side (WSL) helper: (re)create the simulator container from the patched image.
set -u
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
docker rm -f smbu_sim >/dev/null 2>&1 || true
docker run -d --name smbu_sim --restart unless-stopped --network host --ipc host \
  --device /dev/dxg -e TF_SOURCE_PRUNE="${TF_SOURCE_PRUNE:-0}" \
  -v "$PROJECT:/workspace:ro" \
  -v /tmp/.X11-unix:/tmp/.X11-unix -v /mnt/wslg:/mnt/wslg \
  -e DISPLAY=:0 -e XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir \
  smbu_sim_nav:local bash /workspace/setup/start_sim.sh >/dev/null
echo "started smbu_sim TF_SOURCE_PRUNE=${TF_SOURCE_PRUNE:-0} (waiting for sim clock...)"
bash "$PROJECT/setup/reset_sim.sh" --no-restart
