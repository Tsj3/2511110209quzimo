#!/bin/bash
# Host-side (WSL) helper: build the patched simulator image from the official
# SMBU image. Run once before the first `docker run` of smbu_sim.
set -eu
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BASE="ghcr.io/smbu-polarbear-robotics-team/rmu_gazebo_simulator:1.0.0"
NAME="smbu_sim_prepare"
docker rm -f "$NAME" >/dev/null 2>&1 || true
trap 'docker rm -f "$NAME" >/dev/null 2>&1 || true' EXIT
docker run -d --name "$NAME" "$BASE" sleep infinity >/dev/null
docker cp "$PROJECT/setup/patch_sim.py" "$NAME:/tmp/patch_sim.py"
docker exec "$NAME" python3 /tmp/patch_sim.py
docker commit "$NAME" smbu_sim_nav:local >/dev/null
docker rm -f "$NAME" >/dev/null
echo "built smbu_sim_nav:local"
