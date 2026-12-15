#!/bin/bash
# Host-side (WSL) preflight: verify Docker, images, display and disk before
# running the simulation tasks. Non-destructive; prints fixes for missing items.
set -u
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
fail=0
ok()   { echo "[ OK ] $*"; }
miss() { echo "[MISS] $*"; fail=1; }

echo "=== SMBU nav project preflight ==="
if command -v docker >/dev/null 2>&1 && docker info >/dev/null 2>&1; then
  ok "docker daemon reachable ($(docker version --format '{{.Server.Version}}' 2>/dev/null))"
else
  miss "docker not available/daemon not running; start Docker in WSL first"
fi

for img in \
  ghcr.io/smbu-polarbear-robotics-team/rmu_gazebo_simulator:1.0.0 \
  ghcr.io/smbu-polarbear-robotics-team/pb2025_sentry_nav:1.3.2 \
  smbu_sim_nav:local; do
  if docker image inspect "$img" >/dev/null 2>&1; then
    ok "image present: $img"
  else
    if [ "$img" = "smbu_sim_nav:local" ]; then
      miss "image missing: $img  (fix: bash $PROJECT/setup/prepare_sim_image.sh)"
    else
      miss "image missing: $img  (fix: docker pull $img)"
    fi
  fi
done

if [ -S /tmp/.X11-unix/X0 ]; then
  ok "WSLg X11 socket /tmp/.X11-unix/X0 present"
else
  miss "X11 socket /tmp/.X11-unix/X0 missing; Gazebo GUI needs WSLg (DISPLAY=:0)"
fi
if [ -d /mnt/wslg ]; then
  ok "/mnt/wslg present"
else
  miss "/mnt/wslg missing; WSLg is required for the optimized software GUI"
fi

avail_mb=$(df -Pm /var/lib/docker 2>/dev/null | awk 'NR==2{print $4}')
if [ -n "${avail_mb:-}" ] && [ "$avail_mb" -ge 20480 ]; then
  ok "Docker disk free: ${avail_mb} MiB"
else
  echo "[WARN] Docker disk free: ${avail_mb:-unknown} MiB (< 20 GiB is tight for images/runs)"
fi

if command -v python3 >/dev/null 2>&1; then
  ok "python3 present ($(python3 --version 2>&1))"
else
  miss "python3 missing"
fi

echo "=== result: $([ $fail -eq 0 ] && echo READY || echo NEEDS_ATTENTION) ==="
exit $fail
