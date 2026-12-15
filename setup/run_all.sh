#!/bin/bash
# One-command reproduction of all tasks + extra tests, unified under one
# NAV_RUN_ID, followed by manifest writing and automated acceptance checks.
set -euo pipefail
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export NAV_RUN_ID="${NAV_RUN_ID:-$(date +%Y%m%dT%H%M%S)-$$}"

echo "NAV_RUN_ID=$NAV_RUN_ID"
bash "$PROJECT/setup/run_task1.sh"
bash "$PROJECT/setup/run_task2.sh"
bash "$PROJECT/setup/run_task3.sh"
bash "$PROJECT/setup/run_extra_yaw.sh"

echo "=== Write run manifest ==="
python3 "$PROJECT/scripts/write_manifest.py"

echo "=== Automated acceptance checks ==="
python3 "$PROJECT/scripts/verify_results.py"
