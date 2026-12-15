#!/bin/bash
# One-command reproduction of all three tasks + automated acceptance checks.
set -euo pipefail
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

bash "$PROJECT/setup/run_task1.sh"
bash "$PROJECT/setup/run_task2.sh"
bash "$PROJECT/setup/run_task3.sh"

echo "=== Automated acceptance checks ==="
python3 "$PROJECT/scripts/verify_results.py"
