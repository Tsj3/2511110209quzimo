#!/bin/bash
# Pure-Python unit tests (no ROS needed).
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
python3 -m unittest discover -s tests -v
