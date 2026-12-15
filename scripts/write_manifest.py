#!/usr/bin/env python3
"""Write results/manifest.json: provenance for one unified run_all run.

Records the shared NAV_RUN_ID, wall-clock finish time, git commit (when
available) and SHA-256 of every result artifact. verify_results.py checks
that each run.json carries the same run_id and that file hashes match, so
a stale result file from an earlier script version cannot silently pass
acceptance after a partial rerun.
"""
import datetime
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RESULTS = ROOT / "results"

ARTIFACTS = [
    "task1/run.json", "task1/tf_before.json", "task1/sim_tf_before.json",
    "task2/run.json", "task2/tf_after.json", "task2/sim_tf_after.json",
    "task3/run.json", "task3_timeout/run.json",
    "task3_timeout_sim/run.json", "task3_failure/run.json",
    "extra_yaw/run.json",
]


def sha256_file(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def git_commit():
    try:
        out = subprocess.run(
            ["git", "-C", str(ROOT), "rev-parse", "HEAD"],
            capture_output=True, text=True, timeout=10,
        )
        return out.stdout.strip() or None
    except Exception:
        return None


def main():
    run_id = os.environ.get("NAV_RUN_ID")
    if not run_id:
        print("NAV_RUN_ID not set; refusing to write manifest", file=sys.stderr)
        return 1
    files = {}
    for rel in ARTIFACTS:
        path = RESULTS / rel
        if not path.exists():
            print(f"missing artifact: {rel}", file=sys.stderr)
            return 1
        files[rel] = sha256_file(path)
    manifest = {
        "run_id": run_id,
        "finished_at": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "git_commit": git_commit(),
        "nav_task_sha256": sha256_file(ROOT / "scripts/nav_task.py"),
        "files": files,
    }
    (RESULTS / "manifest.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    print(f"manifest written: run_id={run_id} files={len(files)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
