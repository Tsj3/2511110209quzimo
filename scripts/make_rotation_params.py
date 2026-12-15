#!/usr/bin/env python3
"""Regenerate config/nav2_params_rotation.yaml from nav2_params.yaml.

The extra-yaw test uses an isolated parameter file so the main tasks keep
the upstream rotation-off configuration. Differences (all in the
FollowPath controller / velocity_smoother, generated here rather than
hand-edited so they stay explicit):
  enable_rotation: false -> true
  rotation_kp: 3.0 -> 1.2, rotation_ki: 0.1 -> 0.0, rotation_kd: 0.3 -> 0.1
  v_angular_min/max: -3.0/3.0 -> -0.5/0.5
  velocity_smoother max/min_velocity angular: 3.0/-3.0 -> 0.5/-0.5
With the upstream gains the chassis overshot a 90 deg goal to ~164 deg in
trial runs; the gentler rotation loop settles inside the 0.15 rad
tolerance (see README extra-yaw section)."""
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent

REPLACEMENTS = [
    ("      enable_rotation: false", "      enable_rotation: true"),
    ("      rotation_kp: 3.0", "      rotation_kp: 1.2"),
    ("      rotation_ki: 0.1", "      rotation_ki: 0.0"),
    ("      rotation_kd: 0.3", "      rotation_kd: 0.1"),
    ("      v_angular_min: -3.0", "      v_angular_min: -0.5"),
    ("      v_angular_max: 3.0", "      v_angular_max: 0.5"),
    ("    max_velocity: [0.8, 0.8, 3.0]", "    max_velocity: [0.8, 0.8, 0.5]"),
    ("    min_velocity: [-0.8, -0.8, -3.0]", "    min_velocity: [-0.8, -0.8, -0.5]"),
]


def make(src_text):
    out = src_text
    for old, new in REPLACEMENTS:
        if out.count(old) != 1:
            raise ValueError(f"expected exactly one {old!r}, got {out.count(old)}")
        out = out.replace(old, new)
    header = (
        "# Extra-yaw test only: generated from nav2_params.yaml by\n"
        "# scripts/make_rotation_params.py (enable_rotation=true, gentler\n"
        "# rotation PID and angular velocity caps; see README extra-yaw).\n"
    )
    return header + out


def main():
    src = (ROOT / "config/nav2_params.yaml").read_text(encoding="utf-8")
    (ROOT / "config/nav2_params_rotation.yaml").write_text(make(src), encoding="utf-8")
    print("wrote config/nav2_params_rotation.yaml")
    return 0


if __name__ == "__main__":
    sys.exit(main())
