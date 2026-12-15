#!/usr/bin/env python3
"""Regenerate config/nav2_params_failure.yaml from nav2_params.yaml.

The native-failure test isolates Nav2 waypoint_follower stop_on_failure
semantics. With the main BT (navigate_to_pose_w_replanning_and_recovery,
10 retries, RoundRobin clear-costmap / BackUp 1.0 m), a planning failure
makes the robot wander metres away during recovery before aborting
(observed final pose 4.1 m from the unreachable waypoint), which obscures
"stop at the failure position". This isolated file therefore only swaps
bt_navigator.default_nav_to_pose_bt_xml to Nav2's stock
navigate_w_replanning_only_if_goal_is_updated.xml (no recovery actions);
planner, controller, costmaps and stop_on_failure=true are unchanged.
The main tasks keep the upstream recovery BT."""
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent

OLD = ("    default_nav_to_pose_bt_xml: "
       "$(find-pkg-share pb2025_nav_bringup)/behavior_trees/"
       "navigate_to_pose_w_replanning_and_recovery.xml")
NEW = ("    default_nav_to_pose_bt_xml: "
       "/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/"
       "navigate_w_replanning_only_if_goal_is_updated.xml")


def make(src_text):
    if src_text.count(OLD) != 1:
        raise ValueError(f"expected exactly one BT xml line, got {src_text.count(OLD)}")
    header = (
        "# Native-failure test only: generated from nav2_params.yaml by\n"
        "# scripts/make_failure_params.py (BT without recovery actions;\n"
        "# see README native-failure section).\n"
    )
    return header + src_text.replace(OLD, NEW)


def main():
    src = (ROOT / "config/nav2_params.yaml").read_text(encoding="utf-8")
    (ROOT / "config/nav2_params_failure.yaml").write_text(make(src), encoding="utf-8")
    print("wrote config/nav2_params_failure.yaml")
    return 0


if __name__ == "__main__":
    sys.exit(main())
