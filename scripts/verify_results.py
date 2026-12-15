#!/usr/bin/env python3
"""Verify the recorded acceptance artifacts against the task requirements.

Run from anywhere:  python scripts/verify_results.py
Exit code 0 iff every check passes.
"""
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RESULTS = ROOT / "results"


class Checker:
    def __init__(self):
        self.ok = True
        self.passed = 0

    def check(self, name, condition, detail=""):
        status = "PASS" if condition else "FAIL"
        print(f"[{status}] {name}" + (f": {detail}" if detail else ""))
        if condition:
            self.passed += 1
        else:
            self.ok = False

    def close(self, a, b, tol):
        return abs(a - b) <= tol


def load_json(rel):
    return json.loads((RESULTS / rel).read_text(encoding="utf-8"))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def check_single(c, rec, label, xy_tol=0.15, yaw_tol=0.15):
    tol = rec["tolerances"]
    c.check(f"{label}: xy tolerance", c.close(tol["xy_m"], xy_tol, 1e-9), f"{tol['xy_m']}")
    c.check(f"{label}: yaw tolerance", c.close(tol["yaw_rad"], yaw_tol, 1e-9), f"{tol['yaw_rad']}")
    c.check(f"{label}: action succeeded", rec["action_status"] == "succeeded", rec["action_status"])
    c.check(f"{label}: task result success", rec["result"] == "success", rec["result"])
    c.check(f"{label}: within tolerance flag", rec["within_tolerance"] is True)
    c.check(f"{label}: position error <= tol", rec["position_error_m"] <= tol["xy_m"],
            f"{rec['position_error_m']:.4f} m")
    c.check(f"{label}: heading error <= tol", abs(rec["heading_error_rad"]) <= tol["yaw_rad"],
            f"{rec['heading_error_rad']:.6f} rad")
    final = rec["final_pose"]
    goal = rec["goal"]
    recomputed_pos = math.hypot(final["x"] - goal["x"], final["y"] - goal["y"])
    recomputed_yaw = wrap(final["yaw"] - goal["yaw"])
    c.check(f"{label}: position error reproducible from poses",
            c.close(recomputed_pos, rec["position_error_m"], 1e-6),
            f"{recomputed_pos:.6f} vs {rec['position_error_m']:.6f}")
    c.check(f"{label}: heading error reproducible from poses",
            c.close(recomputed_yaw, rec["heading_error_rad"], 1e-6),
            f"{recomputed_yaw:.6f} vs {rec['heading_error_rad']:.6f}")
    c.check(f"{label}: positive elapsed time", rec["elapsed_sim_s"] > 0 and rec["elapsed_wall_s"] > 0,
            f"sim={rec['elapsed_sim_s']:.3f}s wall={rec['elapsed_wall_s']:.3f}s")


def main():
    c = Checker()

    # ---------- Task 1 ----------
    t1 = load_json("task1/run.json")
    c.check("task1: goal frame is map", t1["frame"] == "map" and t1["goal"]["yaw"] == 0.0)
    check_single(c, t1, "task1")

    # ---------- Task 2 ----------
    t2 = load_json("task2/run.json")
    c.check("task2: same goal as task1", t2["goal"] == t1["goal"], str(t2["goal"]))
    check_single(c, t2, "task2")
    diff = math.hypot(t2["final_pose"]["x"] - t1["final_pose"]["x"],
                      t2["final_pose"]["y"] - t1["final_pose"]["y"])
    c.check("task2: repeatability vs task1 (< 0.05 m)", diff < 0.05, f"{diff:.4f} m")

    before = json.loads((RESULTS / "task1/tf_before.json").read_text(encoding="utf-8"))
    after = json.loads((RESULTS / "task2/tf_after.json").read_text(encoding="utf-8"))
    be = {(e["parent"], e["child"]) for e in before["edges"]}
    ae = {(e["parent"], e["child"]) for e in after["edges"]}
    block = {
        x.strip()
        for x in (ROOT / "config/tf_block.txt").read_text(encoding="utf-8").replace("\r", "").replace("\n", ",").split(",")
        if x.strip()
    }
    removed = be - ae
    removed_children = {child for (_parent, child) in removed}
    before_static = before.get("static_edges", sum(1 for e in before["edges"] if e["static"]))
    after_static = after.get("static_edges", sum(1 for e in after["edges"] if e["static"]))
    c.check("task2: before tree has 24 edges", len(be) == 24, str(len(be)))
    c.check("task2: after tree has 8 edges", len(ae) == 8, str(len(ae)))
    c.check("task2: after tree is subset of before", ae <= be, f"{len(ae - be)} extra")
    c.check("task2: removed edges match stop list exactly", removed_children == block,
            f"removed={len(removed_children)} block={len(block)}")
    c.check("task2: before tree has static edges", before_static > 0, str(before_static))
    c.check("task2: after tree has static edges", after_static > 0, str(after_static))
    core = {
        ("map", "odom"), ("odom", "base_footprint"), ("base_footprint", "chassis"),
        ("chassis", "front_mid360"), ("chassis", "gimbal_yaw_odom"),
        ("gimbal_yaw_odom", "gimbal_pitch_odom"), ("gimbal_pitch_odom", "gimbal_yaw"),
        ("gimbal_yaw", "gimbal_yaw_fake"),
    }
    c.check("task2: all 8 core edges retained", ae == core, f"missing={sorted(core - ae)}")

    # ---------- Task 3 ----------
    t3 = load_json("task3/run.json")
    goals = t3["goals"]
    recs = t3["waypoints"]
    tol = t3["tolerances"]
    c.check("task3: at least 4 waypoints", len(goals) >= 4, str(len(goals)))
    c.check("task3: all waypoints success", all(r["result"] == "success" for r in recs),
            str([r["result"] for r in recs]))
    c.check("task3: no missed waypoints", t3["missed_waypoints"] == [], str(t3["missed_waypoints"]))
    c.check("task3: overall success", t3["action_status"] == "succeeded" and t3["result"] == "success"
            and t3["all_success"] is True)
    for r in recs:
        pe, ye = r["position_error_m"], abs(r["heading_error_rad"])
        c.check(f"task3: wp{r['index']} errors within tolerance",
                pe is not None and ye is not None and pe <= tol["xy_m"] and ye <= tol["yaw_rad"],
                f"pe={pe:.4f}m ye={ye:.5f}rad")
    start = t3["initial_pose"]
    d_first = math.hypot(goals[0]["x"] - start["x"], goals[0]["y"] - start["y"])
    c.check("task3: first waypoint near start (<= 1.0 m)", d_first <= 1.0, f"{d_first:.3f} m")
    # At least one turn: angle change of consecutive route segments > 15 deg.
    seg_angles = []
    for a, b in zip(goals, goals[1:]):
        seg_angles.append(math.atan2(b["y"] - a["y"], b["x"] - a["x"]))
    max_turn = max((abs(wrap(b - a)) for a, b in zip(seg_angles, seg_angles[1:])), default=0.0)
    c.check("task3: route has at least one turn (> 15 deg)", math.degrees(max_turn) > 15.0,
            f"{math.degrees(max_turn):.1f} deg")
    elapsed_ok = all(isinstance(r.get("elapsed_sim_s"), (int, float)) for r in recs)
    c.check("task3: sum of point elapsed <= total elapsed",
            elapsed_ok and sum(r["elapsed_sim_s"] for r in recs) <= t3["elapsed_sim_s"] + 0.5)

    # ---------- Task 3 timeout / stop in place ----------
    tt = load_json("task3_timeout/run.json")
    c.check("timeout: first waypoint timed out", tt["timed_out_index"] == 0
            and tt["waypoints"][0]["result"] == "timeout", str(tt["waypoints"][0]["result"]))
    c.check("timeout: later waypoints not attempted",
            all(r["result"] == "not_attempted" for r in tt["waypoints"][1:]),
            str([r["result"] for r in tt["waypoints"][1:]]))
    c.check("timeout: action canceled and task failed",
            tt["action_status"] == "canceled" and tt["result"] == "failed")
    goal0 = tt["goals"][0]
    fin = tt["final_pose"]
    dist_goal = math.hypot(fin["x"] - goal0["x"], fin["y"] - goal0["y"])
    moved = math.hypot(fin["x"] - tt["initial_pose"]["x"], fin["y"] - tt["initial_pose"]["y"])
    c.check("timeout: robot did not reach timed-out waypoint", dist_goal > 0.15, f"dist={dist_goal:.4f} m")
    c.check("timeout: robot moved only partway before stopping", moved < 0.5, f"moved={moved:.4f} m")

    print(f"\nSummary: {c.passed} checks passed" + ("" if c.ok else " — SOME CHECKS FAILED"))
    return 0 if c.ok else 1


if __name__ == "__main__":
    sys.exit(main())
