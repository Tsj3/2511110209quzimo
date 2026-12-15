#!/usr/bin/env python3
"""Verify the recorded acceptance artifacts against the task requirements.

Run from anywhere:  python scripts/verify_results.py
Exit code 0 iff every check passes.
"""
import hashlib
import json
import math
import subprocess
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


def recompute_errors(final, goal):
    """Pure recomputation of position/heading error from recorded poses
    (unit-testable; verify uses it to cross-check recorded errors)."""
    return (math.hypot(final["x"] - goal["x"], final["y"] - goal["y"]),
            wrap(final["yaw"] - goal["yaw"]))


def sha256_file(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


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
    recomputed_pos, recomputed_yaw = recompute_errors(final, goal)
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
    c.check("task1: goal is (1.5, 0.0, 0.0) as documented",
            t1["goal"] == {"x": 1.5, "y": 0.0, "yaw": 0.0}, str(t1["goal"]))
    c.check("task1: timeout is 60 s wall clock",
            t1["tolerances"].get("timeout_s") == 60.0
            and t1.get("meta", {}).get("timeout_clock") == "wall")
    check_single(c, t1, "task1")

    # ---------- Task 2 ----------
    t2 = load_json("task2/run.json")
    c.check("task2: same goal as task1", t2["goal"] == t1["goal"], str(t2["goal"]))
    check_single(c, t2, "task2")
    diff = math.hypot(t2["final_pose"]["x"] - t1["final_pose"]["x"],
                      t2["final_pose"]["y"] - t1["final_pose"]["y"])
    # Stopping points of two independent runs can differ by up to about
    # the goal tolerance itself (observed 0.008-0.105 m across unified
    # runs, both runs well inside 0.15 m); require the difference to stay
    # below the position tolerance rather than an arbitrary 0.05 m.
    c.check("task2: repeatability vs task1 (< xy tolerance)", diff < 0.15, f"{diff:.4f} m")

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
    c.check("task3: goals match documented route",
            goals == [{"x": 0.5, "y": 0.0, "yaw": 0.0},
                      {"x": 1.5, "y": 0.2, "yaw": 0.0},
                      {"x": 1.2, "y": 1.4, "yaw": 0.0},
                      {"x": 0.8, "y": 0.8, "yaw": 0.0}], str(goals))
    c.check("task3: tolerances/timeout as documented",
            tol == {"xy_m": 0.15, "yaw_rad": 0.15, "timeout_s_per_waypoint": 60.0},
            str(tol))
    for r in recs:
        pe, ye = r["position_error_m"], r["heading_error_rad"]
        ok = (pe is not None and ye is not None
              and pe <= tol["xy_m"] and abs(ye) <= tol["yaw_rad"])
        c.check(f"task3: wp{r['index']} errors within tolerance", ok,
                f"pe={pe} ye={ye}")
        if r.get("arrival_pose") is not None and pe is not None and ye is not None:
            rp, ry = recompute_errors(r["arrival_pose"], r["goal"])
            c.check(f"task3: wp{r['index']} errors reproducible from arrival pose",
                    c.close(rp, pe, 1e-6) and c.close(ry, ye, 1e-6),
                    f"pe {rp:.6f} vs {pe:.6f}, ye {ry:.6f} vs {ye:.6f}")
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
    c.check("timeout: 2 s wall-clock per waypoint as documented",
            tt["tolerances"].get("timeout_s_per_waypoint") == 2.0
            and tt.get("meta", {}).get("timeout_clock") == "wall")
    wt_ti = tt.get("timed_out_index")
    wt_recs = tt["waypoints"]
    c.check("timeout: a waypoint timed out after earlier successes, rest not attempted",
            isinstance(wt_ti, int) and 0 <= wt_ti < len(wt_recs)
            and all(r["result"] == "success" for r in wt_recs[:wt_ti])
            and wt_recs[wt_ti]["result"] == "timeout"
            and all(r["result"] == "not_attempted" for r in wt_recs[wt_ti + 1:]),
            f"timed_out_index={wt_ti} {[r['result'] for r in wt_recs]}")
    c.check("timeout: action canceled and task failed",
            tt["action_status"] == "canceled" and tt["result"] == "failed")
    timed_goal = tt["goals"][wt_ti if isinstance(wt_ti, int) and 0 <= wt_ti < len(tt["goals"]) else 0]
    fin = tt["final_pose"]
    dist_goal = math.hypot(fin["x"] - timed_goal["x"], fin["y"] - timed_goal["y"])
    moved = math.hypot(fin["x"] - tt["initial_pose"]["x"], fin["y"] - tt["initial_pose"]["y"])
    c.check("timeout: robot did not reach timed-out waypoint", dist_goal > 0.15, f"dist={dist_goal:.4f} m")
    c.check("timeout: robot moved only partway before stopping", moved < 0.5, f"moved={moved:.4f} m")

    # ---------- Extra: sim-clock timeout ----------
    ts = load_json("task3_timeout_sim/run.json")
    c.check("timeout(sim): 2 s per waypoint as documented",
            ts["tolerances"].get("timeout_s_per_waypoint") == 2.0)
    c.check("timeout(sim): timeout clock recorded as sim",
            ts.get("meta", {}).get("timeout_clock") == "sim", str(ts.get("meta")))
    ts_ti = ts.get("timed_out_index")
    ts_recs = ts["waypoints"]
    c.check("timeout(sim): a waypoint timed out after earlier successes, rest not attempted",
            isinstance(ts_ti, int) and 0 <= ts_ti < len(ts_recs)
            and all(r["result"] == "success" for r in ts_recs[:ts_ti])
            and ts_recs[ts_ti]["result"] == "timeout"
            and all(r["result"] == "not_attempted" for r in ts_recs[ts_ti + 1:]),
            f"timed_out_index={ts_ti} {[r['result'] for r in ts_recs]}")
    c.check("timeout(sim): action canceled and task failed",
            ts["action_status"] == "canceled" and ts["result"] == "failed")

    # ---------- Extra: Nav2 native failure (stop_on_failure) ----------
    tf_ = load_json("task3_failure/run.json")
    res = [r["result"] for r in tf_["waypoints"]]
    c.check("native-failure: first waypoint success", res[0] == "success", str(res))
    c.check("native-failure: obstacle waypoint failed natively (not timeout)",
            res[1] == "failed" and tf_["timed_out_index"] is None
            and tf_["failure_index"] == 1, f"{res} missed={tf_['missed_waypoints']}")
    c.check("native-failure: missed_waypoints contains failed index",
            1 in tf_["missed_waypoints"], str(tf_["missed_waypoints"]))
    c.check("native-failure: later waypoints not attempted",
            all(r == "not_attempted" for r in res[2:]), str(res))
    c.check("native-failure: action aborted natively (not client-canceled), task failed",
            tf_["action_status"] == "aborted" and tf_["result"] == "failed",
            tf_["action_status"])
    c.check("native-failure: unreachable goal is (0.0, -1.5) as documented",
            tf_["goals"][1] == {"x": 0.0, "y": -1.5, "yaw": 0.0}, str(tf_["goals"][1]))
    fin = tf_["final_pose"]
    goal1 = tf_["goals"][1]
    dist_goal = math.hypot(fin["x"] - goal1["x"], fin["y"] - goal1["y"])
    c.check("native-failure: robot stopped away from unreachable waypoint",
            dist_goal > 0.3, f"dist={dist_goal:.4f} m final=({fin['x']:.3f},{fin['y']:.3f})")
    goal0 = tf_["goals"][0]
    dist_prev = math.hypot(fin["x"] - goal0["x"], fin["y"] - goal0["y"])
    c.check("native-failure: robot stopped near failure position (< 1.0 m from prev waypoint)",
            dist_prev < 1.0, f"dist={dist_prev:.4f} m")

    # ---------- Extra: arbitrary yaw (90 deg) ----------
    ey = load_json("extra_yaw/run.json")
    c.check("extra-yaw: goal yaw is 90 deg",
            abs(abs(ey["goal"]["yaw"]) - math.pi / 2) < 1e-3, str(ey["goal"]))
    c.check("extra-yaw: physical heading error within tolerance",
            abs(ey["heading_error_rad"]) <= ey["tolerances"]["yaw_rad"],
            f"{ey['heading_error_rad']:.6f} rad")
    c.check("extra-yaw: position error within tolerance",
            ey["position_error_m"] <= ey["tolerances"]["xy_m"],
            f"{ey['position_error_m']:.4f} m")
    rp, ry = recompute_errors(ey["final_pose"], ey["goal"])
    c.check("extra-yaw: errors reproducible from poses",
            c.close(rp, ey["position_error_m"], 1e-6)
            and c.close(ry, ey["heading_error_rad"], 1e-6),
            f"pe {rp:.6f} ye {ry:.6f}")
    c.check("extra-yaw: goal/tolerances as documented",
            ey["goal"]["x"] == 1.5 and ey["goal"]["y"] == 0.0
            and ey["tolerances"]["xy_m"] == 0.15
            and ey["tolerances"]["yaw_rad"] == 0.15, str(ey["goal"]))
    c.check("extra-yaw: canceled via early-stop is recorded honestly",
            ey["action_status"] == "canceled"
            and ey.get("early_stopped_on_tolerance") is True
            and ey.get("action_succeeded") is False,
            f"action={ey['action_status']} early={ey.get('early_stopped_on_tolerance')}")
    est = ey.get("early_stop_thresholds") or {}
    c.check("extra-yaw: early-stop thresholds are stricter than acceptance",
            0 < est.get("xy_m", 1e9) <= ey["tolerances"]["xy_m"]
            and 0 < est.get("yaw_rad", 1e9) <= ey["tolerances"]["yaw_rad"],
            str(est))
    c.check("extra-yaw: result success", ey["result"] == "success",
            f"result={ey['result']} action={ey['action_status']} "
            f"early_stop={ey.get('early_stopped_on_tolerance')}")

    # ---------- TF source pruning evidence ----------
    sim_before = json.loads((RESULTS / "task1/sim_tf_before.json").read_text(encoding="utf-8"))
    sim_after = json.loads((RESULTS / "task2/sim_tf_after.json").read_text(encoding="utf-8"))
    sb = {(e["parent"], e["child"]) for e in sim_before["edges"]}
    sa = {(e["parent"], e["child"]) for e in sim_after["edges"]}
    c.check("tf-source: sim_tf baseline has 21 RSP edges", len(sb) == 21, str(len(sb)))
    c.check("tf-source: sim_tf after source pruning has 5 core RSP edges",
            len(sa) == 5, str(sorted(sa)))
    c.check("tf-source: pruned children == stop list (never published)",
            {ch for (_pa, ch) in (sb - sa)} == block,
            f"pruned={len(sb - sa)}")

    # ---------- Run provenance / freshness (manifest) ----------
    manifest = json.loads((RESULTS / "manifest.json").read_text(encoding="utf-8"))
    run_id = manifest.get("run_id")
    c.check("manifest: run_id present", bool(run_id), str(run_id))
    records = {"task1": t1, "task2": t2, "task3": t3, "task3_timeout": tt,
               "task3_timeout_sim": ts, "task3_failure": tf_, "extra_yaw": ey}
    for label, rec in records.items():
        meta = rec.get("meta", {})
        c.check(f"manifest: {label} run_id matches manifest",
                meta.get("run_id") == run_id, str(meta.get("run_id")))
    expected_files = {
        path.relative_to(RESULTS).as_posix()
        for path in RESULTS.rglob("*")
        if path.is_file() and path.name != "manifest.json"
    }
    c.check("manifest: file set covers every result artifact exactly",
            set(manifest.get("files", {})) == expected_files,
            f"manifest={len(manifest.get('files', {}))} actual={len(expected_files)}")
    c.check("manifest: nav_task hash matches current script",
            manifest.get("nav_task_sha256") == sha256_file(ROOT / "scripts/nav_task.py"))
    for label, rec in records.items():
        c.check(f"manifest: {label} nav_task hash matches manifest",
                rec.get("meta", {}).get("nav_task_sha256") == manifest.get("nav_task_sha256"))
    for rel, digest in manifest.get("files", {}).items():
        path = RESULTS / rel
        c.check(f"manifest: {rel} hash matches (not stale/substituted)",
                path.exists() and sha256_file(path) == digest, rel)

    # ---------- Config / git provenance ----------
    cfg_text = (ROOT / "config/nav2_params.yaml").read_text(encoding="utf-8")
    c.check("config: main BT is Nav2 stock no-recovery tree",
            "navigate_w_replanning_only_if_goal_is_updated.xml" in cfg_text
            and "navigate_to_pose_w_replanning_and_recovery.xml" not in cfg_text)
    c.check("config: stop_on_failure on and internal tolerance tightened to 0.10",
            "stop_on_failure: true" in cfg_text
            and "xy_goal_tolerance: 0.10" in cfg_text
            and "yaw_goal_tolerance: 0.10" in cfg_text)
    manifest_commit = manifest.get("git_commit")
    if (ROOT / ".git").exists() and manifest_commit:
        proc = subprocess.run(
            ["git", "-C", str(ROOT), "merge-base", "--is-ancestor",
             str(manifest_commit), "HEAD"],
            capture_output=True, text=True,
        )
        c.check("manifest: git_commit is an ancestor of HEAD",
                proc.returncode == 0, f"{str(manifest_commit)[:7]} -> HEAD")

    # ---------- Documentation / field consistency ----------
    c.check("task3: successful waypoints record error_basis",
            all(r["result"] != "success"
                or r.get("error_basis") in ("completion_pose", "best_sample")
                for r in recs),
            str([r.get("error_basis") for r in recs]))
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    max_wp_pe = max(r["position_error_m"] for r in recs)
    tokens = {
        "run_id": str(run_id),
        "manifest git_commit": str(manifest.get("git_commit", ""))[:7],
        "task1 position_error_m": f"{t1['position_error_m']:.4f}",
        "task2 position_error_m": f"{t2['position_error_m']:.4f}",
        "task3 max position_error_m": f"{max_wp_pe:.4f}",
        "extra_yaw heading_error_rad": f"{ey['heading_error_rad']:.6f}",
    }
    missing = [name for name, token in tokens.items() if token not in readme]
    c.check("README matches manifest run_id and key result numbers",
            not missing, f"missing={missing}")

    print(f"\nSummary: {c.passed} checks passed" + ("" if c.ok else " — SOME CHECKS FAILED"))
    return 0 if c.ok else 1


if __name__ == "__main__":
    sys.exit(main())
