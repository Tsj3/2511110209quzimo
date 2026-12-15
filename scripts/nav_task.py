#!/usr/bin/env python3
"""Navigation task runner for the SMBU simulation stack.

Subcommands:
  single     Task 1/2: send one NavigateToPose goal, record pose/error/time/result.
  waypoints  Task 3: send the SMBU Nav2 FollowWaypoints action, enforce a
             per-waypoint timeout and record per-point results.
  pose       Print the current map->base_footprint pose.

All poses are in the ROS map frame. Position error is the XY Euclidean
distance; heading error is wrap(yaw_actual - yaw_goal) in radians.
"""
import argparse
import datetime
import hashlib
import json
import math
import os
import sys
import time

try:
    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped, Twist
    from nav2_msgs.action import FollowWaypoints, NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformException
except ImportError:  # pure helpers stay importable for unit tests without ROS
    rclpy = None
    GoalStatus = None
    Node = object

STATUS_NAME = {} if GoalStatus is None else {
    GoalStatus.STATUS_UNKNOWN: "unknown",
    GoalStatus.STATUS_ACCEPTED: "accepted",
    GoalStatus.STATUS_EXECUTING: "executing",
    GoalStatus.STATUS_CANCELING: "canceling",
    GoalStatus.STATUS_SUCCEEDED: "succeeded",
    GoalStatus.STATUS_CANCELED: "canceled",
    GoalStatus.STATUS_ABORTED: "aborted",
}


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def pose_error_calc(goal_x, goal_y, goal_yaw, pose):
    """Pure pose-error computation (unit-testable without ROS)."""
    pe = math.hypot(pose["x"] - goal_x, pose["y"] - goal_y)
    ye = wrap_angle(pose["yaw"] - goal_yaw)
    return float(pe), float(ye)


def timeout_expired(start_wall, start_sim, now_wall, now_sim, timeout, clock="wall"):
    """Pure timeout decision. clock='wall' uses monotonic wall seconds;
    clock='sim' uses ROS /clock simulation seconds (which run at ~0.5x
    wall speed in this WSL2 setup, so a sim timeout takes longer in
    wall time). Unknown clocks are rejected."""
    if clock == "wall":
        return (now_wall - start_wall) > timeout
    if clock == "sim":
        if start_sim is None or now_sim is None:
            return False
        return (now_sim - start_sim) > timeout
    raise ValueError(f"unknown timeout clock: {clock!r}")


def run_meta(timeout_clock="wall", started_at=None):
    """Provenance recorded in every run.json so stale results cannot be
    silently substituted: wall-clock start time, the NAV_RUN_ID shared by
    one run_all.sh invocation, and a hash of this script."""
    try:
        digest = hashlib.sha256(open(__file__, "rb").read()).hexdigest()
    except OSError:
        digest = None
    return {
        "started_at": started_at or datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "run_id": os.environ.get("NAV_RUN_ID") or None,
        "nav_task_sha256": digest,
        "timeout_clock": timeout_clock,
    }


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def yaw_to_quat(yaw):
    from geometry_msgs.msg import Quaternion

    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class NavTask(Node):
    def __init__(self, ns):
        super().__init__(
            "nav_task",
            namespace=ns,
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.ns = ns
        self.buffer = Buffer()
        # tf2_ros.TransformListener subscribes to absolute /tf, while the SMBU
        # stack keeps TF inside the robot namespace. Feed the Buffer directly.
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        static_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(TFMessage, f"/{ns}/tf", self._on_tf, qos)
        self.create_subscription(TFMessage, f"/{ns}/tf_static", self._on_tf_static, static_qos)
        self._sim_time_s = None
        self.create_subscription(Clock, "/clock", self._on_clock, qos)
        self.cmd_vel_pub = self.create_publisher(Twist, f"/{ns}/cmd_vel", 10)
        self.nav_client = ActionClient(self, NavigateToPose, f"/{ns}/navigate_to_pose")
        self.wp_client = ActionClient(self, FollowWaypoints, f"/{ns}/follow_waypoints")
        self.exec_ = SingleThreadedExecutor()
        self.exec_.add_node(self)

    # ---------- helpers ----------
    def _on_tf(self, msg):
        for t in msg.transforms:
            self.buffer.set_transform(t, "default_authority")

    def _on_tf_static(self, msg):
        for t in msg.transforms:
            self.buffer.set_transform(t, "default_authority")

    def _on_clock(self, msg):
        self._sim_time_s = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.exec_.spin_once(timeout_sec=0.02)

    def spin_until(self, future, timeout_wall):
        end = time.monotonic() + timeout_wall
        while not future.done() and time.monotonic() < end:
            self.exec_.spin_once(timeout_sec=0.02)
        return future.done()

    def send_goal_retry(self, client, req, feedback_callback=None, attempts=15):
        """Send a goal, retrying if the action server is still activating and
        briefly rejects the goal (observed right after lifecycle activation)."""
        for attempt in range(1, attempts + 1):
            if feedback_callback is None:
                fut = client.send_goal_async(req)
            else:
                fut = client.send_goal_async(req, feedback_callback=feedback_callback)
            if not self.spin_until(fut, 30.0):
                # Previous send is still pending; resending could queue a
                # duplicate goal, so fail loudly instead.
                raise RuntimeError("goal send timed out (no accept/reject in 30 s)")
            handle = fut.result()
            if handle and handle.accepted:
                return handle
            self.get_logger().warn(
                f"goal not accepted (attempt {attempt}/{attempts}); retrying in 1.5 s"
            )
            self.spin_for(1.5)
        raise RuntimeError("action server kept rejecting the goal")

    def get_pose(self, frame="base_footprint", timeout=5.0):
        """Return dict with x,y,yaw,stamp_s for map->frame."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.exec_.spin_once(timeout_sec=0.02)
            try:
                tf = self.buffer.lookup_transform("map", frame, rclpy.time.Time())
                t = tf.transform.translation
                yaw = yaw_from_quat(tf.transform.rotation)
                return {
                    "x": float(t.x),
                    "y": float(t.y),
                    "z": float(t.z),
                    "yaw": float(yaw),
                    "yaw_deg": float(math.degrees(yaw)),
                    "stamp_s": float(tf.header.stamp.sec)
                    + float(tf.header.stamp.nanosec) * 1e-9,
                    "frame": frame,
                }
            except TransformException:
                continue
        raise RuntimeError(f"TF map->{frame} unavailable after {timeout}s")

    def wait_localization_stable(self, timeout=25.0, window=1.5, pos_tol=0.04, yaw_tol=0.05):
        """Wait until map->base_footprint is available and stable for one
        window, so the first goal is not sent while relocalization is still
        converging (which can make the first leg much slower than expected)."""
        end = time.monotonic() + timeout
        prev = None
        while time.monotonic() < end:
            try:
                pose = self.get_pose(timeout=1.0)
            except RuntimeError:
                continue
            if prev is not None:
                dpos = math.hypot(pose["x"] - prev["x"], pose["y"] - prev["y"])
                dyaw = abs(wrap_angle(pose["yaw"] - prev["yaw"]))
                if dpos <= pos_tol and dyaw <= yaw_tol:
                    return pose
            prev = pose
            self.spin_for(window)
        self.get_logger().warn("localization stability wait timed out; continuing")
        return self.get_pose()

    def make_pose(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x = float(x)
        p.pose.position.y = float(y)
        p.pose.position.z = 0.0
        p.pose.orientation = yaw_to_quat(float(yaw))
        return p

    def pose_error(self, goal_x, goal_y, goal_yaw, pose):
        return pose_error_calc(goal_x, goal_y, goal_yaw, pose)

    def sim_now(self):
        if self._sim_time_s is not None:
            return self._sim_time_s
        t = self.get_clock().now()
        return float(t.nanoseconds) * 1e-9

    # ---------- task 1/2 ----------
    def run_single(self, goal, xy_tol, yaw_tol, timeout, settle=1.0,
                   timeout_clock="wall", early_stop_on_tolerance=False,
                   early_stop_xy_tol=None, early_stop_yaw_tol=None):
        started_at = datetime.datetime.now(datetime.timezone.utc).isoformat()
        stop_xy = xy_tol if early_stop_xy_tol is None else early_stop_xy_tol
        stop_yaw = yaw_tol if early_stop_yaw_tol is None else early_stop_yaw_tol
        self.get_logger().info("waiting for navigate_to_pose action server...")
        if not self.nav_client.wait_for_server(timeout_sec=60.0):
            raise RuntimeError("navigate_to_pose server unavailable")
        init = self.wait_localization_stable()
        goal_pose = self.make_pose(goal["x"], goal["y"], goal["yaw"])

        req = NavigateToPose.Goal()
        req.pose = goal_pose
        handle = self.send_goal_retry(self.nav_client, req)
        accepted = bool(handle and handle.accepted)
        sim_start, wall_start = self.sim_now(), time.monotonic()

        timed_out = False
        early_stopped = False
        status = GoalStatus.STATUS_UNKNOWN
        result_response = None
        if accepted:
            result_future = handle.get_result_async()
            # Hard wall cap so a stalled sim clock can never hang forever.
            hard_end = wall_start + max(timeout * 4.0, timeout + 120.0)
            within_since = None
            while not result_future.done() and time.monotonic() < hard_end:
                self.exec_.spin_once(timeout_sec=0.05)
                if timeout_expired(wall_start, sim_start, time.monotonic(),
                                   self.sim_now(), timeout, timeout_clock):
                    break
                if early_stop_on_tolerance:
                    # Extra-yaw test: Nav2's goal checker sees the fake
                    # (non-rotating) base frame, so it may never report
                    # success for a rotated goal even when the physical
                    # chassis reached it. Poll the physical pose and stop
                    # once it is inside tolerance.
                    try:
                        pose = self.get_pose(timeout=0.2)
                    except RuntimeError:
                        continue
                    pe, ye = self.pose_error(goal["x"], goal["y"], goal["yaw"], pose)
                    if pe <= stop_xy and abs(ye) <= stop_yaw:
                        # Require a stable stay inside tolerance, not a
                        # momentary crossing while still rotating.
                        if within_since is None:
                            within_since = time.monotonic()
                        elif time.monotonic() - within_since >= 0.3:
                            early_stopped = True
                            break
                    else:
                        within_since = None
            if result_future.done():
                result_response = result_future.result()
                status = result_response.status
            elif early_stopped:
                cancel_future = handle.cancel_goal_async()
                self.spin_until(cancel_future, 5.0)
                # Brake: the chassis keeps rotating from inertia after the
                # cancel (observed overshoot past a 90 deg goal), so hold
                # zero velocity on the chassis cmd_vel while settling.
                brake_end = time.monotonic() + 2.0
                while time.monotonic() < brake_end:
                    self.cmd_vel_pub.publish(Twist())
                    self.exec_.spin_once(timeout_sec=0.05)
                if result_future.done():
                    result_response = result_future.result()
                    status = result_response.status
                else:
                    status = GoalStatus.STATUS_CANCELING
            else:
                timed_out = True
                cancel_future = handle.cancel_goal_async()
                self.spin_until(cancel_future, 5.0)
                self.spin_for(1.0)
                if result_future.done():
                    result_response = result_future.result()
                    status = result_response.status
                else:
                    status = GoalStatus.STATUS_CANCELING
        sim_end, wall_end = self.sim_now(), time.monotonic()

        self.spin_for(settle)
        final = self.get_pose()
        pe, ye = self.pose_error(goal["x"], goal["y"], goal["yaw"], final)
        within = (pe <= xy_tol) and (abs(ye) <= yaw_tol)
        action_ok = (status == GoalStatus.STATUS_SUCCEEDED) and not timed_out
        # With early_stop_on_tolerance the physical pose is the criterion
        # (documented in README extra-yaw section); action_status is still
        # recorded verbatim.
        success = within and (action_ok or early_stopped)
        result = "success" if success else ("timeout" if timed_out else "failed")
        return {
            "task": "single",
            "frame": "map",
            "robot_frame": "base_footprint",
            "goal": goal,
            "tolerances": {"xy_m": xy_tol, "yaw_rad": yaw_tol, "timeout_s": timeout},
            "initial_pose": init,
            "final_pose": final,
            "position_error_m": pe,
            "heading_error_rad": ye,
            "heading_error_deg": math.degrees(ye),
            "elapsed_sim_s": sim_end - sim_start,
            "elapsed_wall_s": wall_end - wall_start,
            "action_accepted": accepted,
            "action_status": STATUS_NAME.get(status, str(status)),
            "action_succeeded": bool(action_ok),
            "timed_out": timed_out,
            "early_stopped_on_tolerance": bool(early_stopped),
            "early_stop_thresholds": (
                {"xy_m": stop_xy, "yaw_rad": stop_yaw}
                if early_stop_on_tolerance else None
            ),
            "within_tolerance": bool(within),
            "result": result,
            "meta": run_meta(timeout_clock, started_at),
        }

    # ---------- task 3 ----------
    def run_waypoints(self, waypoints, xy_tol, yaw_tol, timeout, settle=1.0,
                      timeout_clock="wall"):
        started_at = datetime.datetime.now(datetime.timezone.utc).isoformat()
        self.get_logger().info("waiting for follow_waypoints action server...")
        if not self.wp_client.wait_for_server(timeout_sec=60.0):
            raise RuntimeError("follow_waypoints server unavailable")
        init = self.wait_localization_stable()
        req = FollowWaypoints.Goal()
        req.poses = [self.make_pose(w["x"], w["y"], w["yaw"]) for w in waypoints]

        n = len(waypoints)
        records = [
            {
                "index": i,
                "goal": waypoints[i],
                "result": "not_attempted",
                "position_error_m": None,
                "heading_error_rad": None,
                "heading_error_deg": None,
                "elapsed_sim_s": None,
                "elapsed_wall_s": None,
                "arrival_pose": None,
                "error_basis": None,
            }
            for i in range(n)
        ]

        sim_start, wall_start = self.sim_now(), time.monotonic()
        state = {
            "current": None,
            "fb_idx": None,
            "wp_start_sim": sim_start,
            "wp_start_wall": wall_start,
            "entered": set(),
            "best_pose": None,
            "best_pe": None,
            "last_pose": None,
            "last_pe": None,
            "last_ye": None,
        }
        sim_ref = [sim_start]

        def start_point(idx, now_sim, now_wall):
            state["current"] = idx
            state["wp_start_sim"] = now_sim
            state["wp_start_wall"] = now_wall
            state["last_pose"] = None
            state["last_pe"] = None
            state["last_ye"] = None
            state["best_pose"] = None
            state["best_pe"] = None

        def finalize_point(idx, now_sim, now_wall, pose, basis=None):
            if idx is None or idx < 0 or idx >= n or idx not in state["entered"]:
                return
            if pose is None:
                # WaitAtWaypoint now pauses 800 ms at every waypoint, so the
                # latest sample at feedback transition is a settled pose.
                # Prefer it; fall back to the closest in-tolerance sample only
                # if that transition pose is somehow outside tolerance.
                last = state["last_pose"]
                last_ok = False
                if last is not None:
                    lpe, lye = self.pose_error(
                        waypoints[idx]["x"], waypoints[idx]["y"],
                        waypoints[idx]["yaw"], last,
                    )
                    last_ok = lpe <= xy_tol and abs(lye) <= yaw_tol
                if last_ok:
                    pose = last
                    basis = "completion_pose"
                elif state["best_pose"] is not None:
                    pose = state["best_pose"]
                    basis = "best_sample"
                else:
                    pose = last
                    basis = "completion_pose"
            if pose is None:
                return
            if basis is None:
                basis = "completion_pose"
            pe, ye = self.pose_error(
                waypoints[idx]["x"], waypoints[idx]["y"], waypoints[idx]["yaw"], pose
            )
            if pe > xy_tol or abs(ye) > yaw_tol:
                return
            records[idx].update(
                {
                    "result": "success",
                    "position_error_m": pe,
                    "heading_error_rad": ye,
                    "heading_error_deg": math.degrees(ye),
                    "elapsed_sim_s": now_sim - state["wp_start_sim"],
                    "elapsed_wall_s": now_wall - state["wp_start_wall"],
                    "arrival_pose": pose,
                    "error_basis": basis,
                }
            )

        def feedback_cb(fb):
            state["fb_idx"] = int(fb.feedback.current_waypoint)

        handle = self.send_goal_retry(self.wp_client, req, feedback_callback=feedback_cb)
        # Start timing after the goal is actually accepted (retries may have
        # consumed time while the lifecycle manager was still activating).
        sim_start, wall_start = self.sim_now(), time.monotonic()
        state["wp_start_sim"] = sim_start
        state["wp_start_wall"] = wall_start
        sim_ref[0] = sim_start

        result_future = handle.get_result_async()
        timed_out_index = None
        # Hard wall cap (see run_single); per-point timeout itself follows
        # timeout_clock.
        end_wall = wall_start + max(timeout * n * 4.0, timeout * n + 180.0)

        while not result_future.done():
            self.exec_.spin_once(timeout_sec=0.03)
            now_sim = self.sim_now()
            sim_ref[0] = now_sim
            now_wall = time.monotonic()
            if now_wall > end_wall:
                self.get_logger().warn("overall route timeout reached; canceling waypoint goal")
                if timed_out_index is None and state["current"] is not None \
                        and state["current"] < n:
                    timed_out_index = state["current"]
                cancel_future = handle.cancel_goal_async()
                self.spin_until(cancel_future, 5.0)
                break
            # Feedback current_waypoint changes only after the previous waypoint
            # has been reported reached, so finalize the previous point there.
            fb = state["fb_idx"]
            if fb is not None and fb != state["current"]:
                finalize_point(state["current"], now_sim, now_wall, None)
                if fb < n:
                    start_point(fb, now_sim, now_wall)
                else:
                    state["current"] = fb
            if state["current"] is None:
                start_point(0, sim_start, wall_start)
            idx = state["current"]
            if idx is None or idx >= n:
                continue
            try:
                pose = self.get_pose(timeout=0.3)
            except RuntimeError:
                continue
            state["last_pose"] = pose
            pe, ye = self.pose_error(
                waypoints[idx]["x"], waypoints[idx]["y"], waypoints[idx]["yaw"], pose
            )
            state["last_pe"], state["last_ye"] = pe, ye
            score = max(pe / xy_tol, abs(ye) / yaw_tol) if xy_tol > 0 and yaw_tol > 0 else pe
            if state["best_pe"] is None or score < state["best_pe"]:
                state["best_pe"] = score
                state["best_pose"] = pose
            if pe <= xy_tol and abs(ye) <= yaw_tol:
                state["entered"].add(idx)
            if timeout_expired(state["wp_start_wall"], state["wp_start_sim"],
                               now_wall, now_sim, timeout, timeout_clock) \
                    and idx not in state["entered"]:
                timed_out_index = idx
                self.get_logger().warn(f"waypoint {idx} timeout after {timeout}s; canceling")
                cancel_future = handle.cancel_goal_async()
                self.spin_until(cancel_future, 5.0)
                break

        if not result_future.done():
            self.spin_for(1.0)
        status = GoalStatus.STATUS_UNKNOWN
        missed = []
        if result_future.done():
            rr = result_future.result()
            status = rr.status
            try:
                missed = [int(i) for i in rr.result.missed_waypoints]
            except Exception:
                missed = []
        sim_end, wall_end = self.sim_now(), time.monotonic()

        self.spin_for(settle)
        final = self.get_pose()
        # Finalize the last active waypoint; if the settled pose drifted
        # out of tolerance but a sampled pose was inside, use the best one.
        cur = state["current"]
        if cur is not None and 0 <= cur < n and state["best_pose"] is not None:
            bpe, bye = self.pose_error(waypoints[cur]["x"], waypoints[cur]["y"],
                                       waypoints[cur]["yaw"], state["best_pose"])
            fpe, fye = self.pose_error(waypoints[cur]["x"], waypoints[cur]["y"],
                                       waypoints[cur]["yaw"], final)
            if bpe <= xy_tol and abs(bye) <= yaw_tol and (fpe > xy_tol or abs(fye) > yaw_tol):
                finalize_point(cur, sim_end, wall_end, state["best_pose"], basis="best_sample")
            else:
                finalize_point(cur, sim_end, wall_end, final)
        else:
            finalize_point(cur, sim_end, wall_end, final)
        failure_index = None
        for i in range(n):
            if records[i]["result"] == "success":
                continue
            if i == timed_out_index:
                records[i]["result"] = "timeout"
                if failure_index is None:
                    failure_index = i
            elif i in missed:
                if failure_index is None:
                    records[i]["result"] = "failed"
                    failure_index = i
                else:
                    records[i]["result"] = "not_attempted"
            elif (
                failure_index is None
                and i == state["current"]
                and status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)
                and i not in state["entered"]
            ):
                records[i]["result"] = "failed"
                failure_index = i
            else:
                records[i]["result"] = "not_attempted"
        all_success = all(r["result"] == "success" for r in records)
        return {
            "task": "waypoints",
            "frame": "map",
            "robot_frame": "base_footprint",
            "goals": waypoints,
            "tolerances": {"xy_m": xy_tol, "yaw_rad": yaw_tol, "timeout_s_per_waypoint": timeout},
            "initial_pose": init,
            "final_pose": final,
            "waypoints": records,
            "action_status": STATUS_NAME.get(status, str(status)),
            "missed_waypoints": missed,
            "timed_out_index": timed_out_index,
            "failure_index": failure_index,
            "elapsed_sim_s": sim_end - sim_start,
            "elapsed_wall_s": wall_end - wall_start,
            "all_success": bool(all_success),
            "result": "success" if all_success else "failed",
            "meta": run_meta(timeout_clock, started_at),
        }

    def run_pose(self):
        return self.get_pose()


def parse_waypoints(text):
    out = []
    for part in text.split(";"):
        part = part.strip()
        if not part:
            continue
        vals = [float(v) for v in part.replace(",", " ").split()]
        if len(vals) != 3 or not all(math.isfinite(v) for v in vals):
            raise ValueError(f"waypoint must be finite 'x y yaw': {part}")
        out.append({"x": vals[0], "y": vals[1], "yaw": vals[2]})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ns", default="red_standard_robot1")
    ap.add_argument("--xy-tol", type=float, default=0.15)
    ap.add_argument("--yaw-tol", type=float, default=0.15)
    ap.add_argument("--timeout", type=float, default=60.0, help="seconds; per point for waypoints")
    ap.add_argument("--timeout-clock", choices=["wall", "sim"], default="wall",
                    help="wall: monotonic wall seconds (default, historical); "
                         "sim: ROS /clock simulation seconds")
    ap.add_argument("--early-stop-on-tolerance", action="store_true",
                    help="single only: cancel once the physical pose is inside "
                         "tolerance (extra-yaw test; see README)")
    ap.add_argument("--early-stop-xy-tol", type=float, default=None,
                    help="single only: stricter stop threshold (m) for early-stop")
    ap.add_argument("--early-stop-yaw-tol", type=float, default=None,
                    help="single only: stricter stop threshold (rad) for early-stop")
    ap.add_argument("--settle", type=float, default=1.0)
    ap.add_argument("--out", default=None)
    sub = ap.add_subparsers(dest="cmd", required=True)

    p1 = sub.add_parser("single")
    p1.add_argument("--goal", required=True, help='"x,y,yaw"')
    p2 = sub.add_parser("waypoints")
    p2.add_argument("--waypoints", required=True, help='"x,y,yaw;x,y,yaw;..."')
    sub.add_parser("pose")

    args, unknown = ap.parse_known_args()
    # Unknown args are tolerated only for ROS remapping passthrough; warn so
    # a typo'd option is not silently ignored.
    ros_unknown = [a for a in unknown if a.startswith("--ros-args") or ":=" in a]
    if len(ros_unknown) != len(unknown):
        print(f"warning: ignoring unknown arguments: {unknown}", file=sys.stderr)
    if args.xy_tol <= 0 or args.yaw_tol <= 0 or args.timeout <= 0 or args.settle < 0:
        ap.error("--xy-tol/--yaw-tol/--timeout must be > 0 and --settle >= 0")
    for opt in ("early_stop_xy_tol", "early_stop_yaw_tol"):
        val = getattr(args, opt)
        if val is not None and val <= 0:
            ap.error(f"--{opt.replace('_', '-')} must be > 0")

    rclpy.init(
        args=list(sys.argv)
        + ["--ros-args", "-r", "/tf:=tf", "-r", "/tf_static:=tf_static"]
    )
    node = NavTask(args.ns)
    try:
        if args.cmd == "pose":
            rec = node.run_pose()
        elif args.cmd == "single":
            g = parse_waypoints(args.goal)
            if len(g) != 1:
                raise ValueError("single expects exactly one goal")
            rec = node.run_single(g[0], args.xy_tol, args.yaw_tol, args.timeout, args.settle,
                                  timeout_clock=args.timeout_clock,
                                  early_stop_on_tolerance=args.early_stop_on_tolerance,
                                  early_stop_xy_tol=args.early_stop_xy_tol,
                                  early_stop_yaw_tol=args.early_stop_yaw_tol)
        elif args.cmd == "waypoints":
            wps = parse_waypoints(args.waypoints)
            rec = node.run_waypoints(wps, args.xy_tol, args.yaw_tol, args.timeout, args.settle,
                                     timeout_clock=args.timeout_clock)
        else:
            raise ValueError(args.cmd)
        text = json.dumps(rec, indent=2, ensure_ascii=False)
        print(text)
        if args.out:
            os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
            with open(args.out, "w", encoding="utf-8") as f:
                f.write(text + "\n")
    finally:
        node.exec_.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
