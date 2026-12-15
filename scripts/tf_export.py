#!/usr/bin/env python3
"""Export the ROS 2 TF tree observed by the navigation stack.

Subscribes to the namespaced /tf and /tf_static topics, keeps the latest
transform for every (parent, child) edge, and writes:
  * a text tree, one edge per line with translation / RPY
  * a Graphviz .dot file
  * a JSON snapshot (useful for diffing before/after)
"""
import argparse
import json
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


def rpy_from_quat(x, y, z, w):
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1 else math.asin(sinp)
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


class TfCollector(Node):
    def __init__(self, tf_topic, static_topic):
        super().__init__("tf_export")
        self.edges = {}
        self.counts = {}
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        static_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(TFMessage, tf_topic, self._on_tf, qos)
        self.create_subscription(TFMessage, static_topic, self._on_tf_static, static_qos)

    def _store(self, msg, static):
        for t in msg.transforms:
            key = (t.header.frame_id, t.child_frame_id)
            tr = t.transform.translation
            q = t.transform.rotation
            self.edges[key] = {
                "parent": t.header.frame_id,
                "child": t.child_frame_id,
                "translation": [tr.x, tr.y, tr.z],
                "rotation_xyzw": [q.x, q.y, q.z, q.w],
                "rpy_rad": list(rpy_from_quat(q.x, q.y, q.z, q.w)),
                "static": bool(static),
            }
            self.counts[key] = self.counts.get(key, 0) + 1

    def _on_tf(self, msg):
        self._store(msg, False)

    def _on_tf_static(self, msg):
        self._store(msg, True)


def build_tree(edges):
    children = {}
    parents = {}
    for (p, c) in edges:
        children.setdefault(p, []).append(c)
        parents[c] = p
    roots = sorted(set(children) - set(parents))
    # A frame only referenced as parent still exists; also add parents of roots etc.
    return roots, children, parents


def render(edges, roots, children, indent="", frame=None, lines=None, seen=None):
    if lines is None:
        lines = []
    if seen is None:
        seen = set()
    if frame is None:
        lines.append("TF tree (parent -> child):")
        for r in roots:
            render(edges, roots, children, "", r, lines, seen)
        return "\n".join(lines)
    if frame in seen:
        return "\n".join(lines)
    seen.add(frame)
    for c in sorted(children.get(frame, [])):
        e = edges.get((frame, c))
        if e is None:
            continue
        tr = e["translation"]
        rpy = e["rpy_rad"]
        kind = "static" if e["static"] else "dynamic"
        lines.append(
            f"{indent}{frame} -> {c}  [{kind}]  xyz=({tr[0]:.4f}, {tr[1]:.4f}, {tr[2]:.4f}) "
            f"rpy=({rpy[0]:.4f}, {rpy[1]:.4f}, {rpy[2]:.4f})"
        )
        render(edges, roots, children, indent + "  ", c, lines, seen)
    return "\n".join(lines)


def to_dot(edges, roots, children):
    out = ["digraph tf_tree {", "  rankdir=LR;", "  node [shape=box];"]
    for (p, c), e in sorted(edges.items()):
        style = ' style=dashed' if e["static"] else ""
        out.append(f'  "{p}" -> "{c}"{style};')
    out.append("}")
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ns", default="/red_standard_robot1")
    ap.add_argument("--duration", type=float, default=4.0)
    ap.add_argument("--tf-topic", default=None)
    ap.add_argument("--tf-static-topic", default=None)
    ap.add_argument("--out-prefix", default=None, help="write <prefix>.txt/.dot/.json")
    ap.add_argument(
        "--static-wait",
        type=float,
        default=12.0,
        help="max seconds to wait for latched static TF and min-edges before collecting",
    )
    ap.add_argument(
        "--no-require-static",
        action="store_true",
        help="do not wait for a static TF edge (for trees without static frames)",
    )
    ap.add_argument("--min-edges", type=int, default=1)
    args, _ = ap.parse_known_args()

    ns = args.ns.strip("/")
    tf_topic = args.tf_topic or f"/{ns}/tf"
    static_topic = args.tf_static_topic or f"/{ns}/tf_static"

    rclpy.init(args=sys.argv)
    node = TfCollector(tf_topic, static_topic)
    node.get_logger().info(
        f"waiting for TF on {tf_topic} / {static_topic} "
        f"(min_edges={args.min_edges}, require_static={not args.no_require_static})"
    )
    t0 = time.monotonic()
    wait_deadline = t0 + max(0.0, args.static_wait)
    while rclpy.ok() and time.monotonic() < wait_deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        has_static = any(e["static"] for e in node.edges.values())
        if len(node.edges) >= args.min_edges and (args.no_require_static or has_static):
            break
    waited = time.monotonic() - t0
    has_static = any(e["static"] for e in node.edges.values())
    node.get_logger().info(
        f"collecting for {args.duration}s: edges={len(node.edges)}, "
        f"static={'yes' if has_static else 'no'}, waited={waited:.1f}s"
    )
    # Only count messages during the collection window.
    node.counts = {}
    end = time.monotonic() + args.duration
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    edges = node.edges
    counts = node.counts
    node.destroy_node()
    rclpy.shutdown()
    if len(edges) < args.min_edges:
        print(f"ERROR: only {len(edges)} edges < --min-edges {args.min_edges}",
              file=sys.stderr)
        return 1
    if not args.no_require_static and not any(e["static"] for e in edges.values()):
        print("ERROR: no static TF edge observed", file=sys.stderr)
        return 1

    roots, children, parents = build_tree(edges)
    static_edges = sum(1 for e in edges.values() if e["static"])
    text = render(edges, roots, children)
    text += "\n\nEdges: %d, roots: %s\n" % (len(edges), ", ".join(roots))
    text += "Static edges: %d\n" % static_edges
    text += "Edge message counts (during %.1fs):\n" % args.duration
    for k in sorted(edges):
        text += f"  {k[0]} -> {k[1]}: {counts.get(k, 0)}\n"
    print(text)
    if args.out_prefix:
        os.makedirs(os.path.dirname(os.path.abspath(args.out_prefix)), exist_ok=True)
        with open(args.out_prefix + ".txt", "w", encoding="utf-8") as f:
            f.write(text)
        with open(args.out_prefix + ".dot", "w", encoding="utf-8") as f:
            f.write(to_dot(edges, roots, children))
        with open(args.out_prefix + ".json", "w", encoding="utf-8") as f:
            json.dump(
                {
                    "roots": roots,
                    "static_edges": static_edges,
                    "edges": [edges[k] for k in sorted(edges)],
                    "counts": {f"{k[0]}->{k[1]}": withcounts for k, withcounts in counts.items()},
                },
                f,
                indent=2,
                ensure_ascii=False,
            )


if __name__ == "__main__":
    sys.exit(main() or 0)
