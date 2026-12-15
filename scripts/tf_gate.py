#!/usr/bin/env python3
"""TF gate: relay robot-description TF from the simulator to the navigation
stack, optionally dropping a configured list of non-core child frames.

The simulator's robot_state_publisher is configured (in spawn_robots.launch.py)
to publish on <ns>/sim_tf and <ns>/sim_tf_static. This node subscribes to those
topics and republishes the allowed transforms on <ns>/tf and <ns>/tf_static.

Usage:
  tf_gate.py --block ""                 # relay everything (task 1 baseline;
                                        # task 2 also relays, source-pruned)
  tf_gate.py --block "armor_0,..."     # fallback/comparison filtering
"""
import argparse
import sys

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from tf2_msgs.msg import TFMessage
except ImportError:  # pure helpers stay importable for unit tests without ROS
    rclpy = None
    Node = object


def parse_block(text):
    """Parse a comma-separated TF child-frame block list."""
    return [x.strip() for x in (text or "").split(",") if x.strip()]


def filter_transforms(transforms, block):
    """Pure TF filter: drop transforms whose child frame is blocked.

    Returns (kept, dropped_count). Works on any objects with a
    child_frame_id attribute, so it is unit-testable without ROS.
    Note: since the source-pruning change, task 2 stops the non-core
    transforms at robot_state_publisher itself (pruned robot_description,
    see setup/patch_sim.py); this gate then only relays sim_tf -> tf with
    an empty block list. The filter remains as a documented fallback /
    comparison path."""
    block = set(block)
    kept = [t for t in transforms if t.child_frame_id not in block]
    return kept, len(transforms) - len(kept)


class TfGate(Node):
    def __init__(self, ns, sim_tf, sim_tf_static, out_tf, out_tf_static, block):
        super().__init__("tf_gate")
        self.block = set(block)
        self.dropped = 0
        self.passed = 0
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        static_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub_tf = self.create_publisher(TFMessage, out_tf, qos)
        self.pub_static = self.create_publisher(TFMessage, out_tf_static, static_qos)
        self.create_subscription(TFMessage, sim_tf, self.on_dynamic, qos)
        self.create_subscription(TFMessage, sim_tf_static, self.on_static, static_qos)
        self.get_logger().info(
            f"relaying {sim_tf} -> {out_tf}, {sim_tf_static} -> {out_tf_static}; "
            f"blocked children ({len(self.block)}): {sorted(self.block)}"
        )

    def _filter(self, msg):
        kept, dropped = filter_transforms(msg.transforms, self.block)
        if dropped:
            self.dropped += dropped
        if kept:
            self.passed += len(kept)
            out = TFMessage()
            out.transforms = kept
            return out
        return None

    def on_dynamic(self, msg):
        out = self._filter(msg)
        if out is not None:
            self.pub_tf.publish(out)

    def on_static(self, msg):
        out = self._filter(msg)
        if out is not None:
            self.pub_static.publish(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ns", default="/red_standard_robot1")
    ap.add_argument("--sim-tf", default=None)
    ap.add_argument("--sim-tf-static", default=None)
    ap.add_argument("--out-tf", default=None)
    ap.add_argument("--out-tf-static", default=None)
    ap.add_argument("--block", default="", help="comma separated child frames to drop")
    args, unknown = ap.parse_known_args()

    ns = args.ns.strip("/")
    sim_tf = args.sim_tf or f"/{ns}/sim_tf"
    sim_tf_static = args.sim_tf_static or f"/{ns}/sim_tf_static"
    out_tf = args.out_tf or f"/{ns}/tf"
    out_tf_static = args.out_tf_static or f"/{ns}/tf_static"
    block = parse_block(args.block)

    rclpy.init(args=sys.argv)
    node = TfGate(ns, sim_tf, sim_tf_static, out_tf, out_tf_static, block)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.get_logger().info(f"stats: passed={node.passed} dropped={node.dropped}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
