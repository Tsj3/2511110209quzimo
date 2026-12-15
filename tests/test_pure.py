#!/usr/bin/env python3
"""Pure-Python unit tests (no ROS required).

Run:  python3 -m unittest discover -s tests -v
  or: bash tests/run_tests.sh
"""
import math
import pathlib
import sys
import unittest
from types import SimpleNamespace

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "setup"))

import make_failure_params  # noqa: E402
import make_rotation_params  # noqa: E402
import nav_task  # noqa: E402
import patch_sim  # noqa: E402
import tf_gate  # noqa: E402
import verify_results  # noqa: E402
import write_manifest  # noqa: E402


class TestTfGate(unittest.TestCase):
    def tf(self, child):
        return SimpleNamespace(child_frame_id=child)

    def test_parse_block(self):
        self.assertEqual(tf_gate.parse_block("a, b,,c "), ["a", "b", "c"])
        self.assertEqual(tf_gate.parse_block(""), [])
        self.assertEqual(tf_gate.parse_block(None), [])

    def test_filter_drops_blocked_children(self):
        msgs = [self.tf("chassis"), self.tf("armor_0"), self.tf("front_mid360")]
        kept, dropped = tf_gate.filter_transforms(msgs, {"armor_0"})
        self.assertEqual([t.child_frame_id for t in kept],
                         ["chassis", "front_mid360"])
        self.assertEqual(dropped, 1)

    def test_filter_empty_block_keeps_all(self):
        msgs = [self.tf("a"), self.tf("b")]
        kept, dropped = tf_gate.filter_transforms(msgs, [])
        self.assertEqual(len(kept), 2)
        self.assertEqual(dropped, 0)

    def test_filter_all_blocked(self):
        kept, dropped = tf_gate.filter_transforms([self.tf("armor_1")], ["armor_1"])
        self.assertEqual(kept, [])
        self.assertEqual(dropped, 1)


class TestNavTaskPure(unittest.TestCase):
    def test_wrap_angle(self):
        self.assertAlmostEqual(nav_task.wrap_angle(0.0), 0.0)
        self.assertAlmostEqual(nav_task.wrap_angle(math.pi), math.pi)
        self.assertAlmostEqual(nav_task.wrap_angle(3 * math.pi), math.pi)
        self.assertAlmostEqual(nav_task.wrap_angle(-3 * math.pi / 2), math.pi / 2)

    def test_parse_waypoints(self):
        wps = nav_task.parse_waypoints("0.5,0.0,0.0;1.5,0.2,1.5708")
        self.assertEqual(len(wps), 2)
        self.assertEqual(wps[0], {"x": 0.5, "y": 0.0, "yaw": 0.0})
        self.assertAlmostEqual(wps[1]["yaw"], 1.5708)
        self.assertEqual(nav_task.parse_waypoints(""), [])
        with self.assertRaises(ValueError):
            nav_task.parse_waypoints("1.0,2.0")
        with self.assertRaises(ValueError):
            nav_task.parse_waypoints("nan,0.0,0.0")
        with self.assertRaises(ValueError):
            nav_task.parse_waypoints("inf,0.0,0.0")

    def test_pose_error_calc(self):
        pe, ye = nav_task.pose_error_calc(1.5, 0.0, 0.0,
                                          {"x": 1.4, "y": 0.0, "yaw": 0.1})
        self.assertAlmostEqual(pe, 0.1)
        self.assertAlmostEqual(ye, 0.1)
        # yaw wraps across +-pi
        pe, ye = nav_task.pose_error_calc(0, 0, math.pi - 0.1,
                                          {"x": 0, "y": 0, "yaw": -math.pi + 0.1})
        self.assertAlmostEqual(ye, 0.2)

    def test_timeout_wall(self):
        self.assertFalse(nav_task.timeout_expired(0, 0, 1.9, 100, 2.0, "wall"))
        self.assertTrue(nav_task.timeout_expired(0, 0, 2.1, 0, 2.0, "wall"))

    def test_timeout_sim(self):
        # sim clock runs slower than wall: wall elapsed must not trigger
        self.assertFalse(nav_task.timeout_expired(0, 10, 100, 11.9, 2.0, "sim"))
        self.assertTrue(nav_task.timeout_expired(0, 10, 3, 12.1, 2.0, "sim"))
        self.assertFalse(nav_task.timeout_expired(0, None, 100, None, 2.0, "sim"))

    def test_timeout_unknown_clock(self):
        with self.assertRaises(ValueError):
            nav_task.timeout_expired(0, 0, 1, 1, 2.0, "cpu")


class TestVerifyPure(unittest.TestCase):
    def test_recompute_errors(self):
        pe, ye = verify_results.recompute_errors(
            {"x": 1.4164, "y": -0.0107, "yaw": 0.0004},
            {"x": 1.5, "y": 0.0, "yaw": 0.0})
        self.assertAlmostEqual(pe, math.hypot(0.0836, 0.0107), places=9)
        self.assertAlmostEqual(ye, 0.0004)

    def test_wrap(self):
        self.assertAlmostEqual(verify_results.wrap(4 * math.pi), 0.0)


class TestPruneDescription(unittest.TestCase):
    SAMPLE = """<robot name="simulation_robot">
      <link name="base_footprint"/>
      <joint name="base_to_chassis" type="fixed">
        <parent link="base_footprint"/><child link="chassis"/>
      </joint>
      <link name="chassis"/>
      <joint name="front_livox_joint" type="fixed">
        <parent link="chassis"/><child link="front_mid360"/>
      </joint>
      <link name="front_mid360"/>
      <joint name="armor_0_joint" type="fixed">
        <parent link="chassis"/><child link="armor_0"/>
      </joint>
      <link name="armor_0"/>
      <joint name="gimbal_pitch_joint" type="revolute">
        <parent link="gimbal_yaw"/><child link="gimbal_pitch"/>
      </joint>
      <link name="gimbal_yaw"/>
      <link name="gimbal_pitch"/>
      <joint name="speed_monitor_joint" type="fixed">
        <parent link="gimbal_pitch"/><child link="speed_monitor"/>
      </joint>
      <link name="speed_monitor"/>
    </robot>"""

    def prune(self, xml):
        ns = {}
        exec(patch_sim.PRUNE_FN, ns)
        return ns["prune_robot_description"](xml), ns["TF_PRUNE_CHILDREN"]

    def test_prune_removes_blocked_links_and_joints(self):
        out, blocked = self.prune(self.SAMPLE)
        self.assertEqual(len(blocked), 16)
        for name in ("armor_0", "gimbal_pitch", "speed_monitor"):
            self.assertNotIn(f'name="{name}"', out)
            self.assertNotIn(f'link="{name}"', out)
        for name in ("base_footprint", "chassis", "front_mid360", "gimbal_yaw"):
            self.assertIn(f'name="{name}"', out)

    def test_block_list_matches_config(self):
        block = {x.strip() for x in
                 (ROOT / "config/tf_block.txt").read_text().replace("\n", ",").split(",")
                 if x.strip()}
        _out, blocked = self.prune(self.SAMPLE)
        self.assertEqual(blocked, block)


class TestRotationParams(unittest.TestCase):
    def test_make_applies_documented_replacements_only(self):
        src = (ROOT / "config/nav2_params.yaml").read_text(encoding="utf-8")
        out = make_rotation_params.make(src)
        self.assertEqual(out.count("      enable_rotation: true"), 1)
        self.assertNotIn("      enable_rotation: false", out)
        # body identical apart from header + documented replacements
        body = "\n".join(out.splitlines()[3:])
        for old, new in make_rotation_params.REPLACEMENTS:
            body = body.replace(new, old)
        self.assertEqual(body.strip(), src.strip())

    def test_make_rejects_missing_flag(self):
        with self.assertRaises(ValueError):
            make_rotation_params.make("nothing here")


class TestFailureParams(unittest.TestCase):
    def test_make_only_swaps_bt_xml(self):
        src = (ROOT / "config/nav2_params.yaml").read_text(encoding="utf-8")
        out = make_failure_params.make(src)
        self.assertIn("navigate_w_replanning_only_if_goal_is_updated.xml", out)
        self.assertIn("stop_on_failure: true", out)
        body = "\n".join(out.splitlines()[3:])
        self.assertEqual(body.replace(make_failure_params.NEW,
                                      make_failure_params.OLD).strip(),
                         src.strip())


if __name__ == "__main__":
    unittest.main()


class TestManifestArtifacts(unittest.TestCase):
    def test_artifacts_cover_all_result_files(self):
        arts = write_manifest.artifacts()
        # TF txt/dot exports must be covered too, not only JSON.
        for rel in ("task1/run.json", "task1/tf_before.txt",
                    "task1/tf_before.dot", "task2/sim_tf_after.txt",
                    "extra_yaw/run.json"):
            self.assertIn(rel, arts)
        self.assertNotIn("manifest.json", arts)
