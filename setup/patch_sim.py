#!/usr/bin/env python3
"""Patch a fresh rmu_gazebo_simulator:1.0.0 container for the navigation project.

Changes (all documented in README "相对上游的改动范围"):
  1. rmuc_2025 spawns only red_standard_robot1 (upstream 2027 config also has
     only the red robot; the 1.0.0 image still spawns a distant blue robot
     that doubles rendering cost).
  2. Disable the unused 1920x1080@30Hz industrial camera sensor, because the
     navigation task uses only the MID360 LiDAR + IMU. This keeps software
     rendering real-time in WSL2.
  3. Shrink the Gazebo GUI 3D view to 420x320 (headless display is not needed
     for navigation; this cuts llvmpipe GUI cost).
  4. Remap robot_state_publisher TF to <ns>/sim_tf and <ns>/sim_tf_static so
     tf_gate.py can stop non-core transforms before they reach Nav2.
  5. Do not start the 1v1 referee system (not part of navigation).
  6. Optional TF source pruning (task 2): when the sim container is started
     with TF_SOURCE_PRUNE=1, spawn_robots.launch.py prunes the
     robot_description handed to robot_state_publisher down to the core
     links, so the 16 non-core transforms are never published on
     sim_tf/sim_tf_static at all. The SDF string used to spawn the robot
     in Gazebo is untouched (physics/sensors/controllers see the full
     robot); only the RSP-only URDF derived from it is pruned. With
     TF_SOURCE_PRUNE unset/0 the full description is published (task 1
     baseline).
"""

# Code injected into spawn_robots.launch.py (kept as a literal so the
# patched launch file is self-contained).
PRUNE_FN = '''

# --- nav_project patch: TF source pruning (see setup/patch_sim.py) ---
TF_PRUNE_CHILDREN = {
    "armor_support_frame_0", "armor_support_frame_1",
    "armor_support_frame_2", "armor_support_frame_3",
    "armor_0", "armor_1", "armor_2", "armor_3",
    "front_left_wheel", "front_right_wheel",
    "rear_left_wheel", "rear_right_wheel",
    "front_rplidar_a2", "light_indicator",
    "gimbal_pitch", "speed_monitor",
}


def prune_robot_description(urdf_xml):
    """Drop non-core links/joints from the RSP-only URDF.

    The Gazebo spawn uses the original SDF string, so physics, sensors
    and controllers are unaffected; robot_state_publisher simply never
    publishes the 16 non-core transforms."""
    import xml.etree.ElementTree as ET

    root = ET.fromstring(urdf_xml)
    for elem in list(root):
        if elem.tag == "link" and elem.get("name") in TF_PRUNE_CHILDREN:
            root.remove(elem)
        elif elem.tag == "joint":
            child = elem.find("child")
            if child is not None and child.get("link") in TF_PRUNE_CHILDREN:
                root.remove(elem)
    return ET.tostring(root, encoding="unicode")

'''
import pathlib
import re

WORLD = "/root/ros_ws/src/rmu_gazebo_simulator/rmu_gazebo_simulator/config/gz_world.yaml"
GZ_LAUNCH = "/root/ros_ws/src/rmu_gazebo_simulator/rmu_gazebo_simulator/launch/gazebo.launch.py"
SPAWN = "/root/ros_ws/src/rmu_gazebo_simulator/rmu_gazebo_simulator/launch/spawn_robots.launch.py"
BRINGUP = "/root/ros_ws/src/rmu_gazebo_simulator/rmu_gazebo_simulator/launch/bringup_sim.launch.py"
GUI = "/root/ros_ws/src/rmu_gazebo_simulator/rmu_gazebo_simulator/resource/ign/gui.config"
XMACRO = "/root/ros_ws/install/pb2025_robot_description/share/pb2025_robot_description/resource/xmacro/simulation_robot.sdf.xmacro"


def main():
    import yaml

    with open(WORLD) as f:
        d = yaml.safe_load(f)
    before = len(d["robots"]["rmuc_2025"])
    d["robots"]["rmuc_2025"] = [
        r for r in d["robots"]["rmuc_2025"] if r["name"] != "blue_standard_robot1"
    ]
    if len(d["robots"]["rmuc_2025"]) != before - 1:
        raise RuntimeError("blue_standard_robot1 not found exactly once in gz_world.yaml")
    with open(WORLD, "w") as f:
        yaml.safe_dump(d, f, sort_keys=False)

    s = pathlib.Path(XMACRO).read_text()
    s2 = re.sub(
        r"[ \t]*<!--industrial camera-->\s*\n\s*<xmacro_block name=\"industrial_camera\"[^>]*/>\s*\n",
        "",
        s,
    )
    if s2 == s:
        raise RuntimeError("industrial_camera block not found")
    pathlib.Path(XMACRO).write_text(s2)

    with open(GUI) as f:
        g = f.read()
    gui_before = g
    for a, b in [
        ("<width>1245</width>", "<width>420</width>"),
        ("<height>1376</height>", "<height>320</height>"),
        ('<property key="width" type="double">826</property>', '<property key="width" type="double">420</property>'),
        ('<property key="height" type="double">1328</property>', '<property key="height" type="double">320</property>'),
        ('<property key="availableWidth" type="double">826</property>', '<property key="availableWidth" type="double">420</property>'),
        ('<property key="availableHeight" type="double">1328</property>', '<property key="availableHeight" type="double">320</property>'),
    ]:
        g = g.replace(a, b)
    if g == gui_before:
        raise RuntimeError("gui.config size patterns not found")
    with open(GUI, "w") as f:
        f.write(g)

    t = pathlib.Path(SPAWN).read_text()
    old = 'remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]'
    new = 'remappings = [("/tf", "sim_tf"), ("/tf_static", "sim_tf_static")]'
    if old not in t:
        raise RuntimeError("TF remapping line not found")
    t = t.replace(old, new)

    anchor = "def generate_launch_description():"
    if anchor not in t or "prune_robot_description" in t:
        raise RuntimeError("spawn launch anchor not found / already patched")
    t = t.replace(anchor, PRUNE_FN + anchor, 1)
    old_urdf = "        robot_urdf_xml = urdf_generator.to_string()"
    new_urdf = (
        old_urdf
        + '\n        if os.environ.get("TF_SOURCE_PRUNE") == "1":'
        + "\n            robot_urdf_xml = prune_robot_description(robot_urdf_xml)"
    )
    if old_urdf not in t:
        raise RuntimeError("urdf generation line not found")
    t = t.replace(old_urdf, new_urdf, 1)
    pathlib.Path(SPAWN).write_text(t)

    with open(BRINGUP) as f:
        u = f.read()
    if "    ld.add_action(referee_system_launch)\n" not in u:
        raise RuntimeError("referee_system_launch line not found")
    u = u.replace("    ld.add_action(referee_system_launch)\n", "")
    with open(BRINGUP, "w") as f:
        f.write(u)

    # Upstream 1.0.0 already launches Gazebo with --gui-config (software
    # GUI rendered via WSLg); assert that instead of silently "patching"
    # a pattern that does not exist (audit finding: old replace was a no-op).
    with open(GZ_LAUNCH) as f:
        gl = f.read()
    if 'TextSubstitution(text=" --gui-config "),' not in gl:
        raise RuntimeError("gazebo launch --gui-config pattern not found")
    print("patched OK")


if __name__ == "__main__":
    main()
