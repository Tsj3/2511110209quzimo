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
"""
import re

WORLD = "/root/ros_ws/src/rmu_gazebo_simulator/rmu_gazebo_simulator/config/gz_world.yaml"
GZ_LAUNCH = "/root/ros_ws/src/rmu_gazebo_simulator/rmu_gazebo_simulator/launch/gazebo.launch.py"
SPAWN = "/root/ros_ws/src/rmu_gazebo_simulator/rmu_gazebo_simulator/launch/spawn_robots.launch.py"
BRINGUP = "/root/ros_ws/src/rmu_gazebo_simulator/rmu_gazebo_simulator/launch/bringup_sim.launch.py"
GUI = "/root/ros_ws/src/rmu_gazebo_simulator/rmu_gazebo_simulator/resource/ign/gui.config"
XMACRO = "/root/ros_ws/install/pb2025_robot_description/share/pb2025_robot_description/resource/xmacro/simulation_robot.sdf.xmacro"


def main():
    import yaml

    d = yaml.safe_load(open(WORLD))
    d["robots"]["rmuc_2025"] = [
        r for r in d["robots"]["rmuc_2025"] if r["name"] != "blue_standard_robot1"
    ]
    yaml.safe_dump(d, open(WORLD, "w"), sort_keys=False)

    s = open(XMACRO).read()
    s2 = re.sub(
        r"[ \t]*<!--industrial camera-->\s*\n\s*<xmacro_block name=\"industrial_camera\"[^>]*/>\s*\n",
        "",
        s,
    )
    if s2 == s:
        raise RuntimeError("industrial_camera block not found")
    open(XMACRO, "w").write(s2)

    g = open(GUI).read()
    for a, b in [
        ("<width>1245</width>", "<width>420</width>"),
        ("<height>1376</height>", "<height>320</height>"),
        ('<property key="width" type="double">826</property>', '<property key="width" type="double">420</property>'),
        ('<property key="height" type="double">1328</property>', '<property key="height" type="double">320</property>'),
        ('<property key="availableWidth" type="double">826</property>', '<property key="availableWidth" type="double">420</property>'),
        ('<property key="availableHeight" type="double">1328</property>', '<property key="availableHeight" type="double">320</property>'),
    ]:
        g = g.replace(a, b)
    open(GUI, "w").write(g)

    t = open(SPAWN).read()
    old = 'remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]'
    new = 'remappings = [("/tf", "sim_tf"), ("/tf_static", "sim_tf_static")]'
    if old not in t:
        raise RuntimeError("TF remapping line not found")
    open(SPAWN, "w").write(t.replace(old, new))

    u = open(BRINGUP).read()
    u = u.replace("    ld.add_action(referee_system_launch)\n", "")
    open(BRINGUP, "w").write(u)

    # The default launch uses --gui-config (software GUI rendered via WSLg).
    gl = open(GZ_LAUNCH).read()
    gl = gl.replace('TextSubstitution(text=" -r -s "),', 'TextSubstitution(text=" --gui-config "),')
    open(GZ_LAUNCH, "w").write(gl)
    print("patched OK")


if __name__ == "__main__":
    main()
