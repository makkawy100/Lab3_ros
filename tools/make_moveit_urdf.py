#!/usr/bin/env python3
"""Derive the MoveIt/ros2_control URDF from arm_description/urdf/arm.urdf (the original is not edited).

Adds a fixed tool_tip frame at the fingertips (joint4 + 0.11 m, the tip the kinematics use) and a
ros2_control block for joint1..joint4.  Usage: make_moveit_urdf.py mock|ign OUT.urdf
"""
import sys, pathlib
ROOT = pathlib.Path(__file__).resolve().parents[1]
kind, out = sys.argv[1], sys.argv[2]
s = (ROOT / 'src/arm_description/urdf/arm.urdf').read_text()
hw = {'mock': '<plugin>mock_components/GenericSystem</plugin>',
      'ign': '<plugin>ign_ros2_control/IgnitionSystem</plugin>'}[kind]
joints = ''.join(f'''
    <joint name="joint{i}">
      <command_interface name="position"><param name="min">-1.5708</param><param name="max">1.5708</param></command_interface>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"/>
    </joint>''' for i in range(1, 5))
extra = f'''
  <link name="tool_tip"/>
  <joint name="tool_tip_joint" type="fixed">
    <parent link="end_effector"/>
    <child link="tool_tip"/>
    <origin xyz="0.11 0 0" rpy="0 0 0"/>
  </joint>
  <ros2_control name="ArmSystem" type="system">
    <hardware>
      {hw}
    </hardware>{joints}
  </ros2_control>
'''
if kind == 'ign':
    extra += '''  <gazebo>
    <plugin filename="ign_ros2_control-system" name="ign_ros2_control::IgnitionROS2ControlPlugin">
      <parameters>$(ARM_CONTROLLERS_YAML)</parameters>
    </plugin>
  </gazebo>
'''
pathlib.Path(out).write_text(s.replace('</robot>', extra + '</robot>'))
