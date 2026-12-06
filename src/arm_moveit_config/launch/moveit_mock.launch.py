"""MoveIt 2 for the Lab 2 arm on ros2_control mock hardware (no Gazebo, no GPU needed).

Starts robot_state_publisher, the controller manager with the mock hardware, the
joint_state_broadcaster, the arm_controller (FollowJointTrajectory) and move_group.
"""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def load(path):
    return yaml.safe_load(Path(path).read_text())


def generate_launch_description():
    share = Path(get_package_share_directory('arm_moveit_config'))
    desc = Path(get_package_share_directory('arm_description'))
    cfg = share / 'config'
    urdf = (share / 'urdf/arm_mock.urdf').read_text()
    srdf = (cfg / 'arm.srdf').read_text()
    move_group_params = [
        {'robot_description': urdf},
        {'robot_description_semantic': srdf},
        {'robot_description_kinematics': load(cfg / 'kinematics.yaml')},
        {'robot_description_planning': load(cfg / 'joint_limits.yaml')},
        {'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl', 'ompl': load(cfg / 'ompl_planning.yaml')},
        load(cfg / 'moveit_controllers.yaml'),
        {'moveit_manage_controllers': True,
         'trajectory_execution.allowed_execution_duration_scaling': 2.0,
         'trajectory_execution.allowed_goal_duration_margin': 1.0,
         'trajectory_execution.allowed_start_tolerance': 0.05},
        {'publish_planning_scene': True, 'publish_geometry_updates': True, 'publish_state_updates': True,
         'publish_transforms_updates': True},
        {'use_sim_time': False},
    ]
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[{'robot_description': urdf}, str(cfg / 'ros2_controllers.yaml')], output='screen'),
        Node(package='controller_manager', executable='spawner', arguments=['joint_state_broadcaster']),
        Node(package='controller_manager', executable='spawner', arguments=['arm_controller']),
        Node(package='arm_control', executable='gripper_adapter', parameters=[{'publish_joint_states': True}], output='screen'),
        Node(package='arm_control', executable='scene_markers', output='screen'),
        Node(package='moveit_ros_move_group', executable='move_group', parameters=move_group_params, output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(desc / 'rviz/arm.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
