"""MoveIt 2 driving the Lab 2 arm in Gazebo Fortress through ign_ros2_control.

The world is arm_world_fortress_moveit.sdf, generated with `tools/generate_world.py --moveit`.
Its arm joints belong to ros2_control; the fingers keep the Lab 2 style position controllers.
"""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def load(path):
    return yaml.safe_load(Path(path).read_text())


def generate_launch_description():
    share = Path(get_package_share_directory('arm_moveit_config'))
    sim = Path(get_package_share_directory('arm_simulation'))
    desc = Path(get_package_share_directory('arm_description'))
    gz = Path(get_package_share_directory('ros_gz_sim'))
    cfg = share / 'config'
    controllers = str(cfg / 'ros2_controllers_ign.yaml')
    urdf = (share / 'urdf/arm_ign.urdf').read_text().replace('$(ARM_CONTROLLERS_YAML)', controllers)
    world = Path('/tmp/arm_world_fortress_moveit.sdf')
    world.write_text((sim / 'worlds/arm_world_fortress_moveit.sdf').read_text().replace('$(ARM_CONTROLLERS_YAML)', controllers))
    srdf = (cfg / 'arm.srdf').read_text()
    move_group_params = [
        {'robot_description': urdf},
        {'robot_description_semantic': srdf},
        {'robot_description_kinematics': load(cfg / 'kinematics.yaml')},
        {'robot_description_planning': load(cfg / 'joint_limits.yaml')},
        {'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl', 'ompl': load(cfg / 'ompl_planning.yaml')},
        load(cfg / 'moveit_controllers.yaml'),
        {'moveit_manage_controllers': True,
         'trajectory_execution.allowed_execution_duration_scaling': 3.0,
         'trajectory_execution.allowed_goal_duration_margin': 2.0,
         'trajectory_execution.allowed_start_tolerance': 0.05},
        {'publish_planning_scene': True, 'publish_geometry_updates': True, 'publish_state_updates': True,
         'publish_transforms_updates': True},
        {'use_sim_time': True},
    ]
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gz / 'launch/gz_sim.launch.py')),
                                 launch_arguments={'gz_args': '-r ' + str(world)}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': str(cfg / 'bridge_moveit.yaml')}], output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'use_sim_time': True}], output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', '--controller-manager-timeout', '120', '--param-file', controllers]),
        Node(package='controller_manager', executable='spawner',
             arguments=['arm_controller', '--controller-manager-timeout', '120', '--param-file', controllers]),
        Node(package='arm_control', executable='gripper_adapter', parameters=[{'use_sim_time': True, 'publish_joint_states': True}], output='screen'),
        Node(package='arm_control', executable='scene_markers', parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='moveit_ros_move_group', executable='move_group', parameters=move_group_params, output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(desc / 'rviz/arm.rviz')],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
