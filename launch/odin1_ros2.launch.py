# USAGE: ros2 launch odin_ros_driver odin1_ros2.launch.py
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def driver_nodes(context, default_config):
    # With no override the C++ nodes retain their editable workspace defaults.
    config_file = LaunchConfiguration('config_file').perform(context)
    params = [{'config_file': os.path.abspath(config_file)}] if config_file else []
    nodes = [
        Node(package='odin_ros_driver', executable=name, name=name,
             output='screen', parameters=params)
        for name in ('host_sdk_sample', 'pcd2depth_ros2_node', 'cloud_reprojection_ros2_node')
    ]

    # Overlay reads ROS parameters directly. The other nodes read the YAML file.
    with open(config_file or default_config, encoding='utf-8') as config:
        keys = yaml.safe_load(config)['register_keys']
    if not int(keys.get('sendoverlay', 0)):
        return nodes
    overlay = {key: value for key, value in keys.items() if key.startswith('overlay_')}
    nodes.append(Node(
        package='odin_ros_driver',
        executable='image_overlay_node',
        name='image_overlay_node',
        output='screen',
        parameters=[{'register_keys': overlay}],
    ))
    return nodes


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('odin_ros_driver'), 'config')
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file', default_value='',
            description='Override control_command.yaml for all Odin nodes',
        ),
        DeclareLaunchArgument(
            'rviz_config', default_value=os.path.join(config_dir, 'odin_ros2.rviz'),
            description='Path to RViz2 config file',
        ),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        OpaqueFunction(
            function=driver_nodes,
            args=[os.path.join(config_dir, 'control_command.yaml')],
        ),
        Node(
            package='rviz2', executable='rviz2', name='rviz2', output='screen',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
