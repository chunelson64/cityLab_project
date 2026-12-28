import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    rviz_config = PathJoinSubstitution([
        FindPackageShare('robot_patrol'), 'rviz', 'fastbot_patrol.rviz'
    ])

    model_prefix = PathJoinSubstitution([FindPackageShare('robot_patrol'), 'rviz_model'])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use the simulation clock instead of the system clock.'),
        Node(package='robot_patrol', executable='patrol', output='screen',
             parameters=[{'use_sim_time': use_sim_time}]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', rviz_config], parameters=[{'use_sim_time': use_sim_time}],
             additional_env={'AMENT_PREFIX_PATH': [
                 model_prefix, os.pathsep, EnvironmentVariable('AMENT_PREFIX_PATH', default_value='')
             ]}),
    ])
