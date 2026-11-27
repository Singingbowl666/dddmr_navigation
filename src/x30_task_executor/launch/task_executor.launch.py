from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('task_file', default_value=''),
        DeclareLaunchArgument('dry_run', default_value='false'),
        DeclareLaunchArgument('auto_start', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('backend_enabled', default_value='false'),
        DeclareLaunchArgument('restart_on_task_plan', default_value='true'),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([
            FindPackageShare('x30_task_executor'), 'config', 'executor.yaml'])),
        Node(package='x30_task_executor', executable='task_executor',
             name='x30_task_executor', output='screen',
             parameters=[LaunchConfiguration('config'), {
                 'task_file': LaunchConfiguration('task_file'),
                 'dry_run': ParameterValue(LaunchConfiguration('dry_run'), value_type=bool),
                 'auto_start': ParameterValue(LaunchConfiguration('auto_start'), value_type=bool),
                 'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                 'backend_enabled': ParameterValue(LaunchConfiguration('backend_enabled'), value_type=bool),
                 'restart_on_task_plan': ParameterValue(LaunchConfiguration('restart_on_task_plan'), value_type=bool),
             }]),
    ])
