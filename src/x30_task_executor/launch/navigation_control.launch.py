from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = dict(use_sim_time='false', cmd_vel_topic='/dddmr_cmd_vel_test',
                    publish_base_to_lidar='true', start_rviz='true')
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        Node(package='x30_task_executor', executable='navigation_control',
             name='x30_navigation_control', output='screen', parameters=[{
                 k: (LaunchConfiguration(k) if k == 'cmd_vel_topic' else
                     ParameterValue(LaunchConfiguration(k), value_type=bool)) for k in defaults}])])
