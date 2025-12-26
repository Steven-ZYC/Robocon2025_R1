from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_rqt = LaunchConfiguration('use_rqt')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_rqt',
                default_value='false',
                description='Launch rqt for visualization (requires a GUI).',
            ),
            Node(
                package='active_caster',
                executable='damiao_node',
                name='damiao_node',
                output='screen',
            ),
            Node(
                package='navigation',
                executable='navigation_node',
                name='navigation_node',
                output='screen',
            ),
            Node(
                package='navigation',
                executable='active_caster_node',
                name='active_caster_node',
                output='screen',
            ),
            Node(
                package='ps4',
                executable='ps4_publisher',
                name='ps4_publisher',
                output='screen',
            ),
            ExecuteProcess(
                cmd=['rqt'],
                condition=IfCondition(use_rqt),
                output='screen',
            ),
        ]
    )
