import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('tending_bringup')

    vision_delay_arg = DeclareLaunchArgument(
        'vision_delay', default_value='8.0',
        description='Seconds to wait before starting dual_vision_node'
    )
    supervisor_delay_arg = DeclareLaunchArgument(
        'supervisor_delay', default_value='14.0',
        description='Seconds to wait before starting supervisor_node'
    )

    workcell_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'workcell_sim.launch.py')
        )
    )

    vision_node = TimerAction(
        period=LaunchConfiguration('vision_delay'),
        actions=[
            Node(
                package='tending_vision',
                executable='dual_vision_node',
                name='dual_vision_node',
                output='screen',
            )
        ],
    )

    supervisor_node = TimerAction(
        period=LaunchConfiguration('supervisor_delay'),
        actions=[
            Node(
                package='tending_supervisor',
                executable='supervisor_node',
                name='supervisor_node',
                output='screen',
            )
        ],
    )

    return LaunchDescription([
        vision_delay_arg,
        supervisor_delay_arg,
        workcell_sim,
        vision_node,
        supervisor_node,
    ])
