import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

ws_share = os.path.dirname(get_package_share_directory('tending_description'))
os.environ['GZ_SIM_RESOURCE_PATH'] = (
    os.environ.get('GZ_SIM_RESOURCE_PATH', '') + ':' + ws_share
).lstrip(':')


def generate_launch_description():
    desc_share = get_package_share_directory('tending_description')
    xacro_file = os.path.join(desc_share, 'urdf', 'tending_arm.urdf.xacro')
    world_file = os.path.join(desc_share, 'worlds', 'tending_world.sdf')
    input_cam_sdf = os.path.join(desc_share, 'urdf', 'input_camera.sdf')
    insp_cam_sdf = os.path.join(desc_share, 'urdf', 'inspection_camera.sdf')
    good_part_sdf = os.path.join(desc_share, 'urdf', 'good_part.sdf')
    defect_part_sdf = os.path.join(desc_share, 'urdf', 'defect_part.sdf')

    robot_description = xacro.process_file(xacro_file).toxml()

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'{world_file} -r'}.items(),
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    spawn_arm = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description', '-name', 'five_dof_arm', '-z', '0.005'],
        output='screen',
    )

    spawn_part_1 = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-file', good_part_sdf, '-name', 'part_good_1', '-x', '-0.045', '-y', '0.190', '-z', '0.032'],
        output='screen',
    )
    spawn_part_2 = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-file', defect_part_sdf, '-name', 'part_defect_1', '-x', '0.030', '-y', '0.195', '-z', '0.032'],
        output='screen',
    )
    spawn_part_3 = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-file', good_part_sdf, '-name', 'part_good_2', '-x', '0.105', '-y', '0.170', '-z', '0.032'],
        output='screen',
    )

    spawn_input_cam = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-file', input_cam_sdf, '-name', 'input_camera', '-x', '0.03', '-y', '0.20', '-z', '0.48', '-R', '0', '-P', '1.5708', '-Y', '0'],
        output='screen',
    )
    spawn_insp_cam = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-file', insp_cam_sdf, '-name', 'inspection_camera', '-x', '0.21', '-y', '-0.16', '-z', '0.38', '-R', '0', '-P', '1.5708', '-Y', '0'],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/input_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/inspection_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/reject_pusher/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
            '/gripper/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
            '/fixture_timer/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
            '/cnc_beacon/green@std_msgs/msg/Float64]gz.msgs.Double',
            '/cnc_beacon/amber@std_msgs/msg/Float64]gz.msgs.Double',
            '/cnc_beacon/red@std_msgs/msg/Float64]gz.msgs.Double',
            '/tending/attach/part_good_1@std_msgs/msg/Empty]gz.msgs.Empty',
            '/tending/detach/part_good_1@std_msgs/msg/Empty]gz.msgs.Empty',
            '/tending/attach/part_defect_1@std_msgs/msg/Empty]gz.msgs.Empty',
            '/tending/detach/part_defect_1@std_msgs/msg/Empty]gz.msgs.Empty',
            '/tending/attach/part_good_2@std_msgs/msg/Empty]gz.msgs.Empty',
            '/tending/detach/part_good_2@std_msgs/msg/Empty]gz.msgs.Empty',
        ],
        output='screen',
    )

    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster', '--controller-manager-timeout', '60', '--controller-manager', '/controller_manager'], output='screen')
    arm_ctrl = Node(package='controller_manager', executable='spawner',
                    arguments=['arm_group_controller', '--controller-manager-timeout', '60', '--controller-manager', '/controller_manager'], output='screen')

    return LaunchDescription([
        gazebo, bridge, rsp, spawn_arm,
        spawn_part_1, spawn_part_2, spawn_part_3,
        spawn_input_cam, spawn_insp_cam,
        jsb, arm_ctrl,
    ])
