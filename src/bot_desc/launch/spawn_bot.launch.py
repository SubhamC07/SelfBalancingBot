#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import xacro
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, TimerAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

def generate_launch_description():
    # Package details
    pkg_name = 'bot_desc'
    pkg_rover_share = get_package_share_directory(pkg_name)
    pkg_rover_prefix = get_package_prefix(pkg_name)
    pkg_gazebo_share = get_package_share_directory('bot_gazebo')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='True',
        description='Use simulation (Gazebo) clock'
    )
    start_gazebo_arg = DeclareLaunchArgument(
        'start_gazebo',
        default_value='True',
        description='Start the project Gazebo world and bridge with this launch'
    )
    world_file_arg = DeclareLaunchArgument(
        'world_file',
        default_value=os.path.join(pkg_gazebo_share, 'worlds', 'empty.world'),
        description='SDF world file to launch'
    )
    world_name_arg = DeclareLaunchArgument(
        'world_name',
        default_value='default',
        description='Gazebo world in which to spawn the robot'
    )
    start_balancer_arg = DeclareLaunchArgument(
        'start_balancer',
        default_value='false',
        description='Start the IMU balance controller'
    )
    balance_axis_arg = DeclareLaunchArgument(
        'balance_axis',
        default_value='roll',
        description='IMU axis used to measure forward/back tilt: roll or pitch'
    )
    balance_kp_arg = DeclareLaunchArgument(
        'balance_kp',
        default_value='1.5',
        description='Balance proportional gain'
    )
    balance_kd_arg = DeclareLaunchArgument(
        'balance_kd',
        default_value='0.2',
        description='Balance angular-rate damping gain'
    )
    balance_setpoint_arg = DeclareLaunchArgument(
        'balance_setpoint',
        default_value='0.0',
        description='Upright IMU angle in radians'
    )
    balance_max_speed_arg = DeclareLaunchArgument(
        'balance_max_speed',
        default_value='0.4',
        description='Maximum balance linear speed in m/s'
    )
    balance_max_tilt_arg = DeclareLaunchArgument(
        'balance_max_tilt',
        default_value='1.2',
        description='Disable drive command above this tilt in radians'
    )
    balance_sign_arg = DeclareLaunchArgument(
        'balance_sign',
        default_value='1.0',
        description='Balance command direction; use -1.0 to reverse'
    )

    ign_res = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    ign_res += f":{pkg_rover_share}/models"
    gz_res = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    gz_res += f":{pkg_rover_share}/models"
    ign_plg = os.environ.get('IGN_GAZEBO_PLUGIN_PATH', '')
    ign_plg += f":{pkg_rover_prefix}/lib"

    xacro_file = os.path.join(pkg_rover_share, 'urdf', 'bd1_bot.xacro')

    robot_desc = xacro.process_file(xacro_file, mappings={'prefix': 'bot_'}).toxml()

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_share, 'launch', 'gz.launch.py')
        ),
        launch_arguments={
            'world_file': LaunchConfiguration('world_file')
        }.items(),
        condition=IfCondition(LaunchConfiguration('start_gazebo'))
    )

    rsp_node = Node(
        package='robot_state_publisher', 
        executable='robot_state_publisher',
        name='robot_state_publisher', 
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'robot_description': robot_desc,
        }]
    )

    spawn_rover = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='ros_gz_sim', 
                executable='create', 
                name='spawn_rover',
                output='screen',
                arguments=[
                    '-world', LaunchConfiguration('world_name'),
                    '-name', 'bot', 
                    '-topic', '/robot_description',
                    
                    # '-x', '11.5', 
                    # '-y', '-10.0', 
                    # '-z', '0.1550', 
                    # '-Y', '1.57',

                    # '-x', '-5.0', 
                    # '-y', '-8.417', 
                    # '-z', '0.1550', 
                    # '-Y', '1.57',

                    # '-x', '2.2', 
                    # '-y', '0.2', 
                    # '-z', '1.1550', 
                    # '-Y', '0.785',

                    # '-x', '0.5', 
                    # '-y', '-10.0', 
                    # '-z', '1.6550', 
                    # '-Y', '0.0',


                    '-x', '0.0', 
                    '-y', '0.0', 
                    '-z', '0.005',
                    '-Y', '1.57',
                ],
            )
        ]
    )

    balance_node = Node(
        package='bot_balance',
        executable='balance',
        name='self_balancer',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'balance_axis': LaunchConfiguration('balance_axis'),
            'kp': LaunchConfiguration('balance_kp'),
            'kd': LaunchConfiguration('balance_kd'),
            'setpoint': LaunchConfiguration('balance_setpoint'),
            'max_linear_speed': LaunchConfiguration('balance_max_speed'),
            'max_tilt': LaunchConfiguration('balance_max_tilt'),
            'control_sign': LaunchConfiguration('balance_sign'),
        }],
        condition=IfCondition(LaunchConfiguration('start_balancer')),
    )

    jsp_node = Node(
        package='joint_state_publisher', 
        executable='joint_state_publisher',
        name='joint_state_publisher', 
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'robot_description': robot_desc,
        }]
    )

    bridge = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="rover_gz_bridge",
                # namespace="rover",  # Add namespace for bridge
                arguments=[
                    # "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
                    "/camera/image@sensor_msgs/msg/Image@ignition.msgs.Image",
                    "/camera/depth_image@sensor_msgs/msg/Image@ignition.msgs.Image",
                    "/camera/camera_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo",
                    "/camera/points@sensor_msgs/msg/PointCloud2@ignition.msgs.PointCloudPacked",


                    # "/camera2/image@sensor_msgs/msg/Image@ignition.msgs.Image",
                    # "/camera2/depth_image@sensor_msgs/msg/Image@ignition.msgs.Image",
                    # "/camera2/camera_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo",
                    # "/camera2/points@sensor_msgs/msg/PointCloud2@ignition.msgs.PointCloudPacked",
                ],
                remappings=[
                    ("/camera/image", "/camera/image_raw"),
                    ("/camera/depth_image", "/camera/depth/image_raw"),
                    ("/camera/camera_info", "/camera/camera_info"),
                    ("/camera/points", "/camera/depth/points"),


                    # ("/camera2/image", "/camera2/image_raw"),
                    # ("/camera2/depth_image", "/camera2/depth/image_raw"),
                    # ("/camera2/camera_info", "/camera2/camera_info"),
                    # ("/camera2/points", "/camera2/depth/points"),
                ],
                output="screen",
                parameters=[{"use_sim_time": True}],
            )
        ]
    )


    camera_info_relay = TimerAction(
        period=15.0,
        actions=[
            Node(
                package='topic_tools',
                executable='relay',
                name='camera_info_relay',
                # namespace='rover',  # Add namespace for relay
                arguments=['/camera/camera_info', '/camera/depth/camera_info'],
                output='screen',
                parameters=[{"use_sim_time": True}],
            )
        ]
    )

    velodyne_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/velodyne_points/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked'],
        output='screen',
        remappings=[('/velodyne_points/points', '/velodyne_points')],
    )

    point_cloud_to_laserscan = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'target_frame': 'velodyne',
            'transform_tolerance': 0.1,
            'min_height': 0.20,
            'max_height': 4.0,
            'angle_min': -3.14,
            'angle_max': 3.14,
            'angle_increment': 0.0174,
            'scan_time': 0.1,
            'range_min': 0.75,
            'range_max': 20.0,
            'use_inf': True,
            'qos_overrides': {
                '/scan': {
                    'publisher': {
                        'reliability': 'best_effort',
                        'durability': 'volatile',
                        'history': 'keep_last',
                        'depth': 10,
                    }
                }
            },
        }],
        remappings=[
            ('cloud_in', '/velodyne_points'),
            ('scan', '/scan')
        ]
    )

    spawn_controllers = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["joint_state_broadcaster"],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["diff_cont"],
                output="screen",
            )
        ]
    )

    # Assemble launch description
    return LaunchDescription([
        use_sim_time_arg,
        start_gazebo_arg,
        world_file_arg,
        world_name_arg,
        start_balancer_arg,
        balance_axis_arg,
        balance_kp_arg,
        balance_kd_arg,
        balance_setpoint_arg,
        balance_max_speed_arg,
        balance_max_tilt_arg,
        balance_sign_arg,
        SetEnvironmentVariable(
            name="IGN_GAZEBO_RESOURCE_PATH",
            value=ign_res
        ),
        SetEnvironmentVariable(
            name="GZ_SIM_RESOURCE_PATH",
            value=gz_res
        ),
        SetEnvironmentVariable(
            name="IGN_GAZEBO_PLUGIN_PATH",
            value=ign_plg
        ),
        gazebo_launch,
        rsp_node,
        spawn_rover,
        balance_node,
    ])