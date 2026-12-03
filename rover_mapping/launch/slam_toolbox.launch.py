#!/usr/bin/env python3
"""
Full mapping session workflow:
  # Terminal 1 - robot hardware
  ros2 launch rover_bringup robot.launch.py

  # Terminal 2 - slam_toolbox + camera
  ros2 launch rover_mapping slam_toolbox.launch.py

  # Terminal 3 - drive to build the map
  ros2 run teleop_twist_keyboard teleop_twist_keyboard

  # Terminal 4 - save map when done
  ros2 launch rover_mapping map_saver.launch.py map_name:=my_room

Optional args:
  ros2 launch rover_mapping slam_toolbox.launch.py camera_device:=/dev/video2

Prerequisites:
  sudo apt install ros-jazzy-slam-toolbox
  sudo apt install ros-jazzy-usb-cam
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # -- Arguments -------------------------------------------------------------
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock'
    )
    camera_device_arg = DeclareLaunchArgument(
        'camera_device',
        default_value='/dev/video0',
        description='USB camera device path'
    )

    use_sim_time  = LaunchConfiguration('use_sim_time')
    camera_device = LaunchConfiguration('camera_device')

    # -- Package paths ---------------------------------------------------------
    pkg_rover_mapping = get_package_share_directory('rover_mapping')
    pkg_rover_vision  = get_package_share_directory('rover_vision')
    pkg_slam_toolbox  = get_package_share_directory('slam_toolbox')

    slam_params_file = os.path.join(
        pkg_rover_mapping, 'config', 'slam_toolbox_params.yaml')

    rover_vision_config = os.path.join(pkg_rover_vision, 'config', 'camera_params.yaml')

    # -- USB Camera Driver -----------------------------------------------------
    usb_cam_node = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam',
        parameters=[{
            'video_device': camera_device,
            'image_width': 640,
            'image_height': 480,
            'framerate': 30.0,
            'pixel_format': 'yuyv',
            'camera_frame_id': 'camera_link',
            'io_method': 'mmap',
        }],
        output='screen',
    )

    # -- Camera Viewer ---------------------------------------------------------
    camera_viewer = Node(
        package='rover_vision',
        executable='camera_viewer',
        name='camera_viewer',
        parameters=[rover_vision_config],
        output='screen',
    )

    # -- slam_toolbox ----------------------------------------------------------
    # Subscribes: /scan, TF (odom->base_footprint)
    # Publishes:  /map, map->odom TF
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_slam_toolbox, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'slam_params_file': slam_params_file,
            'use_sim_time': use_sim_time,
        }.items(),
    )

    return LaunchDescription([
        use_sim_time_arg,
        camera_device_arg,
        usb_cam_node,
        camera_viewer,
        slam_toolbox,
    ])
