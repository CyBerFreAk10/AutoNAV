"""EKF (robot_localization) + base_link -> imu_link static TF for AUTONAV.

Put in: ~/autonav_ws/src/rover_nav/launch/ekf.launch.py
Run alongside the normal stack, with laser_odometry started with publish_tf:=false
(otherwise two nodes publish odom -> base_link).

  ros2 launch rover_nav ekf.launch.py
  ros2 launch rover_nav ekf.launch.py imu_x:=0.05 imu_yaw:=0.0     # IMU mounting

For the yaw rate only the IMU's ROTATION relative to base_link matters; set imu_yaw if the
board is not aligned with the rover's forward axis (radians).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('rover_nav'), 'config', 'ekf.yaml')
    a = {n: LaunchConfiguration(n) for n in ['imu_x', 'imu_y', 'imu_z', 'imu_yaw', 'base_frame', 'imu_frame']}
    return LaunchDescription([
        DeclareLaunchArgument('imu_x', default_value='0.0'),
        DeclareLaunchArgument('imu_y', default_value='0.0'),
        DeclareLaunchArgument('imu_z', default_value='0.0'),
        DeclareLaunchArgument('imu_yaw', default_value='0.0'),
        DeclareLaunchArgument('base_frame', default_value='base_link'),
        DeclareLaunchArgument('imu_frame', default_value='imu_link'),
        Node(package='tf2_ros', executable='static_transform_publisher', name='static_tf_pub_imu',
             arguments=['--x', a['imu_x'], '--y', a['imu_y'], '--z', a['imu_z'],
                        '--yaw', a['imu_yaw'], '--pitch', '0', '--roll', '0',
                        '--frame-id', a['base_frame'], '--child-frame-id', a['imu_frame']]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen', parameters=[cfg]),
    ])
