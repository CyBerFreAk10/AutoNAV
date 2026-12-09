"""Shared pieces for the rover_nav launch files."""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

SHARE = get_package_share_directory('rover_nav')
CFG = os.path.join(SHARE, 'config')


def sensors(sim, world, start, lidar_port=''):
    """Lidar driver (+ its base_link->laser_frame TF), or the simulator."""
    if sim:
        x, y, yaw = start
        return [
            Node(package='rover_nav', executable='rover_sim', name='rover_sim', output='screen',
                 parameters=[{'world_yaml': world, 'start_x': x, 'start_y': y, 'start_yaw': yaw}]),
            Node(package='tf2_ros', executable='static_transform_publisher', name='static_tf_pub_laser',
                 arguments=['--z', '0.02', '--frame-id', 'base_link', '--child-frame-id', 'laser_frame']),
        ]
    params = os.path.join(CFG, 'ydlidar_x4.yaml')
    # Prefer the unique udev name (setup_serial_ports) so the lidar never opens the ESP32's port
    port = lidar_port or ('/dev/rover_lidar' if os.path.exists('/dev/rover_lidar') else '')
    if port:
        with open(params) as f:
            cfg = yaml.safe_load(f)
        cfg['ydlidar_ros2_driver_node']['ros__parameters']['port'] = port
        tmp = tempfile.NamedTemporaryFile('w', suffix='.yaml', prefix='ydlidar_', delete=False)
        yaml.safe_dump(cfg, tmp)
        tmp.close()
        params = tmp.name
    # Scoped group: keeps 'params_file' from leaking into includes launched after this one
    return [GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ydlidar_ros2_driver'), 'launch', 'ydlidar_launch.py')),
        launch_arguments={'params_file': params}.items())])]


def odometry(ekf=False):
    """Laser odometry. With ekf=True the EKF owns odom -> base_link, so no TF from here."""
    params = [os.path.join(CFG, 'localizer.yaml')]
    if ekf:
        params.append({'publish_tf': False})
    return Node(package='rover_nav', executable='laser_odometry', name='laser_odometry',
                output='screen', parameters=params)


def ekf():
    """robot_localization EKF (/odom + /imu yaw rate) and the base_link -> imu_link TF."""
    # Scoped: keeps its imu_*/base_frame args from leaking into later includes
    return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(SHARE, 'launch', 'ekf.launch.py')))])


def slam(params_file, overrides, localization=False):
    """slam_toolbox via its own launch file, with overrides merged into a temp params file."""
    with open(params_file) as f:
        cfg = yaml.safe_load(f)
    cfg['slam_toolbox']['ros__parameters'].update(overrides)
    tmp = tempfile.NamedTemporaryFile('w', suffix='.yaml', prefix='slam_', delete=False)
    yaml.safe_dump(cfg, tmp)
    tmp.close()
    launch = 'localization_launch.py' if localization else 'online_async_launch.py'
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', launch)),
        launch_arguments={'slam_params_file': tmp.name, 'use_sim_time': 'false'}.items())


def localizer(**params):
    return Node(package='rover_nav', executable='global_localizer', name='global_localizer',
                output='screen', parameters=[os.path.join(CFG, 'localizer.yaml'), params])


def explorer(**params):
    return Node(package='rover_nav', executable='explorer', name='explorer', output='screen',
                parameters=[os.path.join(CFG, 'explorer.yaml'), params])


def route_follower(**params):
    """Drives dashboard routes around walls. Shares robot size + speeds with the explorer."""
    with open(os.path.join(CFG, 'explorer.yaml')) as f:
        ex = yaml.safe_load(f)['explorer']['ros__parameters']
    shared = {k: ex[k] for k in ('robot_radius', 'lin_speed', 'ang_speed', 'discrete_drive',
                                 'control_hz', 'goal_tolerance', 'use_tof') if k in ex}
    return Node(package='rover_nav', executable='route_follower', name='route_follower',
                output='screen', parameters=[{**shared, **params}])


def as_bool(v):
    return str(v).lower() in ('1', 'true', 'yes', 'on')
