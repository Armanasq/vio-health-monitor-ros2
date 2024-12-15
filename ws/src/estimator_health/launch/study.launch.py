"""OpenVINS (stereo-inertial) + camera fault injector + estimator_health_monitor.

  ros2 launch estimator_health study.launch.py out_dir:=/tmp/run schedule:=sched.json
Then play a bag whose image topics are /cam0/image_raw_clean, /cam1/image_raw_clean (and /imu0).
On a live robot without injection: inject:=false (cameras go straight to OpenVINS)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def setup(ctx):
    a = lambda n: ctx.launch_configurations[n]  # noqa: E731
    out = a('out_dir')
    os.makedirs(out, exist_ok=True)
    ov_cfg = a('ov_config') or os.path.join(get_package_share_directory('ov_msckf'), 'config', 'euroc_mav',
                                            'estimator_config.yaml')
    nodes = [Node(package='ov_msckf', executable='run_subscribe_msckf', namespace='ov_msckf', output='log',
                  parameters=[{'verbosity': 'WARNING', 'use_stereo': True, 'max_cameras': 2,
                               'config_path': ov_cfg}]),
             Node(package='estimator_health', executable='estimator_health_monitor', output='log',
                  parameters=[{'log': os.path.join(out, 'monitor_log.csv'), 'thresholds': a('thresholds'),
                               'references': a('references').split(','),
                               'gyro_bias': [float(x) for x in a('gyro_bias').split(',')]}])]
    if a('inject') == 'true':
        nodes.append(Node(package='estimator_health', executable='image_fault_injector', output='log',
                          parameters=[{'schedule': a('schedule'), 'log': os.path.join(out, 'injector_log.csv')}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('out_dir', default_value='/tmp/estimator_health'),
        DeclareLaunchArgument('schedule', default_value=''),
        DeclareLaunchArgument('inject', default_value='true'),
        DeclareLaunchArgument('thresholds', default_value=''),
        DeclareLaunchArgument('ov_config', default_value=''),
        DeclareLaunchArgument('references', default_value='mahony,vqf,riann,tg_dcm'),
        DeclareLaunchArgument('gyro_bias', default_value='0,0,0', description='pre-flight gyro bias [rad/s] x,y,z'),
        OpaqueFunction(function=setup)])
