"""Isolated Orbbec timestamp experiment; does not launch SLAM or publish TF."""

import math
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def _validate_experiment(context):
    domain = LaunchConfiguration('time_domain').perform(context)
    clock_type = LaunchConfiguration('timestamp_clock_type').perform(context)
    host_sync = LaunchConfiguration('enable_sync_host_time').perform(context)
    sync_imu = LaunchConfiguration('enable_sync_output_accel_gyro').perform(context)
    period = float(LaunchConfiguration('time_sync_period').perform(context))
    prefix_text = LaunchConfiguration('frame_timestamp_csv_file').perform(context)
    if domain not in {'device', 'system', 'global'}:
        raise RuntimeError('time_domain must be device, system, or global')
    if clock_type not in {'realtime', 'monotonic'}:
        raise RuntimeError('timestamp_clock_type must be realtime or monotonic')
    if host_sync not in {'true', 'false'}:
        raise RuntimeError('enable_sync_host_time must be true or false')
    if sync_imu not in {'true', 'false'}:
        raise RuntimeError('enable_sync_output_accel_gyro must be true or false')
    if not math.isfinite(period) or period <= 0:
        raise RuntimeError('time_sync_period must be positive')
    if not prefix_text:
        raise RuntimeError('frame_timestamp_csv_file must be set to a new output prefix')
    prefix = Path(prefix_text).expanduser()
    extension = prefix.suffix or '.csv'
    output_paths = [
        prefix.with_name(f'{prefix.stem}_{suffix}{extension}')
        for suffix in ('imu', 'accel', 'gyro', 'color')
    ]
    existing = [path for path in output_paths if path.exists()]
    if existing:
        raise RuntimeError(f'refusing to overwrite timestamp output: {existing}')
    return []


def generate_launch_description():
    parameters = {
        'enable_color': True,
        'enable_depth': False,
        'enable_ir': False,
        'enable_point_cloud': False,
        'enable_accel': True,
        'enable_gyro': True,
        'accel_rate': '100hz',
        'gyro_rate': '100hz',
        'accel_range': '4g',
        'gyro_range': '1000dps',
        'enable_sync_output_accel_gyro': ParameterValue(
            LaunchConfiguration('enable_sync_output_accel_gyro'), value_type=bool
        ),
        'publish_tf': False,
        'time_domain': LaunchConfiguration('time_domain'),
        'timestamp_clock_type': LaunchConfiguration('timestamp_clock_type'),
        'enable_sync_host_time': ParameterValue(
            LaunchConfiguration('enable_sync_host_time'), value_type=bool
        ),
        'time_sync_period': ParameterValue(
            LaunchConfiguration('time_sync_period'), value_type=float
        ),
        'frame_timestamp_csv_file': LaunchConfiguration('frame_timestamp_csv_file'),
    }
    container = ComposableNodeContainer(
        name='imu_timestamp_experiment_container',
        namespace='camera',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='orbbec_camera',
                plugin='orbbec_camera::OBCameraNodeDriver',
                name='camera',
                namespace='camera',
                parameters=[parameters],
            )
        ],
        output='screen',
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument('time_domain', default_value='global'),
            DeclareLaunchArgument('timestamp_clock_type', default_value='realtime'),
            DeclareLaunchArgument('enable_sync_host_time', default_value='true'),
            DeclareLaunchArgument('enable_sync_output_accel_gyro', default_value='true'),
            DeclareLaunchArgument('time_sync_period', default_value='60.0'),
            DeclareLaunchArgument('frame_timestamp_csv_file'),
            OpaqueFunction(function=_validate_experiment),
            container,
        ]
    )
