import json
import math
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml


def _is_true(value):
    return value.strip().lower() in ('true', '1')


def _fusion_enabled(context):
    profile = LaunchConfiguration('mapping_profile').perform(context).strip().lower()
    if profile not in ('baseline', 'fusion'):
        raise RuntimeError(
            "mapping_profile must be either 'baseline' or 'fusion'."
        )
    legacy_enabled = _is_true(LaunchConfiguration('enable_ekf').perform(context))
    return profile == 'fusion' or legacy_enabled


def _fusion_condition():
    return PythonExpression([
        "'",
        LaunchConfiguration('mapping_profile'),
        "' == 'fusion' or '",
        LaunchConfiguration('enable_ekf'),
        "'.strip().lower() in ('true', '1')",
    ])


def _baseline_condition():
    return PythonExpression(['not (', _fusion_condition(), ')'])


def _is_positive_finite(value):
    return (
        _is_finite_number(value)
        and value > 0.0
    )


def _is_finite_number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(float(value))
    except OverflowError:
        return False


def _valid_gyro_covariance(matrix, statistics):
    if (
        not isinstance(matrix, list)
        or len(matrix) != 3
        or any(not isinstance(row, list) or len(row) != 3 for row in matrix)
        or any(not _is_finite_number(value) for row in matrix for value in row)
    ):
        return False

    for row in range(3):
        for column in range(3):
            if not math.isclose(
                matrix[row][column],
                matrix[column][row],
                rel_tol=1e-6,
                abs_tol=1e-18,
            ):
                return False
        axis = ('x', 'y', 'z')[row]
        if not math.isclose(
            matrix[row][row],
            statistics[axis]['sample_variance'],
            rel_tol=1e-6,
            abs_tol=1e-18,
        ):
            return False

    a = matrix[0][0]
    b = matrix[0][1]
    c = matrix[0][2]
    d = matrix[1][1]
    e = matrix[1][2]
    f = matrix[2][2]
    minor_2 = a * d - b * b
    determinant = a * (d * f - e * e) - b * (b * f - c * e) + c * (b * e - c * d)
    return a > 0.0 and minor_2 > 0.0 and determinant > 0.0


def _valid_calibration_report(report, expected_frame_id):
    if (
        not isinstance(report, dict)
        or not isinstance(expected_frame_id, str)
        or not expected_frame_id
    ):
        return False
    frames = report.get('frame_ids')
    sample_count = report.get('sample_count')
    if (
        not isinstance(frames, list)
        or frames != [expected_frame_id]
        or not isinstance(sample_count, int)
        or isinstance(sample_count, bool)
        or sample_count < 2
        or report.get('header_stamp_zero_count') != 0
        or report.get('duplicate_or_backward_timestamp_count') != 0
        or report.get('non_finite_gyroscope_sample_count') != 0
        or report.get('stationary_gyroscope_covariance_sample_count')
        != sample_count
    ):
        return False

    positive_fields = (
        'nominal_rate_hz',
        'header_rate_hz',
        'nominal_header_period_sec',
        'header_gap_threshold_sec',
        'header_interval_min_sec',
        'header_interval_max_sec',
    )
    if not all(_is_positive_finite(report.get(field)) for field in positive_fields):
        return False
    if not math.isclose(
        report['header_gap_threshold_sec'],
        1.5 * report['nominal_header_period_sec'],
        rel_tol=1e-9,
        abs_tol=1e-12,
    ):
        return False
    if report['header_interval_min_sec'] > report['header_interval_max_sec']:
        return False
    if not (
        report['header_interval_min_sec']
        <= report['nominal_header_period_sec']
        <= report['header_interval_max_sec']
    ):
        return False
    gap_count = report.get('header_gap_over_1_5_nominal_period_count')
    has_gap_interval = (
        report['header_interval_max_sec'] > report['header_gap_threshold_sec']
    )
    if (
        not isinstance(gap_count, int)
        or isinstance(gap_count, bool)
        or not 0 <= gap_count <= sample_count - 1
        or has_gap_interval != (gap_count > 0)
        or (
            report['header_interval_min_sec']
            > report['header_gap_threshold_sec']
            and gap_count != sample_count - 1
        )
    ):
        return False

    statistics = report.get('stationary_gyroscope_rad_s')
    if not isinstance(statistics, dict):
        return False
    for axis in ('x', 'y', 'z'):
        values = statistics.get(axis)
        if (
            not isinstance(values, dict)
            or not _is_finite_number(values.get('mean'))
            or not _is_positive_finite(values.get('sample_variance'))
        ):
            return False
    return _valid_gyro_covariance(
        report.get('stationary_gyroscope_covariance_rad2_s2'),
        statistics,
    )


def _valid_sensor_extrinsics(path):
    with Path(path).expanduser().open(encoding='utf-8') as config_file:
        document = yaml.safe_load(config_file)
    if (
        not isinstance(document, dict)
        or document.get('schema_version') != 1
        or document.get('transform_convention') != 'parent_from_child'
    ):
        return False
    transforms = document.get('transforms')
    if not isinstance(transforms, dict):
        return False

    for name, child_frame in (
        ('base_link_to_camera_link', 'camera_link'),
        ('base_link_to_laser_frame', 'laser_frame'),
    ):
        entry = transforms.get(name)
        if (
            not isinstance(entry, dict)
            or entry.get('status') != 'measured'
            or entry.get('parent_frame') != 'base_link'
            or entry.get('child_frame') != child_frame
        ):
            return False
        translation = entry.get('translation_m')
        quaternion = entry.get('rotation_xyzw')
        if (
            not isinstance(translation, list)
            or len(translation) != 3
            or not all(_is_finite_number(value) for value in translation)
            or not isinstance(quaternion, list)
            or len(quaternion) != 4
            or not all(_is_finite_number(value) for value in quaternion)
        ):
            return False
        norm = math.sqrt(sum(float(value) ** 2 for value in quaternion))
        if not math.isclose(norm, 1.0, rel_tol=0.0, abs_tol=1e-6):
            return False
    return True


def _validate_ekf_configuration(context):
    enabled = _fusion_enabled(context)
    inputs_validated = _is_true(
        LaunchConfiguration('ekf_inputs_validated').perform(context)
    )
    geometry_validated = _is_true(
        LaunchConfiguration('tf_geometry_validated').perform(context)
    )
    if enabled and not inputs_validated:
        raise RuntimeError(
            'EKF startup blocked: validate RF2O twist covariance and timing, '
            'Gemini stationary calibration and sensor TF geometry, then explicitly '
            'set ekf_inputs_validated:=true.'
        )
    if enabled and not geometry_validated:
        raise RuntimeError(
            'EKF startup blocked: define base_link physically and validate the '
            'base_link-to-camera_link, camera_link-to-laser_frame, and '
            'base_link-to-laser_frame geometry before setting '
            'tf_geometry_validated:=true.'
        )
    if enabled:
        extrinsics_path = Path(
            LaunchConfiguration('sensor_extrinsics_file').perform(context)
        ).expanduser()
        if not extrinsics_path.is_file() or not _valid_sensor_extrinsics(
            extrinsics_path
        ):
            raise RuntimeError(
                'EKF startup blocked: sensor_extrinsics_file must contain '
                'measured base_link -> camera_link and base_link -> laser_frame '
                'transforms with finite translation and normalized quaternions.'
            )
    imu_requested = _is_true(
        LaunchConfiguration('require_gemini_imu').perform(context)
    )
    if enabled and not imu_requested:
        raise RuntimeError(
            'EKF mapping requires require_gemini_imu:=true; RF2O-only EKF '
            'must not be presented as the requested two-sensor fusion mode.'
        )
    imu_validated = _is_true(
        LaunchConfiguration('gemini_imu_validated').perform(context)
    )
    if imu_requested and not imu_validated:
        raise RuntimeError(
            'Gemini IMU startup blocked: real IMU data, frame calibration, '
            'timestamp/bias validation, and covariance validation are required '
            'before fused mapping.'
        )
    axis_validated = _is_true(
        LaunchConfiguration('gyro_axis_validated').perform(context)
    )
    if enabled and not axis_validated:
        raise RuntimeError(
            'Gemini IMU startup blocked: complete the controlled physical '
            'gyro-axis/sign validation before setting gyro_axis_validated:=true.'
        )
    if imu_requested and not enabled:
        raise RuntimeError(
            'Gemini IMU fusion requires mapping_profile:=fusion.'
        )
    if imu_requested:
        calibration_path = Path(
            LaunchConfiguration('imu_calibration_file').perform(context)
        ).expanduser()
        if not calibration_path.is_file():
            raise RuntimeError(
                'Gemini IMU fusion requires imu_calibration_file to reference '
                'a measured calibration JSON produced by imu_calibration.'
            )
        with calibration_path.open(encoding='utf-8') as calibration_file:
            report = json.load(calibration_file)
        if not isinstance(report, dict):
            raise RuntimeError(
                f'Gemini calibration {calibration_path} must contain a JSON object.'
            )
        expected_frame_id = LaunchConfiguration(
            'expected_imu_frame_id'
        ).perform(context)
        if not expected_frame_id:
            raise RuntimeError(
                'Gemini IMU fusion requires expected_imu_frame_id to match a '
                'measured IMU header and its validated TF frame.'
            )
        calibration_valid = _valid_calibration_report(
            report,
            expected_frame_id,
        )
        if not calibration_valid:
            raise RuntimeError(
                f'Gemini calibration {calibration_path} is incomplete or '
                'invalid; rerun imu_calibration with stationary hardware.'
            )
    return []


def generate_launch_description():
    fusion_enabled = _fusion_condition()
    rf2o_node = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        output='screen',
        parameters=[{
            'laser_scan_topic': '/scan',
            'odom_topic': '/odom',
            'base_frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'publish_tf': ParameterValue(
                _baseline_condition(),
                value_type=bool,
            ),
            'freq': 13.0,
            'init_pose_from_topic': '',
        }],
    )
    slam_launch = PathJoinSubstitution([
        FindPackageShare('slam_toolbox'),
        'launch',
        'online_async_launch.py',
    ])
    slam_parameters = PathJoinSubstitution([
        FindPackageShare('pengro_slam'),
        'config',
        'ydlidar_x2_online_async.yaml',
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'mapping_profile',
            default_value='baseline',
            description='Mapping profile: baseline or calibration-gated fusion.',
        ),
        DeclareLaunchArgument(
            'enable_ekf',
            default_value='false',
            description=(
                'Deprecated compatibility alias; true selects the fusion profile.'
            ),
        ),
        DeclareLaunchArgument(
            'ekf_inputs_validated',
            default_value='false',
            description=(
                'Safety acknowledgement required to start EKF after its configured '
                'inputs have been validated.'
            ),
        ),
        DeclareLaunchArgument(
            'tf_geometry_validated',
            default_value='false',
            description=(
                'Physical acknowledgement that base_link and both sensor '
                'extrinsics have been measured and match the live TF tree.'
            ),
        ),
        DeclareLaunchArgument(
            'require_gemini_imu',
            default_value='false',
            description='Require validated Gemini 2 IMU telemetry before Start Mapping.',
        ),
        DeclareLaunchArgument(
            'gemini_imu_validated',
            default_value='false',
            description=(
                'Safety acknowledgement after timestamp, bias, covariance, and '
                'IMU-frame validation.'
            ),
        ),
        DeclareLaunchArgument(
            'gyro_axis_validated',
            default_value='false',
            description='Safety acknowledgement after controlled gyro-axis/sign validation.',
        ),
        DeclareLaunchArgument(
            'imu_topic',
            default_value='/camera/gyro/sample',
            description='Standalone Gemini 2 gyro sensor_msgs/Imu topic.',
        ),
        DeclareLaunchArgument(
            'expected_imu_frame_id',
            default_value='',
            description='Measured Gemini 2 IMU header.frame_id; intentionally pending.',
        ),
        DeclareLaunchArgument(
            'imu_calibration_file',
            default_value='',
            description='Measured IMU calibration summary JSON required for EKF fusion.',
        ),
        DeclareLaunchArgument(
            'sensor_extrinsics_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('pengro_slam'),
                'config',
                'sensor_extrinsics_pending.yaml',
            ]),
            description=(
                'Separate measured extrinsics YAML; the installed default is pending '
                'and blocks fusion.'
            ),
        ),
        DeclareLaunchArgument(
            'launch_gemini2',
            default_value='false',
            description='Include the Orbbec Gemini 2 driver with IMU streams requested.',
        ),
        DeclareLaunchArgument(
            'map_directory',
            default_value='~/.ros/pengro_maps',
            description='Directory for saved ROS occupancy maps.',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=slam_parameters,
            description='SLAM Toolbox parameter file.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use the ROS clock only when explicitly running in simulation.',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Configure and activate the SLAM Toolbox lifecycle node.',
        ),
        DeclareLaunchArgument(
            'launch_rviz',
            default_value='true',
            description='Launch RViz 2 with live map, LaserScan, TF and odometry displays.',
        ),
        OpaqueFunction(function=_validate_ekf_configuration),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('orbbec_camera'),
                    'launch',
                    'gemini2.launch.py',
                ])
            ),
            launch_arguments={
                'enable_accel': 'true',
                'enable_gyro': 'true',
                'accel_rate': '100hz',
                'gyro_rate': '100hz',
                'enable_sync_output_accel_gyro': PythonExpression([
                    "'false' if (",
                    fusion_enabled,
                    ") else 'true'",
                ]),
                'enable_point_cloud': 'false',
            }.items(),
            condition=IfCondition(
                LaunchConfiguration('launch_gemini2')
            ),
        ),
        RegisterEventHandler(
            OnProcessStart(
                target_action=rf2o_node,
                on_start=[
                    LogInfo(msg='RF2O started; starting SLAM Toolbox.'),
                    TimerAction(
                        period=1.0,
                        actions=[
                            IncludeLaunchDescription(
                                PythonLaunchDescriptionSource(slam_launch),
                                launch_arguments={
                                    'slam_params_file': LaunchConfiguration(
                                        'slam_params_file'
                                    ),
                                    'use_sim_time': LaunchConfiguration(
                                        'use_sim_time'
                                    ),
                                    'autostart': LaunchConfiguration('autostart'),
                                }.items(),
                            ),
                        ],
                    ),
                ],
            ),
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[PathJoinSubstitution([
                FindPackageShare('pengro_slam'),
                'config',
                'ekf.yaml',
            ])],
            remappings=[
                ('odometry/filtered', '/odometry/filtered'),
            ],
            condition=IfCondition(fusion_enabled),
        ),
        Node(
            package='pengro_slam',
            executable='imu_conditioner',
            name='gemini_imu_conditioner',
            output='screen',
            parameters=[{
                'input_topic': LaunchConfiguration('imu_topic'),
                'calibration_file': LaunchConfiguration('imu_calibration_file'),
                'expected_frame_id': LaunchConfiguration('expected_imu_frame_id'),
            }],
            condition=IfCondition(fusion_enabled),
        ),
        Node(
            package='pengro_slam',
            executable='slam_readiness',
            name='pengro_slam_readiness',
            output='screen',
            parameters=[{
                'enable_ekf': ParameterValue(
                    fusion_enabled,
                    value_type=bool,
                ),
                'tf_geometry_validated': ParameterValue(
                    LaunchConfiguration('tf_geometry_validated'),
                    value_type=bool,
                ),
                'require_gemini_imu': ParameterValue(
                    LaunchConfiguration('require_gemini_imu'),
                    value_type=bool,
                ),
                'imu_topic': LaunchConfiguration('imu_topic'),
                'expected_imu_frame_id': LaunchConfiguration(
                    'expected_imu_frame_id'
                ),
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='pengro_slam_rviz',
            output='screen',
            arguments=[
                '-d',
                PathJoinSubstitution([
                    FindPackageShare('pengro_slam'),
                    'config',
                    'pengro_slam.rviz',
                ]),
            ],
            condition=IfCondition(LaunchConfiguration('launch_rviz')),
        ),
        Node(
            package='pengro_map_storage',
            executable='map_storage',
            output='screen',
            parameters=[{
                'map_directory': LaunchConfiguration('map_directory'),
            }],
        ),
        Node(
            package='pengro_explorer',
            executable='explorer',
            name='pengro_explorer',
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
        rf2o_node,
    ])
