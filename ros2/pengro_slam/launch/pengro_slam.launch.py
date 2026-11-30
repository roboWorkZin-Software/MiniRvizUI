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


def _launch_value(context, name, default):
    return LaunchConfiguration(name, default=default).perform(context)


def _selected_profile(context):
    profile = _launch_value(context, 'mapping_profile', 'baseline').strip().lower()
    if profile not in ('baseline', 'shadow', 'fusion'):
        raise RuntimeError(
            "mapping_profile must be 'baseline', 'shadow', or 'fusion'."
        )
    legacy_enabled = _is_true(
        _launch_value(context, 'enable_ekf', 'false')
    )
    return 'fusion' if legacy_enabled else profile


def _fusion_condition():
    return PythonExpression([
        "'",
        LaunchConfiguration('mapping_profile'),
        "'.strip().lower() in ('shadow', 'fusion') or '",
        LaunchConfiguration('enable_ekf'),
        "'.strip().lower() in ('true', '1')",
    ])


def _active_fusion_condition():
    return PythonExpression([
        "'",
        LaunchConfiguration('mapping_profile'),
        "'.strip().lower() == 'fusion' or '",
        LaunchConfiguration('enable_ekf'),
        "'.strip().lower() in ('true', '1')",
    ])


def _baseline_condition():
    return PythonExpression(['not (', _active_fusion_condition(), ')'])


def _effective_profile():
    return PythonExpression([
        "'fusion' if '",
        LaunchConfiguration('enable_ekf'),
        "'.strip().lower() in ('true', '1') else '",
        LaunchConfiguration('mapping_profile'),
        "'.strip().lower()",
    ])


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
        allowed_statuses = (
            {'measured'}
            if child_frame == 'camera_link'
            else {'measured', 'defined_by_base_link_datum'}
        )
        if (
            not isinstance(entry, dict)
            or entry.get('status') not in allowed_statuses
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
        if entry['status'] == 'defined_by_base_link_datum' and (
            translation != [0.0, 0.0, 0.0]
            or quaternion != [0.0, 0.0, 0.0, 1.0]
        ):
            return False
    return True


def _ekf_configuration_errors(path):
    with Path(path).open(encoding='utf-8') as config_file:
        document = yaml.safe_load(config_file)
    node = document.get('ekf_filter_node') if isinstance(document, dict) else None
    parameters = node.get('ros__parameters') if isinstance(node, dict) else None
    if not isinstance(parameters, dict):
        return ['missing ekf_filter_node.ros__parameters']

    errors = []
    if not _is_positive_finite(parameters.get('frequency')):
        errors.append('frequency must be positive and finite')
    if parameters.get('two_d_mode') is not True:
        errors.append('two_d_mode must be true')
    for key in ('map_frame', 'odom_frame', 'world_frame', 'base_link_frame'):
        expected = {
            'map_frame': 'map',
            'odom_frame': 'odom',
            'world_frame': 'odom',
            'base_link_frame': 'base_link',
        }[key]
        if parameters.get(key) != expected:
            errors.append(f'{key} must be {expected!r}')
    if parameters.get('odom0') != '/odom':
        errors.append('odom0 must be /odom')
    if parameters.get('imu0') != '/camera/gyro/calibrated':
        errors.append('imu0 must use the bias-conditioned Gemini topic')
    if parameters.get('imu0_remove_gravitational_acceleration') is not False:
        errors.append('gravity removal must remain disabled')
    process_noise = parameters.get('process_noise_covariance')
    if (
        not isinstance(process_noise, list)
        or len(process_noise) != 15
        or not all(
            _is_finite_number(value) and value >= 0.0
            for value in process_noise
        )
    ):
        errors.append(
            'process_noise_covariance must contain 15 finite non-negative '
            'diagonal values'
        )
    elif [
        index for index, value in enumerate(process_noise) if value > 0.0
    ] != [6, 11]:
        errors.append(
            'process_noise_covariance may add process noise only to measured '
            'forward velocity and yaw rate'
        )
    for key, selected_indices, label in (
        ('odom0_config', [6], 'RF2O forward velocity'),
        ('imu0_config', [11], 'conditioned gyro yaw rate'),
    ):
        selection = parameters.get(key)
        if (
            not isinstance(selection, list)
            or len(selection) != 15
            or [index for index, selected in enumerate(selection) if selected]
            != selected_indices
        ):
            errors.append(f'{key} must select only {label}')
    if parameters.get('publish_tf') is not False:
        errors.append('the EKF YAML default must keep TF publication disabled')
    return errors


def _validate_ekf_configuration(context):
    profile = _selected_profile(context)
    enabled = profile in ('shadow', 'fusion')
    imu_requested = _is_true(
        _launch_value(context, 'require_gemini_imu', 'false')
    )
    if imu_requested and not enabled:
        raise RuntimeError(
            'Gemini IMU fusion requires mapping_profile:=shadow or fusion.'
        )
    if not enabled:
        return []

    if enabled:
        frequency = _launch_value(context, 'ekf_frequency', '30.0')
        try:
            frequency = float(frequency)
        except ValueError as error:
            raise RuntimeError(
                'ekf_frequency must be a positive finite number.'
            ) from error
        if not math.isfinite(frequency) or frequency <= 0.0:
            raise RuntimeError(
                'ekf_frequency must be a positive finite number.'
            )
        ekf_config = Path(__file__).resolve().parents[1] / 'config' / 'ekf.yaml'
        configuration_errors = _ekf_configuration_errors(ekf_config)
        if configuration_errors:
            raise RuntimeError(
                'EKF configuration is invalid: ' + '; '.join(configuration_errors)
            )

    errors = []
    inputs_validated = _is_true(
        _launch_value(context, 'ekf_inputs_validated', 'false')
    )
    geometry_validated = _is_true(
        _launch_value(context, 'tf_geometry_validated', 'false')
    )
    if not inputs_validated:
        errors.append(
            'RF2O twist covariance/timing and selected sensor inputs are not '
            'validated (ekf_inputs_validated:=false).'
        )
    if not geometry_validated:
        errors.append(
            'Live sensor TF geometry is not validated '
            '(tf_geometry_validated:=false); publish the measured '
            'base_link-to-camera_link transform and verify the live '
            'base_link-to-IMU chain. The active base_link-to-laser_frame '
            'transform must match the defined scan-plane datum.'
        )
    if not imu_requested:
        errors.append(
            'Gemini IMU input is not required (require_gemini_imu:=false).'
        )
    imu_validated = _is_true(
        _launch_value(context, 'gemini_imu_validated', 'false')
    )
    if not imu_validated:
        errors.append(
            'Gemini IMU timestamp/bias/covariance and frame validation are not '
            'confirmed (gemini_imu_validated:=false).'
        )
    axis_validated = _is_true(
        _launch_value(context, 'gyro_axis_validated', 'false')
    )
    if not axis_validated:
        errors.append(
            'Controlled physical gyro-axis/sign validation is pending '
            '(gyro_axis_validated:=false).'
        )

    extrinsics_path = Path(
        _launch_value(
            context,
            'sensor_extrinsics_file',
            str(
                Path(__file__).resolve().parents[1]
                / 'config'
                / 'sensor_extrinsics_pending.yaml'
            ),
        )
    ).expanduser()
    if not extrinsics_path.is_file():
        errors.append(
            f'Measured sensor extrinsics file is missing: {extrinsics_path}.'
        )
    else:
        try:
            extrinsics_valid = _valid_sensor_extrinsics(extrinsics_path)
        except yaml.YAMLError:
            extrinsics_valid = False
        if not extrinsics_valid:
            errors.append(
                'Sensor extrinsics must contain measured base_link -> camera_link '
                'and a measured or datum-defined identity base_link -> laser_frame '
                'transform, finite translations, and normalized quaternions in '
                'parent_from_child direction.'
            )

    expected_frame_id = _launch_value(
        context,
        'expected_imu_frame_id',
        '',
    )
    if not expected_frame_id:
        errors.append(
            'A verified expected_imu_frame_id is required for Gemini fusion.'
        )
    calibration_path = Path(
        _launch_value(context, 'imu_calibration_file', '')
    ).expanduser()
    if not calibration_path.is_file():
        errors.append(
            f'A measured Gemini calibration JSON is missing: {calibration_path}.'
        )
    else:
        try:
            with calibration_path.open(encoding='utf-8') as calibration_file:
                report = json.load(calibration_file)
        except json.JSONDecodeError:
            errors.append(
                f'Gemini calibration JSON is invalid: {calibration_path}.'
            )
        else:
            if not _valid_calibration_report(report, expected_frame_id):
                errors.append(
                    f'Gemini calibration {calibration_path} fails frame, '
                    'timestamp monotonicity/gap, rate, or full gyro covariance '
                    'validation.'
                )
    if profile == 'fusion' and not _is_true(
        _launch_value(context, 'fusion_activation_approved', 'false')
    ):
        errors.append(
            'Active fusion requires explicit approval after shadow results and '
            'TF ownership are reviewed (fusion_activation_approved:=false).'
        )
    if errors:
        raise RuntimeError('EKF startup blocked: ' + ' '.join(errors))
    return []


def generate_launch_description():
    ekf_enabled = _fusion_condition()
    rf2o_node = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        output='screen',
        parameters=[{
            'laser_scan_topic': '/scan',
            'odom_topic': '/odom',
            'base_frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'motion_confidence_threshold': ParameterValue(
                LaunchConfiguration('motion_confidence_threshold'),
                value_type=float,
            ),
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

    readiness_node = Node(
        package='pengro_slam',
        executable='slam_readiness',
        name='pengro_slam_readiness',
        output='screen',
        parameters=[{
            'enable_ekf': ParameterValue(
                ekf_enabled,
                value_type=bool,
            ),
            'ekf_publish_tf': ParameterValue(
                _active_fusion_condition(),
                value_type=bool,
            ),
            'mapping_profile': _effective_profile(),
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
            'conditioned_imu_frame_id': 'base_link',
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'mapping_profile',
            default_value='baseline',
            description=(
                'baseline: RF2O TF; shadow: EKF output without TF; fusion: EKF TF.'
            ),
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
            'ekf_frequency',
            default_value='30.0',
            description='robot_localization output frequency in Hz.',
        ),
        DeclareLaunchArgument(
            'motion_confidence_threshold',
            default_value='2000.0',
            description=(
                'Maximum covariance-normalized RF2O increment score. '
                'Set only from recorded stationary and motion validation.'
            ),
        ),
        DeclareLaunchArgument(
            'fusion_activation_approved',
            default_value='false',
            description=(
                'Explicit approval gate required before EKF takes odom -> base_link.'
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
            description='Measured Gemini 2 raw IMU header.frame_id.',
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
            description='Measured sensor extrinsics and validated gyro-frame rotation.',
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
                    ekf_enabled,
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
            ]), {
                'frequency': ParameterValue(
                    LaunchConfiguration('ekf_frequency'),
                    value_type=float,
                ),
                'publish_tf': ParameterValue(
                    _active_fusion_condition(),
                    value_type=bool,
                ),
            }],
            remappings=[
                ('odometry/filtered', '/odometry/filtered'),
            ],
            condition=IfCondition(ekf_enabled),
        ),
        Node(
            package='pengro_slam',
            executable='imu_conditioner',
            name='gemini_imu_conditioner',
            output='screen',
            parameters=[{
                'input_topic': LaunchConfiguration('imu_topic'),
                'calibration_file': LaunchConfiguration('imu_calibration_file'),
                'sensor_extrinsics_file': LaunchConfiguration(
                    'sensor_extrinsics_file'
                ),
                'expected_frame_id': LaunchConfiguration('expected_imu_frame_id'),
            }],
            condition=IfCondition(ekf_enabled),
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
        TimerAction(period=6.0, actions=[readiness_node]),
    ])
