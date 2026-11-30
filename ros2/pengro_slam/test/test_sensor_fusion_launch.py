import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import numpy as np
import pytest
from sensor_msgs.msg import Imu
import yaml

ROOT = Path(__file__).resolve().parents[1]


def _launch_module():
    launch_path = ROOT / 'launch/pengro_slam.launch.py'
    spec = importlib.util.spec_from_file_location('pengro_slam_launch_test', launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _resolved_launch_nodes(
    mapping_profile='baseline',
    enable_ekf='false',
    motion_confidence_threshold='2000.0',
):
    module = _launch_module()
    context = LaunchContext()
    context.launch_configurations['mapping_profile'] = mapping_profile
    context.launch_configurations['enable_ekf'] = enable_ekf
    context.launch_configurations['ekf_frequency'] = '30.0'
    context.launch_configurations['motion_confidence_threshold'] = (
        motion_confidence_threshold
    )
    actions = module.generate_launch_description().entities
    rf2o = next(
        action for action in actions
        if isinstance(action, Node)
        and action.node_package == 'rf2o_laser_odometry'
    )
    parameters = {}
    for key_parts, value in rf2o._Node__parameters[0].items():
        name = ''.join(part.perform(context) for part in key_parts)
        if isinstance(value, ParameterValue):
            parameters[name] = value.evaluate(context)
        elif isinstance(value, tuple):
            parameters[name] = yaml.safe_load(
                ''.join(part.perform(context) for part in value)
            )
        else:
            parameters[name] = value
    ekf = next(
        action for action in actions
        if isinstance(action, Node)
        and action.node_package == 'robot_localization'
    )
    return context, actions, parameters, ekf


def _resolved_ekf_overrides(context, ekf_node):
    overrides = next(
        parameters for parameters in ekf_node._Node__parameters
        if isinstance(parameters, dict)
    )
    return {
        ''.join(part.perform(context) for part in key_parts):
            value.evaluate(context) if isinstance(value, ParameterValue) else value
        for key_parts, value in overrides.items()
    }


def _valid_calibration_report():
    return {
        'frame_ids': ['camera_accel_gyro_optical_frame'],
        'sample_count': 3000,
        'nominal_rate_hz': 100.0,
        'header_rate_hz': 99.5,
        'header_stamp_zero_count': 0,
        'duplicate_or_backward_timestamp_count': 0,
        'non_finite_gyroscope_sample_count': 0,
        'nominal_header_period_sec': 0.01005,
        'header_gap_threshold_sec': 0.015075,
        'header_gap_over_1_5_nominal_period_count': 0,
        'header_interval_min_sec': 0.0100,
        'header_interval_max_sec': 0.0101,
        'stationary_gyroscope_rad_s': {
            'x': {'mean': 0.01, 'sample_variance': 0.001},
            'y': {'mean': -0.02, 'sample_variance': 0.002},
            'z': {'mean': 0.03, 'sample_variance': 0.003},
        },
        'stationary_gyroscope_covariance_sample_count': 3000,
        'stationary_gyroscope_covariance_rad2_s2': [
            [0.001, 0.0001, -0.00005],
            [0.0001, 0.002, 0.0002],
            [-0.00005, 0.0002, 0.003],
        ],
    }


def test_baseline_and_fusion_select_exclusive_odom_tf_owners():
    launch = (ROOT / 'launch/pengro_slam.launch.py').read_text()
    assert 'odometry/filtered' in launch
    rf2o_configuration = launch.split('rf2o_node = Node(', 1)[1].split(
        'slam_launch =',
        1,
    )[0]
    assert "'odom_topic': '/odom'" in rf2o_configuration
    assert "'publish_tf': ParameterValue(" in rf2o_configuration
    assert not any(
        isinstance(action, Node)
        and action.node_package == 'pengro_slam'
        and action.node_executable == 'odom_compat_relay'
        for action in _launch_module().generate_launch_description().entities
    )
    assert 'ekf_inputs_validated' in launch
    assert 'tf_geometry_validated' in launch
    assert 'require_gemini_imu' in launch


def test_launch_routes_baseline_and_fusion_profiles_without_changing_default():
    baseline_context, baseline_actions, baseline, ekf_node = (
        _resolved_launch_nodes('baseline')
    )
    assert baseline['laser_scan_topic'] == '/scan'
    assert baseline['odom_topic'] == '/odom'
    assert baseline['publish_tf'] is True
    assert baseline['motion_confidence_threshold'] == pytest.approx(2000.0)
    assert not ekf_node.condition.evaluate(baseline_context)

    shadow_context, shadow_actions, shadow, ekf_node = (
        _resolved_launch_nodes('shadow')
    )
    assert shadow['publish_tf'] is True
    assert ekf_node.condition.evaluate(shadow_context)
    shadow_ekf = _resolved_ekf_overrides(shadow_context, ekf_node)
    assert shadow_ekf['publish_tf'] is False
    assert shadow_ekf['frequency'] == pytest.approx(30.0)

    normalized_context, _, normalized_rf2o, normalized_ekf_node = (
        _resolved_launch_nodes(' SHADOW ')
    )
    assert normalized_rf2o['publish_tf'] is True
    assert normalized_ekf_node.condition.evaluate(normalized_context)

    fusion_context, fusion_actions, fusion, ekf_node = (
        _resolved_launch_nodes('fusion')
    )
    assert fusion['laser_scan_topic'] == '/scan'
    assert fusion['odom_topic'] == '/odom'
    assert fusion['publish_tf'] is False
    assert fusion['motion_confidence_threshold'] == pytest.approx(2000.0)
    assert ekf_node.condition.evaluate(fusion_context)
    fusion_ekf = _resolved_ekf_overrides(fusion_context, ekf_node)
    assert fusion_ekf['publish_tf'] is True

    description = _launch_module().generate_launch_description()
    profile_argument = next(
        action for action in description.entities
        if isinstance(action, DeclareLaunchArgument)
        and action.name == 'mapping_profile'
    )
    default_value = ''.join(
        substitution.perform(LaunchContext())
        for substitution in profile_argument.default_value
    )
    assert default_value == 'baseline'
    ekf_parameters = yaml.safe_load(
        (ROOT / 'config/ekf.yaml').read_text()
    )['ekf_filter_node']['ros__parameters']
    assert ekf_parameters['publish_tf'] is False
    assert baseline_actions
    assert shadow_actions
    assert fusion_actions


def test_legacy_enable_ekf_argument_selects_guarded_fusion_profile():
    context, _, rf2o, ekf_node = _resolved_launch_nodes(
        'baseline',
        enable_ekf='true',
    )

    assert rf2o['publish_tf'] is False
    assert ekf_node.condition.evaluate(context)


def test_readiness_node_starts_after_slam_graph_discovery():
    actions = _launch_module().generate_launch_description().entities
    readiness_timer = next(
        action for action in actions
        if isinstance(action, TimerAction)
        and any(
            isinstance(child, Node)
            and child.node_package == 'pengro_slam'
            and child.node_executable == 'slam_readiness'
            for child in action.actions
        )
    )

    assert readiness_timer.period == pytest.approx(6.0)


def test_ekf_input_output_frames_and_slam_lidar_frames_are_consistent():
    _, _, baseline, _ = _resolved_launch_nodes('baseline')
    _, actions, _, ekf_node = _resolved_launch_nodes('fusion')
    assert baseline['odom_frame_id'] == 'odom'
    assert baseline['base_frame_id'] == 'base_link'

    ekf = yaml.safe_load((ROOT / 'config/ekf.yaml').read_text())[
        'ekf_filter_node'
    ]['ros__parameters']
    slam = yaml.safe_load(
        (ROOT / 'config/ydlidar_x2_online_async.yaml').read_text()
    )['slam_toolbox']['ros__parameters']
    assert ekf['odom_frame'] == 'odom'
    assert ekf['base_link_frame'] == 'base_link'
    assert ekf['world_frame'] == 'odom'
    assert ekf['odom0'] == '/odom'
    assert ekf['publish_tf'] is False
    assert ekf['odom0_config'][6] is True
    assert ekf['odom0_config'][11] is False
    assert ekf['imu0'] == '/camera/gyro/calibrated'
    assert ekf['imu0_config'][11] is True
    process_noise = ekf['process_noise_covariance']
    assert len(process_noise) == 15
    assert [index for index, value in enumerate(process_noise) if value > 0.0] == [
        6,
        11,
    ]
    assert slam['map_frame'] == 'map'
    assert slam['odom_frame'] == 'odom'
    assert slam['base_frame'] == 'base_link'
    assert slam['scan_topic'] == '/scan'

    remappings = {}
    for source_parts, target_parts in ekf_node._Node__remappings:
        source = ''.join(part.perform(LaunchContext()) for part in source_parts)
        target = ''.join(part.perform(LaunchContext()) for part in target_parts)
        remappings[source] = target
    assert remappings['odometry/filtered'] == '/odometry/filtered'

    lidar_params = (
        ROOT.parents[2]
        / 'ydlidar_ros2_ws/src/ydlidar_ros2_driver/params/X2.yaml'
    )
    assert yaml.safe_load(lidar_params.read_text())[
        'ydlidar_ros2_driver_node'
    ]['ros__parameters']['frame_id'] == 'laser_frame'


def test_compatibility_relay_forwards_filtered_odom_without_tf():
    relay = (ROOT / 'scripts/odom_compat_relay.py').read_text()
    assert "create_publisher(Odometry, '/odom', 10)" in relay
    assert "Odometry,\n            '/odometry/filtered'," in relay
    assert 'TransformBroadcaster' not in relay
    assert 'TFMessage' not in relay


def test_ekf_launch_requires_physical_geometry_acknowledgement():
    launch = (ROOT / 'launch/pengro_slam.launch.py').read_text()
    assert "'tf_geometry_validated'," in launch
    assert "default_value='false'" in launch
    assert 'base_link-to-IMU chain' in launch
    assert 'base_link-to-laser_frame' in launch
    assert 'defined scan-plane datum' in launch
    assert "'expected_imu_frame_id': LaunchConfiguration(" in launch


@pytest.mark.parametrize('profile', ['shadow', 'fusion'])
def test_launch_blocks_ekf_when_geometry_is_not_validated(profile):
    from launch import LaunchContext

    launch_path = ROOT / 'launch/pengro_slam.launch.py'
    spec = importlib.util.spec_from_file_location('pengro_slam_launch_guard', launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update({
        'enable_ekf': 'true',
        'mapping_profile': profile,
        'ekf_inputs_validated': 'true',
        'tf_geometry_validated': 'false',
        'require_gemini_imu': 'true',
        'gemini_imu_validated': 'true',
    })

    with pytest.raises(RuntimeError, match='Live sensor TF geometry'):
        module._validate_ekf_configuration(context)


def test_ekf_frequency_is_validated_only_for_ekf_profiles():
    module = _launch_module()
    baseline_context = LaunchContext()
    baseline_context.launch_configurations.update({
        'mapping_profile': 'baseline',
        'enable_ekf': 'false',
        'ekf_frequency': 'not-used-by-baseline',
        'ekf_inputs_validated': 'false',
        'tf_geometry_validated': 'false',
        'require_gemini_imu': 'false',
        'gemini_imu_validated': 'false',
        'gyro_axis_validated': 'false',
    })
    assert module._validate_ekf_configuration(baseline_context) == []

    shadow_context = LaunchContext()
    shadow_context.launch_configurations.update({
        'mapping_profile': 'shadow',
        'enable_ekf': 'false',
        'ekf_frequency': '0',
    })
    with pytest.raises(RuntimeError, match='ekf_frequency'):
        module._validate_ekf_configuration(shadow_context)


def test_fusion_guard_rejects_pending_extrinsics_even_after_acknowledgement(
    tmp_path,
):
    module = _launch_module()
    document = yaml.safe_load(
        (ROOT / 'config/sensor_extrinsics_pending.yaml').read_text(encoding='utf-8')
    )
    camera_transform = document['transforms']['base_link_to_camera_link']
    camera_transform['status'] = 'pending_physical_measurement'
    camera_transform['translation_m'] = None
    camera_transform['rotation_xyzw'] = None
    extrinsics_path = tmp_path / 'pending-extrinsics.yaml'
    extrinsics_path.write_text(yaml.safe_dump(document), encoding='utf-8')
    context = LaunchContext()
    context.launch_configurations.update({
        'mapping_profile': 'fusion',
        'enable_ekf': 'false',
        'ekf_inputs_validated': 'true',
        'tf_geometry_validated': 'true',
        'require_gemini_imu': 'true',
        'gemini_imu_validated': 'true',
        'gyro_axis_validated': 'true',
        'sensor_extrinsics_file': str(extrinsics_path),
    })

    with pytest.raises(RuntimeError, match='measured base_link'):
        module._validate_ekf_configuration(context)


def test_launch_extrinsics_validator_checks_direction_values_and_quaternion(tmp_path):
    module = _launch_module()
    document = {
        'schema_version': 1,
        'transform_convention': 'parent_from_child',
        'transforms': {
            'base_link_to_camera_link': {
                'parent_frame': 'base_link',
                'child_frame': 'camera_link',
                'status': 'measured',
                'translation_m': [0.1, 0.2, 0.3],
                'rotation_xyzw': [0.0, 0.0, 0.0, 1.0],
            },
            'base_link_to_laser_frame': {
                'parent_frame': 'base_link',
                'child_frame': 'laser_frame',
                'status': 'measured',
                'translation_m': [0.0, 0.0, 0.02],
                'rotation_xyzw': [0.0, 0.0, 0.0, 1.0],
            },
        },
    }
    config = tmp_path / 'measured-extrinsics.yaml'
    config.write_text(yaml.safe_dump(document), encoding='utf-8')
    assert module._valid_sensor_extrinsics(config)

    document['transforms']['base_link_to_camera_link']['rotation_xyzw'] = [
        0.0, 0.0, 0.0, 2.0,
    ]
    config.write_text(yaml.safe_dump(document), encoding='utf-8')
    assert not module._valid_sensor_extrinsics(config)


def test_launch_accepts_laser_identity_defined_by_base_link_datum(tmp_path):
    module = _launch_module()
    document = {
        'schema_version': 1,
        'transform_convention': 'parent_from_child',
        'transforms': {
            'base_link_to_camera_link': {
                'parent_frame': 'base_link',
                'child_frame': 'camera_link',
                'status': 'measured',
                'translation_m': [0.1, 0.2, 0.3],
                'rotation_xyzw': [0.0, 0.0, 0.0, 1.0],
            },
            'base_link_to_laser_frame': {
                'parent_frame': 'base_link',
                'child_frame': 'laser_frame',
                'status': 'defined_by_base_link_datum',
                'translation_m': [0.0, 0.0, 0.0],
                'rotation_xyzw': [0.0, 0.0, 0.0, 1.0],
            },
        },
    }
    config = tmp_path / 'measured-extrinsics.yaml'
    config.write_text(yaml.safe_dump(document), encoding='utf-8')
    assert module._valid_sensor_extrinsics(config)

    document['transforms']['base_link_to_laser_frame']['translation_m'] = [
        0.0, 0.0, 0.054,
    ]
    config.write_text(yaml.safe_dump(document), encoding='utf-8')
    assert not module._valid_sensor_extrinsics(config)


def test_fusion_requires_a_separate_gyro_axis_validation_ack(tmp_path):
    module = _launch_module()
    extrinsics = tmp_path / 'measured-extrinsics.yaml'
    extrinsics.write_text(yaml.safe_dump({
        'schema_version': 1,
        'transform_convention': 'parent_from_child',
        'transforms': {
            'base_link_to_camera_link': {
                'parent_frame': 'base_link',
                'child_frame': 'camera_link',
                'status': 'measured',
                'translation_m': [0.1, 0.2, 0.3],
                'rotation_xyzw': [0.0, 0.0, 0.0, 1.0],
            },
            'base_link_to_laser_frame': {
                'parent_frame': 'base_link',
                'child_frame': 'laser_frame',
                'status': 'measured',
                'translation_m': [0.0, 0.0, 0.02],
                'rotation_xyzw': [0.0, 0.0, 0.0, 1.0],
            },
        },
    }), encoding='utf-8')
    context = LaunchContext()
    context.launch_configurations.update({
        'mapping_profile': 'fusion',
        'enable_ekf': 'false',
        'ekf_inputs_validated': 'true',
        'tf_geometry_validated': 'true',
        'sensor_extrinsics_file': str(extrinsics),
        'require_gemini_imu': 'true',
        'gemini_imu_validated': 'true',
        'gyro_axis_validated': 'false',
    })

    with pytest.raises(RuntimeError, match='gyro-axis/sign validation'):
        module._validate_ekf_configuration(context)


def test_active_fusion_requires_explicit_approval_after_calibration_gates(tmp_path):
    module = _launch_module()
    extrinsics_path = tmp_path / 'measured-extrinsics.yaml'
    extrinsics_path.write_text(yaml.safe_dump({
        'schema_version': 1,
        'transform_convention': 'parent_from_child',
        'transforms': {
            'base_link_to_camera_link': {
                'parent_frame': 'base_link',
                'child_frame': 'camera_link',
                'status': 'measured',
                'translation_m': [0.1, 0.2, 0.3],
                'rotation_xyzw': [0.0, 0.0, 0.0, 1.0],
            },
            'base_link_to_laser_frame': {
                'parent_frame': 'base_link',
                'child_frame': 'laser_frame',
                'status': 'measured',
                'translation_m': [0.0, 0.0, 0.02],
                'rotation_xyzw': [0.0, 0.0, 0.0, 1.0],
            },
        },
    }), encoding='utf-8')
    calibration_path = tmp_path / 'measured-imu.json'
    calibration_path.write_text(
        json.dumps(_valid_calibration_report()),
        encoding='utf-8',
    )
    context = LaunchContext()
    context.launch_configurations.update({
        'mapping_profile': 'fusion',
        'enable_ekf': 'false',
        'ekf_inputs_validated': 'true',
        'tf_geometry_validated': 'true',
        'require_gemini_imu': 'true',
        'gemini_imu_validated': 'true',
        'gyro_axis_validated': 'true',
        'expected_imu_frame_id': 'camera_accel_gyro_optical_frame',
        'imu_calibration_file': str(calibration_path),
        'sensor_extrinsics_file': str(extrinsics_path),
        'fusion_activation_approved': 'false',
    })

    with pytest.raises(RuntimeError, match='explicit approval'):
        module._validate_ekf_configuration(context)

    context.launch_configurations['fusion_activation_approved'] = 'true'
    assert module._validate_ekf_configuration(context) == []


def test_launch_has_orbbec_gemini_imu_settings():
    module = _launch_module()
    launch = (ROOT / 'launch/pengro_slam.launch.py').read_text()
    assert 'gemini2.launch.py' in launch
    assert "'enable_accel': 'true'" in launch
    assert "'enable_gyro': 'true'" in launch
    assert "'accel_rate': '100hz'" in launch
    assert "'gyro_rate': '100hz'" in launch
    assert "default_value='/camera/gyro/sample'" in launch
    assert "default_value='/camera/gyro_accel/sample'" not in launch
    include = next(
        action for action in module.generate_launch_description().entities
        if isinstance(action, IncludeLaunchDescription)
    )
    arguments = dict(include.launch_arguments)
    for profile, expected in (
        ('baseline', 'true'),
        ('shadow', 'false'),
        ('fusion', 'false'),
    ):
        context = LaunchContext()
        context.launch_configurations.update({
            'mapping_profile': profile,
            'enable_ekf': 'false',
        })
        assert arguments['enable_sync_output_accel_gyro'].perform(context) == expected


def test_ekf_only_fuses_rf2o_forward_velocity_and_conditioned_gyro_yaw_rate():
    params = yaml.safe_load(
        (ROOT / 'config/ekf.yaml').read_text()
    )['ekf_filter_node']['ros__parameters']
    assert params['imu0'] == '/camera/gyro/calibrated'
    assert params['imu0_remove_gravitational_acceleration'] is False
    assert params['odom0'] == '/odom'
    assert params['publish_tf'] is False
    assert params['frequency'] == pytest.approx(30.0)
    assert [index for index, value in enumerate(params['odom0_config']) if value] == [6]
    assert [index for index, value in enumerate(params['imu0_config']) if value] == [11]


def test_readiness_checks_real_topics_tf_and_gemini_validation():
    readiness = (ROOT / 'scripts/slam_readiness.py').read_text()
    for required in (
        "'/scan'",
        "'/odom'",
        "'/odometry/filtered'",
        'self.imu_frame_id',
        'self.imu_frame_mismatch',
        'self.imu_angular_velocity_valid',
        'imu_duplicate_or_backward',
        'tf_geometry_validated',
        'expected_imu_frame_id',
        '_publisher_names',
        "_subscriber_names('/scan')",
        "'ekf_filter_node'",
        "'slam_toolbox'",
    ):
        assert required in readiness


def test_imu_fusion_is_explicitly_blocked_without_measured_configuration():
    launch = (ROOT / 'launch/pengro_slam.launch.py').read_text()
    assert 'imu_calibration_file' in launch
    assert 'stationary_gyroscope_covariance_rad2_s2' in launch
    assert 'header_gap_threshold_sec' in launch
    assert 'sensor_extrinsics_file' in launch
    assert 'gyro_axis_validated' in launch


def test_conditioner_requires_measured_frame_bias_and_positive_variance():
    conditioner = (ROOT / 'scripts/imu_conditioner.py').read_text()
    assert 'expected_frame' in conditioner
    assert 'gyro_bias' in conditioner
    assert 'stationary_gyroscope_covariance_rad2_s2' in conditioner
    assert 'load_gyro_to_base_rotation' in conditioner
    assert 'receipt_stamp_nanoseconds' in conditioner
    assert 'raw_header_regressions=' in conditioner
    assert 'Raw messages remain unchanged' in conditioner


def test_calibration_statistics_report_sample_variance():
    script_path = ROOT / 'scripts/imu_calibration.py'
    spec = importlib.util.spec_from_file_location('imu_calibration', script_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    stats = module._sample_statistics([1.0, 2.0, 3.0])
    assert stats == {
        'mean': 2.0,
        'sample_variance': 1.0,
        'valid_sample_count': 3,
        'non_finite_sample_count': 0,
    }


def test_calibration_reports_measured_full_sample_covariance():
    script_path = ROOT / 'scripts/imu_calibration.py'
    spec = importlib.util.spec_from_file_location('imu_calibration_covariance', script_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    samples = [
        (1.0, 2.0, 1.0),
        (2.0, 1.0, 3.0),
        (3.0, 4.0, 0.0),
        (4.0, 3.0, 2.0),
        (5.0, 0.0, 4.0),
    ]

    covariance = module._sample_covariance_matrix(samples)

    np.testing.assert_allclose(covariance, np.cov(samples, rowvar=False, ddof=1))
    assert module._sample_covariance_matrix(
        [(1.0, 2.0, 3.0), (float('nan'), 4.0, 5.0)]
    ) is None


def test_calibration_report_includes_header_rate_gap_and_covariance_diagnostics():
    script_path = ROOT / 'scripts/imu_calibration.py'
    spec = importlib.util.spec_from_file_location('imu_calibration_report', script_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]
    samples = []
    for index, gyro in enumerate(((0.1, 0.0, 0.2), (0.2, 0.1, 0.1), (0.3, 0.2, 0.4))):
        samples.append({
            'stamp_nanoseconds': 1_000_000_000 + index * 10_000_000,
            'arrival': index * 0.01,
            'frame_id': 'camera_accel_gyro_optical_frame',
            'accel_x': 0.0,
            'accel_y': 0.0,
            'accel_z': 9.81,
            'gyro_x': gyro[0],
            'gyro_y': gyro[1],
            'gyro_z': gyro[2],
            'orientation_covariance': [-1.0] + [0.0] * 8,
            'angular_velocity_covariance': covariance,
            'linear_acceleration_covariance': covariance,
        })
    recorder = SimpleNamespace(
        imu_topic='/camera/gyro_accel/sample',
        nominal_rate_hz=100.0,
        samples=samples,
    )

    report = module.ImuCalibrationRecorder._report(recorder)

    assert report['header_rate_hz'] == pytest.approx(100.0)
    assert report['arrival_rate_hz'] == pytest.approx(100.0)
    assert report['nominal_header_period_sec'] == pytest.approx(0.01)
    assert report['header_gap_threshold_sec'] == pytest.approx(0.015)
    assert report['header_gap_over_1_5_nominal_period_count'] == 0
    assert report['stationary_gyroscope_covariance_sample_count'] == 3
    assert np.asarray(
        report['stationary_gyroscope_covariance_rad2_s2']
    ).shape == (3, 3)


def test_timestamp_gap_diagnostics_has_no_gaps_at_about_100_hz():
    script_path = ROOT / 'scripts/imu_calibration.py'
    spec = importlib.util.spec_from_file_location('imu_calibration_gaps', script_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    start = 1_000_000_000
    stamps = [start + index * 10_050_000 for index in range(100)]

    result = module._timestamp_gap_diagnostics(stamps)

    assert result['nominal_header_period_sec'] == pytest.approx(0.01005)
    assert result['header_gap_threshold_sec'] == pytest.approx(0.015075)
    assert result['header_gap_over_1_5_nominal_period_count'] == 0


def test_timestamp_gap_diagnostics_counts_missing_interval_only():
    script_path = ROOT / 'scripts/imu_calibration.py'
    spec = importlib.util.spec_from_file_location('imu_calibration_missing_gap', script_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    start = 1_000_000_000
    stamps = [
        start + index * 10_000_000
        for index in range(100)
        if index != 50
    ]

    result = module._timestamp_gap_diagnostics(stamps)

    assert result['nominal_header_period_sec'] == pytest.approx(0.01)
    assert result['header_gap_threshold_sec'] == pytest.approx(0.015)
    assert result['header_gap_over_1_5_nominal_period_count'] == 1


def test_timestamp_gap_diagnostics_ignores_invalid_and_nonmonotonic_intervals():
    script_path = ROOT / 'scripts/imu_calibration.py'
    spec = importlib.util.spec_from_file_location('imu_calibration_invalid_gaps', script_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    stamps = [
        0,
        1_000_000_000,
        1_010_000_000,
        1_010_000_000,
        1_020_000_000,
        1_000_000_000,
        1_010_000_000,
    ]

    result = module._timestamp_gap_diagnostics(stamps)

    assert result['nominal_header_period_sec'] == pytest.approx(0.01)
    assert result['header_gap_over_1_5_nominal_period_count'] == 0


def test_calibration_json_serializes_numpy_scalars_and_arrays(tmp_path):
    script_path = ROOT / 'scripts/imu_calibration.py'
    spec = importlib.util.spec_from_file_location('imu_calibration_numpy', script_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    report_path = tmp_path / 'imu_report.json'
    report = {
        'orientation_available': np.bool_(True),
        'sample_count': np.int64(2),
        'statistics': np.array([np.float64(1.25), np.float64(2.5)]),
    }

    serialized = module._write_json_report(report_path, report)

    assert json.loads(serialized) == {
        'orientation_available': True,
        'sample_count': 2,
        'statistics': [1.25, 2.5],
    }
    assert json.loads(report_path.read_text(encoding='utf-8')) == json.loads(serialized)

    with pytest.raises(ValueError):
        module._write_json_report(
            tmp_path / 'invalid.json',
            {'invalid_number': np.float64(np.nan)},
        )


def test_calibration_help_prints_usage_without_starting_recorder(
    monkeypatch,
    capsys,
):
    script_path = ROOT / 'scripts/imu_calibration.py'
    spec = importlib.util.spec_from_file_location('imu_calibration_help', script_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(
        module.rclpy,
        'init',
        lambda **_kwargs: pytest.fail('Help must not initialize ROS.'),
    )

    assert module.main(['--help']) == 0
    assert 'usage: imu_calibration' in capsys.readouterr().out


def test_conditioner_loads_only_valid_measured_calibration(tmp_path):
    script_path = ROOT / 'scripts/imu_conditioner.py'
    spec = importlib.util.spec_from_file_location('imu_conditioner', script_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    report = _valid_calibration_report()
    report_path = tmp_path / 'measured.json'
    report_path.write_text(json.dumps(report), encoding='utf-8')
    assert module.load_gyro_calibration(report_path) == (
        'camera_accel_gyro_optical_frame',
        (0.01, -0.02, 0.03),
        (
            (0.001, 0.0001, -0.00005),
            (0.0001, 0.002, 0.0002),
            (-0.00005, 0.0002, 0.003),
        ),
    )

    report['header_gap_over_1_5_nominal_period_count'] = 1
    report_path.write_text(json.dumps(report), encoding='utf-8')
    try:
        module.load_gyro_calibration(report_path)
    except ValueError as error:
        assert 'conflicts' in str(error)
    else:
        raise AssertionError('Inconsistent timestamp diagnostics must be rejected.')


def test_fresh_stationary_capture_report_is_valid_for_fusion():
    module = _launch_module()
    report_path = (
        ROOT
        / 'calibration_reports/gemini2_stationary_gyro_20261128_verified.json'
    )
    report = json.loads(report_path.read_text(encoding='utf-8'))
    assert module._valid_calibration_report(
        report,
        'camera_gyro_optical_frame',
    )
    assert module._valid_sensor_extrinsics(
        ROOT / 'config/sensor_extrinsics_pending.yaml'
    )

    script_path = ROOT / 'scripts/imu_conditioner.py'
    spec = importlib.util.spec_from_file_location('measured_imu_conditioner', script_path)
    conditioner = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(conditioner)
    frame, bias, covariance = conditioner.load_gyro_calibration(
        report_path,
        'camera_gyro_optical_frame',
    )
    assert frame == 'camera_gyro_optical_frame'
    assert bias == pytest.approx(
        (-0.0024448772791239694, 0.000985990954426936, -0.003643063399869105)
    )
    assert covariance[1][1] == pytest.approx(4.489586062651344e-06)


def test_fusion_launch_accepts_the_confirmed_calibration_and_geometry():
    module = _launch_module()
    context = LaunchContext()
    context.launch_configurations.update({
        'mapping_profile': 'fusion',
        'enable_ekf': 'false',
        'ekf_inputs_validated': 'true',
        'tf_geometry_validated': 'true',
        'require_gemini_imu': 'true',
        'gemini_imu_validated': 'true',
        'gyro_axis_validated': 'true',
        'fusion_activation_approved': 'true',
        'expected_imu_frame_id': 'camera_gyro_optical_frame',
        'imu_calibration_file': str(
            ROOT
            / 'calibration_reports/gemini2_stationary_gyro_20261128_verified.json'
        ),
        'sensor_extrinsics_file': str(
            ROOT / 'config/sensor_extrinsics_pending.yaml'
        ),
    })

    assert module._validate_ekf_configuration(context) == []


def test_conditioner_rejects_non_positive_definite_gyro_covariance(tmp_path):
    script_path = ROOT / 'scripts/imu_conditioner.py'
    spec = importlib.util.spec_from_file_location('imu_conditioner_covariance', script_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    report = _valid_calibration_report()
    root_variances = np.sqrt([0.001, 0.002, 0.003])
    report['stationary_gyroscope_covariance_rad2_s2'] = [
        [
            float(root_variances[row] * root_variances[column])
            for column in range(3)
        ]
        for row in range(3)
    ]
    report_path = tmp_path / 'singular_covariance.json'
    report_path.write_text(json.dumps(report), encoding='utf-8')

    with pytest.raises(ValueError, match='positive definite'):
        module.load_gyro_calibration(report_path)


def test_conditioner_applies_measured_bias_and_full_covariance_without_mutation():
    script_path = ROOT / 'scripts/imu_conditioner.py'
    spec = importlib.util.spec_from_file_location('imu_conditioner_message', script_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    message = Imu()
    message.header.frame_id = 'camera_accel_gyro_optical_frame'
    message.header.stamp.sec = 12
    message.header.stamp.nanosec = 345
    message.angular_velocity.x = 0.11
    message.angular_velocity.y = -0.22
    message.angular_velocity.z = 0.33
    message.angular_velocity_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]
    message.linear_acceleration.x = 1.25
    message.orientation_covariance[0] = -1.0
    bias = (0.01, -0.02, 0.03)
    covariance = (
        (0.001, 0.0001, -0.00005),
        (0.0001, 0.002, 0.0002),
        (-0.00005, 0.0002, 0.003),
    )

    conditioned = module.condition_imu_message(
        message,
        'camera_accel_gyro_optical_frame',
        bias,
        covariance,
        ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
        90_000_000_123,
    )

    assert conditioned.header.stamp.sec == 90
    assert conditioned.header.stamp.nanosec == 123
    assert conditioned.angular_velocity.x == pytest.approx(0.10)
    assert conditioned.angular_velocity.y == pytest.approx(-0.20)
    assert conditioned.angular_velocity.z == pytest.approx(0.30)
    np.testing.assert_allclose(
        conditioned.angular_velocity_covariance,
        [value for row in covariance for value in row],
    )
    assert conditioned.header.frame_id == 'base_link'
    assert conditioned.linear_acceleration.x == 0.0
    assert conditioned.orientation_covariance[0] == -1.0
    assert conditioned.linear_acceleration_covariance[0] == -1.0
    assert message.angular_velocity.x == pytest.approx(0.11)
    assert message.angular_velocity_covariance[0] == pytest.approx(0.01)


@pytest.mark.parametrize(
    ('frame_id', 'stamp_sec', 'stamp_nanosec', 'gyro_x', 'error'),
    [
        ('wrong_frame', 1, 0, 0.1, 'does not match'),
        ('camera_accel_gyro_optical_frame', 1, 0, float('nan'), 'non-finite'),
    ],
)
def test_conditioner_rejects_wrong_frame_and_nonfinite_gyro(
    frame_id,
    stamp_sec,
    stamp_nanosec,
    gyro_x,
    error,
):
    script_path = ROOT / 'scripts/imu_conditioner.py'
    spec = importlib.util.spec_from_file_location('imu_conditioner_invalid', script_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    message = Imu()
    message.header.frame_id = frame_id
    message.header.stamp.sec = stamp_sec
    message.header.stamp.nanosec = stamp_nanosec
    message.angular_velocity.x = gyro_x

    with pytest.raises(ValueError, match=error):
        module.condition_imu_message(
            message,
            'camera_accel_gyro_optical_frame',
            (0.0, 0.0, 0.0),
            ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
            ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
            1_000_000_000,
        )


def test_ekf_configuration_fuses_only_validated_velocity_components():
    config = yaml.safe_load((ROOT / 'config/ekf.yaml').read_text())
    params = config['ekf_filter_node']['ros__parameters']
    assert params['publish_tf'] is False
    assert params['world_frame'] == 'odom'
    assert params['odom0'] == '/odom'
    assert params['imu0'] == '/camera/gyro/calibrated'
    assert [index for index, value in enumerate(params['odom0_config']) if value] == [6]
    assert [index for index, value in enumerate(params['imu0_config']) if value] == [11]
    assert params['imu0_remove_gravitational_acceleration'] is False


def test_current_phase8a_report_cannot_enable_ekf():
    module = _launch_module()
    report_path = (
        ROOT
        / 'calibration_reports/phase8a_gemini2_imu_calibration_20261127.json'
    )
    report = json.loads(
        report_path.read_text(encoding='utf-8')
    )

    assert not module._valid_calibration_report(
        report,
        'camera_accel_gyro_optical_frame',
    )
    assert module._ekf_configuration_errors(ROOT / 'config/ekf.yaml') == []
    context = LaunchContext()
    context.launch_configurations.update({
        'mapping_profile': 'shadow',
        'enable_ekf': 'false',
        'ekf_inputs_validated': 'false',
        'tf_geometry_validated': 'false',
        'require_gemini_imu': 'false',
        'gemini_imu_validated': 'false',
        'gyro_axis_validated': 'false',
        'expected_imu_frame_id': 'camera_accel_gyro_optical_frame',
        'imu_calibration_file': str(report_path),
        'sensor_extrinsics_file': str(ROOT / 'config/sensor_extrinsics_pending.yaml'),
    })
    with pytest.raises(RuntimeError) as error:
        module._validate_ekf_configuration(context)
    message = str(error.value)
    assert 'RF2O twist covariance/timing' in message
    assert 'Live sensor TF geometry' in message
    assert 'require_gemini_imu:=false' in message
    assert 'gyro-axis/sign validation is pending' in message
    assert module._valid_sensor_extrinsics(
        ROOT / 'config/sensor_extrinsics_pending.yaml'
    )
    assert 'timestamp monotonicity/gap' in message


def test_launch_calibration_validation_rejects_stale_gap_count():
    launch_path = ROOT / 'launch/pengro_slam.launch.py'
    spec = importlib.util.spec_from_file_location('pengro_slam_launch_validation', launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    report = _valid_calibration_report()

    assert module._valid_calibration_report(
        report,
        'camera_accel_gyro_optical_frame',
    )
    report['header_gap_over_1_5_nominal_period_count'] = 1
    assert not module._valid_calibration_report(
        report,
        'camera_accel_gyro_optical_frame',
    )
