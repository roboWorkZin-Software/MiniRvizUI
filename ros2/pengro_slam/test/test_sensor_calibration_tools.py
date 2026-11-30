import csv
import importlib.util
import json
from pathlib import Path

import pytest
import yaml


MODULE_PATH = (
    Path(__file__).resolve().parents[1] / 'scripts' / 'sensor_calibration_tools.py'
)
SPEC = importlib.util.spec_from_file_location('sensor_calibration_tools', MODULE_PATH)
TOOLS = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(TOOLS)


def test_timestamp_diagnostics_preserve_order_and_classify_regressions():
    original = [0, 100, 100, 300, 50]

    report = TOOLS.timestamp_diagnostics(original, expected_period_ns=100)

    assert report['raw_timestamps_ns'] == original
    assert report['duplicate_intervals'] == 1
    assert report['backward_intervals'] == 1
    assert report['gaps_above_threshold'] == 1
    assert report['gap_threshold_ns'] == 150


def test_driver_timestamp_csv_keeps_independent_clock_columns(tmp_path):
    path = tmp_path / 'driver_imu.csv'
    columns = list(TOOLS.IMU_TIMESTAMP_FIELDS)
    values = {
        f'{stream}_{source}_ts_sec': '1.000001'
        for stream in ('accel', 'gyro')
        for source in TOOLS.TIMESTAMP_SOURCES
    }
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerow(values)

    report = TOOLS._read_driver_timestamp_csv(path, expected_period_ns=10_000_000)

    assert report['row_count'] == 1
    assert report['fields']['gyro_device_ts_sec']['raw_timestamps_ns'] == [1_000_001_000]
    assert report['fields']['gyro_device_ts_sec']['raw_timestamp_text_seconds'] == [
        '1.000001'
    ]
    assert report['fields']['accel_arrival_system_ts_sec']['raw_timestamps_ns'] == [
        1_000_001_000
    ]


def test_driver_timestamp_csv_accepts_standalone_gyro_log(tmp_path):
    path = tmp_path / 'driver_gyro.csv'
    columns = list(TOOLS.STREAM_TIMESTAMP_FIELDS['gyro'])
    values = {column: '2.000002' for column in columns}
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerow(values)

    report = TOOLS._read_driver_timestamp_csv(path, expected_period_ns=None)

    assert report['available_streams'] == ['gyro']
    assert report['fields']['gyro_system_ts_sec']['raw_timestamp_text_seconds'] == [
        '2.000002'
    ]


def test_timestamp_report_preserves_stamps_without_assuming_row_alignment(tmp_path):
    capture = tmp_path / 'gyro.csv'
    driver = tmp_path / 'driver_imu.csv'
    fields = list(TOOLS.IMU_TIMESTAMP_FIELDS)
    with driver.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for timestamp in ('1.000000', '1.010000'):
            writer.writerow({field: timestamp for field in fields})
    with capture.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=TOOLS.CAPTURE_FIELDS)
        writer.writeheader()
        for index, nanosec in enumerate((0, 10_000_000)):
            writer.writerow(
                {
                    'sample_index': index,
                    'header_sec': 1,
                    'header_nanosec': nanosec,
                    'frame_id': 'camera_accel_gyro_optical_frame',
                    'callback_system_ns': 10_000_000_000 + index * 10_000_000,
                    'callback_monotonic_ns': 20_000_000_000 + index * 10_000_000,
                    'gyro_x_rad_s': 0.1,
                    'gyro_y_rad_s': 0.2,
                    'gyro_z_rad_s': 0.3,
                }
            )
    capture.with_suffix('.meta.json').write_text(
        json.dumps(
            {
                'run_id': 'test-run',
                'configuration': {
                    'time_domain': 'device',
                    'timestamp_stream': 'accel',
                    'timestamp_clock_type': 'realtime',
                    'enable_sync_host_time': False,
                    'nominal_rate_hz': 100.0,
                },
                'driver_timestamp_csv': str(driver),
            }
        ),
        encoding='utf-8',
    )

    report = TOOLS._capture_timestamp_report(capture, nominal_rate_hz=100.0)

    assert report['header_raw_sec_nanosec'] == [
        {'sec': '1', 'nanosec': '0'},
        {'sec': '1', 'nanosec': '10000000'},
    ]
    assert report['selected_domain_header_comparison']['status'] == (
        'not_paired_no_shared_sample_identifier'
    )
    assert report['driver_timestamp_csv']['fields']['accel_device_ts_sec'][
        'raw_timestamp_text_seconds'
    ] == ['1.000000', '1.010000']


def test_measured_extrinsics_and_optical_frame_references_validate():
    config_path = MODULE_PATH.parents[1] / 'config' / 'sensor_extrinsics_pending.yaml'
    with config_path.open(encoding='utf-8') as stream:
        document = yaml.safe_load(stream)

    result = TOOLS.validate_extrinsics_document(document)

    assert result['calibration_ready']
    camera_transform = result['transforms']['base_link_to_camera_link']
    assert camera_transform['status'] == 'measured'
    assert camera_transform['translation_m'] == [0.0, 0.0, -0.015]
    assert camera_transform['rotation_xyzw'] == [0.0, 0.0, 0.0, 1.0]
    quaternion = document['reference_transforms']['camera_link_from_imu_optical'][
        'rotation_xyzw'
    ]
    assert TOOLS.rotate_vector_xyzw(quaternion, [1.0, 0.0, 0.0]) == pytest.approx(
        [0.0, -1.0, 0.0]
    )
    assert TOOLS.rotate_vector_xyzw(quaternion, [0.0, 1.0, 0.0]) == pytest.approx(
        [0.0, 0.0, -1.0]
    )
    assert TOOLS.rotate_vector_xyzw(quaternion, [0.0, 0.0, 1.0]) == pytest.approx(
        [1.0, 0.0, 0.0]
    )
    laser_transform = result['transforms']['base_link_to_laser_frame']
    assert laser_transform['status'] == 'defined_by_base_link_datum'
    assert laser_transform['translation_m'] == [0.0, 0.0, 0.0]
    assert laser_transform['rotation_xyzw'] == [0.0, 0.0, 0.0, 1.0]
    gyro_transform = result['reference_transforms'][
        'camera_link_from_standalone_gyro_optical'
    ]
    assert gyro_transform['status'] == 'validated_from_live_driver_tf'
    assert gyro_transform['child_frame'] == 'camera_gyro_optical_frame'
    assert gyro_transform['translation_m'] == [0.0, 0.0, 0.0]
    assert gyro_transform['rotation_xyzw'] == [-0.5, 0.5, -0.5, 0.5]
    assert gyro_transform['quaternion_norm'] == pytest.approx(1.0)


def test_base_link_datum_transform_is_only_valid_for_identity_laser_transform():
    entry = {
        'parent_frame': 'base_link',
        'child_frame': 'laser_frame',
        'status': 'defined_by_base_link_datum',
        'translation_m': [0.0, 0.0, 0.0],
        'rotation_xyzw': [0.0, 0.0, 0.0, 1.0],
    }

    assert TOOLS.validate_transform_entry(
        entry, 'base_link', 'laser_frame', allow_pending=True
    )['status'] == 'defined_by_base_link_datum'

    entry['translation_m'] = [0.0, 0.0, 0.054]
    with pytest.raises(ValueError, match='must be identity'):
        TOOLS.validate_transform_entry(
            entry, 'base_link', 'laser_frame', allow_pending=True
        )

    entry['child_frame'] = 'camera_link'
    entry['translation_m'] = [0.0, 0.0, 0.0]
    with pytest.raises(ValueError, match='only valid'):
        TOOLS.validate_transform_entry(
            entry, 'base_link', 'camera_link', allow_pending=True
        )


def test_transform_validation_rejects_bad_quaternion_and_reverse_direction():
    entry = {
        'parent_frame': 'base_link',
        'child_frame': 'camera_link',
        'status': 'measured',
        'translation_m': [0.0, 0.0, 0.0],
        'rotation_xyzw': [0.0, 0.0, 0.0, 2.0],
    }

    with pytest.raises(ValueError, match='normalized'):
        TOOLS.validate_transform_entry(
            entry, 'base_link', 'camera_link', allow_pending=True
        )

    entry['rotation_xyzw'] = [0.0, 0.0, 0.0, 1.0]
    entry['parent_frame'], entry['child_frame'] = 'camera_link', 'base_link'
    with pytest.raises(ValueError, match='direction'):
        TOOLS.validate_transform_entry(
            entry, 'base_link', 'camera_link', allow_pending=True
        )


def test_transform_validation_rejects_non_finite_translation():
    entry = {
        'parent_frame': 'base_link',
        'child_frame': 'camera_link',
        'status': 'measured',
        'translation_m': [float('nan'), 0.0, 0.0],
        'rotation_xyzw': [0.0, 0.0, 0.0, 1.0],
    }

    with pytest.raises(ValueError, match='finite'):
        TOOLS.validate_transform_entry(
            entry, 'base_link', 'camera_link', allow_pending=True
        )


def test_gyro_rotation_integration_and_known_axis_sign():
    rows = [
        {
            'header_timestamp_ns': timestamp,
            'callback_monotonic_ns_value': timestamp,
            'gyro_rad_s': [0.0, 0.0, 1.0],
        }
        for timestamp in (0, 1_000_000_000, 2_000_000_000)
    ]

    result = TOOLS.analyze_rotation_samples(
        rows,
        bias_rad_s=[0.0, 0.0, 0.0],
        reference_vector=[0.0, 0.0, 1.0],
        reference_angle_deg=2.0 * 180.0 / 3.141592653589793,
        tolerance_deg=0.01,
    )

    assert result['integrated_rotation_vector_rad'] == pytest.approx([0.0, 0.0, 2.0])
    assert result['physical_reference_comparison']['status'] == (
        'agreement_within_operator_tolerance'
    )


def test_gyro_integration_blocks_non_monotonic_header_without_rewriting():
    rows = [
        {
            'header_timestamp_ns': timestamp,
            'callback_monotonic_ns_value': index * 1_000_000_000,
            'gyro_rad_s': [0.0, 0.0, 1.0],
        }
        for index, timestamp in enumerate((0, 1_000_000_000, 500_000_000))
    ]

    result = TOOLS.analyze_rotation_samples(rows, integration_clock='header')

    assert result['integration_status'].startswith('blocked')
    assert result['integrated_rotation_vector_rad'] is None
    assert result['timestamp_diagnostics']['raw_timestamps_ns'] == [
        0,
        1_000_000_000,
        500_000_000,
    ]
