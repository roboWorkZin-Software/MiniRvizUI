"""Focused tests for offline IMU bag calibration helpers."""

import importlib.util
import json
from pathlib import Path

import numpy as np

import pytest


SCRIPT_PATH = (
    Path(__file__).resolve().parents[1] / 'scripts/imu_calibration.py'
)
SPEC = importlib.util.spec_from_file_location(
    'imu_calibration_offline_test',
    SCRIPT_PATH,
)
CALIBRATION = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(CALIBRATION)


def test_offline_timestamp_diagnostics_separate_duplicates_and_backwards():
    """Count duplicate and backward timestamps separately."""
    start = 1_000_000_000
    stamps = [
        start,
        start + 10_000_000,
        start + 10_000_000,
        start,
        start + 10_000_000,
        start + 40_000_000,
    ]

    result = CALIBRATION._timestamp_sequence_diagnostics(stamps)

    assert result['duplicate_timestamp_count'] == 1
    assert result['backward_timestamp_count'] == 1
    assert result['zero_timestamp_count'] == 0
    assert not result['strictly_monotonic_nonzero']
    assert result['nominal_period_sec'] == pytest.approx(0.01)
    assert result['gap_over_1_5_median_count'] == 1


def test_gyro_mean_uncertainty_uses_full_measured_sample_covariance():
    """Derive covariance and IID mean uncertainty from the gyro samples."""
    samples = [(1.0, 2.0, 0.0), (3.0, 4.0, 0.0), (5.0, 6.0, 0.0)]
    statistics = CALIBRATION._vector_statistics(samples)

    result = CALIBRATION._gyro_mean_uncertainty(samples, statistics)

    assert result['temporal_correlation_adjusted'] is False
    assert result['axes']['x']['standard_error_iid_rad_s'] == pytest.approx(
        np.sqrt(4.0 / 3.0)
    )
    expected_interval = [
        3.0 - 1.96 * np.sqrt(4.0 / 3.0),
        3.0 + 1.96 * np.sqrt(4.0 / 3.0),
    ]
    assert result['axes']['x'][
        'normal_95_percent_interval_iid_rad_s'
    ] == pytest.approx(expected_interval)
    assert CALIBRATION._sample_covariance_matrix(samples) == [
        [4.0, 4.0, 0.0],
        [4.0, 4.0, 0.0],
        [0.0, 0.0, 0.0],
    ]


def test_static_transform_composition_maps_imu_optical_to_camera_link():
    """Compose the recorded optical-frame rotation into camera_link."""
    transforms = [{
        'parent_frame': 'camera_link',
        'child_frame': 'camera_accel_gyro_optical_frame',
        'translation_xyz_m': [0.0, 0.0, 0.0],
        'rotation_xyzw': [-0.5, 0.5, -0.5, 0.5],
    }]

    result = CALIBRATION._compose_static_transform(
        transforms,
        'camera_accel_gyro_optical_frame',
        'camera_link',
    )

    assert result['path_frames'] == [
        'camera_accel_gyro_optical_frame',
        'camera_link',
    ]
    np.testing.assert_allclose(
        result['rotation_matrix_target_from_source'],
        [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]],
        atol=1e-12,
    )
    missing = CALIBRATION._compose_static_transform(
        transforms,
        'camera_link',
        'base_link',
    )
    assert missing['status'] == 'missing_transform_path'


def test_offline_report_writer_refuses_to_overwrite_existing_output(tmp_path):
    """Exclusive report creation leaves prior output unchanged."""
    output = tmp_path / 'new-calibration.json'
    original = {'gyro_bias': [0.1, 0.2, 0.3]}

    CALIBRATION._write_json_report_exclusive(output, original)

    with pytest.raises(FileExistsError):
        CALIBRATION._write_json_report_exclusive(
            output,
            {'gyro_bias': [9.0, 9.0, 9.0]},
        )
    assert json.loads(output.read_text(encoding='utf-8')) == original
