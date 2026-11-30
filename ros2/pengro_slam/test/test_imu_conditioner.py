import copy
import importlib.util
from pathlib import Path

import pytest
import numpy as np
from sensor_msgs.msg import Imu


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    'pengro_imu_conditioner',
    ROOT / 'scripts/imu_conditioner.py',
)
CONDITIONER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(CONDITIONER)


def test_loads_live_validated_gyro_rotation_into_base_link():
    rotation = CONDITIONER.load_gyro_to_base_rotation(
        ROOT / 'config/sensor_extrinsics_pending.yaml',
        'camera_gyro_optical_frame',
    )

    np.testing.assert_allclose(rotation, (
        (0.0, 0.0, 1.0),
        (-1.0, 0.0, 0.0),
        (0.0, -1.0, 0.0),
    ), atol=1e-12)


def test_conditions_gyro_bias_covariance_frame_and_receipt_stamp():
    message = Imu()
    message.header.frame_id = 'camera_gyro_optical_frame'
    message.header.stamp.sec = 0
    message.header.stamp.nanosec = 0
    message.angular_velocity.x = 1.0
    message.angular_velocity.y = 2.0
    message.angular_velocity.z = 3.0
    original = copy.deepcopy(message)
    rotation = (
        (0.0, 0.0, 1.0),
        (-1.0, 0.0, 0.0),
        (0.0, -1.0, 0.0),
    )
    covariance = (
        (1.0, 0.0, 0.0),
        (0.0, 4.0, 0.0),
        (0.0, 0.0, 9.0),
    )

    conditioned = CONDITIONER.condition_imu_message(
        message,
        'camera_gyro_optical_frame',
        (0.1, 0.2, 0.3),
        covariance,
        rotation,
        1_795_854_300_123_456_789,
    )

    assert message == original
    assert conditioned.header.frame_id == 'base_link'
    assert conditioned.header.stamp.sec == 1_795_854_300
    assert conditioned.header.stamp.nanosec == 123_456_789
    assert conditioned.angular_velocity.x == pytest.approx(2.7)
    assert conditioned.angular_velocity.y == pytest.approx(-0.9)
    assert conditioned.angular_velocity.z == pytest.approx(-1.8)
    assert conditioned.angular_velocity_covariance == pytest.approx([
        9.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 4.0,
    ])
    assert conditioned.orientation_covariance[0] == -1.0
    assert conditioned.linear_acceleration_covariance[0] == -1.0


def test_precomputed_covariance_preserves_output_and_raw_message():
    message = Imu()
    message.header.frame_id = 'camera_gyro_optical_frame'
    message.angular_velocity.x = 0.3
    message.angular_velocity.y = -0.2
    message.angular_velocity.z = 0.1
    original = copy.deepcopy(message)
    rotation = (
        (0.0, 0.0, 1.0),
        (-1.0, 0.0, 0.0),
        (0.0, -1.0, 0.0),
    )
    covariance = (
        (1.0, 0.1, 0.0),
        (0.1, 4.0, 0.2),
        (0.0, 0.2, 9.0),
    )
    rotated_covariance = CONDITIONER._rotate_covariance(rotation, covariance)

    calculated = CONDITIONER.condition_imu_message(
        message,
        'camera_gyro_optical_frame',
        (0.01, -0.02, 0.03),
        covariance,
        rotation,
        1_795_854_300_123_456_789,
    )
    precomputed = CONDITIONER.condition_imu_message(
        message,
        'camera_gyro_optical_frame',
        (0.01, -0.02, 0.03),
        covariance,
        rotation,
        1_795_854_300_123_456_789,
        target_frame_covariance=rotated_covariance,
    )

    assert calculated == precomputed
    assert message == original
