#!/usr/bin/env python3

import json
import math
import time
from collections import deque
from pathlib import Path
from statistics import median

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
import yaml


NANOSECONDS_PER_SECOND = 1_000_000_000
TARGET_FRAME_ID = 'base_link'


def _is_finite_number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(float(value))
    except OverflowError:
        return False


def _nonnegative_integer(value):
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


def _positive_number(value):
    return _is_finite_number(value) and value > 0.0


def _validate_covariance(matrix, statistics):
    if (
        not isinstance(matrix, list)
        or len(matrix) != 3
        or any(not isinstance(row, list) or len(row) != 3 for row in matrix)
        or any(not _is_finite_number(value) for row in matrix for value in row)
    ):
        raise ValueError(
            'Calibration must contain a finite measured 3x3 gyro covariance matrix.'
        )

    for row in range(3):
        for column in range(3):
            if not math.isclose(
                float(matrix[row][column]),
                float(matrix[column][row]),
                rel_tol=1e-6,
                abs_tol=1e-18,
            ):
                raise ValueError('Measured gyro covariance matrix must be symmetric.')
        if not math.isclose(
            float(matrix[row][row]),
            float(statistics[('x', 'y', 'z')[row]]['sample_variance']),
            rel_tol=1e-6,
            abs_tol=1e-18,
        ):
            raise ValueError(
                'Gyro covariance diagonal must match the measured sample variances.'
            )

    a = float(matrix[0][0])
    b = float(matrix[0][1])
    c = float(matrix[0][2])
    d = float(matrix[1][1])
    e = float(matrix[1][2])
    f = float(matrix[2][2])
    minor_2 = a * d - b * b
    determinant = a * (d * f - e * e) - b * (b * f - c * e) + c * (b * e - c * d)
    if a <= 0.0 or minor_2 <= 0.0 or determinant <= 0.0:
        raise ValueError('Measured gyro covariance matrix must be positive definite.')

    return tuple(
        tuple(float(value) for value in row)
        for row in matrix
    )


def _validated_quaternion(value, label):
    if (
        not isinstance(value, (list, tuple))
        or len(value) != 4
        or not all(_is_finite_number(component) for component in value)
    ):
        raise ValueError(f'{label} must be a finite xyzw quaternion.')
    quaternion = tuple(float(component) for component in value)
    norm = math.sqrt(sum(component * component for component in quaternion))
    if not math.isclose(norm, 1.0, rel_tol=0.0, abs_tol=1e-6):
        raise ValueError(f'{label} must be normalized.')
    return quaternion


def _quaternion_multiply(left, right):
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return (
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    )


def _rotation_matrix(quaternion):
    x, y, z, w = quaternion
    return (
        (
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - z * w),
            2.0 * (x * z + y * w),
        ),
        (
            2.0 * (x * y + z * w),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - x * w),
        ),
        (
            2.0 * (x * z - y * w),
            2.0 * (y * z + x * w),
            1.0 - 2.0 * (x * x + y * y),
        ),
    )


def load_gyro_to_base_rotation(extrinsics_path, expected_frame_id):
    with Path(extrinsics_path).expanduser().open(encoding='utf-8') as config_file:
        document = yaml.safe_load(config_file)
    if (
        not isinstance(document, dict)
        or document.get('schema_version') != 1
        or document.get('transform_convention') != 'parent_from_child'
    ):
        raise ValueError(
            'Sensor extrinsics must use schema_version 1 and parent_from_child.'
        )

    transforms = document.get('transforms')
    references = document.get('reference_transforms')
    base_camera = (
        transforms.get('base_link_to_camera_link')
        if isinstance(transforms, dict)
        else None
    )
    camera_gyro = (
        references.get('camera_link_from_standalone_gyro_optical')
        if isinstance(references, dict)
        else None
    )
    if (
        not isinstance(base_camera, dict)
        or base_camera.get('status') != 'measured'
        or base_camera.get('parent_frame') != TARGET_FRAME_ID
        or base_camera.get('child_frame') != 'camera_link'
        or not isinstance(camera_gyro, dict)
        or camera_gyro.get('status') != 'validated_from_live_driver_tf'
        or camera_gyro.get('parent_frame') != 'camera_link'
        or camera_gyro.get('child_frame') != expected_frame_id
    ):
        raise ValueError(
            'Measured base_link -> camera_link and validated camera_link -> '
            f'{expected_frame_id} rotations are required.'
        )

    base_camera_rotation = _validated_quaternion(
        base_camera.get('rotation_xyzw'),
        'base_link -> camera_link rotation',
    )
    camera_gyro_rotation = _validated_quaternion(
        camera_gyro.get('rotation_xyzw'),
        f'camera_link -> {expected_frame_id} rotation',
    )
    base_gyro_rotation = _quaternion_multiply(
        base_camera_rotation,
        camera_gyro_rotation,
    )
    return _rotation_matrix(base_gyro_rotation)


def _rotate_vector(rotation, vector):
    return tuple(
        sum(rotation[row][column] * vector[column] for column in range(3))
        for row in range(3)
    )


def _rotate_covariance(rotation, covariance):
    return tuple(
        tuple(
            sum(
                rotation[row][left] * covariance[left][right]
                * rotation[column][right]
                for left in range(3)
                for right in range(3)
            )
            for column in range(3)
        )
        for row in range(3)
    )


def _latency_summary_nanoseconds(samples):
    if not samples:
        return 'unavailable'
    ordered = sorted(samples)
    return (
        f'p50={median(ordered) / 1_000_000:.3f} ms, '
        f'p95={ordered[int(0.95 * (len(ordered) - 1))] / 1_000_000:.3f} ms'
    )


def load_gyro_calibration(path, expected_frame_id=None):
    with Path(path).expanduser().open(encoding='utf-8') as calibration_file:
        report = json.load(calibration_file)
    if not isinstance(report, dict):
        raise ValueError('Calibration report must contain a JSON object.')

    frames = report.get('frame_ids')
    if (
        not isinstance(frames, list)
        or len(frames) != 1
        or not isinstance(frames[0], str)
        or not frames[0]
    ):
        raise ValueError('Calibration must contain exactly one non-empty IMU frame_id.')
    if expected_frame_id and frames[0] != expected_frame_id:
        raise ValueError(
            f'Calibration frame {frames[0]!r} does not match expected '
            f'IMU frame {expected_frame_id!r}.'
        )

    sample_count = report.get('sample_count')
    if (
        not isinstance(sample_count, int)
        or isinstance(sample_count, bool)
        or sample_count < 2
    ):
        raise ValueError('Calibration must contain at least two stationary samples.')
    if report.get('header_stamp_zero_count') != 0:
        raise ValueError('Calibration contains zero or invalid header timestamps.')
    if report.get('duplicate_or_backward_timestamp_count') != 0:
        raise ValueError('Calibration timestamps are not strictly increasing.')
    if report.get('non_finite_gyroscope_sample_count') != 0:
        raise ValueError('Calibration contains non-finite gyroscope values.')

    for field in ('nominal_rate_hz', 'header_rate_hz'):
        if not _positive_number(report.get(field)):
            raise ValueError(f'Calibration must contain a positive finite {field}.')
    for field in (
        'nominal_header_period_sec',
        'header_gap_threshold_sec',
        'header_interval_min_sec',
        'header_interval_max_sec',
    ):
        if not _positive_number(report.get(field)):
            raise ValueError(f'Calibration must contain a positive finite {field}.')

    gap_count = report.get('header_gap_over_1_5_nominal_period_count')
    if not _nonnegative_integer(gap_count) or gap_count > sample_count - 1:
        raise ValueError('Calibration contains an invalid timestamp gap count.')
    expected_gap_threshold = 1.5 * report['nominal_header_period_sec']
    if not math.isclose(
        report['header_gap_threshold_sec'],
        expected_gap_threshold,
        rel_tol=1e-9,
        abs_tol=1e-12,
    ):
        raise ValueError('Calibration timestamp gap threshold is inconsistent.')
    if report['header_interval_min_sec'] > report['header_interval_max_sec']:
        raise ValueError('Calibration header interval bounds are inconsistent.')
    if not (
        report['header_interval_min_sec']
        <= report['nominal_header_period_sec']
        <= report['header_interval_max_sec']
    ):
        raise ValueError('Calibration nominal period is outside its interval bounds.')
    has_gap_interval = (
        report['header_interval_max_sec'] > report['header_gap_threshold_sec']
    )
    if has_gap_interval != (gap_count > 0):
        raise ValueError(
            'Calibration gap count conflicts with its header interval bounds.'
        )
    if (
        report['header_interval_min_sec'] > report['header_gap_threshold_sec']
        and gap_count != sample_count - 1
    ):
        raise ValueError('Calibration gap count conflicts with all intervals exceeding threshold.')

    statistics = report.get('stationary_gyroscope_rad_s')
    if not isinstance(statistics, dict):
        raise ValueError('Calibration is missing gyroscope statistics.')
    bias = []
    for axis in ('x', 'y', 'z'):
        values = statistics.get(axis, {})
        if not isinstance(values, dict):
            raise ValueError(f'Calibration is missing gyro axis {axis} statistics.')
        mean = values.get('mean')
        sample_variance = values.get('sample_variance')
        if not _is_finite_number(mean) or not _positive_number(sample_variance):
            raise ValueError(
                f'Calibration needs a finite {axis}-axis gyro mean and '
                'positive measured sample variance.'
            )
        bias.append(float(mean))

    if report.get('stationary_gyroscope_covariance_sample_count') != sample_count:
        raise ValueError(
            'Calibration gyro covariance must use every finite stationary sample.'
        )
    covariance = _validate_covariance(
        report.get('stationary_gyroscope_covariance_rad2_s2'),
        statistics,
    )
    return frames[0], tuple(bias), covariance


def condition_imu_message(
    message,
    expected_frame_id,
    gyro_bias,
    gyro_covariance,
    rotation,
    receipt_stamp_nanoseconds,
    target_frame_id=TARGET_FRAME_ID,
    target_frame_covariance=None,
):
    if message.header.frame_id != expected_frame_id:
        raise ValueError(
            f'frame {message.header.frame_id!r} does not match calibration '
            f'frame {expected_frame_id!r}'
        )
    if receipt_stamp_nanoseconds <= 0:
        raise ValueError('host receipt timestamp must be positive')

    raw_gyro = (
        message.angular_velocity.x,
        message.angular_velocity.y,
        message.angular_velocity.z,
    )
    if not all(math.isfinite(value) for value in raw_gyro):
        raise ValueError('non-finite angular velocity')

    corrected_sensor_gyro = tuple(
        raw_gyro[axis] - gyro_bias[axis]
        for axis in range(3)
    )
    base_gyro = _rotate_vector(rotation, corrected_sensor_gyro)
    base_covariance = (
        target_frame_covariance
        if target_frame_covariance is not None
        else _rotate_covariance(rotation, gyro_covariance)
    )
    calibrated = Imu()
    calibrated.header.frame_id = target_frame_id
    calibrated.header.stamp.sec, calibrated.header.stamp.nanosec = divmod(
        receipt_stamp_nanoseconds,
        NANOSECONDS_PER_SECOND,
    )
    calibrated.orientation.x = 0.0
    calibrated.orientation.y = 0.0
    calibrated.orientation.z = 0.0
    calibrated.orientation.w = 1.0
    calibrated.orientation_covariance = [-1.0] + [0.0] * 8
    calibrated.angular_velocity.x = base_gyro[0]
    calibrated.angular_velocity.y = base_gyro[1]
    calibrated.angular_velocity.z = base_gyro[2]
    calibrated.angular_velocity_covariance = [
        value for row in base_covariance for value in row
    ]
    calibrated.linear_acceleration.x = 0.0
    calibrated.linear_acceleration.y = 0.0
    calibrated.linear_acceleration.z = 0.0
    calibrated.linear_acceleration_covariance = [-1.0] + [0.0] * 8
    return calibrated


class ImuConditioner(Node):
    def __init__(self):
        super().__init__('gemini_imu_conditioner')
        self.declare_parameter('input_topic', '/camera/gyro/sample')
        self.declare_parameter('output_topic', '/camera/gyro/calibrated')
        self.declare_parameter('calibration_file', '')
        self.declare_parameter('sensor_extrinsics_file', '')
        self.declare_parameter('expected_frame_id', '')
        self.input_topic = str(self.get_parameter('input_topic').value)
        self.output_topic = str(self.get_parameter('output_topic').value)
        calibration_file = str(self.get_parameter('calibration_file').value)
        extrinsics_file = str(self.get_parameter('sensor_extrinsics_file').value)
        self.expected_frame_id = str(self.get_parameter('expected_frame_id').value)
        if not calibration_file:
            raise ValueError('calibration_file must point to a measured report JSON.')
        if not extrinsics_file:
            raise ValueError(
                'sensor_extrinsics_file must point to measured sensor transforms.'
            )
        if not self.expected_frame_id:
            raise ValueError('expected_frame_id must be non-empty.')
        if self.input_topic == self.output_topic:
            raise ValueError('input_topic and output_topic must be different.')
        (
            self.expected_frame,
            self.gyro_bias,
            self.gyro_covariance,
        ) = load_gyro_calibration(calibration_file, self.expected_frame_id)
        self.gyro_to_base_rotation = load_gyro_to_base_rotation(
            extrinsics_file,
            self.expected_frame,
        )
        self.gyro_covariance_in_base = _rotate_covariance(
            self.gyro_to_base_rotation,
            self.gyro_covariance,
        )
        self.last_raw_stamp_nanoseconds = None
        self.last_receipt_stamp_nanoseconds = None
        self._recent_stamps = deque(maxlen=256)
        self._recent_raw_intervals = deque(maxlen=256)
        self._recent_sensor_to_publish_latency = deque(maxlen=256)
        self._recent_callback_publish_latency = deque(maxlen=256)
        self._raw_timestamp_anomaly_count = 0
        self._invalid_raw_timestamp_count = 0
        self._host_clock_adjustment_count = 0
        self._accepted_count = 0
        self._rejected_count = 0
        self._rejection_counts = {}

        self.publisher = self.create_publisher(
            Imu,
            self.output_topic,
            qos_profile_sensor_data,
        )
        self.subscription = self.create_subscription(
            Imu,
            self.input_topic,
            self._on_imu,
            qos_profile_sensor_data,
        )
        self.create_timer(10.0, self._report_diagnostics)
        self.get_logger().info(
            f'Applying measured gyro bias from {calibration_file}, rotating '
            f'{self.expected_frame} angular velocity into {TARGET_FRAME_ID} '
            f'using {extrinsics_file}. Raw messages remain unchanged; conditioned '
            'stamps use the ROS system clock at callback receipt, the same clock '
            'domain used by RF2O.'
        )

    def _record_raw_timestamp(self, message):
        stamp = message.header.stamp
        if stamp.sec < 0 or not 0 <= stamp.nanosec < NANOSECONDS_PER_SECOND:
            self._invalid_raw_timestamp_count += 1
            return
        stamp_nanoseconds = stamp.sec * NANOSECONDS_PER_SECOND + stamp.nanosec
        if stamp_nanoseconds <= 0:
            self._invalid_raw_timestamp_count += 1
            return
        if self.last_raw_stamp_nanoseconds is not None:
            interval = stamp_nanoseconds - self.last_raw_stamp_nanoseconds
            if interval <= 0:
                self._raw_timestamp_anomaly_count += 1
            else:
                self._recent_raw_intervals.append(interval)
        self.last_raw_stamp_nanoseconds = stamp_nanoseconds

    def _on_imu(self, message):
        callback_started_nanoseconds = time.perf_counter_ns()
        self._record_raw_timestamp(message)
        receipt_stamp_nanoseconds = self.get_clock().now().nanoseconds
        if receipt_stamp_nanoseconds <= 0:
            self._rejected_count += 1
            self._rejection_counts['invalid host receipt timestamp'] = (
                self._rejection_counts.get('invalid host receipt timestamp', 0) + 1
            )
            self.get_logger().error(
                'Rejecting IMU sample: host ROS clock returned a non-positive '
                'receipt timestamp.'
            )
            return
        if (
            self.last_receipt_stamp_nanoseconds is not None
            and receipt_stamp_nanoseconds <= self.last_receipt_stamp_nanoseconds
        ):
            receipt_stamp_nanoseconds = self.last_receipt_stamp_nanoseconds + 1
            self._host_clock_adjustment_count += 1

        try:
            calibrated = condition_imu_message(
                message,
                self.expected_frame,
                self.gyro_bias,
                self.gyro_covariance,
                self.gyro_to_base_rotation,
                receipt_stamp_nanoseconds,
                target_frame_covariance=self.gyro_covariance_in_base,
            )
        except ValueError as error:
            reason = str(error)
            self._rejected_count += 1
            self._rejection_counts[reason] = (
                self._rejection_counts.get(reason, 0) + 1
            )
            self.get_logger().error(f'Rejecting IMU sample: {reason}.')
            return

        self.last_receipt_stamp_nanoseconds = receipt_stamp_nanoseconds
        self._recent_stamps.append(receipt_stamp_nanoseconds)
        self._accepted_count += 1
        self.publisher.publish(calibrated)
        callback_publish_nanoseconds = (
            time.perf_counter_ns() - callback_started_nanoseconds
        )
        self._recent_callback_publish_latency.append(
            callback_publish_nanoseconds
        )
        raw_stamp = message.header.stamp
        raw_stamp_nanoseconds = (
            raw_stamp.sec * NANOSECONDS_PER_SECOND + raw_stamp.nanosec
        )
        if raw_stamp_nanoseconds > 0:
            self._recent_sensor_to_publish_latency.append(
                receipt_stamp_nanoseconds
                - raw_stamp_nanoseconds
                + callback_publish_nanoseconds
            )

    def _report_diagnostics(self):
        stamps = tuple(self._recent_stamps)
        intervals = [
            current - previous
            for previous, current in zip(stamps, stamps[1:])
        ]
        if intervals:
            nominal_period = median(intervals)
            threshold = 1.5 * nominal_period
            header_rate = (
                (len(stamps) - 1) * NANOSECONDS_PER_SECOND
                / (stamps[-1] - stamps[0])
            )
            gap_count = sum(interval > threshold for interval in intervals)
            timing = (
                f'receipt_rate={header_rate:.3f} Hz, '
                f'median_period={nominal_period / NANOSECONDS_PER_SECOND:.6f} s, '
                f'gaps={gap_count} '
                f'(threshold={threshold / NANOSECONDS_PER_SECOND:.6f} s)'
            )
        else:
            timing = 'receipt timing unavailable (fewer than two accepted samples)'
        raw_gap_count = 0
        if self._recent_raw_intervals:
            raw_period = median(self._recent_raw_intervals)
            raw_gap_count = sum(
                interval > 1.5 * raw_period
                for interval in self._recent_raw_intervals
            )
        diagnostics = (
            f'IMU conditioner diagnostics: received={self._accepted_count + self._rejected_count}, '
            f'published={self._accepted_count}, rejected={self._rejected_count}, '
            f'raw_header_regressions={self._raw_timestamp_anomaly_count}, '
            f'raw_invalid_timestamps={self._invalid_raw_timestamp_count}, '
            f'raw_gaps={raw_gap_count}, '
            f'host_clock_adjustments={self._host_clock_adjustment_count}, '
            f'sensor_to_conditioned_publish_latency=('
            f'{_latency_summary_nanoseconds(self._recent_sensor_to_publish_latency)}), '
            f'callback_to_publish_latency=('
            f'{_latency_summary_nanoseconds(self._recent_callback_publish_latency)}), '
            f'frame={TARGET_FRAME_ID}, {timing}; '
            f'rejection_reasons={self._rejection_counts}'
        )
        if (
            self._raw_timestamp_anomaly_count
            or self._invalid_raw_timestamp_count
            or self._host_clock_adjustment_count
        ):
            self.get_logger().warning(diagnostics)
        else:
            self.get_logger().info(diagnostics)


def main(args=None):
    rclpy.init(args=args)
    node = ImuConditioner()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
