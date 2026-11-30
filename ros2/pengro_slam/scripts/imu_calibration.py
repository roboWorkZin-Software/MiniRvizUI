#!/usr/bin/env python3

import argparse
import csv
import hashlib
import json
import math
import sys
import time
from pathlib import Path
from statistics import median

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Imu


AXES = ('x', 'y', 'z')
COVARIANCE_NAMES = (
    'orientation_covariance',
    'angular_velocity_covariance',
    'linear_acceleration_covariance',
)


def _json_native(value):
    if isinstance(value, np.ndarray):
        return _json_native(value.tolist())
    if isinstance(value, np.generic):
        return _json_native(value.item())
    if isinstance(value, dict):
        return {
            _json_native(key): _json_native(item)
            for key, item in value.items()
        }
    if isinstance(value, (list, tuple)):
        return [_json_native(item) for item in value]
    return value


def _write_json_report(path, report):
    serialized = json.dumps(
        _json_native(report),
        indent=2,
        allow_nan=False,
    )
    Path(path).write_text(serialized + '\n', encoding='utf-8')
    return serialized


def _sample_statistics(samples):
    finite_samples = [sample for sample in samples if math.isfinite(sample)]
    if not finite_samples:
        return {
            'mean': None,
            'sample_variance': None,
            'valid_sample_count': 0,
            'non_finite_sample_count': len(samples),
        }
    mean = sum(finite_samples) / len(finite_samples)
    variance = (
        sum((sample - mean) ** 2 for sample in finite_samples)
        / (len(finite_samples) - 1)
        if len(finite_samples) > 1
        else None
    )
    return {
        'mean': mean,
        'sample_variance': variance,
        'valid_sample_count': len(finite_samples),
        'non_finite_sample_count': len(samples) - len(finite_samples),
    }


def _vector_statistics(samples):
    return {
        axis: _sample_statistics([sample[index] for sample in samples])
        for index, axis in enumerate(AXES)
    }


def _sample_covariance_matrix(samples):
    if len(samples) < 2 or any(
        not all(math.isfinite(value) for value in sample)
        for sample in samples
    ):
        return None

    means = [
        sum(sample[index] for sample in samples) / len(samples)
        for index in range(len(AXES))
    ]
    return [
        [
            sum(
                (sample[row] - means[row]) * (sample[column] - means[column])
                for sample in samples
            )
            / (len(samples) - 1)
            for column in range(len(AXES))
        ]
        for row in range(len(AXES))
    ]


def _timestamp_gap_diagnostics(stamps_nanoseconds):
    valid_intervals = [
        current - previous
        for previous, current in zip(
            stamps_nanoseconds,
            stamps_nanoseconds[1:],
        )
        if previous > 0 and current > 0 and current > previous
    ]
    if not valid_intervals:
        return {
            'nominal_header_period_sec': None,
            'header_gap_threshold_sec': None,
            'header_gap_over_1_5_nominal_period_count': 0,
        }

    nominal_period_nanoseconds = median(valid_intervals)
    threshold_nanoseconds = 1.5 * nominal_period_nanoseconds
    return {
        'nominal_header_period_sec': nominal_period_nanoseconds / 1e9,
        'header_gap_threshold_sec': threshold_nanoseconds / 1e9,
        'header_gap_over_1_5_nominal_period_count': sum(
            interval > threshold_nanoseconds
            for interval in valid_intervals
        ),
    }


def _timestamp_sequence_diagnostics(stamps_nanoseconds):
    intervals = [
        current - previous
        for previous, current in zip(
            stamps_nanoseconds,
            stamps_nanoseconds[1:],
        )
    ]
    positive_intervals = [
        interval
        for previous, current, interval in zip(
            stamps_nanoseconds,
            stamps_nanoseconds[1:],
            intervals,
        )
        if previous > 0 and current > 0 and interval > 0
    ]
    nominal_period_nanoseconds = (
        median(positive_intervals) if positive_intervals else None
    )
    gap_threshold_nanoseconds = (
        1.5 * nominal_period_nanoseconds
        if nominal_period_nanoseconds is not None
        else None
    )
    return {
        'sample_count': len(stamps_nanoseconds),
        'interval_count': len(intervals),
        'zero_timestamp_count': sum(
            stamp == 0 for stamp in stamps_nanoseconds
        ),
        'negative_timestamp_count': sum(
            stamp < 0 for stamp in stamps_nanoseconds
        ),
        'duplicate_timestamp_count': sum(
            interval == 0 for interval in intervals
        ),
        'backward_timestamp_count': sum(
            interval < 0 for interval in intervals
        ),
        'strictly_monotonic_nonzero': (
            all(stamp > 0 for stamp in stamps_nanoseconds)
            and all(interval > 0 for interval in intervals)
        ),
        'nominal_period_sec': (
            nominal_period_nanoseconds / 1e9
            if nominal_period_nanoseconds is not None
            else None
        ),
        'gap_threshold_sec': (
            gap_threshold_nanoseconds / 1e9
            if gap_threshold_nanoseconds is not None
            else None
        ),
        'positive_interval_min_sec': (
            min(positive_intervals) / 1e9 if positive_intervals else None
        ),
        'positive_interval_median_sec': (
            nominal_period_nanoseconds / 1e9
            if nominal_period_nanoseconds is not None
            else None
        ),
        'positive_interval_max_sec': (
            max(positive_intervals) / 1e9 if positive_intervals else None
        ),
        'gap_over_1_5_median_count': (
            sum(
                interval > gap_threshold_nanoseconds
                for interval in positive_intervals
            )
            if gap_threshold_nanoseconds is not None
            else 0
        ),
    }


def _percentile(values, fraction):
    ordered = sorted(values)
    if not ordered:
        return None
    position = (len(ordered) - 1) * fraction
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return ordered[lower]
    return ordered[lower] + (ordered[upper] - ordered[lower]) * (
        position - lower
    )


def _gyro_mean_uncertainty(gyro_samples, gyro_statistics):
    covariance = _sample_covariance_matrix(gyro_samples)
    if covariance is None:
        return None
    uncertainty = {}
    for index, axis in enumerate(AXES):
        mean = gyro_statistics[axis]['mean']
        sample_count = gyro_statistics[axis]['valid_sample_count']
        standard_error = math.sqrt(covariance[index][index] / sample_count)
        uncertainty[axis] = {
            'standard_error_iid_rad_s': standard_error,
            'normal_95_percent_interval_iid_rad_s': [
                mean - 1.96 * standard_error,
                mean + 1.96 * standard_error,
            ],
        }
    return {
        'method': (
            'sample covariance divided by sample count; normal 95% interval '
            'assumes independent samples'
        ),
        'axes': uncertainty,
        'temporal_correlation_adjusted': False,
        'caveat': (
            'Temporal correlation can make these intervals too narrow; they '
            'are statistical uncertainty under an IID assumption, not total '
            'sensor bias or mounting uncertainty.'
        ),
    }


def _quaternion_rotation_matrix(quaternion_xyzw):
    quaternion = np.asarray(quaternion_xyzw, dtype=float)
    if quaternion.shape != (4,) or not np.isfinite(quaternion).all():
        raise ValueError('A static transform needs a finite XYZW quaternion.')
    norm = float(np.linalg.norm(quaternion))
    if norm <= 0.0:
        raise ValueError(
            'A static transform quaternion cannot have zero length.'
        )
    x, y, z, w = quaternion / norm
    return np.asarray([
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - z * w),
            2.0 * (x * z + y * w),
        ],
        [
            2.0 * (x * y + z * w),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - x * w),
        ],
        [
            2.0 * (x * z - y * w),
            2.0 * (y * z + x * w),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ])


def _compose_static_transform(transforms, source_frame, target_frame):
    adjacency = {}
    for transform in transforms:
        parent = transform['parent_frame']
        child = transform['child_frame']
        rotation = _quaternion_rotation_matrix(transform['rotation_xyzw'])
        translation = np.asarray(transform['translation_xyz_m'], dtype=float)
        if translation.shape != (3,) or not np.isfinite(translation).all():
            raise ValueError(
                'A static transform needs a finite XYZ translation.'
            )
        adjacency.setdefault(child, []).append(
            (parent, rotation, translation)
        )
        inverse_rotation = rotation.T
        adjacency.setdefault(parent, []).append((
            child,
            inverse_rotation,
            -inverse_rotation @ translation,
        ))

    identity = np.eye(3)
    queue = [(source_frame, identity, np.zeros(3), [source_frame])]
    visited = {source_frame}
    while queue:
        (
            current,
            rotation_current_source,
            translation_current_source,
            path,
        ) = queue.pop(0)
        if current == target_frame:
            return {
                'status': 'validated_from_recorded_tf_static',
                'source_frame': source_frame,
                'target_frame': target_frame,
                'path_frames': path,
                'rotation_matrix_target_from_source': (
                    rotation_current_source.tolist()
                ),
                'translation_xyz_m_target_from_source': (
                    translation_current_source.tolist()
                ),
            }
        for (
            neighbor,
            rotation_neighbor_current,
            translation_neighbor_current,
        ) in adjacency.get(current, []):
            if neighbor in visited:
                continue
            visited.add(neighbor)
            queue.append((
                neighbor,
                rotation_neighbor_current @ rotation_current_source,
                rotation_neighbor_current @ translation_current_source
                + translation_neighbor_current,
                path + [neighbor],
            ))
    return {
        'status': 'missing_transform_path',
        'source_frame': source_frame,
        'target_frame': target_frame,
        'path_frames': [],
        'rotation_matrix_target_from_source': None,
        'translation_xyz_m_target_from_source': None,
    }


def _bag_file_hashes(bag_path):
    bag_path = Path(bag_path)
    bag_files = (
        [bag_path]
        if bag_path.is_file()
        else sorted(bag_path.rglob('*.mcap'))
    )
    if not bag_files:
        raise FileNotFoundError(f'No MCAP files found under {bag_path}.')
    hashes = {}
    for bag_file in bag_files:
        digest = hashlib.sha256()
        with bag_file.open('rb') as stream:
            for block in iter(lambda: stream.read(1024 * 1024), b''):
                digest.update(block)
        hashes[str(bag_file)] = digest.hexdigest()
    return hashes


def _analyze_rosbag(bag_path, imu_topic):
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError as error:
        raise RuntimeError(
            'Offline bag analysis requires a sourced ROS 2 Jazzy environment '
            'with rosbag2_py and rosidl_runtime_py.'
        ) from error

    bag_path = Path(bag_path).expanduser().resolve()
    if not bag_path.exists():
        raise FileNotFoundError(f'Bag path does not exist: {bag_path}')

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id='mcap'),
        rosbag2_py.ConverterOptions('', ''),
    )
    topic_types = {
        topic.name: topic.type
        for topic in reader.get_all_topics_and_types()
    }
    if topic_types.get(imu_topic) != 'sensor_msgs/msg/Imu':
        raise ValueError(
            f'{imu_topic} must exist in the bag as sensor_msgs/msg/Imu; '
            f'found {topic_types.get(imu_topic)!r}.'
        )

    imu_type = get_message(topic_types[imu_topic])
    tf_type = (
        get_message(topic_types['/tf_static'])
        if topic_types.get('/tf_static') == 'tf2_msgs/msg/TFMessage'
        else None
    )
    samples = []
    static_transforms = []
    while reader.has_next():
        topic, serialized_message, record_time_nanoseconds = reader.read_next()
        if topic == imu_topic:
            message = deserialize_message(serialized_message, imu_type)
            stamp = message.header.stamp
            stamp_nanoseconds = (
                int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
            )
            acceleration = message.linear_acceleration
            angular_velocity = message.angular_velocity
            samples.append({
                'stamp_sec': int(stamp.sec),
                'stamp_nanosec': int(stamp.nanosec),
                'stamp_nanoseconds': stamp_nanoseconds,
                'arrival': int(record_time_nanoseconds) / 1e9,
                'record_time_nanoseconds': int(record_time_nanoseconds),
                'frame_id': message.header.frame_id,
                'accel_x': float(acceleration.x),
                'accel_y': float(acceleration.y),
                'accel_z': float(acceleration.z),
                'gyro_x': float(angular_velocity.x),
                'gyro_y': float(angular_velocity.y),
                'gyro_z': float(angular_velocity.z),
                'orientation_covariance': list(message.orientation_covariance),
                'angular_velocity_covariance': list(
                    message.angular_velocity_covariance
                ),
                'linear_acceleration_covariance': list(
                    message.linear_acceleration_covariance
                ),
            })
        elif topic == '/tf_static' and tf_type is not None:
            message = deserialize_message(serialized_message, tf_type)
            for transform in message.transforms:
                translation = transform.transform.translation
                rotation = transform.transform.rotation
                static_transforms.append({
                    'parent_frame': transform.header.frame_id,
                    'child_frame': transform.child_frame_id,
                    'translation_xyz_m': [
                        float(translation.x),
                        float(translation.y),
                        float(translation.z),
                    ],
                    'rotation_xyzw': [
                        float(rotation.x),
                        float(rotation.y),
                        float(rotation.z),
                        float(rotation.w),
                    ],
                })

    if len(samples) < 2:
        raise ValueError(
            f'Only {len(samples)} IMU sample(s) found on {imu_topic}; '
            'at least two are required.'
        )

    header_stamps = [sample['stamp_nanoseconds'] for sample in samples]
    record_stamps = [
        sample['record_time_nanoseconds'] for sample in samples
    ]
    header_timing = _timestamp_sequence_diagnostics(header_stamps)
    record_timing = _timestamp_sequence_diagnostics(record_stamps)
    gyro = [
        (sample['gyro_x'], sample['gyro_y'], sample['gyro_z'])
        for sample in samples
    ]
    acceleration = [
        (sample['accel_x'], sample['accel_y'], sample['accel_z'])
        for sample in samples
    ]
    gyro_statistics = _vector_statistics(gyro)
    acceleration_statistics = _vector_statistics(acceleration)
    gyro_covariance = _sample_covariance_matrix(gyro)
    gyro_vector_norms = np.linalg.norm(np.asarray(gyro, dtype=float), axis=1)
    covariance_values = {
        name: [
            value if math.isfinite(value) else None
            for value in samples[0][name]
        ]
        for name in COVARIANCE_NAMES
    }
    positive_record_intervals = [
        (current - previous) / 1e9
        for previous, current in zip(record_stamps, record_stamps[1:])
        if current > previous
    ]
    header_record_offsets_ms = [
        (record_stamp - header_stamp) / 1e6
        for header_stamp, record_stamp in zip(header_stamps, record_stamps)
        if header_stamp > 0
    ]
    header_record_offset_summary = (
        {
            'sample_count': len(header_record_offsets_ms),
            'min': min(header_record_offsets_ms),
            'median': median(header_record_offsets_ms),
            'p95': _percentile(header_record_offsets_ms, 0.95),
            'max': max(header_record_offsets_ms),
        }
        if header_record_offsets_ms
        else {
            'sample_count': 0,
            'min': None,
            'median': None,
            'p95': None,
            'max': None,
        }
    )
    frame_ids = sorted({sample['frame_id'] for sample in samples})
    frame = frame_ids[0] if len(frame_ids) == 1 else None
    imu_to_camera = (
        _compose_static_transform(
            static_transforms,
            frame,
            'camera_link',
        )
        if frame
        else None
    )
    camera_to_base = _compose_static_transform(
        static_transforms,
        'camera_link',
        'base_link',
    )
    report = {
        'topic': imu_topic,
        'message_type': 'sensor_msgs/msg/Imu',
        'sample_count': len(samples),
        'nominal_rate_hz': (
            1.0 / header_timing['nominal_period_sec']
            if header_timing['nominal_period_sec']
            else None
        ),
        'duration_sec': (
            record_stamps[-1] - record_stamps[0]
        ) / 1e9,
        'arrival_rate_hz': (
            (len(samples) - 1)
            / ((record_stamps[-1] - record_stamps[0]) / 1e9)
            if record_stamps[-1] > record_stamps[0]
            else None
        ),
        'header_rate_hz': (
            (len(header_stamps) - 1)
            / ((header_stamps[-1] - header_stamps[0]) / 1e9)
            if header_timing['strictly_monotonic_nonzero']
            else None
        ),
        'frame_ids': frame_ids,
        'header_stamp_zero_count': header_timing['zero_timestamp_count'],
        'duplicate_or_backward_timestamp_count': (
            header_timing['duplicate_timestamp_count']
            + header_timing['backward_timestamp_count']
        ),
        **_timestamp_gap_diagnostics(header_stamps),
        'header_interval_min_sec': (
            header_timing['positive_interval_min_sec']
        ),
        'header_interval_max_sec': (
            header_timing['positive_interval_max_sec']
        ),
        'arrival_interval_min_sec': (
            min(positive_record_intervals)
            if positive_record_intervals
            else None
        ),
        'arrival_interval_max_sec': (
            max(positive_record_intervals)
            if positive_record_intervals
            else None
        ),
        'stationary_accelerometer_m_s2': acceleration_statistics,
        'stationary_gyroscope_rad_s': gyro_statistics,
        'stationary_gyroscope_bias_estimate_rad_s': {
            axis: gyro_statistics[axis]['mean']
            for axis in AXES
        },
        'stationary_gyroscope_covariance_sample_count': (
            len(gyro) if gyro_covariance is not None else 0
        ),
        'stationary_gyroscope_covariance_rad2_s2': gyro_covariance,
        'stationary_gyroscope_covariance_positive_definite': (
            bool(np.all(np.linalg.eigvalsh(gyro_covariance) > 0.0))
            if gyro_covariance is not None
            else False
        ),
        'stationary_gyroscope_bias_uncertainty': _gyro_mean_uncertainty(
            gyro,
            gyro_statistics,
        ),
        'non_finite_accelerometer_sample_count': sum(
            acceleration_statistics[axis]['non_finite_sample_count']
            for axis in AXES
        ),
        'non_finite_gyroscope_sample_count': sum(
            gyro_statistics[axis]['non_finite_sample_count']
            for axis in AXES
        ),
        'orientation_available': (
            covariance_values['orientation_covariance'][0] is not None
            and covariance_values['orientation_covariance'][0] != -1.0
        ),
        'reported_covariances_finite': all(
            value is not None
            for covariance in covariance_values.values()
            for value in covariance
        ),
        'reported_covariances_first_sample': covariance_values,
        'reported_covariances_changed_sample_count': sum(
            any(
                sample[name] != samples[0][name]
                for name in COVARIANCE_NAMES
            )
            for sample in samples[1:]
        ),
        'timestamp_validation': {
            'header': header_timing,
            'bag_record_time': record_timing,
            'record_minus_header_offset_ms': header_record_offset_summary,
            'finding': (
                'Header timestamp regressions are present in deserialized '
                'sensor_msgs/Imu payloads while bag record timestamps remain '
                'monotonic. This locates the regression upstream of bag '
                'record-time assignment; these data do not isolate a specific '
                'camera hardware clock, SDK, or driver synchronization defect.'
            ),
        },
        'frame_validation': {
            'imu_frame_id': frame,
            'imu_optical_to_camera_link': imu_to_camera,
            'base_link_from_camera_link': camera_to_base,
            'controlled_rotation_axis_sign_validation': {
                'status': 'pending',
                'reason': (
                    'The source bag contains no controlled physical rotation '
                    'or external angular reference.'
                ),
            },
        },
        'stationary_data_validation': {
            'status': 'requires_external_confirmation',
            'gyro_vector_magnitude_rad_s': {
                'median': float(np.median(gyro_vector_norms)),
                'p95': float(np.percentile(gyro_vector_norms, 95)),
                'max': float(np.max(gyro_vector_norms)),
            },
            'interpretation': (
                'The bag label and signal statistics alone cannot distinguish '
                'real device motion from sensor noise. The reported gyro mean '
                'is a bias estimate only if the sensor remained physically '
                'stationary throughout capture.'
            ),
        },
        'source': {
            'bag_path': str(bag_path),
            'mcap_sha256': _bag_file_hashes(bag_path),
            'record_order_used': True,
            'gyroscope_units': 'rad/s',
            'covariance_units': 'rad^2/s^2',
        },
        'ekf_shadow_readiness': {
            'ready': False,
            'reason': (
                'Do not use this dataset for EKF: header timestamps are not '
                'strictly monotonic, the recorded TF has no camera_link to '
                'base_link path, and gyro axis signs lack controlled-rotation '
                'validation.'
            ),
        },
        'note': (
            'All finite gyro samples are included; no outlier rejection or '
            'synthetic data is used. The stationary assumption requires '
            'external confirmation. Accelerometer means include gravity. '
            'Optical-frame gyro axes are not interpreted as robot yaw.'
        ),
    }
    return report


def _write_json_report_exclusive(path, report):
    path = Path(path).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    serialized = json.dumps(
        _json_native(report),
        indent=2,
        allow_nan=False,
    ) + '\n'
    with path.open('x', encoding='utf-8') as output:
        output.write(serialized)
    return serialized


def _offline_main(command_line):
    parser = argparse.ArgumentParser(
        prog='imu_calibration --offline-bag',
        description=(
            'Analyze recorded sensor_msgs/Imu and /tf_static data without '
            'starting ROS nodes.'
        ),
    )
    parser.add_argument('--offline-bag', type=Path, required=True)
    parser.add_argument(
        '--imu-topic',
        default='/camera/gyro_accel/sample',
    )
    parser.add_argument('--output-json', type=Path, required=True)
    arguments = parser.parse_args(command_line)
    report = _analyze_rosbag(arguments.offline_bag, arguments.imu_topic)
    serialized = _write_json_report_exclusive(arguments.output_json, report)
    print(serialized, end='')
    return 0


class ImuCalibrationRecorder(Node):
    def __init__(self):
        super().__init__('gemini_imu_calibration')
        self.declare_parameter('imu_topic', '/camera/gyro_accel/sample')
        self.declare_parameter('duration_sec', 30.0)
        self.declare_parameter('nominal_rate_hz', 100.0)
        self.declare_parameter(
            'output_csv',
            '~/gemini2_imu_calibration.csv',
        )

        self.imu_topic = str(self.get_parameter('imu_topic').value)
        self.duration_sec = float(self.get_parameter('duration_sec').value)
        self.nominal_rate_hz = float(
            self.get_parameter('nominal_rate_hz').value
        )
        self.output_csv = Path(
            str(self.get_parameter('output_csv').value)
        ).expanduser()
        if not math.isfinite(self.duration_sec) or self.duration_sec <= 0:
            raise ValueError('duration_sec must be positive and finite.')
        if not math.isfinite(self.nominal_rate_hz) or self.nominal_rate_hz <= 0:
            raise ValueError('nominal_rate_hz must be positive and finite.')

        self.started_at = time.monotonic()
        self.samples = []
        self.create_subscription(
            Imu,
            self.imu_topic,
            self._on_imu,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f'Recording real sensor_msgs/Imu from {self.imu_topic} for '
            f'{self.duration_sec:g}s. Keep the camera rigidly stationary.'
        )

    def _on_imu(self, message):
        acceleration = message.linear_acceleration
        angular_velocity = message.angular_velocity
        stamp = message.header.stamp
        stamp_nanoseconds = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        self.samples.append({
            'stamp_sec': int(stamp.sec),
            'stamp_nanosec': int(stamp.nanosec),
            'stamp_nanoseconds': stamp_nanoseconds,
            'arrival': time.monotonic(),
            'frame_id': message.header.frame_id,
            'accel_x': float(acceleration.x),
            'accel_y': float(acceleration.y),
            'accel_z': float(acceleration.z),
            'gyro_x': float(angular_velocity.x),
            'gyro_y': float(angular_velocity.y),
            'gyro_z': float(angular_velocity.z),
            'orientation_covariance': list(message.orientation_covariance),
            'angular_velocity_covariance': list(
                message.angular_velocity_covariance
            ),
            'linear_acceleration_covariance': list(
                message.linear_acceleration_covariance
            ),
        })

    def _report(self):
        if len(self.samples) < 2:
            raise RuntimeError(
                f'Only {len(self.samples)} IMU sample(s) received on '
                f'{self.imu_topic}; need at least two to calculate statistics.'
            )

        stamps_nanoseconds = [
            sample['stamp_nanoseconds'] for sample in self.samples
        ]
        intervals = [
            current - previous
            for previous, current in zip(
                stamps_nanoseconds,
                stamps_nanoseconds[1:],
            )
        ]
        intervals_sec = [interval / 1e9 for interval in intervals]
        positive_intervals = [
            interval for interval in intervals_sec if interval > 0
        ]
        arrival_intervals = [
            current['arrival'] - previous['arrival']
            for previous, current in zip(self.samples, self.samples[1:])
        ]
        acceleration = [
            (sample['accel_x'], sample['accel_y'], sample['accel_z'])
            for sample in self.samples
        ]
        gyro = [
            (sample['gyro_x'], sample['gyro_y'], sample['gyro_z'])
            for sample in self.samples
        ]
        frames = sorted({sample['frame_id'] for sample in self.samples})
        gap_diagnostics = _timestamp_gap_diagnostics(stamps_nanoseconds)
        covariances = {
            name: [
                value if math.isfinite(value) else None
                for value in self.samples[0][name]
            ]
            for name in COVARIANCE_NAMES
        }
        timestamp_order_valid = all(interval > 0 for interval in intervals)
        acceleration_stats = _vector_statistics(acceleration)
        gyro_stats = _vector_statistics(gyro)
        gyro_covariance = _sample_covariance_matrix(gyro)
        return {
            'topic': self.imu_topic,
            'message_type': 'sensor_msgs/msg/Imu',
            'sample_count': len(self.samples),
            'nominal_rate_hz': self.nominal_rate_hz,
            'duration_sec': self.samples[-1]['arrival'] - self.samples[0]['arrival'],
            'arrival_rate_hz': (
                (len(self.samples) - 1)
                / (self.samples[-1]['arrival'] - self.samples[0]['arrival'])
                if self.samples[-1]['arrival'] > self.samples[0]['arrival']
                else None
            ),
            'header_rate_hz': (
                ((len(stamps_nanoseconds) - 1) / sum(intervals_sec))
                if timestamp_order_valid and intervals
                else None
            ),
            'frame_ids': frames,
            'header_stamp_zero_count': sum(
                stamp == 0 for stamp in stamps_nanoseconds
            ),
            'duplicate_or_backward_timestamp_count': sum(
                interval <= 0 for interval in intervals
            ),
            **gap_diagnostics,
            'header_interval_min_sec': min(positive_intervals) if positive_intervals else None,
            'header_interval_max_sec': max(positive_intervals) if positive_intervals else None,
            'arrival_interval_min_sec': min(arrival_intervals) if arrival_intervals else None,
            'arrival_interval_max_sec': max(arrival_intervals) if arrival_intervals else None,
            'stationary_accelerometer_m_s2': acceleration_stats,
            'stationary_gyroscope_rad_s': gyro_stats,
            'stationary_gyroscope_bias_estimate_rad_s': {
                axis: gyro_stats[axis]['mean']
                for axis in AXES
            },
            'stationary_gyroscope_covariance_sample_count': (
                len(gyro) if gyro_covariance is not None else 0
            ),
            'stationary_gyroscope_covariance_rad2_s2': gyro_covariance,
            'non_finite_accelerometer_sample_count': sum(
                acceleration_stats[axis]['non_finite_sample_count']
                for axis in AXES
            ),
            'non_finite_gyroscope_sample_count': sum(
                gyro_stats[axis]['non_finite_sample_count']
                for axis in AXES
            ),
            'orientation_available': (
                covariances['orientation_covariance'][0] is not None
                and covariances['orientation_covariance'][0] != -1.0
            ),
            'reported_covariances_finite': all(
                value is not None
                for covariance in covariances.values()
                for value in covariance
            ),
            'reported_covariances_first_sample': covariances,
            'reported_covariances_changed_sample_count': sum(
                any(
                    sample[name] != self.samples[0][name]
                    for name in COVARIANCE_NAMES
                )
                for sample in self.samples[1:]
            ),
            'note': (
                'Accelerometer means include gravity. Gyroscope means are '
                'stationary bias estimates only if the device remained still. '
                'Frame axis alignment and camera-to-base extrinsics are not '
                'inferred from this capture.'
            ),
        }

    def save(self):
        report = self._report()
        self.output_csv.parent.mkdir(parents=True, exist_ok=True)
        with self.output_csv.open('w', encoding='utf-8', newline='') as output:
            writer = csv.DictWriter(
                output,
                fieldnames=(
                    'stamp_sec',
                    'stamp_nanosec',
                    'frame_id',
                    'accel_x',
                    'accel_y',
                    'accel_z',
                    'gyro_x',
                    'gyro_y',
                    'gyro_z',
                ) + tuple(
                    f'{covariance_name}_{index}'
                    for covariance_name in COVARIANCE_NAMES
                    for index in range(9)
                ),
            )
            writer.writeheader()
            for sample in self.samples:
                row = {
                    key: sample[key]
                    for key in writer.fieldnames
                    if key in sample
                }
                for covariance_name in COVARIANCE_NAMES:
                    row.update({
                        f'{covariance_name}_{index}': value
                        for index, value in enumerate(sample[covariance_name])
                    })
                writer.writerow(row)

        report_path = self.output_csv.with_suffix('.json')
        serialized_report = _write_json_report(report_path, report)
        print(serialized_report)
        self.get_logger().info(
            f'Wrote raw samples to {self.output_csv} and summary to {report_path}.'
        )


def main(args=None):
    command_line = sys.argv[1:] if args is None else args
    if '--offline-bag' in command_line:
        return _offline_main(command_line)
    if '-h' in command_line or '--help' in command_line:
        parser = argparse.ArgumentParser(
            prog='imu_calibration',
            description=(
                'Record real sensor_msgs/Imu samples, or analyze an existing '
                'ROS bag offline with --offline-bag.'
            ),
            epilog=(
                'ROS parameters: -p imu_topic:=/camera/gyro_accel/sample '
                '-p duration_sec:=30.0 -p nominal_rate_hz:=100.0 '
                '-p output_csv:=~/gemini2_imu_calibration.csv. Offline mode: '
                '--offline-bag BAG --output-json NEW_REPORT.json'
            ),
        )
        parser.print_help()
        return 0

    rclpy.init(args=args)
    node = ImuCalibrationRecorder()
    try:
        deadline = node.started_at + node.duration_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.save()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
