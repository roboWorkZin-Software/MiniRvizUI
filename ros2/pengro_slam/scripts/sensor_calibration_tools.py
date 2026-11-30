#!/usr/bin/env python3
"""Isolated Gemini IMU timestamp and rotation analysis tools."""

from __future__ import annotations

import argparse
import csv
from decimal import Decimal, InvalidOperation
import hashlib
import json
import math
from pathlib import Path
import sys
import time
from typing import Any, Iterable, Sequence

import yaml


CAPTURE_FIELDS = (
    'sample_index',
    'header_sec',
    'header_nanosec',
    'frame_id',
    'callback_system_ns',
    'callback_monotonic_ns',
    'gyro_x_rad_s',
    'gyro_y_rad_s',
    'gyro_z_rad_s',
)
TIMESTAMP_SOURCES = ('device', 'global', 'system', 'arrival_system', 'publish_system')
STREAM_TIMESTAMP_FIELDS = {
    stream: tuple(
        f'{stream}_{source}_ts_sec'
        for source in TIMESTAMP_SOURCES
    )
    for stream in ('accel', 'gyro')
}
IMU_TIMESTAMP_FIELDS = tuple(
    f'{stream}_{source}_ts_sec'
    for stream in ('accel', 'gyro')
    for source in TIMESTAMP_SOURCES
)
EXTRINSIC_TRANSFORMS = {
    'base_link_to_camera_link': ('base_link', 'camera_link'),
    'base_link_to_laser_frame': ('base_link', 'laser_frame'),
}
REFERENCE_TRANSFORMS = {
    'camera_link_from_imu_optical': (
        'camera_link',
        'camera_accel_gyro_optical_frame',
    ),
    'camera_link_from_standalone_gyro_optical': (
        'camera_link',
        'camera_gyro_optical_frame',
    ),
    'recorded_base_link_to_laser_frame': ('base_link', 'laser_frame'),
}


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def _write_json_exclusive(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='utf-8') as stream:
        json.dump(data, stream, indent=2, allow_nan=False)
        stream.write('\n')


def _number_ns_from_seconds(value: str) -> int:
    try:
        ns = Decimal(value) * Decimal(1_000_000_000)
    except InvalidOperation as error:
        raise ValueError(f'invalid timestamp value {value!r}') from error
    if not ns.is_finite():
        raise ValueError(f'non-finite timestamp value {value!r}')
    return int(ns)


def timestamp_diagnostics(
    timestamps_ns: Sequence[int | None],
    expected_period_ns: int | None = None,
) -> dict[str, Any]:
    present = [value for value in timestamps_ns if value is not None]
    intervals = [
        current - previous
        for previous, current in zip(present, present[1:])
    ]
    positive = sorted(delta for delta in intervals if delta > 0)
    median_period_ns = (
        positive[len(positive) // 2]
        if positive and len(positive) % 2
        else (
            (positive[len(positive) // 2 - 1] + positive[len(positive) // 2]) // 2
            if positive
            else None
        )
    )
    gap_threshold_ns = (
        int(expected_period_ns * 1.5) if expected_period_ns is not None else None
    )
    if gap_threshold_ns is None and median_period_ns is not None:
        gap_threshold_ns = int(median_period_ns * 1.5)
    return {
        'input_count': len(timestamps_ns),
        'valid_count': len(present),
        'missing_count': len(timestamps_ns) - len(present),
        'zero_count': sum(value == 0 for value in present),
        'duplicate_intervals': sum(delta == 0 for delta in intervals),
        'backward_intervals': sum(delta < 0 for delta in intervals),
        'positive_interval_count': len(positive),
        'median_positive_interval_ns': median_period_ns,
        'min_positive_interval_ns': min(positive) if positive else None,
        'max_positive_interval_ns': max(positive) if positive else None,
        'gap_threshold_ns': gap_threshold_ns,
        'gap_threshold_basis': (
            '1.5x_configured_nominal_period'
            if expected_period_ns is not None
            else '1.5x_median_positive_interval_heuristic'
        ),
        'gaps_above_threshold': (
            sum(delta > gap_threshold_ns for delta in intervals)
            if gap_threshold_ns is not None
            else 0
        ),
        'raw_timestamps_ns': list(timestamps_ns),
        'raw_intervals_ns': intervals,
    }


def _read_capture(path: Path) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    metadata_path = path.with_suffix('.meta.json')
    with metadata_path.open(encoding='utf-8') as stream:
        metadata = json.load(stream)
    rows: list[dict[str, Any]] = []
    with path.open(newline='', encoding='utf-8') as stream:
        reader = csv.DictReader(stream)
        missing_fields = set(CAPTURE_FIELDS) - set(reader.fieldnames or [])
        if missing_fields:
            raise ValueError(f'{path}: missing columns {sorted(missing_fields)}')
        for row in reader:
            sec = int(row['header_sec'])
            nanosec = int(row['header_nanosec'])
            rows.append(
                {
                    **row,
                    'header_timestamp_ns': sec * 1_000_000_000 + nanosec,
                    'header_nanosec_valid': 0 <= nanosec < 1_000_000_000,
                    'gyro_rad_s': [
                        float(row['gyro_x_rad_s']),
                        float(row['gyro_y_rad_s']),
                        float(row['gyro_z_rad_s']),
                    ],
                    'callback_system_ns_value': int(row['callback_system_ns']),
                    'callback_monotonic_ns_value': int(row['callback_monotonic_ns']),
                }
            )
    return rows, metadata


def _read_driver_timestamp_csv(path: Path, expected_period_ns: int | None) -> dict[str, Any]:
    with path.open(newline='', encoding='utf-8') as stream:
        reader = csv.DictReader(stream)
        fieldnames = reader.fieldnames or []
        available_streams = [
            stream
            for stream, stream_fields in STREAM_TIMESTAMP_FIELDS.items()
            if set(stream_fields).issubset(fieldnames)
        ]
        if not available_streams:
            raise ValueError(
                f'{path}: no complete accel or gyro timestamp stream found'
            )
        raw_rows = list(reader)

    fields: dict[str, Any] = {}
    available_fields = [
        field
        for stream in available_streams
        for field in STREAM_TIMESTAMP_FIELDS[stream]
    ]
    for field in available_fields:
        values: list[int | None] = []
        raw_values: list[str | None] = []
        for row in raw_rows:
            value = row.get(field, '').strip()
            raw_values.append(value if value else None)
            values.append(_number_ns_from_seconds(value) if value else None)
        fields[field] = {
            **timestamp_diagnostics(values, expected_period_ns),
            'raw_timestamp_text_seconds': raw_values,
        }
    return {
        'path': str(path),
        'sha256': _sha256(path),
        'row_count': len(raw_rows),
        'available_streams': available_streams,
        'timestamp_precision_note': (
            'Driver CSV values are serialized in seconds to six decimal places; '
            'the raw CSV remains unchanged.'
        ),
        'fields': fields,
    }


def _capture_timestamp_report(
    capture_path: Path,
    nominal_rate_hz: float | None = None,
) -> dict[str, Any]:
    rows, metadata = _read_capture(capture_path)
    period_ns = (
        int(1_000_000_000 / nominal_rate_hz)
        if nominal_rate_hz is not None and nominal_rate_hz > 0
        else None
    )
    header_times = [row['header_timestamp_ns'] for row in rows]
    report: dict[str, Any] = {
        'run_id': metadata['run_id'],
        'configuration': metadata['configuration'],
        'capture_csv': str(capture_path),
        'capture_sha256': _sha256(capture_path),
        'sample_count': len(rows),
        'nominal_rate_hz': nominal_rate_hz,
        'header_raw_sec_nanosec': [
            {'sec': row['header_sec'], 'nanosec': row['header_nanosec']}
            for row in rows
        ],
        'header_timestamp': timestamp_diagnostics(header_times, period_ns),
        'callback_system_timestamp': timestamp_diagnostics(
            [row['callback_system_ns_value'] for row in rows], period_ns
        ),
        'callback_monotonic_timestamp': timestamp_diagnostics(
            [row['callback_monotonic_ns_value'] for row in rows], period_ns
        ),
        'invalid_header_nanosec_count': sum(
            not row['header_nanosec_valid'] for row in rows
        ),
    }
    driver_csv_value = metadata.get('driver_timestamp_csv')
    if driver_csv_value:
        driver_path = Path(driver_csv_value).expanduser()
        if not driver_path.is_file():
            raise FileNotFoundError(
                f'driver timestamp CSV recorded in {capture_path} is missing: {driver_path}'
            )
        report['driver_timestamp_csv'] = _read_driver_timestamp_csv(
            driver_path, period_ns
        )
        domain = metadata['configuration']['time_domain']
        source_stream = metadata['configuration']['timestamp_stream']
        expected_field = f'{source_stream}_{domain}_ts_sec'
        if expected_field not in report['driver_timestamp_csv']['fields']:
            report['selected_domain_header_comparison'] = {
                'status': 'selected_driver_field_unavailable',
                'selected_source_field': expected_field,
                'available_driver_streams': report['driver_timestamp_csv'][
                    'available_streams'
                ],
            }
        else:
            driver_times = report['driver_timestamp_csv']['fields'][expected_field][
                'raw_timestamps_ns'
            ]
            report['selected_domain_header_comparison'] = {
                'status': 'not_paired_no_shared_sample_identifier',
                'selected_source_field': expected_field,
                'capture_header_count': len(header_times),
                'driver_timestamp_count': len(driver_times),
                'equal_row_counts_are_not_treated_as_proof_of_sample_alignment': True,
            }
    return report


def _finite_vector(values: Iterable[Any], expected_length: int, name: str) -> list[float]:
    try:
        result = [float(value) for value in values]
    except (TypeError, ValueError) as error:
        raise ValueError(f'{name} must contain numeric values') from error
    if len(result) != expected_length or not all(math.isfinite(value) for value in result):
        raise ValueError(f'{name} must contain {expected_length} finite values')
    return result


def validate_transform_entry(
    entry: dict[str, Any],
    expected_parent: str,
    expected_child: str,
    *,
    allow_pending: bool,
) -> dict[str, Any]:
    if not isinstance(entry, dict):
        raise ValueError('transform entry must be a mapping')
    if entry.get('parent_frame') != expected_parent or entry.get('child_frame') != expected_child:
        raise ValueError(
            f'transform direction must be {expected_parent} <- {expected_child}'
        )
    status = entry.get('status')
    if allow_pending and status == 'pending_physical_measurement':
        if entry.get('translation_m') is not None or entry.get('rotation_xyzw') is not None:
            raise ValueError('pending transforms must not contain guessed values')
        return {
            'status': 'pending_physical_measurement',
            'parent_frame': expected_parent,
            'child_frame': expected_child,
        }
    translation = _finite_vector(entry.get('translation_m', []), 3, 'translation_m')
    quaternion = _finite_vector(entry.get('rotation_xyzw', []), 4, 'rotation_xyzw')
    norm = math.sqrt(sum(value * value for value in quaternion))
    if abs(norm - 1.0) > 1e-6:
        raise ValueError(f'rotation_xyzw must be normalized (norm={norm:.9g})')
    if status == 'defined_by_base_link_datum':
        if (expected_parent, expected_child) != ('base_link', 'laser_frame'):
            raise ValueError(
                'defined_by_base_link_datum is only valid for '
                'base_link -> laser_frame'
            )
        if translation != [0.0, 0.0, 0.0] or quaternion != [0.0, 0.0, 0.0, 1.0]:
            raise ValueError(
                'a transform defined by the base_link datum must be identity'
            )
    if status not in {
        'measured',
        'validated_from_phase8a_tf',
        'validated_from_live_driver_tf',
        'recorded_unvalidated_reference',
        'defined_by_base_link_datum',
    }:
        raise ValueError(f'unsupported transform status {status!r}')
    matrix = entry.get('rotation_matrix')
    if matrix is not None:
        if not isinstance(matrix, list) or len(matrix) != 3:
            raise ValueError('rotation_matrix must be a finite 3x3 matrix')
        matrix_rows = [
            _finite_vector(row, 3, 'rotation_matrix row') for row in matrix
        ]
        quaternion_matrix = [
            rotate_vector_xyzw(quaternion, basis)
            for basis in ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0])
        ]
        expected_matrix = [
            [quaternion_matrix[column][row] for column in range(3)]
            for row in range(3)
        ]
        if any(
            abs(matrix_rows[row][column] - expected_matrix[row][column]) > 1e-6
            for row in range(3)
            for column in range(3)
        ):
            raise ValueError('rotation_matrix does not match rotation_xyzw')
    return {
        'status': status,
        'parent_frame': expected_parent,
        'child_frame': expected_child,
        'translation_m': translation,
        'rotation_xyzw': quaternion,
        'quaternion_norm': norm,
    }


def validate_extrinsics_document(document: dict[str, Any]) -> dict[str, Any]:
    if not isinstance(document, dict):
        raise ValueError('extrinsics document must be a mapping')
    if document.get('schema_version') != 1:
        raise ValueError('unsupported extrinsics schema_version')
    if document.get('transform_convention') != 'parent_from_child':
        raise ValueError('transform_convention must be parent_from_child')
    transforms = document.get('transforms')
    references = document.get('reference_transforms')
    if not isinstance(transforms, dict) or not isinstance(references, dict):
        raise ValueError('transforms and reference_transforms mappings are required')
    result: dict[str, Any] = {'transforms': {}, 'reference_transforms': {}}
    for name, (parent, child) in EXTRINSIC_TRANSFORMS.items():
        if name not in transforms:
            raise ValueError(f'missing transform {name}')
        result['transforms'][name] = validate_transform_entry(
            transforms[name], parent, child, allow_pending=True
        )
    for name, (parent, child) in REFERENCE_TRANSFORMS.items():
        if name not in references:
            raise ValueError(f'missing reference transform {name}')
        result['reference_transforms'][name] = validate_transform_entry(
            references[name], parent, child, allow_pending=False
        )
    result['calibration_ready'] = all(
        item['status'] in {'measured', 'defined_by_base_link_datum'}
        for item in result['transforms'].values()
    )
    return result


def rotate_vector_xyzw(quaternion: Sequence[float], vector: Sequence[float]) -> list[float]:
    q = _finite_vector(quaternion, 4, 'quaternion')
    v = _finite_vector(vector, 3, 'vector')
    norm = math.sqrt(sum(value * value for value in q))
    if abs(norm - 1.0) > 1e-6:
        raise ValueError('quaternion must be normalized')
    x, y, z, w = q
    vx, vy, vz = v
    return [
        (1 - 2 * (y * y + z * z)) * vx + 2 * (x * y - z * w) * vy + 2 * (x * z + y * w) * vz,
        2 * (x * y + z * w) * vx + (1 - 2 * (x * x + z * z)) * vy + 2 * (y * z - x * w) * vz,
        2 * (x * z - y * w) * vx + 2 * (y * z + x * w) * vy + (1 - 2 * (x * x + y * y)) * vz,
    ]


def analyze_rotation_samples(
    rows: Sequence[dict[str, Any]],
    integration_clock: str = 'header',
    bias_rad_s: Sequence[float] | None = None,
    reference_vector: Sequence[float] | None = None,
    reference_angle_deg: float | None = None,
    tolerance_deg: float | None = None,
) -> dict[str, Any]:
    if integration_clock not in {'header', 'callback_monotonic'}:
        raise ValueError('integration_clock must be header or callback_monotonic')
    if not rows:
        raise ValueError('capture contains no gyro samples')
    gyro = [row['gyro_rad_s'] for row in rows]
    if not all(math.isfinite(value) for sample in gyro for value in sample):
        raise ValueError('capture contains non-finite gyro values')
    bias = _finite_vector(bias_rad_s, 3, 'bias_rad_s') if bias_rad_s is not None else [0.0] * 3
    raw_mean = [sum(sample[axis] for sample in gyro) / len(gyro) for axis in range(3)]
    corrected = [[sample[axis] - bias[axis] for axis in range(3)] for sample in gyro]
    corrected_mean = [
        sum(sample[axis] for sample in corrected) / len(corrected) for axis in range(3)
    ]
    if integration_clock == 'header':
        timestamps = [int(row['header_timestamp_ns']) for row in rows]
    else:
        timestamps = [int(row['callback_monotonic_ns_value']) for row in rows]
    timing = timestamp_diagnostics(timestamps)
    strictly_increasing = (
        len(timestamps) >= 2
        and all(current > previous for previous, current in zip(timestamps, timestamps[1:]))
    )
    integrated = [0.0, 0.0, 0.0]
    if strictly_increasing:
        for index in range(1, len(corrected)):
            dt = (timestamps[index] - timestamps[index - 1]) / 1_000_000_000
            for axis in range(3):
                integrated[axis] += (
                    corrected[index - 1][axis] + corrected[index][axis]
                ) * 0.5 * dt
    result: dict[str, Any] = {
        'sample_count': len(rows),
        'integration_clock': integration_clock,
        'timestamp_diagnostics': timing,
        'integration_status': (
            'available'
            if strictly_increasing
            else 'blocked_non_monotonic_or_insufficient_timestamps'
        ),
        'raw_mean_angular_velocity_rad_s': raw_mean,
        'bias_rad_s_applied': bias if bias_rad_s is not None else None,
        'bias_corrected_mean_angular_velocity_rad_s': (
            corrected_mean if bias_rad_s is not None else None
        ),
        'mean_angular_velocity_used_for_integration_rad_s': corrected_mean,
        'integrated_rotation_vector_rad': integrated if strictly_increasing else None,
        'integrated_rotation_vector_deg': (
            [math.degrees(value) for value in integrated] if strictly_increasing else None
        ),
    }
    if reference_vector is None and reference_angle_deg is None and tolerance_deg is None:
        result['physical_reference_comparison'] = {
            'status': 'pending_operator_measurement',
            'note': (
                'Provide a known rotation vector in the IMU frame and measured '
                'angle/tolerance.'
            ),
        }
        return result
    if reference_vector is None or reference_angle_deg is None or tolerance_deg is None:
        raise ValueError(
            'reference_vector, reference_angle_deg, and tolerance_deg must be supplied together'
        )
    axis = _finite_vector(reference_vector, 3, 'reference_vector')
    axis_norm = math.sqrt(sum(value * value for value in axis))
    if axis_norm == 0:
        raise ValueError('reference_vector must be non-zero')
    axis = [value / axis_norm for value in axis]
    if (
        not math.isfinite(reference_angle_deg)
        or not math.isfinite(tolerance_deg)
        or tolerance_deg < 0
    ):
        raise ValueError(
            'reference angle and tolerance must be finite; tolerance cannot be negative'
        )
    if not strictly_increasing:
        result['physical_reference_comparison'] = {
            'status': 'blocked_by_timestamp_order',
            'reference_vector_imu_frame_unit': axis,
            'reference_angle_deg': reference_angle_deg,
        }
        return result
    projection_rad = sum(value * component for value, component in zip(integrated, axis))
    residual = [
        integrated[index] - projection_rad * axis[index] for index in range(3)
    ]
    residual_norm_deg = math.degrees(math.sqrt(sum(value * value for value in residual)))
    angle_error_deg = abs(math.degrees(projection_rad) - reference_angle_deg)
    within_tolerance = (
        angle_error_deg <= tolerance_deg and residual_norm_deg <= tolerance_deg
    )
    result['physical_reference_comparison'] = {
        'status': (
            'bias_correction_pending'
            if bias_rad_s is None
            else (
                'agreement_within_operator_tolerance'
                if within_tolerance
                else 'disagreement'
            )
        ),
        'uncorrected_measurement_comparison': (
            'within_operator_tolerance' if within_tolerance else 'outside_operator_tolerance'
        ),
        'reference_vector_imu_frame_unit': axis,
        'reference_angle_deg': reference_angle_deg,
        'measured_signed_projection_deg': math.degrees(projection_rad),
        'cross_axis_residual_deg': residual_norm_deg,
        'angle_error_deg': angle_error_deg,
        'tolerance_deg': tolerance_deg,
        'bias_corrected': bias_rad_s is not None,
        'note': 'The reference vector must be expressed in the captured IMU frame.',
    }
    return result


def _parse_capture_args(argv: Sequence[str]) -> int:
    parser = argparse.ArgumentParser(
        prog='sensor_calibration_tools capture-gyro',
        description='Record raw Gemini gyro values and untouched message timestamps.',
    )
    parser.add_argument('--run-id', required=True)
    parser.add_argument('--duration-sec', type=float, required=True)
    parser.add_argument('--imu-topic', default='/camera/gyro_accel/sample')
    parser.add_argument('--output-csv', type=Path, required=True)
    parser.add_argument('--time-domain', choices=('device', 'system', 'global'), required=True)
    parser.add_argument('--timestamp-clock-type', choices=('realtime', 'monotonic'), required=True)
    parser.add_argument('--timestamp-stream', choices=('accel', 'gyro'), required=True)
    parser.add_argument('--enable-sync-host-time', choices=('true', 'false'), required=True)
    parser.add_argument('--time-sync-period-sec', type=float, required=True)
    parser.add_argument('--nominal-rate-hz', type=float, default=100.0)
    parser.add_argument('--driver-timestamp-csv', type=Path, required=True)
    args, ros_args = parser.parse_known_args(argv)
    if not math.isfinite(args.duration_sec) or args.duration_sec <= 0:
        parser.error('--duration-sec must be positive and finite')
    if not math.isfinite(args.time_sync_period_sec) or args.time_sync_period_sec <= 0:
        parser.error('--time-sync-period-sec must be positive and finite')
    if not math.isfinite(args.nominal_rate_hz) or args.nominal_rate_hz <= 0:
        parser.error('--nominal-rate-hz must be positive and finite')
    output = args.output_csv.expanduser()
    metadata_path = output.with_suffix('.meta.json')
    if output.exists() or metadata_path.exists():
        parser.error(f'capture output already exists: {output} or {metadata_path}')
    output.parent.mkdir(parents=True, exist_ok=True)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu

    class GyroCaptureNode(Node):
        def __init__(self) -> None:
            super().__init__('gemini_gyro_capture')
            self.started_system_ns = time.time_ns()
            self.started_monotonic_ns = time.monotonic_ns()
            self.sample_count = 0
            self._stream = output.open('x', newline='', encoding='utf-8')
            self._writer = csv.DictWriter(self._stream, fieldnames=CAPTURE_FIELDS)
            self._writer.writeheader()
            self._subscription = self.create_subscription(
                Imu, args.imu_topic, self._record, qos_profile_sensor_data
            )

        def _record(self, message: Any) -> None:
            self.sample_count += 1
            self._writer.writerow(
                {
                    'sample_index': self.sample_count - 1,
                    'header_sec': message.header.stamp.sec,
                    'header_nanosec': message.header.stamp.nanosec,
                    'frame_id': message.header.frame_id,
                    'callback_system_ns': time.time_ns(),
                    'callback_monotonic_ns': time.monotonic_ns(),
                    'gyro_x_rad_s': repr(message.angular_velocity.x),
                    'gyro_y_rad_s': repr(message.angular_velocity.y),
                    'gyro_z_rad_s': repr(message.angular_velocity.z),
                }
            )
            if self.sample_count % 100 == 0:
                self._stream.flush()

        def finish(self, termination: str) -> None:
            self._stream.flush()
            self._stream.close()
            metadata = {
                'run_id': args.run_id,
                'configuration': {
                    'time_domain': args.time_domain,
                    'timestamp_clock_type': args.timestamp_clock_type,
                    'timestamp_stream': args.timestamp_stream,
                    'enable_sync_host_time': args.enable_sync_host_time == 'true',
                    'time_sync_period_sec': args.time_sync_period_sec,
                    'nominal_rate_hz': args.nominal_rate_hz,
                    'imu_topic': args.imu_topic,
                },
                'driver_timestamp_csv': str(args.driver_timestamp_csv.expanduser()),
                'capture_csv': str(output),
                'started_system_ns': self.started_system_ns,
                'started_monotonic_ns': self.started_monotonic_ns,
                'finished_system_ns': time.time_ns(),
                'finished_monotonic_ns': time.monotonic_ns(),
                'sample_count': self.sample_count,
                'termination': termination,
                'timestamp_handling': 'ROS header sec/nanosec are recorded unchanged.',
            }
            _write_json_exclusive(metadata_path, metadata)

    rclpy.init(args=ros_args)
    node = GyroCaptureNode()
    termination = 'duration_elapsed'
    deadline = time.monotonic() + args.duration_sec
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=min(0.1, deadline - time.monotonic()))
    except KeyboardInterrupt:
        termination = 'interrupted'
    finally:
        node.finish(termination)
        node.destroy_node()
        rclpy.shutdown()
    print(f'Recorded {node.sample_count} raw gyro samples to {output}')
    return 0


def _parse_timestamp_args(argv: Sequence[str]) -> int:
    parser = argparse.ArgumentParser(
        prog='sensor_calibration_tools analyze-timestamps',
        description='Analyze raw capture and Orbbec timestamp CSVs without rewriting them.',
    )
    parser.add_argument('--capture-csv', action='append', type=Path, required=True)
    parser.add_argument('--output-json', type=Path, required=True)
    args = parser.parse_args(argv)
    reports = []
    for capture in args.capture_csv:
        _, metadata = _read_capture(capture.expanduser())
        nominal = float(metadata['configuration']['nominal_rate_hz'])
        reports.append(_capture_timestamp_report(capture.expanduser(), nominal))
    result = {
        'report_type': 'gemini_imu_timestamp_comparison',
        'runs': reports,
        'cross_run_summary': [
            {
                'run_id': report['run_id'],
                'time_domain': report['configuration']['time_domain'],
                'timestamp_clock_type': report['configuration']['timestamp_clock_type'],
                'enable_sync_host_time': report['configuration']['enable_sync_host_time'],
                'header_timestamp': {
                    'duplicates': report['header_timestamp']['duplicate_intervals'],
                    'backward': report['header_timestamp']['backward_intervals'],
                    'gaps': report['header_timestamp']['gaps_above_threshold'],
                },
                'selected_domain_header_comparison': report.get(
                    'selected_domain_header_comparison'
                ),
            }
            for report in reports
        ],
        'timestamp_policy': 'No timestamp is sorted, corrected, or rewritten.',
    }
    _write_json_exclusive(args.output_json.expanduser(), result)
    print(json.dumps(result, indent=2, allow_nan=False))
    return 0


def _parse_rotation_args(argv: Sequence[str]) -> int:
    parser = argparse.ArgumentParser(
        prog='sensor_calibration_tools analyze-rotation',
        description='Integrate captured gyro samples and compare to an operator reference.',
    )
    parser.add_argument('--capture-csv', type=Path, required=True)
    parser.add_argument('--output-json', type=Path, required=True)
    parser.add_argument(
        '--integration-clock', choices=('header', 'callback_monotonic'), default='header'
    )
    parser.add_argument('--bias-rad-s', nargs=3, type=float)
    parser.add_argument('--reference-vector', nargs=3, type=float)
    parser.add_argument('--reference-angle-deg', type=float)
    parser.add_argument('--tolerance-deg', type=float)
    args = parser.parse_args(argv)
    rows, metadata = _read_capture(args.capture_csv.expanduser())
    report = {
        'report_type': 'gemini_gyro_rotation_validation',
        'run_id': metadata['run_id'],
        'configuration': metadata['configuration'],
        'capture_csv': str(args.capture_csv.expanduser()),
        'capture_sha256': _sha256(args.capture_csv.expanduser()),
        **analyze_rotation_samples(
            rows,
            integration_clock=args.integration_clock,
            bias_rad_s=args.bias_rad_s,
            reference_vector=args.reference_vector,
            reference_angle_deg=args.reference_angle_deg,
            tolerance_deg=args.tolerance_deg,
        ),
    }
    _write_json_exclusive(args.output_json.expanduser(), report)
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0


def _parse_extrinsics_args(argv: Sequence[str]) -> int:
    parser = argparse.ArgumentParser(
        prog='sensor_calibration_tools validate-extrinsics',
        description='Validate calibration YAML only; this command never publishes TF.',
    )
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--require-measured', action='store_true')
    args = parser.parse_args(argv)
    with args.config.expanduser().open(encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    result = validate_extrinsics_document(document)
    print(json.dumps(result, indent=2, allow_nan=False))
    if args.require_measured and not result['calibration_ready']:
        return 2
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    arguments = list(sys.argv[1:] if argv is None else argv)
    if not arguments or arguments[0] in {'-h', '--help'}:
        print(
            'Usage: sensor_calibration_tools '
            '{capture-gyro|analyze-timestamps|analyze-rotation|validate-extrinsics} ...'
        )
        return 0
    command, remaining = arguments[0], arguments[1:]
    commands = {
        'capture-gyro': _parse_capture_args,
        'analyze-timestamps': _parse_timestamp_args,
        'analyze-rotation': _parse_rotation_args,
        'validate-extrinsics': _parse_extrinsics_args,
    }
    if command not in commands:
        raise SystemExit(f'unknown command {command!r}')
    return commands[command](remaining)


if __name__ == '__main__':
    raise SystemExit(main())
