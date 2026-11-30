"""ROS 2 node for LiDAR clustering and geometric object classification."""

from collections import Counter
from copy import deepcopy
import math
import time

from pengro_interfaces.msg import ObjectDetectionArray
from pengro_object_detection.detection_messages import (
    detection_array,
    detection_from_fit,
    marker_array,
)
from pengro_object_detection.object_classifier import (
    classify_fit,
    table_candidate_rejection_reasons,
    TableClassificationConfig,
)
from pengro_object_detection.object_tracking import ObjectTracker
from pengro_object_detection.rectangle_geometry import (
    calculate_pca_bounding_box,
    euclidean_clustering,
    extract_points,
    fit_rectangle,
    RectangleValidationConfig,
)
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    HistoryPolicy,
    qos_profile_sensor_data,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import MarkerArray


class LidarProcessor(Node):
    """Cluster real LaserScan returns and validate rectangular geometry."""

    def __init__(self):
        super().__init__('lidar_processor')

        self.declare_parameter('cluster_distance_m', 0.15)
        self.declare_parameter('min_cluster_points', 4)
        self.declare_parameter('max_cluster_points', 100)
        self.cluster_distance = float(
            self.get_parameter('cluster_distance_m').value
        )
        self.min_cluster_points = int(
            self.get_parameter('min_cluster_points').value
        )
        self.max_cluster_points = int(
            self.get_parameter('max_cluster_points').value
        )
        if (not math.isfinite(self.cluster_distance)
                or self.cluster_distance <= 0
                or self.min_cluster_points < 1
                or self.max_cluster_points < self.min_cluster_points):
            raise ValueError('invalid LiDAR clustering parameters')

        self.declare_parameter('table_min_length_m', 0.75)
        self.declare_parameter('table_max_length_m', 1.40)
        self.declare_parameter('table_min_width_m', 0.60)
        self.declare_parameter('table_max_width_m', 0.95)
        self.declare_parameter('table_min_aspect_ratio', 1.0)
        self.declare_parameter('table_max_aspect_ratio', 2.2)
        self.declare_parameter('table_min_perimeter_m', 2.7)
        self.declare_parameter('table_max_perimeter_m', 4.7)
        self.declare_parameter('table_min_geometry_confidence', 0.35)
        self.declare_parameter('table_min_observed_sides', 2)
        self.declare_parameter('table_confirmation_scans', 3)
        self.declare_parameter('diagnostics_log_interval_s', 1.0)
        self.declare_parameter('max_detection_range_m', 8.0)
        self.table_confirmation_scans = int(
            self.get_parameter('table_confirmation_scans').value
        )
        self.diagnostics_log_interval = float(
            self.get_parameter('diagnostics_log_interval_s').value
        )
        self._last_diagnostic_log_time = 0.0
        if self.table_confirmation_scans < 1:
            raise ValueError('table_confirmation_scans must be at least 1')
        if (not math.isfinite(self.diagnostics_log_interval)
                or self.diagnostics_log_interval <= 0):
            raise ValueError(
                'diagnostics_log_interval_s must be finite and positive'
            )
        self.max_detection_range = float(
            self.get_parameter('max_detection_range_m').value
        )
        if (not math.isfinite(self.max_detection_range)
                or self.max_detection_range <= 0):
            raise ValueError('max_detection_range_m must be finite and positive')
        self.classification_config = TableClassificationConfig(
            min_length=float(self.get_parameter('table_min_length_m').value),
            max_length=float(self.get_parameter('table_max_length_m').value),
            min_width=float(self.get_parameter('table_min_width_m').value),
            max_width=float(self.get_parameter('table_max_width_m').value),
            min_aspect_ratio=float(
                self.get_parameter('table_min_aspect_ratio').value
            ),
            max_aspect_ratio=float(
                self.get_parameter('table_max_aspect_ratio').value
            ),
            min_perimeter=float(
                self.get_parameter('table_min_perimeter_m').value
            ),
            max_perimeter=float(
                self.get_parameter('table_max_perimeter_m').value
            ),
            min_geometry_confidence=float(
                self.get_parameter('table_min_geometry_confidence').value
            ),
            min_observed_sides=int(
                self.get_parameter('table_min_observed_sides').value
            ),
        )
        self.table_min_length = self.classification_config.min_length
        self.table_max_length = self.classification_config.max_length
        self.table_min_width = self.classification_config.min_width
        self.table_max_width = self.classification_config.max_width
        self.min_aspect_ratio = self.classification_config.min_aspect_ratio
        self.max_aspect_ratio = self.classification_config.max_aspect_ratio

        self.declare_parameter('rectangle_line_tolerance_m', 0.04)
        self.declare_parameter('rectangle_parallel_tolerance_degrees', 12.0)
        self.declare_parameter('rectangle_corner_tolerance_degrees', 15.0)
        self.declare_parameter('rectangle_corner_join_tolerance_m', 0.04)
        self.declare_parameter('rectangle_min_side_points', 3)
        self.declare_parameter('rectangle_min_side_coverage', 0.55)
        self.declare_parameter('rectangle_angle_step_degrees', 0.5)
        self.declare_parameter('rectangle_min_opposite_side_separation_m', 0.07)
        self.declare_parameter('tracking_max_match_distance_m', 0.45)
        self.declare_parameter('tracking_max_age_seconds', 1.5)
        self.object_tracker = ObjectTracker(
            max_match_distance=float(
                self.get_parameter('tracking_max_match_distance_m').value
            ),
            max_age_seconds=float(
                self.get_parameter('tracking_max_age_seconds').value
            ),
        )
        self.rectangle_config = RectangleValidationConfig(
            line_tolerance=float(
                self.get_parameter('rectangle_line_tolerance_m').value
            ),
            parallel_tolerance_degrees=float(
                self.get_parameter(
                    'rectangle_parallel_tolerance_degrees'
                ).value
            ),
            corner_tolerance_degrees=float(
                self.get_parameter(
                    'rectangle_corner_tolerance_degrees'
                ).value
            ),
            corner_join_tolerance=float(
                self.get_parameter('rectangle_corner_join_tolerance_m').value
            ),
            min_side_points=int(
                self.get_parameter('rectangle_min_side_points').value
            ),
            min_side_coverage=float(
                self.get_parameter('rectangle_min_side_coverage').value
            ),
            angle_step_degrees=float(
                self.get_parameter('rectangle_angle_step_degrees').value
            ),
            min_opposite_side_separation=float(
                self.get_parameter(
                    'rectangle_min_opposite_side_separation_m'
                ).value
            ),
        )

        scan_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        marker_qos = QoSProfile(depth=10)
        self._detection_publisher = self.create_publisher(
            ObjectDetectionArray,
            '/pengro/detections',
            qos_profile_sensor_data,
        )
        self._marker_publisher = self.create_publisher(
            MarkerArray,
            '/pengro/detections/markers',
            marker_qos,
        )
        self._active_marker_ids = set()
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            scan_qos,
        )
        self.get_logger().info(
            'LiDAR rectangle validation started '
            f'(table size={self.classification_config.min_length:.2f}-'
            f'{self.classification_config.max_length:.2f} x '
            f'{self.classification_config.min_width:.2f}-'
            f'{self.classification_config.max_width:.2f} m, '
            f'min aspect={self.classification_config.min_aspect_ratio:.2f}, '
            f'min observed sides='
            f'{self.classification_config.min_observed_sides}, '
            f'table confirmation={self.table_confirmation_scans} scans, '
            f'line tolerance={self.rectangle_config.line_tolerance:.3f} m, '
            f'parallel tolerance='
            f'{self.rectangle_config.parallel_tolerance_degrees:.1f} deg, '
            f'corner tolerance='
            f'{self.rectangle_config.corner_tolerance_degrees:.1f} deg, '
            f'corner join tolerance='
            f'{self.rectangle_config.corner_join_tolerance:.3f} m)'
        )

    def scan_callback(self, msg):
        """Process valid points from the real /scan topic."""
        header = deepcopy(msg.header)
        if not header.frame_id:
            header.frame_id = 'laser_frame'
        points = extract_points(msg)
        cluster_rejections = Counter()
        clusters = self.euclidean_clustering(points, cluster_rejections)

        detections = []
        detection_metadata = []
        object_diagnostics = []
        valid_objects = []
        geometry_rejected = 0
        out_of_range = 0
        table_candidate_rejected = 0
        table_candidate_rejections = Counter()
        geometry_rejections = Counter()
        range_rejections = Counter()
        for cluster in clusters:
            if min(
                math.hypot(float(point[0]), float(point[1]))
                for point in cluster
            ) > self.max_detection_range:
                out_of_range += 1
                range_rejections[
                    f'cluster farther than {self.max_detection_range:.2f} m'
                ] += 1
                continue
            fit = fit_rectangle(cluster, self.rectangle_config)
            if fit is None:
                geometry_rejected += 1
                geometry_rejections[
                    'rectangle fit unavailable for cluster'
                ] += 1
                continue
            if not fit.rectangle_valid:
                geometry_rejected += 1
                for reason in table_candidate_rejection_reasons(
                    fit,
                    self.classification_config,
                ):
                    geometry_rejections[reason] += 1
                continue

            classification = classify_fit(fit, self.classification_config)
            if classification != 'Possible Table':
                table_candidate_rejected += 1
                for reason in table_candidate_rejection_reasons(
                    fit,
                    self.classification_config,
                ):
                    table_candidate_rejections[reason] += 1
            valid_objects.append((fit, classification))

        table_candidate_flags = [
            classification == 'Possible Table'
            for _, classification in valid_objects
        ]
        object_ids = self.object_tracker.update(
            [fit for fit, _ in valid_objects],
            header.frame_id,
            table_candidates=table_candidate_flags,
        )
        table_candidates = sum(table_candidate_flags)
        pending_table_candidates = 0
        for (fit, candidate_classification), object_id in zip(
            valid_objects,
            object_ids,
        ):
            classification = candidate_classification
            if classification == 'Possible Table':
                if (self.object_tracker.table_candidate_hits(object_id)
                        < self.table_confirmation_scans):
                    classification = 'Rectangular Object'
                    pending_table_candidates += 1

            detection = detection_from_fit(
                header,
                object_id,
                classification,
                fit,
            )
            if detection is not None:
                detections.append(detection)
                detection_metadata.append({
                    'validation_status': fit.validation_status,
                    'confidence': fit.geometry_confidence,
                    'dimension_status': fit.dimension_status,
                    'position_estimated': fit.position_estimated,
                    'perimeter_estimated': fit.perimeter_estimated,
                })
                area = fit.length * fit.width
                area_label = (
                    f'{area:.2f} m^2'
                    if fit.geometry_mode == 'full'
                    else f'~{area:.2f} m^2 (estimated)'
                )
                object_diagnostics.append(
                    f'{object_id}:{classification} '
                    f'L={fit.length:.2f}m W={fit.width:.2f}m '
                    f'P={2 * (fit.length + fit.width):.2f}m '
                    f'Area={area_label} '
                    f'Sides={fit.observed_side_count}/4 '
                    f'Confidence={fit.geometry_confidence:.2f} '
                    f'Geometry={fit.validation_status}'
                )

        rejection_reasons = Counter()
        for reason, count in cluster_rejections.items():
            rejection_reasons[f'clustering: {reason}'] += count
        for reason, count in geometry_rejections.items():
            rejection_reasons[f'geometry: {reason}'] += count
        for reason, count in range_rejections.items():
            rejection_reasons[f'range: {reason}'] += count
        for reason, count in table_candidate_rejections.items():
            rejection_reasons[f'table gate: {reason}'] += count

        self._publish_detections(header, detections, detection_metadata)
        self._log_detection_pipeline(
            scan_points=len(points),
            clusters=len(clusters),
            rectangular_candidates=len(valid_objects),
            table_candidates=table_candidates,
            pending_table_candidates=pending_table_candidates,
            published_detections=len(detections),
            possible_tables=sum(
                detection.classification == 'Possible Table'
                for detection in detections
            ),
            rectangular_objects=sum(
                detection.classification == 'Rectangular Object'
                for detection in detections
            ),
            geometry_rejected=geometry_rejected,
            table_candidate_rejected=table_candidate_rejected,
            out_of_range=out_of_range,
            rejected_clusters=sum(cluster_rejections.values()),
            serialization_rejected=len(valid_objects) - len(detections),
            rejection_reasons=rejection_reasons,
            object_diagnostics=object_diagnostics,
        )

    def _log_detection_pipeline(
        self,
        scan_points,
        clusters,
        rectangular_candidates,
        table_candidates,
        pending_table_candidates,
        published_detections,
        possible_tables,
        rectangular_objects,
        geometry_rejected,
        table_candidate_rejected,
        out_of_range,
        rejected_clusters,
        serialization_rejected,
        rejection_reasons,
        object_diagnostics,
    ):
        now = time.monotonic()
        if now - self._last_diagnostic_log_time < self.diagnostics_log_interval:
            return
        self._last_diagnostic_log_time = now

        published_objects = '; '.join(object_diagnostics) or 'none'
        reason_summary = '; '.join(
            f'{reason} x{count}'
            for reason, count in sorted(rejection_reasons.items())
        ) or 'none'
        rejected_candidates = (
            rejected_clusters
            + geometry_rejected
            + out_of_range
            + serialization_rejected
        )
        self.get_logger().info(
            'Detection pipeline | '
            '/pengro/detections [pengro_interfaces/msg/ObjectDetectionArray] | '
            f'RawLiDARPoints={scan_points} Clusters={clusters} '
            f'RectangularCandidates={rectangular_candidates} '
            f'TableCandidates={table_candidates} '
            f'PendingTableConfirmation={pending_table_candidates} '
            f'PossibleTables={possible_tables} '
            f'RectangularObjects={rectangular_objects} '
            f'RejectedCandidates={rejected_candidates} '
            f'GeometryRejected={geometry_rejected} '
            f'TableCandidateRejected={table_candidate_rejected} '
            f'OutOfRange={out_of_range} '
            f'SerializationRejected={serialization_rejected} | '
            f'RejectionReasons=[{reason_summary}] | '
            f'Objects=[{published_objects}]'
        )

    def _publish_detections(self, header, detections, detection_metadata=()):
        message = detection_array(header, detections)
        markers, active_marker_ids = marker_array(
            header,
            detections,
            self._active_marker_ids,
            detection_metadata=detection_metadata,
        )
        self._detection_publisher.publish(message)
        self._marker_publisher.publish(markers)
        self._active_marker_ids = active_marker_ids

    def _log_unmeasurable_cluster(self, cluster_id, point_count, reason):
        self.get_logger().info(
            f'Cluster {cluster_id} | Points={point_count} | '
            'Length=unknown | Width=unknown | Angle=unknown | '
            'Perimeter=unknown | Straightness=INVALID | Parallel=INVALID | '
            'CornerAngles=INVALID | Rectangle=INVALID | '
            f'Classification=Unknown | Reason={reason}'
        )

    def _log_rejected_cluster(self, cluster_id, cluster, fit, reason=None):
        if fit is None:
            side_diagnostics = 'unavailable'
            rejection_reason = reason or 'rectangle fit unavailable'
        else:
            side_diagnostics = '; '.join(fit.side_diagnostics) or 'unavailable'
            rejection_reason = (
                '; '.join(fit.failure_reasons)
                or 'rectangle_valid=False without a reported failure reason'
            )

        self.get_logger().warning(
            f'REJECTED CLUSTER {cluster_id} | Points={len(cluster)} | '
            f'ObservedSides={fit.observed_side_count if fit else 0}/4 | '
            f'SideDiagnostics=[{side_diagnostics}] | '
            f'Rejection reason: {rejection_reason}'
        )

    @staticmethod
    def _validation_label(valid):
        return 'VALID' if valid else 'INVALID'

    def calculate_oriented_box(self, cluster):
        """Preserve the PCA bounding-box helper for existing callers."""
        return calculate_pca_bounding_box(cluster)

    def classify_table(self, length, width):
        """Apply the existing dimensions as preliminary table thresholds."""
        if length < width:
            length, width = width, length
        if not (
            self.table_min_length <= length <= self.table_max_length
            and self.table_min_width <= width <= self.table_max_width
        ):
            return False
        aspect_ratio = length / width
        return self.min_aspect_ratio <= aspect_ratio <= self.max_aspect_ratio

    def euclidean_clustering(self, points, rejection_counts=None):
        """Preserve the existing clustering limits and distance threshold."""
        return euclidean_clustering(
            points,
            distance_threshold=self.cluster_distance,
            min_points=self.min_cluster_points,
            max_points=self.max_cluster_points,
            rejection_counts=rejection_counts,
        )


def main(args=None):
    """Run the ROS 2 LiDAR processor."""
    rclpy.init(args=args)
    node = LidarProcessor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
