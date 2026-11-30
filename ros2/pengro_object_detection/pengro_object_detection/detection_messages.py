"""ROS message conversion and marker helpers for validated detections."""

from copy import deepcopy
import math

from geometry_msgs.msg import Point
from pengro_interfaces.msg import ObjectDetection, ObjectDetectionArray
from visualization_msgs.msg import Marker, MarkerArray


_RECTANGLE_CLASSIFICATIONS = {'Possible Table', 'Rectangular Object'}
_MARKER_NAMESPACE = 'pengro_detections'


def detection_from_fit(header, object_id, classification, fit):
    """Create a detection message only for finite, validated rectangles."""
    if (fit is None or not fit.rectangle_valid
            or classification not in _RECTANGLE_CLASSIFICATIONS):
        return None

    values = (
        fit.center_x,
        fit.center_y,
        fit.length,
        fit.width,
        fit.angle,
    )
    if not all(math.isfinite(value) for value in values):
        return None
    if fit.length <= 0 or fit.width <= 0:
        return None

    detection = ObjectDetection()
    detection.header = deepcopy(header)
    detection.object_id = object_id
    detection.classification = classification
    detection.position_x = fit.center_x
    detection.position_y = fit.center_y
    detection.length = fit.length
    detection.width = fit.width
    detection.perimeter = 2.0 * (fit.length + fit.width)
    detection.orientation = fit.angle
    detection.rectangle_valid = True
    if fit.observed_boundary:
        detection.boundary = [
            Point(x=point[0], y=point[1], z=0.0)
            for point in fit.observed_boundary
        ]
    else:
        cosine = math.cos(fit.angle)
        sine = math.sin(fit.angle)
        local_corners = (
            (-fit.length / 2, -fit.width / 2),
            (fit.length / 2, -fit.width / 2),
            (fit.length / 2, fit.width / 2),
            (-fit.length / 2, fit.width / 2),
        )
        detection.boundary = [
            Point(
                x=fit.center_x + x * cosine - y * sine,
                y=fit.center_y + x * sine + y * cosine,
                z=0.0,
            )
            for x, y in local_corners
        ]
    return detection


def detection_array(header, detections):
    """Build a stamped array, including a real empty result when appropriate."""
    message = ObjectDetectionArray()
    message.header = deepcopy(header)
    message.detections = list(detections)
    return message


def marker_array(header, detections, previous_marker_ids=(),
                 detection_metadata=()):
    """Build boundary/text markers and delete IDs absent from this scan."""
    markers = MarkerArray()
    active_ids = set()
    for index, detection in enumerate(detections):
        if not detection.rectangle_valid or len(detection.boundary) < 3:
            continue

        boundary_id = index * 2
        label_id = boundary_id + 1
        active_ids.update((boundary_id, label_id))
        color = _marker_color(detection.classification)
        metadata = (
            detection_metadata[index]
            if index < len(detection_metadata) else None
        )
        partial = (
            metadata is not None
            and metadata.get('validation_status') == 'PARTIALLY_VALIDATED'
        )

        boundary = Marker()
        boundary.header = deepcopy(header)
        boundary.ns = _MARKER_NAMESPACE
        boundary.id = boundary_id
        boundary.type = Marker.LINE_STRIP
        boundary.action = Marker.ADD
        boundary.pose.orientation.w = 1.0
        boundary.scale.x = 0.025
        boundary.lifetime.sec = 1
        boundary.color.r, boundary.color.g, boundary.color.b, boundary.color.a = color
        boundary.points = [deepcopy(point) for point in detection.boundary]
        if not partial:
            boundary.points.append(deepcopy(detection.boundary[0]))
        markers.markers.append(boundary)

        label = Marker()
        label.header = deepcopy(header)
        label.ns = _MARKER_NAMESPACE
        label.id = label_id
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = detection.position_x
        label.pose.position.y = detection.position_y
        label.pose.position.z = 0.1
        label.pose.orientation.w = 1.0
        label.scale.z = 0.15
        label.lifetime.sec = 1
        label.color.r, label.color.g, label.color.b, label.color.a = color

        geometry_label = ''
        if metadata is not None:
            geometry_label = (
                f'{metadata["validation_status"]} '
                f'confidence={metadata["confidence"]:.2f} | '
                f'dimensions={metadata["dimension_status"]} | '
                f'position={"ESTIMATED" if metadata["position_estimated"] else "MEASURED"} | '
                f'perimeter={"ESTIMATED" if metadata["perimeter_estimated"] else "MEASURED"} | '
            )
        label.text = geometry_label + (
            f'{detection.classification} | '
            f'{detection.length:.2f} x {detection.width:.2f} m | '
            f'P={detection.perimeter:.2f} m'
        )
        markers.markers.append(label)

    for stale_id in sorted(set(previous_marker_ids) - active_ids):
        marker = Marker()
        marker.header = deepcopy(header)
        marker.ns = _MARKER_NAMESPACE
        marker.id = stale_id
        marker.action = Marker.DELETE
        markers.markers.append(marker)

    return markers, active_ids


def _marker_color(classification):
    if classification == 'Possible Table':
        return 1.0, 0.72, 0.25, 1.0
    return 0.3, 0.82, 0.9, 1.0
