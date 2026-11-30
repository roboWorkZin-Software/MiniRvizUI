"""Tests for converting validated geometry into ROS detection messages."""

import math

import numpy as np

from pengro_object_detection.detection_messages import (
    detection_array,
    detection_from_fit,
    marker_array,
)
from pengro_object_detection.rectangle_geometry import (
    classify_object,
    fit_rectangle,
    RectangleFit,
)
from std_msgs.msg import Header
from visualization_msgs.msg import Marker


def make_header():
    header = Header()
    header.stamp.sec = 123
    header.stamp.nanosec = 456
    header.frame_id = 'laser_frame'
    return header


def make_valid_fit():
    return RectangleFit(
        center_x=2.0,
        center_y=1.0,
        length=2.0,
        width=1.0,
        angle=math.pi / 2,
        straightness_valid=True,
        parallel_sides_valid=True,
        corner_angles_valid=True,
        rectangle_valid=True,
    )


def make_detection():
    return detection_from_fit(
        make_header(),
        'cluster_1',
        'Rectangular Object',
        make_valid_fit(),
    )


def test_detection_message_contains_frame_dimensions_and_boundary():
    detection = make_detection()

    assert detection is not None
    assert detection.header.frame_id == 'laser_frame'
    assert detection.header.stamp.sec == 123
    assert detection.object_id == 'cluster_1'
    assert detection.classification == 'Rectangular Object'
    assert detection.rectangle_valid
    assert detection.position_x == 2.0
    assert detection.position_y == 1.0
    assert detection.length == 2.0
    assert detection.width == 1.0
    assert detection.perimeter == 6.0
    assert abs(detection.orientation - math.pi / 2) < 1e-12
    assert len(detection.boundary) == 4
    assert abs(detection.boundary[0].x - 2.5) < 1e-12
    assert abs(detection.boundary[0].y) < 1e-12


def test_unvalidated_geometry_is_not_converted_to_a_detection():
    invalid_fit = RectangleFit(
        center_x=0.0,
        center_y=0.0,
        length=1.0,
        width=0.5,
        angle=0.0,
        straightness_valid=False,
        parallel_sides_valid=False,
        corner_angles_valid=False,
        rectangle_valid=False,
    )

    assert detection_from_fit(
        make_header(),
        'cluster_2',
        'Other Object',
        invalid_fit,
    ) is None


def test_measured_rectangle_geometry_converts_to_a_detection_in_scan_frame():
    length = 1.2
    width = 0.75
    angle = 0.25
    center = np.array((1.5, -0.8))
    long_side = np.linspace(-length / 2, length / 2, 20)
    short_side = np.linspace(-width / 2, width / 2, 20)
    points = np.vstack((
        np.column_stack((long_side, np.full(20, -width / 2))),
        np.column_stack((long_side, np.full(20, width / 2))),
        np.column_stack((np.full(20, -length / 2), short_side)),
        np.column_stack((np.full(20, length / 2), short_side)),
    ))
    rotation = np.array((
        (math.cos(angle), -math.sin(angle)),
        (math.sin(angle), math.cos(angle)),
    ))
    fit = fit_rectangle(points @ rotation.T + center)
    assert fit is not None and fit.rectangle_valid
    classification = classify_object(fit, 0.75, 1.4, 0.6, 0.95, 1.1, 2.2)

    detection = detection_from_fit(
        make_header(),
        'cluster_1',
        classification,
        fit,
    )

    assert detection is not None
    assert detection.classification == 'Possible Table'
    assert abs(detection.position_x - center[0]) < 0.02
    assert abs(detection.position_y - center[1]) < 0.02
    assert abs(detection.length - length) < 0.02
    assert abs(detection.width - width) < 0.02


def test_detection_array_preserves_header_and_real_empty_result():
    message = detection_array(make_header(), [])

    assert message.header.frame_id == 'laser_frame'
    assert message.header.stamp.sec == 123
    assert message.detections == []


def test_markers_are_unique_and_stale_marker_ids_are_deleted():
    detection = make_detection()

    markers, active_ids = marker_array(
        make_header(),
        [detection],
        previous_marker_ids={0, 1, 2, 3},
    )

    assert active_ids == {0, 1}
    assert len(markers.markers) == 4
    boundary, label, *deletes = markers.markers
    assert (boundary.id, label.id) == (0, 1)
    assert boundary.action == Marker.ADD
    assert boundary.type == Marker.LINE_STRIP
    assert boundary.lifetime.sec == 1
    assert len(boundary.points) == 5
    assert label.action == Marker.ADD
    assert label.type == Marker.TEXT_VIEW_FACING
    assert 'Rectangular Object' in label.text
    assert {(marker.id, marker.action) for marker in deletes} == {
        (2, Marker.DELETE),
        (3, Marker.DELETE),
    }


def test_empty_detections_only_delete_previous_markers():
    message = detection_array(make_header(), [])
    markers, active_ids = marker_array(
        message.header,
        message.detections,
        previous_marker_ids={0, 1},
    )

    assert message.detections == []
    assert active_ids == set()
    assert [(marker.id, marker.action) for marker in markers.markers] == [
        (0, Marker.DELETE),
        (1, Marker.DELETE),
    ]


def test_partial_detection_keeps_open_boundary_and_estimation_metadata():
    horizontal = np.column_stack((
        np.linspace(-1.0, 0.0, 20),
        np.zeros(20),
    ))
    vertical = np.column_stack((
        np.zeros(20),
        np.linspace(0.0, 0.75, 20),
    ))
    fit = fit_rectangle(np.vstack((horizontal, vertical)))

    assert fit is not None and fit.rectangle_valid
    assert fit.validation_status == 'PARTIALLY_VALIDATED'
    assert fit.dimension_status == 'ESTIMATED_FROM_VISIBLE_SIDES'
    assert len(fit.measured_side_lengths) == 2
    detection = detection_from_fit(
        make_header(),
        'cluster_3',
        'Rectangular Object',
        fit,
    )
    markers, active_ids = marker_array(
        make_header(),
        [detection],
        detection_metadata=[{
            'validation_status': fit.validation_status,
            'confidence': fit.geometry_confidence,
            'dimension_status': fit.dimension_status,
            'position_estimated': fit.position_estimated,
            'perimeter_estimated': fit.perimeter_estimated,
        }],
    )

    assert len(detection.boundary) == 3
    assert active_ids == {0, 1}
    boundary, label = markers.markers
    assert len(boundary.points) == 3
    assert boundary.points[0] != boundary.points[-1]
    assert 'PARTIALLY_VALIDATED' in label.text
    assert 'ESTIMATED_FROM_VISIBLE_SIDES' in label.text
    assert 'position=ESTIMATED' in label.text
    assert 'perimeter=ESTIMATED' in label.text
