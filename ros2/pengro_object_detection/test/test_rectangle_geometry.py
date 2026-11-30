"""Synthetic-only tests for LiDAR rectangle geometry validation."""

import math
from types import SimpleNamespace

import numpy as np

from pengro_object_detection.rectangle_geometry import (
    _segments_are_duplicate,
    calculate_pca_bounding_box,
    classify_object,
    euclidean_clustering,
    extract_points,
    fit_rectangle,
    RectangleValidationConfig,
)

CLUSTER_4 = np.array((
    (-0.2304, 0.4762),
    (-0.3621, 0.4351),
    (-0.4347, 0.4294),
    (-0.3916, 0.4265),
    (-0.3338, 0.4434),
    (-0.3073, 0.4525),
    (-0.2808, 0.4601),
    (-0.2557, 0.4688),
), dtype=np.float64)


def rectangle_points(length=1.2, width=0.75, angle=0.0, samples=25,
                     noise=0.0, seed=7, visible_sides=(0, 1, 2, 3)):
    """Create test-only points along selected rectangle boundaries."""
    long_side = np.linspace(-length / 2, length / 2, samples)
    short_side = np.linspace(-width / 2, width / 2, samples)
    sides = (
        np.column_stack((long_side, np.full(samples, -width / 2))),
        np.column_stack((long_side, np.full(samples, width / 2))),
        np.column_stack((np.full(samples, -length / 2), short_side)),
        np.column_stack((np.full(samples, length / 2), short_side)),
    )
    points = np.vstack([sides[index] for index in visible_sides])
    rotation = np.array((
        (math.cos(angle), -math.sin(angle)),
        (math.sin(angle), math.cos(angle)),
    ))
    points = points @ rotation.T
    if noise:
        points += np.random.default_rng(seed).normal(
            0.0, noise, points.shape
        )
    return points


def table_classification(fit):
    return classify_object(fit, 0.75, 1.40, 0.60, 0.95, 1.0, 2.2)


def two_side_corner(side_angle=math.pi / 2, samples=20, noise=0.0, gap=0.0,
                    first_length=1.0, second_length=0.75):
    first = np.column_stack((
        np.linspace(-first_length, 0.0, samples),
        np.zeros(samples),
    ))
    second_distances = np.linspace(gap, second_length, samples)
    second = np.column_stack((
        second_distances * math.cos(side_angle),
        second_distances * math.sin(side_angle),
    ))
    points = np.vstack((first, second))
    if noise:
        points += np.random.default_rng(11).normal(0.0, noise, points.shape)
    return points


def test_perfect_rectangle_has_four_valid_sides_and_table_dimensions():
    fit = fit_rectangle(rectangle_points(angle=0.31))

    assert fit is not None
    assert fit.rectangle_valid
    assert fit.observed_side_count == 4
    assert fit.geometry_mode == 'full'
    assert fit.straightness_valid
    assert fit.parallel_sides_valid
    assert fit.corner_angles_valid
    assert abs(fit.length - 1.2) < 1e-6
    assert abs(fit.width - 0.75) < 1e-6
    assert math.isclose(2.0 * (fit.length + fit.width), 3.9, abs_tol=1e-6)
    assert abs(fit.angle - 0.31) < math.radians(0.5)
    assert table_classification(fit) == 'Possible Table'
    assert {line[0] for line in fit.supported_side_lines} == {
        'left', 'top', 'right', 'bottom',
    }
    assert all(
        math.isfinite(coordinate)
        for _, start, end in fit.supported_side_lines
        for point in (start, end)
        for coordinate in point
    )


def test_noisy_rectangle_passes_configured_geometric_tolerances():
    fit = fit_rectangle(rectangle_points(angle=-0.42, noise=0.008))

    assert fit is not None
    assert fit.rectangle_valid
    assert fit.straightness_valid
    assert fit.parallel_sides_valid
    assert fit.corner_angles_valid
    assert abs(fit.length - 1.2) < 0.04
    assert abs(fit.width - 0.75) < 0.04
    assert table_classification(fit) == 'Possible Table'


def test_straight_wall_segment_is_not_a_rectangle():
    x = np.linspace(-1.0, 1.0, 40)
    points = np.column_stack((x, 0.002 * np.sin(4 * x)))

    fit = fit_rectangle(points)

    assert fit is not None
    assert not fit.rectangle_valid
    assert fit.failure_reasons
    assert any('observed' in reason for reason in fit.failure_reasons)
    assert table_classification(fit) == 'Other Object'


def test_cluster_2_duplicate_opposite_side_coordinates_rejected():
    """Regression test using exact Cluster 2 coordinates and point count."""
    start = np.array([-1.7864, -1.7340], dtype=np.float64)
    end = np.array([-0.9903, -1.8340], dtype=np.float64)
    ts = np.linspace(0.0, 1.0, 21)[:, None]
    rng = np.random.default_rng(42)
    cluster = (
        start[None, :] * (1.0 - ts)
        + end[None, :] * ts
        + rng.normal(0.0, 0.003, size=(21, 2))
    )

    fit = fit_rectangle(
        cluster,
        RectangleValidationConfig(min_opposite_side_separation=0.12),
    )

    assert fit is not None
    assert len(cluster) == 21
    assert fit.rectangle_valid is False
    assert fit.width < 0.12
    assert fit.failure_reasons
    assert table_classification(fit) == 'Other Object'


def test_cluster_4_thin_segment_counts_one_observed_side():
    """
    Regression test using the exact eight Cluster 4 coordinates.

    The cluster is thinner than the opposite-side separation, so the top and
    bottom bands both capture the same physical line. Only one side may be
    counted and reported as supported.
    """
    cluster = CLUSTER_4

    fit = fit_rectangle(
        cluster,
        RectangleValidationConfig(min_opposite_side_separation=0.12),
    )

    assert fit is not None
    assert len(cluster) == 8
    assert fit.observed_side_count == 1
    assert fit.rectangle_valid is False
    assert len(fit.supported_side_lines) == 1
    assert fit.geometry_mode == 'insufficient'
    assert not fit.parallel_sides_valid
    assert fit.parallel_validation_status == 'UNOBSERVED'
    assert any('collapsed onto' in detail for detail in fit.side_diagnostics)
    assert not any('duplicate' in reason for reason in fit.failure_reasons)
    assert not any('not adjacent' in reason for reason in fit.failure_reasons)
    assert not any('adjacent corners validated' in reason
                   for reason in fit.failure_reasons)
    assert any('only 1/4 sides observed' in reason
               for reason in fit.failure_reasons)
    assert table_classification(fit) == 'Other Object'


def test_exactly_two_adjacent_observed_sides_leave_parallelism_unobserved():
    for fit in (
        fit_rectangle(rectangle_points(visible_sides=(0, 2))),
        fit_rectangle(two_side_corner()),
    ):
        assert fit is not None
        assert fit.observed_side_count == 2
        assert fit.rectangle_valid
        assert fit.geometry_mode == 'partial'
        assert fit.corner_angles_valid
        assert fit.parallel_sides_valid is False
        assert fit.parallel_validation_status == 'UNOBSERVED'
        assert all('not both observed' in detail
                   for detail in fit.parallel_diagnostics)
        assert not fit.failure_reasons


def test_no_opposite_side_pair_never_validates_parallelism():
    wall_x = np.linspace(-1.0, 1.0, 40)
    cases = (
        fit_rectangle(np.column_stack((wall_x, 0.002 * np.sin(4 * wall_x)))),
        fit_rectangle(
            CLUSTER_4,
            RectangleValidationConfig(min_opposite_side_separation=0.12),
        ),
        fit_rectangle(two_side_corner(noise=0.004)),
        fit_rectangle(rectangle_points(visible_sides=(0,))),
    )

    for fit in cases:
        assert fit is not None
        assert fit.parallel_sides_valid is False
        assert fit.parallel_validation_status == 'UNOBSERVED'

    # Guard against over-correcting: a real opposite pair still validates.
    three_sides = fit_rectangle(rectangle_points(
        angle=0.23, samples=12, noise=0.004, visible_sides=(0, 2, 3),
    ))
    assert three_sides.parallel_sides_valid is True
    assert three_sides.parallel_validation_status == 'VALIDATED'


def test_insufficient_sides_do_not_report_corner_requirement():
    x = np.linspace(-1.0, 1.0, 40)
    for fit in (
        fit_rectangle(np.column_stack((x, 0.002 * np.sin(4 * x)))),
        fit_rectangle(
            CLUSTER_4,
            RectangleValidationConfig(min_opposite_side_separation=0.12),
        ),
    ):
        assert fit.observed_side_count < 2
        assert any('only 1/4 sides observed; at least 2 required' in reason
                   for reason in fit.failure_reasons)
        assert not any('adjacent corners validated' in reason
                       for reason in fit.failure_reasons)

    # With two observed sides the corner requirement is still reported.
    parallel_only = fit_rectangle(rectangle_points(visible_sides=(0, 1)))
    assert parallel_only.observed_side_count == 2
    assert any('adjacent corners validated' in reason
               for reason in parallel_only.failure_reasons)


def test_duplicate_opposite_sides_are_rejected_by_secondary_check():
    # Disable the thin-cluster collapse so both bands stay observed; the
    # duplicate-segment check must then still reject the pair.
    config = RectangleValidationConfig(min_opposite_side_separation=0.001)

    fit = fit_rectangle(CLUSTER_4, config)

    assert fit is not None
    assert fit.observed_side_count == 2
    assert fit.rectangle_valid is False
    assert fit.parallel_sides_valid is False
    assert fit.parallel_validation_status == 'INVALID'
    assert len(fit.supported_side_lines) == 2
    assert any('duplicate/overlapping' in reason
               for reason in fit.failure_reasons)
    assert any('FAIL' in detail for detail in fit.parallel_diagnostics)
    assert table_classification(fit) == 'Other Object'


def test_segments_are_duplicate_helper_detects_same_and_reversed_segments():
    def line(start, end):
        return {
            'segment_start': np.array(start, dtype=np.float64),
            'segment_end': np.array(end, dtype=np.float64),
        }

    base = line((0.0, 0.0), (1.0, 0.0))

    assert _segments_are_duplicate(base, line((0.0, 0.0), (1.0, 0.0)), 0.02)
    assert _segments_are_duplicate(base, line((1.0, 0.0), (0.0, 0.0)), 0.02)
    assert _segments_are_duplicate(base, line((0.01, 0.0), (1.0, 0.01)), 0.02)
    assert not _segments_are_duplicate(
        base, line((0.0, 0.5), (1.0, 0.5)), 0.02
    )
    assert not _segments_are_duplicate(None, base, 0.02)
    assert not _segments_are_duplicate(base, None, 0.02)


def test_circular_cluster_is_not_a_rectangle():
    angles = np.linspace(0.0, 2 * math.pi, 80, endpoint=False)
    points = np.column_stack((0.45 * np.cos(angles), 0.45 * np.sin(angles)))

    fit = fit_rectangle(points)

    assert fit is not None
    assert not fit.rectangle_valid
    assert table_classification(fit) == 'Other Object'


def test_t_junction_is_not_a_rectangle():
    horizontal = np.column_stack((
        np.linspace(-0.7, 0.7, 30),
        np.zeros(30),
    ))
    vertical = np.column_stack((
        np.zeros(20),
        np.linspace(0.0, 0.7, 20),
    ))

    fit = fit_rectangle(np.vstack((horizontal, vertical)))

    assert fit is not None
    assert not fit.rectangle_valid
    assert table_classification(fit) == 'Other Object'


def test_three_visible_sides_validate_a_partial_rectangle_with_diagnostics():
    points = rectangle_points(
        angle=0.23,
        samples=12,
        noise=0.004,
        visible_sides=(0, 2, 3),
    )

    fit = fit_rectangle(points)

    assert fit is not None
    assert fit.rectangle_valid
    assert fit.geometry_mode == 'partial'
    assert fit.observed_side_count == 3
    assert fit.straightness_valid
    assert fit.parallel_sides_valid
    assert fit.corner_angles_valid
    assert any('top:' in detail and 'interior=0' in detail
               for detail in fit.side_diagnostics)
    assert not fit.failure_reasons
    assert abs(fit.length - 1.2) < 0.04
    assert abs(fit.width - 0.75) < 0.04
    assert table_classification(fit) == 'Possible Table'


def test_two_supported_adjacent_sides_validate_as_partial_geometry():
    fit = fit_rectangle(rectangle_points(visible_sides=(0, 2)))

    assert fit is not None
    assert fit.rectangle_valid
    assert fit.geometry_mode == 'partial'
    assert fit.validation_status == 'PARTIALLY_VALIDATED'
    assert fit.observed_side_count == 2
    assert fit.corner_angles_valid
    assert not fit.parallel_sides_valid
    assert fit.parallel_validation_status == 'UNOBSERVED'
    assert fit.geometry_confidence > 0
    assert fit.dimension_status == 'ESTIMATED_FROM_VISIBLE_SIDES'
    assert fit.position_estimated
    assert fit.perimeter_estimated
    assert len(fit.observed_boundary) == 3
    assert table_classification(fit) == 'Possible Table'


def test_two_noisy_adjacent_sides_validate_without_relaxing_tolerances():
    fit = fit_rectangle(two_side_corner(noise=0.005))

    assert fit is not None
    assert fit.rectangle_valid
    assert fit.geometry_mode == 'partial'
    assert fit.observed_side_count == 2
    assert fit.corner_angles_valid
    assert 0 < fit.geometry_confidence <= 1


def test_two_parallel_lines_do_not_validate_as_a_rectangle():
    fit = fit_rectangle(rectangle_points(visible_sides=(0, 1)))

    assert fit is not None
    assert not fit.rectangle_valid
    assert not fit.corner_angles_valid
    assert any('not adjacent' in reason for reason in fit.failure_reasons)


def test_disconnected_orthogonal_segments_do_not_validate_as_adjacent_sides():
    fit = fit_rectangle(two_side_corner(gap=0.25))

    assert fit is not None
    assert not fit.rectangle_valid
    assert any('do not meet' in reason for reason in fit.failure_reasons)


def test_connected_but_non_perpendicular_sides_fail_corner_validation():
    fit = fit_rectangle(
        two_side_corner(
            side_angle=math.radians(60),
            first_length=0.3,
            second_length=0.3,
        ),
        RectangleValidationConfig(line_tolerance=0.08),
    )

    assert fit is not None
    assert not fit.rectangle_valid
    assert not fit.corner_angles_valid
    assert any('from perpendicular' in reason for reason in fit.failure_reasons)


def test_two_sides_with_insufficient_interior_points_are_rejected():
    fit = fit_rectangle(rectangle_points(samples=3, visible_sides=(0, 2)))

    assert fit is not None
    assert not fit.rectangle_valid
    assert fit.observed_side_count < 2
    assert any('interior points' in detail for detail in fit.side_diagnostics)


def test_partial_noisy_rectangle_does_not_count_corner_points_as_a_side():
    points = rectangle_points(
        angle=-0.37,
        samples=9,
        noise=0.006,
        visible_sides=(0, 1, 3),
    )

    fit = fit_rectangle(points)

    assert fit is not None
    assert fit.rectangle_valid
    assert fit.geometry_mode == 'partial'
    assert fit.observed_side_count == 3
    assert any('interior=0' in detail
               for detail in fit.side_diagnostics)


def test_sparse_partial_rectangle_needs_three_interior_returns_per_side():
    fit = fit_rectangle(rectangle_points(
        angle=0.16,
        samples=3,
        visible_sides=(0, 1, 3),
    ))

    assert fit is not None
    assert not fit.rectangle_valid
    assert fit.observed_side_count < 3
    assert any('interior points' in detail for detail in fit.side_diagnostics)


def test_insufficient_points_return_unknown_without_raising():
    points = np.array(((0.0, 0.0), (1.0, 1.0)))

    assert fit_rectangle(points) is None
    assert calculate_pca_bounding_box(points) is None
    assert table_classification(None) == 'Unknown'


def test_valid_rectangle_outside_table_dimensions_is_generic_rectangle():
    fit = fit_rectangle(rectangle_points(length=1.6, width=1.0))

    assert fit is not None and fit.rectangle_valid

    assert table_classification(fit) == 'Rectangular Object'


def test_chair_sized_partial_rectangle_is_not_a_table_candidate():
    fit = fit_rectangle(rectangle_points(
        visible_sides=(0, 2),
        length=0.45,
        width=0.45,
    ))

    assert fit is not None and fit.rectangle_valid
    assert fit.observed_side_count == 2
    assert table_classification(fit) == 'Rectangular Object'


def test_multiple_separate_tables_remain_separate_candidates():
    first = rectangle_points(length=1.2, width=0.75, angle=0.2)
    second = rectangle_points(length=0.8, width=0.8, angle=-0.3)
    second += np.array((2.5, 0.0))
    clusters = euclidean_clustering(np.vstack((first, second)))

    fits = [fit_rectangle(cluster) for cluster in clusters]

    assert len(clusters) == 2
    assert len(fits) == 2
    assert all(fit is not None and fit.rectangle_valid for fit in fits)
    assert [table_classification(fit) for fit in fits] == [
        'Possible Table',
        'Possible Table',
    ]


def test_scan_point_extraction_discards_invalid_and_out_of_range_returns():
    scan = SimpleNamespace(
        ranges=[1.0, math.inf, math.nan, 0.05, 2.0],
        angle_min=0.0,
        angle_increment=math.pi / 2,
        range_min=0.1,
        range_max=3.0,
    )

    points = extract_points(scan)

    assert points.shape == (2, 2)
    np.testing.assert_allclose(points[0], (1.0, 0.0), atol=1e-12)
    np.testing.assert_allclose(points[1], (2.0, 0.0), atol=1e-12)


def test_clustering_preserves_configured_point_count_limits():
    points = np.array((
        (0.00, 0.0),
        (0.05, 0.0),
        (0.10, 0.0),
        (0.15, 0.0),
        (1.00, 0.0),
    ))

    clusters = euclidean_clustering(points)

    assert len(clusters) == 1
    assert len(clusters[0]) == 4


def test_clustering_reports_small_noise_components_without_point_dumps():
    points = np.array((
        (0.0, 0.0),
        (0.04, 0.0),
        (1.0, 1.0),
    ))
    rejection_counts = {}

    clusters = euclidean_clustering(
        points,
        min_points=2,
        max_points=10,
        rejection_counts=rejection_counts,
    )

    assert len(clusters) == 1
    assert rejection_counts == {'cluster smaller than 2 points': 1}


def test_validation_tolerances_are_configurable():
    config = RectangleValidationConfig(
        line_tolerance=0.02,
        parallel_tolerance_degrees=8.0,
        corner_tolerance_degrees=10.0,
        min_side_points=3,
        min_side_coverage=0.7,
        angle_step_degrees=0.25,
    )

    fit = fit_rectangle(rectangle_points(noise=0.003), config)

    assert fit is not None and fit.rectangle_valid
