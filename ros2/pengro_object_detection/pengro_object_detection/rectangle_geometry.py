"""Geometry helpers for validating LiDAR clusters as rectangles."""

from dataclasses import dataclass
import math

import numpy as np

from pengro_object_detection.object_classifier import (
    classify_fit,
    TableClassificationConfig,
)


@dataclass(frozen=True)
class RectangleValidationConfig:
    """Tolerances used to validate measured sides of a rectangle."""

    line_tolerance: float = 0.04
    parallel_tolerance_degrees: float = 12.0
    corner_tolerance_degrees: float = 15.0
    corner_join_tolerance: float = 0.04
    min_side_points: int = 3
    min_side_coverage: float = 0.55
    angle_step_degrees: float = 0.5
    min_opposite_side_separation: float = 0.07
    duplicate_segment_tolerance: float = 0.02

    def __post_init__(self):
        if not math.isfinite(self.line_tolerance) or self.line_tolerance <= 0:
            raise ValueError('line_tolerance must be finite and positive')
        if not 0 <= self.parallel_tolerance_degrees < 45:
            raise ValueError(
                'parallel_tolerance_degrees must be in [0, 45)'
            )
        if not 0 <= self.corner_tolerance_degrees < 45:
            raise ValueError('corner_tolerance_degrees must be in [0, 45)')
        if (not math.isfinite(self.corner_join_tolerance)
                or self.corner_join_tolerance <= 0):
            raise ValueError('corner_join_tolerance must be finite and positive')
        if self.min_side_points < 2:
            raise ValueError('min_side_points must be at least 2')
        if not 0 < self.min_side_coverage <= 1:
            raise ValueError('min_side_coverage must be in (0, 1]')
        if not 0 < self.angle_step_degrees <= 45:
            raise ValueError('angle_step_degrees must be in (0, 45]')
        if (not math.isfinite(self.min_opposite_side_separation)
                or self.min_opposite_side_separation <= 0):
            raise ValueError(
                'min_opposite_side_separation must be finite and positive'
            )
        if (not math.isfinite(self.duplicate_segment_tolerance)
                or self.duplicate_segment_tolerance < 0):
            raise ValueError(
                'duplicate_segment_tolerance must be finite and non-negative'
            )


@dataclass(frozen=True)
class RectangleFit:
    """Measured oriented bounds and geometric validation results."""

    center_x: float
    center_y: float
    length: float
    width: float
    angle: float
    straightness_valid: bool
    parallel_sides_valid: bool
    corner_angles_valid: bool
    rectangle_valid: bool
    observed_side_count: int = 0
    geometry_mode: str = 'insufficient'
    side_diagnostics: tuple = ()
    parallel_diagnostics: tuple = ()
    corner_diagnostics: tuple = ()
    failure_reasons: tuple = ()
    evidence_score: float = 0.0
    refined_axis_angle: float | None = None
    validation_status: str = 'FULL'
    geometry_confidence: float = 1.0
    parallel_validation_status: str = 'UNOBSERVED'
    dimension_status: str = 'MEASURED'
    position_estimated: bool = False
    perimeter_estimated: bool = False
    measured_side_lengths: tuple = ()
    observed_boundary: tuple = ()
    supported_side_lines: tuple = ()


def extract_points(scan):
    """Convert valid LaserScan ranges into finite Cartesian points."""
    try:
        ranges = np.asarray(scan.ranges, dtype=np.float64)
        angle_min = float(scan.angle_min)
        angle_increment = float(scan.angle_increment)
        range_min = float(scan.range_min)
        range_max = float(scan.range_max)
    except (AttributeError, TypeError, ValueError):
        return np.empty((0, 2), dtype=np.float64)

    if (not math.isfinite(angle_min)
            or not math.isfinite(angle_increment)
            or not math.isfinite(range_min)
            or not math.isfinite(range_max)
            or range_max < range_min):
        return np.empty((0, 2), dtype=np.float64)

    indices = np.arange(ranges.size, dtype=np.float64)
    angles = angle_min + indices * angle_increment
    valid = (
        np.isfinite(ranges)
        & (ranges >= range_min)
        & (ranges <= range_max)
        & np.isfinite(angles)
    )
    if not np.any(valid):
        return np.empty((0, 2), dtype=np.float64)

    valid_ranges = ranges[valid]
    valid_angles = angles[valid]
    return np.column_stack((
        valid_ranges * np.cos(valid_angles),
        valid_ranges * np.sin(valid_angles),
    ))


def euclidean_clustering(points, distance_threshold=0.15,
                         min_points=4, max_points=100,
                         rejection_counts=None):
    """Group points by Euclidean connectivity, retaining configured sizes."""
    points = np.asarray(points, dtype=np.float64)
    if (points.ndim != 2 or points.shape[1] != 2
            or not np.isfinite(points).all()
            or not math.isfinite(distance_threshold)
            or distance_threshold <= 0
            or min_points < 1
            or max_points < min_points):
        return []

    visited = np.zeros(len(points), dtype=bool)
    clusters = []
    for seed in range(len(points)):
        if visited[seed]:
            continue
        visited[seed] = True
        queue = [seed]
        cluster_indices = []
        while queue:
            current = queue.pop()
            cluster_indices.append(current)
            distances = np.linalg.norm(points - points[current], axis=1)
            neighbors = np.flatnonzero(
                (distances <= distance_threshold) & ~visited
            )
            visited[neighbors] = True
            queue.extend(neighbors.tolist())

        if len(cluster_indices) < min_points:
            if rejection_counts is not None:
                reason = f'cluster smaller than {min_points} points'
                rejection_counts[reason] = rejection_counts.get(reason, 0) + 1
        elif len(cluster_indices) > max_points:
            if rejection_counts is not None:
                reason = f'cluster larger than {max_points} points'
                rejection_counts[reason] = rejection_counts.get(reason, 0) + 1
        else:
            clusters.append(points[cluster_indices])
    return clusters


def calculate_pca_bounding_box(cluster):
    """Return PCA-aligned length, width, and major-axis angle."""
    points = _valid_cluster(cluster)
    if points is None or len(points) < 3:
        return None

    centered = points - np.mean(points, axis=0)
    covariance = np.cov(centered, rowvar=False)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    major_axis = eigenvectors[:, np.argsort(eigenvalues)[-1]]
    projected = centered @ eigenvectors[:, np.argsort(eigenvalues)[::-1]]
    extents = np.ptp(projected, axis=0)
    length, width = float(extents[0]), float(extents[1])
    angle = math.atan2(float(major_axis[1]), float(major_axis[0]))
    if width > length:
        length, width = width, length
        angle += math.pi / 2
    return length, width, _normalize_axis_angle(angle)


def _valid_cluster(cluster):
    try:
        points = np.asarray(cluster, dtype=np.float64)
    except (TypeError, ValueError):
        return None
    if (points.ndim != 2 or points.shape[1] != 2
            or not np.isfinite(points).all()):
        return None
    return points


def _normalize_axis_angle(angle):
    """Normalize an undirected major-axis angle to [-pi/2, pi/2)."""
    return (angle + math.pi / 2) % math.pi - math.pi / 2


def _segments_are_duplicate(first_line, second_line, tol):
    """Detect if two fitted segments represent the same or duplicate surface."""
    if first_line is None or second_line is None:
        return False
    s1, e1 = first_line['segment_start'], first_line['segment_end']
    s2, e2 = second_line['segment_start'], second_line['segment_end']
    same_endpoints = (
        float(np.linalg.norm(s1 - s2)) <= tol
        and float(np.linalg.norm(e1 - e2)) <= tol
    )
    reversed_endpoints = (
        float(np.linalg.norm(s1 - e2)) <= tol
        and float(np.linalg.norm(e1 - s2)) <= tol
    )
    return same_endpoints or reversed_endpoints


def _fit_line(points, tolerance, side_extent, endpoint_margin=0.0):
    if len(points) < 2:
        return None
    centered = points - np.mean(points, axis=0)
    sum_xx = float(np.sum(centered[:, 0] ** 2))
    sum_yy = float(np.sum(centered[:, 1] ** 2))
    sum_xy = float(np.sum(centered[:, 0] * centered[:, 1]))
    if sum_xx + sum_yy <= np.finfo(np.float64).eps:
        return None

    angle = 0.5 * math.atan2(2 * sum_xy, sum_xx - sum_yy)
    cosine = math.cos(angle)
    sine = math.sin(angle)
    deviation = np.abs(-centered[:, 0] * sine + centered[:, 1] * cosine)
    along_line = centered[:, 0] * cosine + centered[:, 1] * sine
    coverage = (
        float(np.ptp(along_line)) / side_extent
        if side_extent > 0 else 0.0
    )
    coverage = min(coverage, 1.0)
    p90_deviation = float(np.quantile(deviation, 0.9))
    line_spacing = (
        float(np.median(np.diff(np.sort(along_line))))
        if len(along_line) > 2 else 0.0
    )
    origin = np.mean(points, axis=0)
    direction = np.array((cosine, sine))
    segment_start = origin + float(np.min(along_line)) * direction
    segment_end = origin + float(np.max(along_line)) * direction
    return {
        'angle': angle,
        'p90_deviation': p90_deviation,
        'coverage': coverage,
        'straight': p90_deviation <= tolerance,
        'origin': origin,
        'direction': direction,
        'segment_start': segment_start,
        'segment_end': segment_end,
        'endpoint_margin': endpoint_margin + line_spacing,
    }


def _cross_2d(first, second):
    return float(first[0] * second[1] - first[1] * second[0])


def _intersect_segments(first, second, endpoint_tolerance):
    first_direction = first['direction']
    second_direction = second['direction']
    denominator = _cross_2d(first_direction, second_direction)
    if abs(denominator) <= 1e-8:
        return None

    offset = second['origin'] - first['origin']
    first_parameter = _cross_2d(offset, second_direction) / denominator
    second_parameter = _cross_2d(offset, first_direction) / denominator
    first_start = float(
        (first['segment_start'] - first['origin']) @ first_direction
    )
    first_end = float(
        (first['segment_end'] - first['origin']) @ first_direction
    )
    second_start = float(
        (second['segment_start'] - second['origin']) @ second_direction
    )
    second_end = float(
        (second['segment_end'] - second['origin']) @ second_direction
    )
    first_gap = min(
        abs(first_parameter - first_start),
        abs(first_parameter - first_end),
    )
    second_gap = min(
        abs(second_parameter - second_start),
        abs(second_parameter - second_end),
    )
    intersection = (
        first['origin'] + first_parameter * first_direction
    )
    first_allowance = endpoint_tolerance + first['endpoint_margin']
    second_allowance = endpoint_tolerance + second['endpoint_margin']
    return {
        'point': intersection,
        'first_gap': first_gap,
        'second_gap': second_gap,
        'first_allowance': first_allowance,
        'second_allowance': second_allowance,
        'first_excess': max(0.0, first_gap - first['endpoint_margin']),
        'second_excess': max(0.0, second_gap - second['endpoint_margin']),
        'connected': (
            first_gap <= first_allowance
            and second_gap <= second_allowance
        ),
    }


def _line_angle_difference(first, second):
    """Return the acute difference between two undirected line angles."""
    return abs((first - second + math.pi / 2) % math.pi - math.pi / 2)


def _evaluate_orientation(points, angle, config, center_offset):
    cosine = math.cos(angle)
    sine = math.sin(angle)
    u = points[:, 0] * cosine + points[:, 1] * sine
    v = -points[:, 0] * sine + points[:, 1] * cosine
    min_u, max_u = float(np.min(u)), float(np.max(u))
    min_v, max_v = float(np.min(v)), float(np.max(v))
    extent_u, extent_v = max_u - min_u, max_v - min_v
    center_u = (min_u + max_u) / 2
    center_v = (min_v + max_v) / 2
    center_x = (
        center_offset[0] + center_u * cosine - center_v * sine
    )
    center_y = (
        center_offset[1] + center_u * sine + center_v * cosine
    )

    side_masks = (
        np.abs(u - min_u) <= config.line_tolerance,
        np.abs(v - max_v) <= config.line_tolerance,
        np.abs(u - max_u) <= config.line_tolerance,
        np.abs(v - min_v) <= config.line_tolerance,
    )
    side_extents = (extent_v, extent_u, extent_v, extent_u)
    side_names = ('left', 'top', 'right', 'bottom')
    tangents = (v, u, v, u)
    side_limits = ((min_v, max_v), (min_u, max_u),
                   (min_v, max_v), (min_u, max_u))
    sides = []
    side_details = []
    failure_reasons = []

    for name, mask, tangent, limits, side_extent in zip(
        side_names, side_masks, tangents, side_limits, side_extents
    ):
        lower, upper = limits
        margin = min(
            max(config.line_tolerance * 2, side_extent * 0.05),
            side_extent * 0.25,
        )
        interior = mask & (tangent >= lower + margin) & (tangent <= upper - margin)
        band_count = int(np.count_nonzero(mask))
        interior_count = int(np.count_nonzero(interior))
        interior_extent = max(0.0, side_extent - 2 * margin)
        line = _fit_line(
            points[interior],
            config.line_tolerance,
            interior_extent,
            endpoint_margin=margin,
        )
        observed = (
            line is not None
            and interior_count >= config.min_side_points
            and line['coverage'] >= config.min_side_coverage
        )
        straight = observed and line['straight']
        if interior_count < 2:
            reason = (
                f'{interior_count} interior points; at least 2 required '
                'to fit a line'
            )
        elif line is None:
            reason = 'degenerate interior points; line fit unavailable'
        elif interior_count < config.min_side_points:
            reason = (
                f'{interior_count} interior points; '
                f'{config.min_side_points} required'
            )
        elif line['coverage'] < config.min_side_coverage:
            reason = (
                f'coverage {line["coverage"]:.2f} below '
                f'{config.min_side_coverage:.2f}'
            )
        elif not line['straight']:
            reason = (
                f'p90 deviation {line["p90_deviation"]:.3f} m exceeds '
                f'{config.line_tolerance:.3f} m'
            )
        else:
            reason = 'supported'

        if observed and not straight:
            failure_reasons.append(f'{name} side is not straight: {reason}')

        side_details.append(
            f'{name}: band={band_count}, interior={interior_count}, '
            f'coverage={line["coverage"]:.2f}' if line is not None
            else f'{name}: band={band_count}, interior={interior_count}, no line fit'
        )
        if line is not None:
            side_details[-1] += (
                f', p90={line["p90_deviation"]:.3f}m, '
                f'angle={math.degrees(line["angle"]):.1f}deg, {reason}'
            )
        else:
            side_details[-1] += f', {reason}'
        sides.append({
            'line': line,
            'observed': observed,
            'straight': straight,
            'interior_count': interior_count,
            'endpoint_margin': margin,
            'coverage': line['coverage'] if line is not None else 0.0,
            'p90_deviation': line['p90_deviation'] if line is not None else None,
        })

    # Opposite side bands are measured from the cluster extents. When the
    # cluster is thinner than the minimum opposite-side separation, both
    # bands capture the same physical line, so only the better-supported
    # side may count as observed.
    for (first, second), separation in zip(
        ((0, 2), (1, 3)), (extent_u, extent_v)
    ):
        if (sides[first]['observed'] and sides[second]['observed']
                and separation < config.min_opposite_side_separation):
            keep, drop = (
                (first, second)
                if sides[first]['interior_count']
                >= sides[second]['interior_count']
                else (second, first)
            )
            sides[drop]['observed'] = False
            sides[drop]['straight'] = False
            side_details[drop] += (
                f' (collapsed onto {side_names[keep]}: opposite-side '
                f'separation {separation:.3f}m is below minimum '
                f'{config.min_opposite_side_separation:.3f}m)'
            )

    supported_side_lines = []
    for name, side in zip(side_names, sides):
        if side['observed']:
            start = side['line']['segment_start'] + center_offset
            end = side['line']['segment_end'] + center_offset
            supported_side_lines.append((
                name,
                (float(start[0]), float(start[1])),
                (float(end[0]), float(end[1])),
            ))

    observed_side_count = sum(side['observed'] for side in sides)
    straightness_valid = (
        observed_side_count >= 2
        and all(not side['observed'] or side['straight'] for side in sides)
    )
    if observed_side_count < 2:
        failure_reasons.append(
            f'only {observed_side_count}/4 sides observed; at least 2 required'
        )

    parallel_pairs = []
    parallel_details = []
    pair_separations = (extent_u, extent_v)
    for pair_idx, (first, second) in enumerate(((0, 2), (1, 3))):
        separation = pair_separations[pair_idx]
        if (sides[first]['observed'] and sides[second]['observed']
                and sides[first]['straight'] and sides[second]['straight']):
            is_duplicate = _segments_are_duplicate(
                sides[first]['line'],
                sides[second]['line'],
                config.duplicate_segment_tolerance,
            )
            has_separation = separation >= config.min_opposite_side_separation
            difference = math.degrees(_line_angle_difference(
                sides[first]['line']['angle'],
                sides[second]['line']['angle'],
            ))
            angle_ok = difference <= config.parallel_tolerance_degrees
            valid = angle_ok and has_separation and not is_duplicate
            parallel_pairs.append(valid)
            parallel_details.append(
                f'{side_names[first]}/{side_names[second]} '
                f'{difference:.1f}deg sep={separation:.3f}m '
                f'{"PASS" if valid else "FAIL"}'
            )
            if is_duplicate:
                failure_reasons.append(
                    f'{side_names[first]} and {side_names[second]} share '
                    'duplicate/overlapping segment coordinates'
                )
            elif not has_separation:
                failure_reasons.append(
                    f'{side_names[first]} and {side_names[second]} separation '
                    f'{separation:.3f}m is below minimum '
                    f'{config.min_opposite_side_separation:.3f}m'
                )
            elif not angle_ok:
                failure_reasons.append(
                    f'{side_names[first]} and {side_names[second]} sides differ '
                    f'by {difference:.1f}deg; tolerance is '
                    f'{config.parallel_tolerance_degrees:.1f}deg'
                )
        else:
            parallel_details.append(
                f'{side_names[first]}/{side_names[second]} not both observed'
            )

    required_parallel_pairs = (
        2 if observed_side_count == 4
        else 1 if observed_side_count == 3
        else 0
    )
    # Parallelism is only validated when at least one opposite-side pair was
    # actually measured; an empty set of pairs must never pass vacuously.
    parallel_valid = (
        bool(parallel_pairs)
        and len(parallel_pairs) >= required_parallel_pairs
        and all(parallel_pairs)
    )

    adjacent_observed_pairs = []
    corner_details = []
    corner_checks = []
    corner_qualities = []
    corner_intersections = {}
    for index in range(4):
        following = (index + 1) % 4
        if not (sides[index]['observed'] and sides[following]['observed']
                and sides[index]['straight'] and sides[following]['straight']):
            corner_details.append(
                f'{side_names[index]}/{side_names[following]} not both observed'
            )
            continue

        adjacent_observed_pairs.append((index, following))
        angle_difference = math.degrees(_line_angle_difference(
            sides[index]['line']['angle'],
            sides[following]['line']['angle'],
        ))
        corner_error = abs(90 - angle_difference)
        intersection = _intersect_segments(
            sides[index]['line'],
            sides[following]['line'],
            config.corner_join_tolerance,
        )
        if intersection is None:
            gap = math.inf
            excess_gap = math.inf
            connected = False
        else:
            gap = max(intersection['first_gap'], intersection['second_gap'])
            excess_gap = max(
                intersection['first_excess'],
                intersection['second_excess'],
            )
            connected = intersection['connected']
            corner_intersections[(index, following)] = intersection['point']

        angle_valid = corner_error <= config.corner_tolerance_degrees
        valid = angle_valid and connected
        corner_checks.append(valid)
        angle_quality = max(
            0.0,
            1 - corner_error / max(config.corner_tolerance_degrees, 1e-9),
        )
        join_quality = max(
            0.0,
            1 - excess_gap / config.corner_join_tolerance,
        ) if math.isfinite(excess_gap) else 0.0
        corner_qualities.append(angle_quality * join_quality)
        allowance_detail = (
            f'allowed={intersection["first_allowance"]:.3f}/'
            f'{intersection["second_allowance"]:.3f}m '
            if intersection is not None else ''
        )
        corner_details.append(
            f'{side_names[index]}/{side_names[following]} '
            f'{angle_difference:.1f}deg '
            f'({"PASS" if angle_valid else "FAIL"}, '
            f'endpoint_gap={gap:.3f}m '
            f'{allowance_detail}'
            f'{"CONNECTED" if connected else "DISCONNECTED"})'
        )
        if not angle_valid:
            failure_reasons.append(
                f'{side_names[index]}/{side_names[following]} corner is '
                f'{corner_error:.1f}deg from perpendicular; tolerance is '
                f'{config.corner_tolerance_degrees:.1f}deg'
            )
        if not connected:
            failure_reasons.append(
                f'{side_names[index]}/{side_names[following]} fitted segments '
                f'do not meet at their observed endpoints '
                f'(gap={gap:.3f}m, configured extra tolerance='
                f'{config.corner_join_tolerance:.3f}m)'
            )

    required_corners = (
        4 if observed_side_count == 4
        else 2 if observed_side_count == 3
        else 1
    )
    corner_valid = (
        len(corner_checks) >= required_corners
        and all(corner_checks)
    )
    # With fewer than two observed sides no corner can exist, so the
    # insufficient-side reason already explains the rejection.
    if observed_side_count >= 2 and len(corner_checks) < required_corners:
        failure_reasons.append(
            f'only {len(corner_checks)} adjacent corners validated; '
            f'{required_corners} required for {observed_side_count} observed sides'
        )
    if observed_side_count == 2 and not adjacent_observed_pairs:
        failure_reasons.append(
            'the two observed sides are not adjacent; a parallel or duplicate '
            'pair alone cannot validate a rectangle'
        )

    parallel_status = (
        'VALIDATED'
        if parallel_valid else
        'INVALID'
        if parallel_pairs else
        'UNOBSERVED'
    )
    if required_parallel_pairs and not parallel_pairs:
        failure_reasons.append('no observed opposite-side pair to validate parallelism')

    length, width = extent_u, extent_v
    major_angle = angle
    if extent_v > extent_u:
        length, width = extent_v, extent_u
        major_angle += math.pi / 2

    rectangle_valid = (
        observed_side_count >= 2
        and straightness_valid
        and corner_valid
        and (
            (observed_side_count == 2 and bool(adjacent_observed_pairs))
            or parallel_valid
        )
    )
    geometry_mode = (
        'full' if rectangle_valid and observed_side_count == 4
        else 'partial' if rectangle_valid
        else 'inconsistent' if observed_side_count >= 2
        else 'insufficient'
    )
    validation_status = (
        'FULLY_VALIDATED' if geometry_mode == 'full'
        else 'PARTIALLY_VALIDATED' if geometry_mode == 'partial'
        else 'INVALID'
    )
    evidence_score = sum(
        side['coverage']
        + (1 - min(side['p90_deviation'] / config.line_tolerance, 1))
        for side in sides
        if side['observed'] and side['p90_deviation'] is not None
    )
    observed_indices = [
        index for index, side in enumerate(sides) if side['observed']
    ]
    measured_side_lengths = tuple(
        float(np.linalg.norm(
            sides[index]['line']['segment_end']
            - sides[index]['line']['segment_start']
        ))
        for index in observed_indices
    )
    observed_boundary = ()
    position_estimated = geometry_mode != 'full'
    perimeter_estimated = geometry_mode != 'full'
    dimension_status = (
        'ESTIMATED_FROM_VISIBLE_SIDES'
        if rectangle_valid and observed_side_count == 2
        else 'MEASURED'
    )
    if rectangle_valid and observed_side_count == 2:
        pair = adjacent_observed_pairs[0]
        intersection = corner_intersections[pair]
        endpoints = [
            max(
                (sides[index]['line']['segment_start'],
                 sides[index]['line']['segment_end']),
                key=lambda point: float(np.linalg.norm(point - intersection)),
            )
            for index in pair
        ]
        vectors = [endpoint - intersection for endpoint in endpoints]
        side_lengths = [float(np.linalg.norm(vector)) for vector in vectors]
        if min(side_lengths) > np.finfo(np.float64).eps:
            long_index = int(np.argmax(side_lengths))
            length, width = max(side_lengths), min(side_lengths)
            major_angle = math.atan2(
                float(vectors[long_index][1]),
                float(vectors[long_index][0]),
            )
            center = intersection + 0.5 * (vectors[0] + vectors[1])
            center_x = center_offset[0] + center[0]
            center_y = center_offset[1] + center[1]
            observed_boundary = tuple(
                tuple(float(value) for value in point + center_offset)
                for point in (endpoints[0], intersection, endpoints[1])
            )
            measured_side_lengths = tuple(side_lengths)
    elif rectangle_valid and observed_side_count == 3:
        for first in range(4):
            second = (first + 1) % 4
            third = (first + 2) % 4
            previous = (first - 1) % 4
            if (sides[first]['observed'] and sides[second]['observed']
                    and sides[third]['observed']
                    and not sides[previous]['observed']):
                first_corner = corner_intersections[(first, second)]
                second_corner = corner_intersections[(second, third)]
                first_end = max(
                    (sides[first]['line']['segment_start'],
                     sides[first]['line']['segment_end']),
                    key=lambda point: float(np.linalg.norm(point - first_corner)),
                )
                last_end = max(
                    (sides[third]['line']['segment_start'],
                     sides[third]['line']['segment_end']),
                    key=lambda point: float(np.linalg.norm(point - second_corner)),
                )
                boundary = (
                    first_end,
                    first_corner,
                    second_corner,
                    last_end,
                )
                observed_boundary = tuple(
                    tuple(float(value) for value in point + center_offset)
                    for point in boundary
                )
                break
    elif rectangle_valid and observed_side_count == 4:
        observed_boundary = tuple(
            tuple(
                float(value)
                for value in corner_intersections[(index, (index + 1) % 4)]
                + center_offset
            )
            for index in range(4)
        )

    side_quality = [
        side['coverage'] * max(
            0.0,
            1 - side['p90_deviation'] / config.line_tolerance,
        )
        for side in sides
        if side['observed'] and side['p90_deviation'] is not None
    ]
    side_score = float(np.mean(side_quality)) if side_quality else 0.0
    corner_score = float(np.mean(corner_qualities)) if corner_qualities else 0.0
    completeness = {
        2: 0.72,
        3: 0.88,
        4: 1.0,
    }.get(observed_side_count, 0.0)
    geometry_confidence = max(
        0.0,
        min(1.0, completeness * (0.55 * side_score + 0.45 * corner_score)),
    )
    line_fits = [
        side for side in sides
        if side['observed'] and side['straight'] and side['line'] is not None
    ]
    refined_axis_angle = None
    if line_fits:
        cosine_sum = sum(
            side['interior_count'] * math.cos(4 * side['line']['angle'])
            for side in line_fits
        )
        sine_sum = sum(
            side['interior_count'] * math.sin(4 * side['line']['angle'])
            for side in line_fits
        )
        if math.hypot(cosine_sum, sine_sum) > np.finfo(np.float64).eps:
            refined_axis_angle = (
                math.atan2(sine_sum, cosine_sum) / 4
            ) % (math.pi / 2)

    return RectangleFit(
        center_x=float(center_x),
        center_y=float(center_y),
        length=float(length),
        width=float(width),
        angle=_normalize_axis_angle(major_angle),
        straightness_valid=straightness_valid,
        parallel_sides_valid=parallel_valid,
        corner_angles_valid=corner_valid,
        rectangle_valid=rectangle_valid,
        observed_side_count=observed_side_count,
        geometry_mode=geometry_mode,
        side_diagnostics=tuple(side_details),
        parallel_diagnostics=tuple(parallel_details),
        corner_diagnostics=tuple(corner_details),
        failure_reasons=tuple(failure_reasons),
        evidence_score=evidence_score,
        refined_axis_angle=refined_axis_angle,
        validation_status=validation_status,
        geometry_confidence=geometry_confidence,
        dimension_status=dimension_status,
        position_estimated=position_estimated,
        perimeter_estimated=perimeter_estimated,
        measured_side_lengths=measured_side_lengths,
        observed_boundary=observed_boundary,
        supported_side_lines=tuple(supported_side_lines),
        parallel_validation_status=parallel_status,
    )


def fit_rectangle(cluster, config=None):
    """Fit bounds and validate measured sides and their connecting corners."""
    points = _valid_cluster(cluster)
    if points is None or len(points) < 3:
        return None

    config = config or RectangleValidationConfig()
    step = math.radians(config.angle_step_degrees)
    center_offset = np.mean(points, axis=0)
    centered = points - center_offset
    pca_box = calculate_pca_bounding_box(points)
    hull = _convex_hull(points)
    hull_angles = []
    orientation_votes = {}
    for first, second in zip(hull, hull[1:] + hull[:1]):
        edge_length = float(np.linalg.norm(second - first))
        if edge_length <= np.finfo(np.float64).eps:
            continue
        edge_angle = math.atan2(
            float(second[1] - first[1]),
            float(second[0] - first[0]),
        )
        axis_angle = edge_angle % (math.pi / 2)
        hull_angles.append(axis_angle)
        bin_width = max(math.radians(2.0), step * 4)
        bin_index = int(round(axis_angle / bin_width))
        vote = orientation_votes.setdefault(bin_index, [0.0, 0.0, 0.0])
        vote[0] += edge_length
        vote[1] += edge_length * math.cos(4 * axis_angle)
        vote[2] += edge_length * math.sin(4 * axis_angle)

    def area_at(angle):
        cosine = math.cos(angle)
        sine = math.sin(angle)
        u = centered[:, 0] * cosine + centered[:, 1] * sine
        v = -centered[:, 0] * sine + centered[:, 1] * cosine
        return float(np.ptp(u) * np.ptp(v))

    if hull_angles:
        minimum_area_angle = min(hull_angles, key=area_at)
    else:
        minimum_area_angle = 0.0

    seeds = [minimum_area_angle]
    for vote in sorted(
        orientation_votes.values(), key=lambda item: item[0], reverse=True
    )[:6]:
        if math.hypot(vote[1], vote[2]) <= np.finfo(np.float64).eps:
            continue
        axis_angle = (math.atan2(vote[2], vote[1]) / 4) % (math.pi / 2)
        if all(
            _line_angle_difference(axis_angle, seed) > step for seed in seeds
        ):
            seeds.append(axis_angle)
    if pca_box:
        pca_angle = pca_box[2] % (math.pi / 2)
        if all(
            _line_angle_difference(pca_angle, seed) > step for seed in seeds
        ):
            seeds.append(pca_angle)

    refinement_steps = max(1, math.ceil(math.radians(1.5) / step))
    angles = {
        round((seed + offset * step) % (math.pi / 2), 12)
        for seed in seeds
        for offset in range(-refinement_steps, refinement_steps + 1)
    }

    evaluated = [
        _evaluate_orientation(centered, angle, config, center_offset)
        for angle in angles
    ]
    refined_angles = {
        round(result.refined_axis_angle, 12)
        for result in evaluated
        if result.refined_axis_angle is not None
    }
    evaluated.extend(
        _evaluate_orientation(centered, angle, config, center_offset)
        for angle in refined_angles
        if all(
            _line_angle_difference(angle, candidate_angle) > 1e-10
            for candidate_angle in angles
        )
    )
    return max(
        evaluated,
        key=lambda result: (
            result.rectangle_valid,
            result.observed_side_count,
            result.straightness_valid,
            result.parallel_sides_valid,
            result.corner_angles_valid,
            -(result.length * result.width),
            result.evidence_score,
        ),
    )


def _convex_hull(points):
    unique = sorted(set(map(tuple, points.tolist())))
    if len(unique) <= 1:
        return [np.asarray(point, dtype=np.float64) for point in unique]

    def cross(origin, first, second):
        return (
            (first[0] - origin[0]) * (second[1] - origin[1])
            - (first[1] - origin[1]) * (second[0] - origin[0])
        )

    lower = []
    for point in unique:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    upper = []
    for point in reversed(unique):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return [
        np.asarray(point, dtype=np.float64)
        for point in lower[:-1] + upper[:-1]
    ]


def classify_object(
    fit,
    table_min_length,
    table_max_length,
    table_min_width,
    table_max_width,
    min_aspect_ratio,
    max_aspect_ratio,
    min_perimeter=None,
    max_perimeter=None,
    min_confidence=0.35,
    min_observed_sides=2,
):
    """Keep the original call signature while delegating classification."""
    config = TableClassificationConfig(
        min_length=table_min_length,
        max_length=table_max_length,
        min_width=table_min_width,
        max_width=table_max_width,
        min_aspect_ratio=min_aspect_ratio,
        max_aspect_ratio=max_aspect_ratio,
        min_perimeter=(
            min_perimeter                  
            if min_perimeter is not None
            else 2.0 * (table_min_length + table_min_width)
        ),
        max_perimeter=(
            max_perimeter
            if max_perimeter is not None
            else 2.0 * (table_max_length + table_max_width)
        ),
        min_geometry_confidence=min_confidence,
        min_observed_sides=min_observed_sides,
    )
    return classify_fit(fit, config)
