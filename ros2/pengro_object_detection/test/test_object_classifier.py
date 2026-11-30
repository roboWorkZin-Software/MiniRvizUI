from dataclasses import replace
import math

import numpy as np

from pengro_object_detection.object_classifier import (
    classify_fit,
    table_candidate_rejection_reasons,
    TableClassificationConfig,
)
from pengro_object_detection.rectangle_geometry import fit_rectangle


def rectangle_points(
    visible_sides=(0, 1, 2, 3),
    length=1.2,
    width=0.75,
    angle=0.0,
):
    long_side = np.linspace(-length / 2, length / 2, 25)
    short_side = np.linspace(-width / 2, width / 2, 25)
    sides = (
        np.column_stack((long_side, np.full(25, -width / 2))),
        np.column_stack((long_side, np.full(25, width / 2))),
        np.column_stack((np.full(25, -length / 2), short_side)),
        np.column_stack((np.full(25, length / 2), short_side)),
    )
    points = np.vstack([sides[index] for index in visible_sides])
    rotation = np.array((
        (math.cos(angle), -math.sin(angle)),
        (math.sin(angle), math.cos(angle)),
    ))
    return points @ rotation.T


def test_table_classification_uses_dimensions_aspect_perimeter_and_confidence():
    fit = fit_rectangle(rectangle_points())

    assert fit is not None
    assert math.isclose(2.0 * (fit.length + fit.width), 3.9, abs_tol=1e-6)
    assert classify_fit(fit) == 'Possible Table'
    assert classify_fit(
        fit,
        TableClassificationConfig(min_perimeter=4.0, max_perimeter=4.7),
    ) == 'Rectangular Object'
    assert classify_fit(
        replace(fit, geometry_confidence=0.1),
    ) == 'Rectangular Object'


def test_partial_geometry_is_candidate_but_invalid_geometry_is_rejected():
    partial_fit = fit_rectangle(rectangle_points((0, 2)))
    invalid_fit = fit_rectangle(np.column_stack((
        np.linspace(-1.0, 1.0, 40),
        np.zeros(40),
    )))

    assert partial_fit is not None and partial_fit.rectangle_valid
    assert partial_fit.observed_side_count == 2
    assert classify_fit(partial_fit) == 'Possible Table'
    assert invalid_fit is not None and not invalid_fit.rectangle_valid
    assert classify_fit(invalid_fit) == 'Other Object'
    assert classify_fit(None) == 'Unknown'


def test_square_table_is_a_valid_table_candidate():
    fit = fit_rectangle(rectangle_points(length=0.8, width=0.8, angle=0.37))

    assert fit is not None and fit.rectangle_valid
    assert math.isclose(fit.length / fit.width, 1.0, abs_tol=0.02)
    assert classify_fit(fit) == 'Possible Table'


def test_narrow_rectangle_is_not_a_table_and_reports_width_rejection():
    fit = fit_rectangle(rectangle_points(length=0.838, width=0.105))

    assert fit is not None and fit.rectangle_valid
    assert math.isclose(fit.length, 0.838, abs_tol=0.01)
    assert math.isclose(fit.width, 0.105, abs_tol=0.01)
    assert classify_fit(fit) == 'Rectangular Object'
    assert any(
        'width 0.105 m outside' in reason
        for reason in table_candidate_rejection_reasons(fit)
    )
