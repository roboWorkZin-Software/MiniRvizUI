from types import SimpleNamespace

import numpy as np
import pytest

from pengro_perception.person_detector import (
    depth_image_array,
    estimate_depth_m,
    rgb_image_array,
)


def test_rgb_image_array_respects_padded_rows():
    message = SimpleNamespace(
        encoding='rgb8',
        width=1,
        height=2,
        step=4,
        data=bytes([1, 2, 3, 99, 4, 5, 6, 99]),
    )

    result = rgb_image_array(message)

    assert result.tolist() == [[[1, 2, 3]], [[4, 5, 6]]]


def test_depth_image_array_reads_16uc1_rows_and_units_as_raw_mm():
    message = SimpleNamespace(
        encoding='16UC1',
        width=2,
        height=2,
        step=4,
        is_bigendian=False,
        data=bytes([0xE8, 0x03, 0xD0, 0x07, 0xB8, 0x0B, 0xA0, 0x0F]),
    )

    result = depth_image_array(message)

    assert result.tolist() == [[1000, 2000], [3000, 4000]]


def test_distance_uses_the_median_of_valid_torso_depth_pixels():
    depth = np.full((20, 20), 3000, dtype=np.uint16)
    depth[6:14, 6:14] = 1200
    depth[8, 8] = 0

    distance = estimate_depth_m(depth, (0, 0, 20, 20))

    assert distance == pytest.approx(1.2)


def test_distance_is_unavailable_when_the_roi_has_too_few_valid_pixels():
    depth = np.zeros((20, 20), dtype=np.uint16)

    assert estimate_depth_m(depth, (0, 0, 20, 20)) is None


def test_image_decoders_reject_bad_encoding_and_truncated_data():
    with pytest.raises(ValueError, match='Expected rgb8'):
        rgb_image_array(SimpleNamespace(encoding='bgr8'))
    with pytest.raises(ValueError, match='shorter'):
        depth_image_array(SimpleNamespace(
            encoding='16UC1',
            width=2,
            height=1,
            step=4,
            is_bigendian=False,
            data=bytes([1, 2]),
        ))
