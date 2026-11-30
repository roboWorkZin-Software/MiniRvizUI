from array import array
from types import SimpleNamespace

import numpy as np
from sensor_msgs.msg import CameraInfo, Image

from pengro_depth_camera.depth_camera import (
    colorize_depth,
    depth_image_array,
    measure_depth_at_pixel,
)


def test_decodes_16uc1_depth_with_row_padding_and_endianness():
    message = Image()
    message.width = 2
    message.height = 2
    message.encoding = '16UC1'
    message.is_bigendian = False
    message.step = 6
    message.data = array('B', [0xE8, 0x03, 0xD0, 0x07, 0, 0, 0xC4, 0x09, 0xB8, 0x0B, 0, 0])

    assert depth_image_array(message).tolist() == [[1000, 2000], [2500, 3000]]


def test_colorizes_real_depth_and_marks_invalid_zero_pixels_black():
    depth_mm = np.array([[0, 300], [1000, 5000]], dtype=np.uint16)

    color = colorize_depth(depth_mm)

    assert color.shape == (2, 2, 3)
    assert color[0, 0].tolist() == [0, 0, 0]
    assert not np.array_equal(color[0, 1], color[1, 1])


def test_measures_median_depth_and_camera_range_using_intrinsics():
    depth_mm = np.full((9, 9), 1000, dtype=np.uint16)
    camera_info = CameraInfo()
    camera_info.width = 9
    camera_info.height = 9
    camera_info.k = [100.0, 0.0, 4.0, 0.0, 100.0, 4.0, 0.0, 0.0, 1.0]

    result = measure_depth_at_pixel(depth_mm, 4, 4, 3, camera_info)

    assert result['success']
    assert result['depth_z_m'] == 1.0
    assert result['range_valid']
    assert result['range_m'] >= result['depth_z_m']
    assert result['valid_pixel_count'] == 49


def test_reports_invalid_depth_without_fabricating_a_distance():
    depth_mm = np.zeros((9, 9), dtype=np.uint16)
    result = measure_depth_at_pixel(depth_mm, 4, 4, 3, SimpleNamespace())

    assert not result['success']
    assert result['depth_z_m'] == 0.0
    assert result['valid_pixel_count'] == 0
