import time
from collections import deque
from copy import deepcopy

import cv2
import numpy as np
import rclpy
from pengro_interfaces.srv import MeasureDepth
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


DEPTH_MIN_VALID_MM = 200
DEPTH_MAX_VALID_MM = 8000
DEPTH_NEAR_M = 0.3
DEPTH_FAR_M = 5.0
DEPTH_FRAME_BUFFER_SIZE = 24
MAX_MEASUREMENT_RADIUS = 12


def depth_image_array(message):
    if message.encoding != '16UC1':
        raise ValueError(f'Expected 16UC1 depth frames, got {message.encoding!r}.')
    if message.width <= 0 or message.height <= 0:
        raise ValueError('Depth image dimensions must be positive.')
    if message.step < message.width * 2:
        raise ValueError('Depth image row stride is shorter than one image row.')

    data = message.data
    try:
        payload = memoryview(data)
    except TypeError:
        payload = memoryview(bytes(data))
    if payload.nbytes < message.step * message.height:
        raise ValueError('Depth image payload is shorter than its dimensions.')

    dtype = np.dtype('>u2' if message.is_bigendian else '<u2')
    return np.ndarray(
        (message.height, message.width),
        dtype=dtype,
        buffer=payload,
        strides=(message.step, 2),
    ).copy()


def colorize_depth(depth_mm, near_m=DEPTH_NEAR_M, far_m=DEPTH_FAR_M):
    if not np.isfinite(near_m) or not np.isfinite(far_m) or far_m <= near_m:
        raise ValueError('Depth visualization range must be finite and increasing.')
    if depth_mm.ndim != 2 or depth_mm.dtype != np.uint16:
        raise ValueError('Depth visualization requires a 2D uint16 millimeter image.')

    near_mm = near_m * 1000.0
    far_mm = far_m * 1000.0
    normalized = np.clip(
        (depth_mm.astype(np.float32) - near_mm) * (255.0 / (far_mm - near_mm)),
        0,
        255,
    ).astype(np.uint8)
    color = cv2.applyColorMap(normalized, cv2.COLORMAP_TURBO)
    color[depth_mm == 0] = (0, 0, 0)
    return color


def measure_depth_at_pixel(depth_mm, u, v, radius, camera_info=None):
    if depth_mm.ndim != 2 or depth_mm.dtype != np.uint16:
        raise ValueError('Point measurement requires a 2D uint16 millimeter image.')
    if not 0 <= u < depth_mm.shape[1] or not 0 <= v < depth_mm.shape[0]:
        return {
            'success': False,
            'message': 'Selected pixel is outside the depth image.',
            'depth_z_m': 0.0,
            'range_m': 0.0,
            'range_valid': False,
            'valid_pixel_count': 0,
        }
    if not 0 <= radius <= MAX_MEASUREMENT_RADIUS:
        return {
            'success': False,
            'message': f'Measurement radius must be between 0 and {MAX_MEASUREMENT_RADIUS} pixels.',
            'depth_z_m': 0.0,
            'range_m': 0.0,
            'range_valid': False,
            'valid_pixel_count': 0,
        }

    left = max(0, u - radius)
    right = min(depth_mm.shape[1], u + radius + 1)
    top = max(0, v - radius)
    bottom = min(depth_mm.shape[0], v + radius + 1)
    region = depth_mm[top:bottom, left:right]
    valid_mask = (
        (region >= DEPTH_MIN_VALID_MM)
        & (region <= DEPTH_MAX_VALID_MM)
    )
    valid_pixel_count = int(np.count_nonzero(valid_mask))
    minimum_valid_pixels = min(
        region.size,
        max(3, int(np.ceil(region.size * 0.1))),
    )
    if valid_pixel_count < minimum_valid_pixels:
        return {
            'success': False,
            'message': 'Not enough valid depth pixels around the selected point.',
            'depth_z_m': 0.0,
            'range_m': 0.0,
            'range_valid': False,
            'valid_pixel_count': valid_pixel_count,
        }

    rows, columns = np.nonzero(valid_mask)
    depths_m = region[valid_mask].astype(np.float64) / 1000.0
    depth_z_m = float(np.median(depths_m))
    result = {
        'success': True,
        'message': 'Measured the median valid depth in the selected pixel neighborhood.',
        'depth_z_m': depth_z_m,
        'range_m': 0.0,
        'range_valid': False,
        'valid_pixel_count': valid_pixel_count,
    }

    if (
        camera_info is None
        or camera_info.width != depth_mm.shape[1]
        or camera_info.height != depth_mm.shape[0]
        or len(camera_info.k) < 9
    ):
        result['message'] += ' Camera intrinsics are unavailable; Euclidean range was not calculated.'
        return result
    fx, cx, fy, cy = (
        float(camera_info.k[0]),
        float(camera_info.k[2]),
        float(camera_info.k[4]),
        float(camera_info.k[5]),
    )
    if not all(np.isfinite(value) for value in (fx, fy, cx, cy)) or fx <= 0 or fy <= 0:
        result['message'] += ' Camera intrinsics are invalid; Euclidean range was not calculated.'
        return result

    pixel_x = columns.astype(np.float64) + left
    pixel_y = rows.astype(np.float64) + top
    range_values = np.sqrt(
        depths_m ** 2
        + ((pixel_x - cx) * depths_m / fx) ** 2
        + ((pixel_y - cy) * depths_m / fy) ** 2
    )
    result['range_m'] = float(np.median(range_values))
    result['range_valid'] = True
    return result


class DepthCameraNode(Node):
    def __init__(self):
        super().__init__('pengro_depth_camera')
        self.declare_parameter('near_m', DEPTH_NEAR_M)
        self.declare_parameter('far_m', DEPTH_FAR_M)
        self.declare_parameter('visualization_rate_hz', 10.0)
        self._near_m = float(self.get_parameter('near_m').value)
        self._far_m = float(self.get_parameter('far_m').value)
        visualization_rate = float(
            self.get_parameter('visualization_rate_hz').value
        )
        if (
            not np.isfinite(self._near_m)
            or not np.isfinite(self._far_m)
            or self._far_m <= self._near_m
            or not np.isfinite(visualization_rate)
            or visualization_rate <= 0
        ):
            raise ValueError('Depth visualization parameters must define a valid range and rate.')
        self._visualization_period = 1.0 / visualization_rate

        self._camera_info = None
        self._frames = deque(maxlen=DEPTH_FRAME_BUFFER_SIZE)
        self._last_visualization = 0.0
        self._publisher = self.create_publisher(
            CompressedImage,
            '/camera/depth/visualization/compressed',
            1,
        )
        self._depth_subscription = self.create_subscription(
            Image,
            '/camera/depth/image_raw',
            self._on_depth_image,
            qos_profile_sensor_data,
        )
        self._camera_info_subscription = self.create_subscription(
            CameraInfo,
            '/camera/depth/camera_info',
            self._on_camera_info,
            qos_profile_sensor_data,
        )
        self._measurement_service = self.create_service(
            MeasureDepth,
            '/pengro/camera/measure_depth',
            self._measure_depth,
        )
        self.get_logger().info(
            'Depth camera ready: 16UC1 millimeters -> colorized JPEG; '
            'measurements use timestamp-matched depth and CameraInfo.'
        )

    def _on_camera_info(self, message):
        self._camera_info = message

    def _on_depth_image(self, message):
        try:
            depth_mm = depth_image_array(message)
        except ValueError as error:
            self.get_logger().error(str(error))
            return

        header = deepcopy(message.header)
        self._frames.append((header, depth_mm))
        now = time.monotonic()
        if now - self._last_visualization < self._visualization_period:
            return
        self._last_visualization = now

        visualization = colorize_depth(depth_mm, self._near_m, self._far_m)
        encoded, jpeg = cv2.imencode(
            '.jpg',
            visualization,
            [cv2.IMWRITE_JPEG_QUALITY, 82],
        )
        if not encoded:
            self.get_logger().error('OpenCV could not encode the depth visualization as JPEG.')
            return

        result = CompressedImage()
        result.header = header
        result.format = (
            'jpeg; depth=16UC1; units=mm; '
            f'near={self._near_m:.2f}m; far={self._far_m:.2f}m'
        )
        result.data = jpeg.tobytes()
        self._publisher.publish(result)

    def _measure_depth(self, request, response):
        requested_header = request.image_header
        matching_frame = next(
            (
                (header, depth_mm)
                for header, depth_mm in reversed(self._frames)
                if header.frame_id == requested_header.frame_id
                and header.stamp.sec == requested_header.stamp.sec
                and header.stamp.nanosec == requested_header.stamp.nanosec
            ),
            None,
        )
        if matching_frame is None:
            response.success = False
            response.message = (
                'The displayed depth frame is no longer buffered. '
                'Click the current depth image and try again.'
            )
            response.valid_pixel_count = 0
            return response

        header, depth_mm = matching_frame
        camera_info = self._camera_info
        if (
            camera_info is not None
            and camera_info.header.frame_id != header.frame_id
        ):
            camera_info = None
        measurement = measure_depth_at_pixel(
            depth_mm,
            request.u,
            request.v,
            request.radius,
            camera_info,
        )
        response.success = measurement['success']
        response.message = measurement['message']
        response.depth_z_m = measurement['depth_z_m']
        response.range_m = measurement['range_m']
        response.range_valid = measurement['range_valid']
        response.valid_pixel_count = measurement['valid_pixel_count']
        response.sampled_header = deepcopy(header)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = DepthCameraNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
