import time

import cv2
import numpy as np
import rclpy
from message_filters import ApproximateTimeSynchronizer, Subscriber
from pengro_interfaces.msg import PersonDetection, PersonDetectionArray
from rclpy.node import Node
from sensor_msgs.msg import Image


def rgb_image_array(message):
    if message.encoding != 'rgb8':
        raise ValueError(
            f'Expected rgb8 color frames, got {message.encoding!r}'
        )
    if message.width <= 0 or message.height <= 0:
        raise ValueError('RGB image dimensions must be positive')
    if message.step < message.width * 3:
        raise ValueError('RGB image row stride is too short')
    if len(message.data) < message.step * message.height:
        raise ValueError('RGB image payload is shorter than its dimensions')

    return np.ndarray(
        (message.height, message.width, 3),
        dtype=np.uint8,
        buffer=message.data,
        strides=(message.step, 3, 1),
    ).copy()


def depth_image_array(message):
    if message.encoding != '16UC1':
        raise ValueError(
            f'Expected 16UC1 depth frames, got {message.encoding!r}'
        )
    if message.width <= 0 or message.height <= 0:
        raise ValueError('Depth image dimensions must be positive')
    if message.step < message.width * 2:
        raise ValueError('Depth image row stride is too short')
    if len(message.data) < message.step * message.height:
        raise ValueError('Depth image payload is shorter than its dimensions')

    dtype = np.dtype('>u2' if message.is_bigendian else '<u2')
    return np.ndarray(
        (message.height, message.width),
        dtype=dtype,
        buffer=message.data,
        strides=(message.step, 2),
    ).copy()


def estimate_depth_m(depth_mm, box):
    x, y, width, height = box
    left = max(0, int(round(x + width * 0.25)))
    right = min(depth_mm.shape[1], int(round(x + width * 0.75)))
    top = max(0, int(round(y + height * 0.2)))
    bottom = min(depth_mm.shape[0], int(round(y + height * 0.8)))
    if right <= left or bottom <= top:
        return None

    region = depth_mm[top:bottom, left:right]
    valid = region[(region >= 200) & (region <= 8000)]
    if valid.size < max(10, int(region.size * 0.1)):
        return None
    return float(np.median(valid)) / 1000.0


class CameraPersonDetector(Node):
    def __init__(self):
        super().__init__('camera_person_detector')
        self._publisher = self.create_publisher(
            PersonDetectionArray,
            '/pengro/perception/person_detections',
            5,
        )
        self._hog = cv2.HOGDescriptor()
        self._hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self._last_detection_time = 0.0
        self._alignment_warning_logged = False

        color_subscriber = Subscriber(
            self, Image, '/camera/color/image_raw'
        )
        depth_subscriber = Subscriber(
            self, Image, '/camera/depth/image_raw'
        )
        synchronizer = ApproximateTimeSynchronizer(
            [color_subscriber, depth_subscriber],
            queue_size=5,
            slop=0.05,
        )
        synchronizer.registerCallback(self._process_images)
        self._synchronizer = synchronizer

        self.get_logger().info(
            'OpenCV HOG detector listening for synchronized Gemini RGB-D'
        )

    def _process_images(self, color_message, depth_message):
        now = time.monotonic()
        if now - self._last_detection_time < 0.5:
            return
        self._last_detection_time = now

        try:
            color = rgb_image_array(color_message)
            depth_mm = depth_image_array(depth_message)
        except ValueError as error:
            self.get_logger().error(str(error))
            return

        aligned = (
            color_message.header.frame_id == depth_message.header.frame_id
            and color_message.width == depth_message.width
            and color_message.height == depth_message.height
        )
        if not aligned and not self._alignment_warning_logged:
            self.get_logger().warning(
                'RGB and depth frames are not aligned; distances are omitted'
            )
            self._alignment_warning_logged = True
        elif aligned:
            self._alignment_warning_logged = False

        target_width = 960
        target_height = max(
            128,
            round(color_message.height * target_width / color_message.width),
        )
        target_height = max(
            128,
            round(color_message.height * target_width / color_message.width),
        )
        bgr = cv2.cvtColor(color, cv2.COLOR_RGB2BGR)
        resized = cv2.resize(bgr, (target_width, target_height))
        boxes, scores = self._hog.detectMultiScale(
            resized,
            hitThreshold=0.0,
            winStride=(8, 8),
            padding=(8, 8),
            scale=1.05,
        )
        scale_x = color_message.width / target_width
        scale_y = color_message.height / target_height

        result = PersonDetectionArray()
        result.header = color_message.header
        result.image_width = color_message.width
        result.image_height = color_message.height
        for box, score in zip(boxes, scores):
            small_x, small_y, small_width, small_height = map(int, box)
            left = max(0, int(round(small_x * scale_x)))
            top = max(0, int(round(small_y * scale_y)))
            right = min(
                color_message.width,
                int(round((small_x + small_width) * scale_x)),
            )
            bottom = min(
                color_message.height,
                int(round((small_y + small_height) * scale_y)),
            )
            if right <= left or bottom <= top:
                continue
            detection = PersonDetection()
            detection.x = left
            detection.y = top
            detection.width = right - left
            detection.height = bottom - top
            detection.score = float(score)
            distance_m = (
                estimate_depth_m(
                    depth_mm,
                    (left, top, right - left, bottom - top),
                )
                if aligned
                else None
            )
            detection.distance_valid = distance_m is not None
            detection.distance_m = distance_m or 0.0
            result.people.append(detection)

        self._publisher.publish(result)


def main(args=None):
    rclpy.init(args=args)
    node = CameraPersonDetector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
