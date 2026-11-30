#!/usr/bin/env python3

from collections import deque
import math
import time

from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener


ODOM_TF_FRESHNESS_TIMEOUT_SEC = 3.0
CALIBRATED_IMU_TOPIC = '/camera/gyro/calibrated'
RF2O_NODE_IDENTITY = ('/', 'CLaserOdometry2DNode')
EKF_NODE_IDENTITY = ('/', 'ekf_filter_node')
SLAM_NODE_IDENTITY = ('/', 'slam_toolbox')


def _normalize_gid(gid):
    if gid is None:
        return None
    if isinstance(gid, dict):
        gid = gid.get('data')
    if hasattr(gid, 'data'):
        gid = gid.data
    try:
        return bytes(gid)
    except (TypeError, ValueError):
        return None


def _participant_gid(gid):
    normalized = _normalize_gid(gid)
    if normalized is None or len(normalized) <= 4:
        return None
    # ROS GIDs end with a four-byte endpoint ID; the preceding bytes identify its participant.
    return normalized[:-4]


def _tf_owner_identities_from_endpoints(source_endpoints, tf_endpoints):
    if len(source_endpoints) != 1:
        return set()
    source_endpoint = source_endpoints[0]
    participant = _participant_gid(
        getattr(source_endpoint, 'endpoint_gid', None)
    )
    if participant is None or source_endpoint.node_name == '_NODE_NAME_UNKNOWN_':
        return set()
    matching_tf_endpoints = [
        endpoint
        for endpoint in tf_endpoints
        if _participant_gid(getattr(endpoint, 'endpoint_gid', None))
        == participant
    ]
    matching_identities = {
        (
            endpoint.node_namespace.rstrip('/') or '/',
            endpoint.node_name,
        )
        for endpoint in matching_tf_endpoints
        if endpoint.node_name != '_NODE_NAME_UNKNOWN_'
    }
    if len(matching_identities) != 1:
        return set()
    # This attributes an observed TFMessage to a ROS node via its DDS participant;
    # it is lower confidence than per-message publisher GID attribution.
    return matching_identities


def _single_expected_publisher_errors(topic, endpoints, expected_identity):
    identities = {
        (
            endpoint.node_namespace.rstrip('/') or '/',
            endpoint.node_name,
        )
        for endpoint in endpoints
    }
    if len(endpoints) != 1:
        return [
            f'{topic} must have exactly one expected publisher '
            f'{expected_identity[1]}; found {len(endpoints)}: '
            f'{sorted(identities)}.'
        ]
    if identities != {expected_identity}:
        return [
            f'{topic} must be published by {expected_identity[1]}; '
            f'found {sorted(identities)}.'
        ]
    return []


def _expected_tf_owner_identity(enable_ekf):
    return EKF_NODE_IDENTITY if enable_ekf else RF2O_NODE_IDENTITY


def _valid_occupancy_grid(message):
    info = message.info
    return (
        message.header.frame_id == 'map'
        and info.width > 0
        and info.height > 0
        and len(message.data) == info.width * info.height
        and math.isfinite(info.resolution)
        and info.resolution > 0.0
    )


def scan_timestamp_tf_errors(
    scan_stamps,
    transform_available,
    latest_transform_stamp_ns=None,
):
    if not scan_stamps:
        return ['No valid /scan timestamps are available for TF validation.']
    if latest_transform_stamp_ns is not None:
        scan_stamps = [
            stamp_ns
            for stamp_ns in scan_stamps
            if stamp_ns <= latest_transform_stamp_ns
        ]
        if not scan_stamps:
            return [
                'No recent /scan timestamp is covered by the latest '
                'odom -> base_link TF sample.'
            ]
    missing = [
        stamp_ns
        for stamp_ns in scan_stamps
        if not transform_available(stamp_ns)
    ]
    return [
        f'No odom -> base_link TF is available at /scan timestamp {stamp_ns}.'
        for stamp_ns in missing
    ]


class TFEdgeMonitor:
    def __init__(
        self,
        parent_frame='odom',
        child_frame='base_link',
        freshness_timeout_sec=ODOM_TF_FRESHNESS_TIMEOUT_SEC,
        detect_duplicate_samples=True,
    ):
        self.parent_frame = parent_frame
        self.child_frame = child_frame
        self.edge_name = f'{parent_frame} -> {child_frame}'
        self.freshness_timeout_sec = freshness_timeout_sec
        self.detect_duplicate_samples = detect_duplicate_samples
        self._observations = deque(maxlen=512)
        self._seen = {}
        self.last_verification_confidence = 'unverified'

    def record(self, message, publisher_gid, received_at):
        gid = _normalize_gid(publisher_gid)
        seen_in_message = set()
        for transform in message.transforms:
            parent = transform.header.frame_id
            child = transform.child_frame_id
            if parent != self.parent_frame and child != self.child_frame:
                continue

            stamp = transform.header.stamp
            stamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
            key = (gid, parent, child, stamp_ns)
            duplicate = key in seen_in_message or key in self._seen
            seen_in_message.add(key)
            self._seen[key] = received_at
            self._observations.append({
                'parent': parent,
                'child': child,
                'stamp_ns': stamp_ns,
                'received_at': received_at,
                'publisher_gid': gid,
                'duplicate': duplicate,
            })

        duplicate_window = (
            self.freshness_timeout_sec
            if self.freshness_timeout_sec is not None
            else ODOM_TF_FRESHNESS_TIMEOUT_SEC
        )
        cutoff = received_at - duplicate_window
        self._seen = {
            key: timestamp
            for key, timestamp in self._seen.items()
            if timestamp >= cutoff
        }

    def latest_edge_stamp_ns(self):
        stamps = [
            item['stamp_ns']
            for item in self._observations
            if (
                item['parent'] == self.parent_frame
                and item['child'] == self.child_frame
            )
        ]
        return max(stamps, default=None)

    def validate(
        self,
        now_ros_ns,
        now_monotonic,
        publisher_identities,
        expected_identities,
        fallback_owner_identities=None,
        require_fresh_timestamp=True,
    ):
        self.last_verification_confidence = 'unverified'
        fallback_owner_identities = (
            set() if fallback_owner_identities is None
            else fallback_owner_identities
        )
        cutoff = (
            now_monotonic - self.freshness_timeout_sec
            if self.freshness_timeout_sec is not None
            else float('-inf')
        )
        recent = [
            item for item in self._observations
            if item['received_at'] >= cutoff
        ]
        exact = [
            item for item in recent
            if (
                item['parent'] == self.parent_frame
                and item['child'] == self.child_frame
            )
        ]
        errors = []

        incorrect_edges = sorted({
            (item['parent'], item['child'])
            for item in recent
            if (
                item['parent'] != self.parent_frame
                or item['child'] != self.child_frame
            )
        })
        if incorrect_edges:
            errors.append(
                f'Unexpected TF edge(s) related to {self.edge_name}: '
                f'{incorrect_edges}; expected {self.edge_name}.'
            )
        if not exact:
            errors.append(
                f'No recent actual {self.edge_name} transform message was received.'
                if not recent
                else f'No recent actual {self.edge_name} transform message was '
                'received; observed frame names do not match.'
            )
            return errors

        if self.detect_duplicate_samples and any(
            item['duplicate'] for item in exact
        ):
            errors.append(
                f'Duplicate {self.edge_name} transform message(s) were received.'
            )

        publisher_gids = {
            item['publisher_gid']
            for item in exact
            if item['publisher_gid'] is not None
        }
        fallback_owner_verified = (
            len(expected_identities) == 1
            and fallback_owner_identities == expected_identities
        )
        missing_gid = any(item['publisher_gid'] is None for item in exact)
        if len(publisher_gids) > 1:
            errors.append(
                f'Conflicting publishers are sending {self.edge_name} transforms.'
            )
        if missing_gid and not fallback_owner_verified:
            errors.append(
                f'Could not identify the publisher GID for a {self.edge_name} '
                'transform message, and DDS participant graph information did '
                'not uniquely match the expected owner.'
            )

        latest_by_publisher = {}
        for item in exact:
            key = item['publisher_gid']
            if (
                key not in latest_by_publisher
                or item['received_at'] > latest_by_publisher[key]['received_at']
            ):
                latest_by_publisher[key] = item
        if require_fresh_timestamp:
            timeout_ns = (
                int(self.freshness_timeout_sec * 1_000_000_000)
                if self.freshness_timeout_sec is not None
                else None
            )
            for item in latest_by_publisher.values():
                age_ns = now_ros_ns - item['stamp_ns']
                if item['stamp_ns'] <= 0 or age_ns < 0:
                    errors.append(
                        f'{self.edge_name} transform has a zero or future timestamp.'
                    )
                elif timeout_ns is not None and age_ns > timeout_ns:
                    errors.append(
                        f'{self.edge_name} transform timestamp is stale.'
                    )

        observed_identities = set()
        for gid in publisher_gids:
            identity = publisher_identities.get(gid)
            if identity is None:
                errors.append(
                    f'Could not map a {self.edge_name} message GID to a live '
                    '/tf publisher endpoint.'
                )
            else:
                observed_identities.add(identity)

        if not expected_identities:
            errors.append(
                f'Could not determine the expected {self.edge_name} TF owner '
                'from the selected odometry topic.'
            )
        elif missing_gid and fallback_owner_verified:
            observed_identities.update(fallback_owner_identities)
            self.last_verification_confidence = 'dds_participant_graph_fallback'
        if observed_identities and observed_identities != expected_identities:
            errors.append(
                f'{self.edge_name} transform owner does not match the '
                'selected source.'
            )
        elif not observed_identities:
            errors.append(
                f'Could not verify the {self.edge_name} transform owner.'
            )
        elif not missing_gid:
            self.last_verification_confidence = 'per_message_publisher_gid'

        return errors


# Keep the previous internal name available to downstream tests and tools.
OdomTransformMonitor = TFEdgeMonitor


class SlamReadiness(Node):
    def __init__(self):
        super().__init__('pengro_slam_readiness')
        self.declare_parameter('enable_ekf', False)
        self.declare_parameter('tf_geometry_validated', False)
        self.declare_parameter('require_gemini_imu', False)
        self.declare_parameter('imu_topic', '/camera/gyro/sample')
        self.declare_parameter('expected_imu_frame_id', '')

        self.enable_ekf = bool(self.get_parameter('enable_ekf').value)
        self.tf_geometry_validated = bool(
            self.get_parameter('tf_geometry_validated').value
        )
        self.require_imu = bool(
            self.get_parameter('require_gemini_imu').value
        )
        self.imu_topic = str(self.get_parameter('imu_topic').value)
        self.expected_imu_frame_id = str(
            self.get_parameter('expected_imu_frame_id').value
        )

        self.scan_seen = None
        self.scan_stamps = deque(maxlen=5)
        self.scan_stamp_invalid = False
        self.map_seen = None
        self.map_valid = False
        self.odom_seen = None
        self.odom_twist_valid = False
        self.filtered_seen = None
        self.imu_seen = None
        self.last_imu_stamp = None
        self.imu_duplicate_or_backward = False
        self.imu_stamp_invalid = False
        self.imu_frame_id = ''
        self.imu_frame_mismatch = False
        self.imu_angular_velocity_valid = False
        self.calibrated_imu_seen = None
        self.calibrated_frame_id = ''
        self.calibrated_stamp_invalid = False
        self.calibrated_duplicate_or_backward = False
        self.calibrated_angular_velocity_valid = False
        self.last_calibrated_stamp = None
        self.odom_tf_monitor = TFEdgeMonitor('odom', 'base_link')
        self.map_tf_monitor = TFEdgeMonitor(
            'map',
            'odom',
            freshness_timeout_sec=None,
            detect_duplicate_samples=False,
        )

        self.create_subscription(
            LaserScan, '/scan', self._scan, qos_profile_sensor_data
        )
        self.create_subscription(
            OccupancyGrid, '/map', self._map, 10
        )
        self.create_subscription(
            TFMessage, '/tf', self._tf_message, 100
        )
        odom_topic = '/odom'
        self.create_subscription(Odometry, odom_topic, self._odom, 10)
        if self.enable_ekf:
            self.create_subscription(
                Odometry,
                '/odometry/filtered',
                self._filtered,
                10,
            )
        if self.require_imu:
            self.create_subscription(
                Imu, self.imu_topic, self._imu, qos_profile_sensor_data
            )
            if self.enable_ekf:
                self.create_subscription(
                    Imu,
                    CALIBRATED_IMU_TOPIC,
                    self._calibrated_imu,
                    qos_profile_sensor_data,
                )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_service(
            Trigger,
            '/pengro/slam/readiness',
            self._readiness,
        )

    @staticmethod
    def _stamp_nanoseconds(message):
        stamp = message.header.stamp
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)

    def _scan(self, message):
        self.scan_seen = time.monotonic()
        stamp = self._stamp_nanoseconds(message)
        if stamp <= 0:
            self.scan_stamp_invalid = True
        else:
            self.scan_stamps.append(stamp)

    def _map(self, message):
        self.map_seen = time.monotonic()
        self.map_valid = _valid_occupancy_grid(message)

    def _odom(self, message):
        self.odom_seen = time.monotonic()
        if self.enable_ekf:
            covariance = message.twist.covariance
            self.odom_twist_valid = (
                len(covariance) == 36
                and math.isfinite(message.twist.twist.linear.x)
                and math.isfinite(covariance[0])
                and covariance[0] > 0.0
            )

    def _filtered(self, _message):
        self.filtered_seen = time.monotonic()

    def _tf_message(self, message, message_info):
        if hasattr(message_info, 'get'):
            publisher_gid = message_info.get('publisher_gid')
        else:
            publisher_gid = getattr(message_info, 'publisher_gid', None)
        received_at = time.monotonic()
        self.odom_tf_monitor.record(message, publisher_gid, received_at)
        self.map_tf_monitor.record(message, publisher_gid, received_at)

    def _imu(self, message):
        stamp = self._stamp_nanoseconds(message)
        now = time.monotonic()
        self.imu_seen = now
        self.imu_frame_id = message.header.frame_id
        self.imu_frame_mismatch = bool(self.expected_imu_frame_id) and (
            self.imu_frame_id != self.expected_imu_frame_id
        )
        if stamp <= 0:
            self.imu_stamp_invalid = True
        if self.last_imu_stamp is not None and stamp <= self.last_imu_stamp:
            self.imu_duplicate_or_backward = True
        self.last_imu_stamp = stamp
        self.imu_angular_velocity_valid = all(
            math.isfinite(value)
            for value in (
                message.angular_velocity.x,
                message.angular_velocity.y,
                message.angular_velocity.z,
            )
        )

    def _calibrated_imu(self, message):
        self.calibrated_imu_seen = time.monotonic()
        self.calibrated_frame_id = message.header.frame_id
        stamp = self._stamp_nanoseconds(message)
        if stamp <= 0:
            self.calibrated_stamp_invalid = True
        if (
            self.last_calibrated_stamp is not None
            and stamp <= self.last_calibrated_stamp
        ):
            self.calibrated_duplicate_or_backward = True
        self.last_calibrated_stamp = stamp
        self.calibrated_angular_velocity_valid = (
            all(
                math.isfinite(value)
                for value in (
                    message.angular_velocity.x,
                    message.angular_velocity.y,
                    message.angular_velocity.z,
                )
            )
            and self._positive_definite_covariance(
                message.angular_velocity_covariance
            )
        )

    @staticmethod
    def _positive_definite_covariance(covariance):
        if (
            len(covariance) != 9
            or not all(math.isfinite(value) for value in covariance)
        ):
            return False
        if not math.isclose(covariance[1], covariance[3], rel_tol=1e-6, abs_tol=1e-18):
            return False
        if not math.isclose(covariance[2], covariance[6], rel_tol=1e-6, abs_tol=1e-18):
            return False
        if not math.isclose(covariance[5], covariance[7], rel_tol=1e-6, abs_tol=1e-18):
            return False
        a, b, c = covariance[0], covariance[1], covariance[2]
        d, e, f = covariance[4], covariance[5], covariance[8]
        minor_2 = a * d - b * b
        determinant = a * (d * f - e * e) - b * (b * f - c * e) + c * (b * e - c * d)
        return a > 0.0 and minor_2 > 0.0 and determinant > 0.0

    def _has_recent(self, value, timeout=3.0):
        return value is not None and time.monotonic() - value <= timeout

    def _topic_available(self, topic, expected_type):
        names = dict(self.get_topic_names_and_types())
        types = names.get(topic)
        if types is None:
            return False
        return expected_type in types

    def _publisher_names(self, topic):
        return {
            endpoint.node_name
            for endpoint in self.get_publishers_info_by_topic(topic)
        }

    @staticmethod
    def _endpoint_identity(endpoint):
        namespace = endpoint.node_namespace.rstrip('/') or '/'
        return (namespace, endpoint.node_name)

    @staticmethod
    def _endpoint_gid(endpoint):
        return _normalize_gid(endpoint.endpoint_gid)

    def _tf_publisher_identities_by_gid(self):
        return {
            self._endpoint_gid(endpoint): self._endpoint_identity(endpoint)
            for endpoint in self.get_publishers_info_by_topic('/tf')
            if self._endpoint_gid(endpoint) is not None
        }

    def _subscriber_names(self, topic):
        return {
            endpoint.node_name
            for endpoint in self.get_subscriptions_info_by_topic(topic)
        }

    def _tf_available(self, parent, child):
        try:
            self.tf_buffer.lookup_transform(
                parent, child, rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=1.0)
            )
            return True
        except (TransformException, RuntimeError):
            return False

    def _tf_available_at_scan_stamp(self, stamp_ns):
        try:
            self.tf_buffer.lookup_transform(
                'odom',
                'base_link',
                rclpy.time.Time(nanoseconds=stamp_ns),
                timeout=rclpy.duration.Duration(seconds=0.05),
            )
            return True
        except (TransformException, RuntimeError):
            return False

    def _readiness(self, _request, response):
        errors = []
        if self.enable_ekf and not self.tf_geometry_validated:
            errors.append(
                'EKF mode requires physically measured base_link and sensor '
                'extrinsics; tf_geometry_validated is false.'
            )
        if self.enable_ekf and not self.require_imu:
            errors.append('EKF mode requires validated Gemini IMU input.')
        if not self._topic_available('/scan', 'sensor_msgs/msg/LaserScan'):
            errors.append('Missing /scan with sensor_msgs/msg/LaserScan.')
        elif not self._has_recent(self.scan_seen):
            errors.append('No recent real /scan data was received.')
        if self.scan_stamp_invalid:
            errors.append('/scan contains a zero or invalid timestamp.')
        errors.extend(
            scan_timestamp_tf_errors(
                self.scan_stamps,
                self._tf_available_at_scan_stamp,
                self.odom_tf_monitor.latest_edge_stamp_ns(),
            )
        )
        scan_publisher_endpoints = self.get_publishers_info_by_topic('/scan')
        scan_publishers = {
            endpoint.node_name for endpoint in scan_publisher_endpoints
        }
        if len(scan_publisher_endpoints) != 1:
            errors.append(
                f'/scan must have exactly one real sensor publisher; found '
                f'{len(scan_publisher_endpoints)}: {sorted(scan_publishers)}.'
            )
        scan_subscribers = self._subscriber_names('/scan')
        if 'slam_toolbox' not in scan_subscribers:
            errors.append('SLAM Toolbox is not directly subscribed to /scan.')

        odom_topic = '/odom'
        odom_type = 'nav_msgs/msg/Odometry'
        if not self._topic_available(odom_topic, odom_type):
            errors.append(f'Missing {odom_topic} with {odom_type}.')
        elif not self._has_recent(self.odom_seen):
            errors.append(f'No recent data received on {odom_topic}.')
        elif self.enable_ekf and not self.odom_twist_valid:
            errors.append(
                f'{odom_topic} must provide finite linear.x and positive '
                'finite twist covariance for the fused forward velocity.'
            )
        odom_publisher_endpoints = self.get_publishers_info_by_topic(odom_topic)
        odom_publishers = {
            endpoint.node_name for endpoint in odom_publisher_endpoints
        }
        errors.extend(_single_expected_publisher_errors(
            odom_topic,
            odom_publisher_endpoints,
            RF2O_NODE_IDENTITY,
        ))
        if (
            len(odom_publisher_endpoints) == 1
            and next(iter(odom_publishers)) not in scan_subscribers
        ):
            errors.append(
                f'The {odom_topic} publisher is not subscribed to the original /scan.'
            )

        if not self._topic_available('/map', 'nav_msgs/msg/OccupancyGrid'):
            errors.append('Missing /map with nav_msgs/msg/OccupancyGrid.')
        elif self.map_seen is None:
            errors.append('No OccupancyGrid update has been received on /map yet.')
        elif not self.map_valid:
            errors.append(
                '/map must contain a valid map-frame grid with positive dimensions, '
                'matching cell data, and positive finite resolution.'
            )
        map_publisher_endpoints = self.get_publishers_info_by_topic('/map')
        errors.extend(_single_expected_publisher_errors(
            '/map',
            map_publisher_endpoints,
            SLAM_NODE_IDENTITY,
        ))
        if not self._tf_available('map', 'odom'):
            errors.append('SLAM Toolbox is not publishing map -> odom TF.')
        map_tf_owners = {SLAM_NODE_IDENTITY}
        map_tf_fallback_owners = _tf_owner_identities_from_endpoints(
            map_publisher_endpoints,
            self.get_publishers_info_by_topic('/tf'),
        )
        errors.extend(self.map_tf_monitor.validate(
            now_ros_ns=self.get_clock().now().nanoseconds,
            now_monotonic=time.monotonic(),
            publisher_identities=self._tf_publisher_identities_by_gid(),
            expected_identities=map_tf_owners,
            fallback_owner_identities=map_tf_fallback_owners,
            require_fresh_timestamp=False,
        ))

        if not self._tf_available('base_link', 'laser_frame'):
            errors.append('Missing TF base_link -> laser_frame.')

        if self.enable_ekf:
            if not self._topic_available(
                '/odometry/filtered', 'nav_msgs/msg/Odometry'
            ):
                errors.append(
                    'Missing /odometry/filtered with nav_msgs/msg/Odometry.'
                )
            elif not self._has_recent(self.filtered_seen):
                errors.append(
                    'EKF is not publishing recent /odometry/filtered data.'
                )
            if not self._tf_available('odom', 'base_link'):
                errors.append(
                    'Missing odom -> base_link TF from the fusion-mode EKF.'
                )
            filtered_publisher_endpoints = self.get_publishers_info_by_topic(
                '/odometry/filtered'
            )
            errors.extend(_single_expected_publisher_errors(
                '/odometry/filtered',
                filtered_publisher_endpoints,
                EKF_NODE_IDENTITY,
            ))
        tf_owner_topic = (
            '/odometry/filtered' if self.enable_ekf else odom_topic
        )
        expected_tf_endpoints = self.get_publishers_info_by_topic(
            tf_owner_topic
        )
        expected_tf_owners = {_expected_tf_owner_identity(self.enable_ekf)}
        fallback_tf_owners = _tf_owner_identities_from_endpoints(
            expected_tf_endpoints,
            self.get_publishers_info_by_topic('/tf'),
        )

        errors.extend(self.odom_tf_monitor.validate(
            now_ros_ns=self.get_clock().now().nanoseconds,
            now_monotonic=time.monotonic(),
            publisher_identities=self._tf_publisher_identities_by_gid(),
            expected_identities=expected_tf_owners,
            fallback_owner_identities=fallback_tf_owners,
        ))
        if not self._tf_available('odom', 'base_link'):
            errors.append(
                'TF buffer cannot resolve odom -> base_link.'
            )

        if self.require_imu:
            if not self._topic_available(
                self.imu_topic, 'sensor_msgs/msg/Imu'
            ):
                errors.append(
                    f'Missing {self.imu_topic} with sensor_msgs/msg/Imu.'
                )
            elif not self._has_recent(self.imu_seen):
                errors.append(
                    f'No recent Gemini IMU data received on {self.imu_topic}.'
                )
            if self.imu_duplicate_or_backward:
                errors.append(
                    'Gemini IMU timestamps contain duplicates or backward values.'
                )
            if self.imu_stamp_invalid:
                errors.append('Gemini IMU contains zero or invalid timestamps.')
            if not self.imu_frame_id:
                errors.append('Gemini IMU messages have an empty frame_id.')
            if not self.expected_imu_frame_id:
                errors.append(
                    'A measured expected_imu_frame_id is required for fusion.'
                )
            elif self.imu_frame_mismatch:
                errors.append(
                    f'Gemini IMU frame {self.imu_frame_id!r} does not match '
                    f'expected frame {self.expected_imu_frame_id!r}.'
                )
            if self.expected_imu_frame_id and not self._tf_available(
                'base_link',
                self.expected_imu_frame_id,
            ):
                errors.append(
                    'Missing TF from base_link to Gemini IMU frame '
                    f'{self.expected_imu_frame_id}.'
                )
            if not self.imu_angular_velocity_valid:
                errors.append(
                    'Gemini IMU angular velocity must contain three finite '
                    'components.'
                )
            if self.enable_ekf:
                if not self._topic_available(
                    CALIBRATED_IMU_TOPIC,
                    'sensor_msgs/msg/Imu',
                ):
                    errors.append(
                        'Missing calibrated Gemini topic '
                        f'{CALIBRATED_IMU_TOPIC}.'
                    )
                elif not self._has_recent(self.calibrated_imu_seen):
                    errors.append(
                        'No recent calibrated Gemini IMU data is reaching '
                        f'{CALIBRATED_IMU_TOPIC}.'
                    )
                if self.calibrated_frame_id != self.expected_imu_frame_id:
                    errors.append(
                        'Calibrated Gemini IMU frame does not match expected '
                        f'frame {self.expected_imu_frame_id!r}.'
                    )
                if self.calibrated_stamp_invalid:
                    errors.append(
                        'Calibrated Gemini IMU contains zero or invalid timestamps.'
                    )
                if self.calibrated_duplicate_or_backward:
                    errors.append(
                        'Calibrated Gemini IMU timestamps contain duplicates '
                        'or backward values.'
                    )
                if not self.calibrated_angular_velocity_valid:
                    errors.append(
                        'Calibrated Gemini angular velocity or its full '
                        'covariance matrix is invalid.'
                    )

        if errors:
            response.success = False
            response.message = 'Mapping readiness failed: ' + ' '.join(errors)
        else:
            response.success = True
            confidence = {
                self.odom_tf_monitor.last_verification_confidence,
                self.map_tf_monitor.last_verification_confidence,
            }
            if 'dds_participant_graph_fallback' in confidence:
                response.message = (
                    'LiDAR, RF2O, TF and the selected mapping mode are ready. '
                    'TF ownership confidence is reduced: rclpy did not provide '
                    'per-message publisher GID, so the observed TF edges were '
                    'attributed through the unique DDS participant-to-node match.'
                )
            else:
                response.message = (
                    'LiDAR, RF2O, TF and the selected mapping mode are ready; '
                    'TF ownership was verified from per-message publisher GIDs.'
                )
        return response


def main(args=None):
    rclpy.init(args=args)
    node = SlamReadiness()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
