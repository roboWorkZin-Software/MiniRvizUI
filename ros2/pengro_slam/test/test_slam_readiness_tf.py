from collections import deque
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    'pengro_slam_readiness_tf',
    ROOT / 'scripts/slam_readiness.py',
)
READINESS = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(READINESS)
OdomTransformMonitor = READINESS.OdomTransformMonitor
SlamReadiness = READINESS.SlamReadiness
TFEdgeMonitor = READINESS.TFEdgeMonitor
expected_tf_owner_identity = READINESS._expected_tf_owner_identity
profile_configuration_errors = READINESS._profile_configuration_errors
timestamp_sequence_problem = READINESS._timestamp_sequence_problem
single_expected_publisher_errors = READINESS._single_expected_publisher_errors
tf_owner_identities_from_endpoints = READINESS._tf_owner_identities_from_endpoints
valid_occupancy_grid = READINESS._valid_occupancy_grid
scan_timestamp_tf_errors = READINESS.scan_timestamp_tf_errors
map_output_errors = READINESS._map_output_errors

NOW_NS = 20_000_000_000
NOW_MONOTONIC = 100.0
RF2O_GID = b'rf2o-publisher-gid'
EKF_GID = b'ekf-publisher-gid'
SLAM_GID = b'slam-publisher-gid'
RF2O_IDENTITY = ('/', 'CLaserOdometry2DNode')
EKF_IDENTITY = ('/', 'ekf_filter_node')
SLAM_IDENTITY = ('/', 'slam_toolbox')


def transform(parent='odom', child='base_link', stamp_ns=NOW_NS):
    return SimpleNamespace(
        header=SimpleNamespace(
            frame_id=parent,
            stamp=SimpleNamespace(
                sec=stamp_ns // 1_000_000_000,
                nanosec=stamp_ns % 1_000_000_000,
            ),
        ),
        child_frame_id=child,
    )


def record(monitor, publisher_gid, *transforms, received_at=NOW_MONOTONIC):
    monitor.record(
        SimpleNamespace(transforms=list(transforms)),
        publisher_gid,
        received_at,
    )


def errors(
    monitor,
    expected_identities,
    publishers=None,
    now_ns=NOW_NS,
    fallback_owner_identities=None,
):
    return monitor.validate(
        now_ros_ns=now_ns,
        now_monotonic=NOW_MONOTONIC,
        publisher_identities=publishers or {
            RF2O_GID: RF2O_IDENTITY,
            EKF_GID: EKF_IDENTITY,
        },
        expected_identities=expected_identities,
        fallback_owner_identities=fallback_owner_identities,
    )


def test_baseline_accepts_a_fresh_rf2o_owned_transform():
    monitor = OdomTransformMonitor()
    record(monitor, RF2O_GID, transform())

    assert errors(monitor, {RF2O_IDENTITY}) == []


def test_ekf_accepts_its_transform_when_rf2o_endpoint_sends_no_transform():
    monitor = OdomTransformMonitor()
    record(monitor, EKF_GID, transform())
    # RF2O's endpoint is discoverable, but it has emitted no edge message.
    endpoints = {
        RF2O_GID: RF2O_IDENTITY,
        EKF_GID: EKF_IDENTITY,
    }

    assert errors(monitor, {EKF_IDENTITY}, publishers=endpoints) == []


def test_ekf_accepts_a_fresh_ekf_owned_transform():
    monitor = OdomTransformMonitor()
    record(monitor, EKF_GID, transform())

    assert errors(monitor, {EKF_IDENTITY}) == []


def test_missing_callback_gid_uses_matching_odometry_dds_participant():
    monitor = OdomTransformMonitor()
    record(monitor, None, transform())

    assert errors(
        monitor,
        {RF2O_IDENTITY},
        fallback_owner_identities={RF2O_IDENTITY},
    ) == []
    assert monitor.last_verification_confidence == 'dds_participant_graph_fallback'


def test_missing_callback_gid_is_rejected_without_unambiguous_graph_owner():
    monitor = OdomTransformMonitor()
    record(monitor, None, transform())

    result = errors(monitor, {RF2O_IDENTITY})

    assert any('publisher GID' in error for error in result)
    assert any('Could not verify the odom -> base_link transform owner' in error
               for error in result)


def test_tf_owner_fallback_matches_the_shared_dds_participant():
    participant = bytes(range(12))
    odometry_endpoint = SimpleNamespace(
        node_namespace='/',
        node_name='CLaserOdometry2DNode',
        endpoint_gid=participant + b'\x00\x00\x00\x01',
    )
    rf2o_tf_endpoint = SimpleNamespace(
        node_namespace='/',
        node_name='CLaserOdometry2DNode',
        endpoint_gid=participant + b'\x00\x00\x00\x02',
    )
    slam_tf_endpoint = SimpleNamespace(
        node_namespace='/',
        node_name='slam_toolbox',
        endpoint_gid=bytes(reversed(range(12))) + b'\x00\x00\x00\x03',
    )

    assert tf_owner_identities_from_endpoints(
        [odometry_endpoint],
        [rf2o_tf_endpoint, slam_tf_endpoint],
    ) == {RF2O_IDENTITY}


def test_tf_owner_fallback_does_not_match_an_unrelated_participant():
    odometry_endpoint = SimpleNamespace(
        node_namespace='/',
        node_name='CLaserOdometry2DNode',
        endpoint_gid=b'o' * 16,
    )
    tf_endpoint = SimpleNamespace(
        node_namespace='/',
        node_name='slam_toolbox',
        endpoint_gid=b's' * 16,
    )

    assert tf_owner_identities_from_endpoints(
        [odometry_endpoint],
        [tf_endpoint],
    ) == set()


def test_tf_owner_fallback_accepts_multiple_endpoints_from_one_expected_node():
    participant = b'p' * 12
    odometry_endpoint = SimpleNamespace(
        node_namespace='/',
        node_name='CLaserOdometry2DNode',
        endpoint_gid=participant + b'\x00\x00\x00\x01',
    )
    tf_endpoints = [
        SimpleNamespace(
            node_namespace='/',
            node_name='CLaserOdometry2DNode',
            endpoint_gid=participant + suffix,
        )
        for suffix in (b'\x00\x00\x00\x02', b'\x00\x00\x00\x03')
    ]

    assert tf_owner_identities_from_endpoints(
        [odometry_endpoint],
        tf_endpoints,
    ) == {RF2O_IDENTITY}


def test_tf_owner_fallback_rejects_ambiguous_node_identities():
    participant = b'p' * 12
    odometry_endpoint = SimpleNamespace(
        node_namespace='/',
        node_name='CLaserOdometry2DNode',
        endpoint_gid=participant + b'\x00\x00\x00\x01',
    )
    tf_endpoints = [
        SimpleNamespace(
            node_namespace='/',
            node_name=node_name,
            endpoint_gid=participant + suffix,
        )
        for node_name, suffix in (
            ('CLaserOdometry2DNode', b'\x00\x00\x00\x02'),
            ('unexpected_node', b'\x00\x00\x00\x03'),
        )
    ]

    assert tf_owner_identities_from_endpoints(
        [odometry_endpoint],
        tf_endpoints,
    ) == set()


def test_baseline_requires_exactly_one_expected_rf2o_odom_publisher():
    endpoint = SimpleNamespace(
        node_namespace='/',
        node_name='CLaserOdometry2DNode',
    )
    assert single_expected_publisher_errors(
        '/odom',
        [endpoint],
        RF2O_IDENTITY,
    ) == []
    assert single_expected_publisher_errors('/odom', [], RF2O_IDENTITY)


def test_map_requires_exactly_one_expected_slam_toolbox_publisher():
    endpoint = SimpleNamespace(
        node_namespace='/',
        node_name='slam_toolbox',
    )
    assert single_expected_publisher_errors(
        '/map',
        [endpoint],
        SLAM_IDENTITY,
    ) == []
    assert single_expected_publisher_errors(
        '/map',
        [SimpleNamespace(node_namespace='/', node_name='other_mapper')],
        SLAM_IDENTITY,
    )


def test_duplicate_odom_publishers_are_rejected_even_if_one_is_rf2o():
    rf2o = SimpleNamespace(
        node_namespace='/',
        node_name='CLaserOdometry2DNode',
    )
    other = SimpleNamespace(
        node_namespace='/',
        node_name='other_odometry',
    )
    result = single_expected_publisher_errors(
        '/odom',
        [rf2o, other],
        RF2O_IDENTITY,
    )
    assert result
    assert 'exactly one expected publisher' in result[0]


def test_baseline_and_fusion_select_exclusive_tf_owners():
    assert expected_tf_owner_identity(False) == RF2O_IDENTITY
    assert expected_tf_owner_identity(True) == EKF_IDENTITY


@pytest.mark.parametrize(
    ('profile', 'ekf_enabled', 'ekf_publishes_tf'),
    [
        ('baseline', False, False),
        ('shadow', True, False),
        ('fusion', True, True),
    ],
)
def test_mapping_profiles_have_unambiguous_tf_ownership(
    profile,
    ekf_enabled,
    ekf_publishes_tf,
):
    assert profile_configuration_errors(
        profile,
        ekf_enabled,
        ekf_publishes_tf,
    ) == []
    assert expected_tf_owner_identity(ekf_publishes_tf) == (
        EKF_IDENTITY if profile == 'fusion' else RF2O_IDENTITY
    )


def test_readiness_rejects_mismatched_profile_and_tf_owner():
    assert profile_configuration_errors(
        'shadow',
        True,
        True,
    ) == [
        "Mapping profile 'shadow' does not match the running EKF "
        'and TF ownership settings.'
    ]


def test_readiness_rejects_unrecognized_mapping_profile():
    assert profile_configuration_errors('unknown', False, False) == [
        'mapping_profile must be baseline, shadow, or fusion.'
    ]


def test_mapping_preflight_allows_slam_to_publish_its_first_map():
    assert map_output_errors(
        map_seen=None,
        map_valid=False,
        map_tf_available=False,
        now_monotonic=NOW_MONOTONIC,
    ) == ([], False)


def test_active_map_readiness_requires_a_valid_grid_and_map_transform():
    errors, active = map_output_errors(
        map_seen=NOW_MONOTONIC,
        map_valid=False,
        map_tf_available=False,
        now_monotonic=NOW_MONOTONIC + 0.1,
    )

    assert active
    assert any('valid map-frame grid' in error for error in errors)
    assert 'SLAM Toolbox is not publishing map -> odom TF.' in errors


def test_stale_map_is_treated_as_preflight_not_as_live_mapping():
    assert map_output_errors(
        map_seen=NOW_MONOTONIC,
        map_valid=True,
        map_tf_available=False,
        now_monotonic=NOW_MONOTONIC + 4.0,
    ) == ([], False)


@pytest.mark.parametrize(
    ('stamp_ns', 'previous_stamp_ns', 'expected'),
    [
        (0, None, '/camera/gyro/sample timestamp is zero or invalid.'),
        (10, 10, '/camera/gyro/sample timestamps contain duplicates or backward values.'),
        (9, 10, '/camera/gyro/sample timestamps contain duplicates or backward values.'),
        (11, 10, None),
    ],
)
def test_fusion_timestamp_validation_preserves_arrival_order(
    stamp_ns,
    previous_stamp_ns,
    expected,
):
    assert timestamp_sequence_problem(
        stamp_ns,
        previous_stamp_ns,
        '/camera/gyro/sample',
    ) == expected


def test_fusion_rejects_an_rf2o_owned_odom_transform():
    monitor = TFEdgeMonitor('odom', 'base_link')
    record(monitor, RF2O_GID, transform())
    assert errors(monitor, {EKF_IDENTITY})


def test_map_to_odom_requires_an_actual_slam_owned_transform():
    monitor = TFEdgeMonitor('map', 'odom', freshness_timeout_sec=3.0)
    result = monitor.validate(
        now_ros_ns=NOW_NS,
        now_monotonic=NOW_MONOTONIC,
        publisher_identities={},
        expected_identities={SLAM_IDENTITY},
        fallback_owner_identities=set(),
    )
    assert any('No recent actual map -> odom' in error for error in result)


def test_map_to_odom_rejects_non_slam_publisher_gid():
    monitor = TFEdgeMonitor('map', 'odom')
    record(monitor, RF2O_GID, transform(parent='map', child='odom'))
    assert any('owner does not match' in error for error in monitor.validate(
        now_ros_ns=NOW_NS,
        now_monotonic=NOW_MONOTONIC,
        publisher_identities={RF2O_GID: RF2O_IDENTITY},
        expected_identities={SLAM_IDENTITY},
    ))


def test_map_to_odom_accepts_the_actual_slam_owned_edge():
    monitor = TFEdgeMonitor(
        'map',
        'odom',
        freshness_timeout_sec=None,
        detect_duplicate_samples=False,
    )
    map_transform = transform(
        parent='map',
        child='odom',
        stamp_ns=NOW_NS + 1_000_000_000,
    )
    record(monitor, SLAM_GID, map_transform)
    record(monitor, SLAM_GID, map_transform, received_at=NOW_MONOTONIC + 0.1)
    assert monitor.validate(
        now_ros_ns=NOW_NS,
        now_monotonic=NOW_MONOTONIC + 0.1,
        publisher_identities={SLAM_GID: SLAM_IDENTITY},
        expected_identities={SLAM_IDENTITY},
        require_fresh_timestamp=False,
    ) == []


def test_tf_callback_records_both_edges_when_message_gid_is_missing():
    readiness = object.__new__(SlamReadiness)
    readiness.odom_tf_monitor = TFEdgeMonitor('odom', 'base_link')
    readiness.map_tf_monitor = TFEdgeMonitor(
        'map',
        'odom',
        freshness_timeout_sec=None,
    )
    message = SimpleNamespace(
        transforms=[
            transform(),
            transform(parent='map', child='odom'),
        ]
    )
    SlamReadiness._tf_message(
        readiness,
        message,
        {'source_timestamp': 1, 'received_timestamp': 1},
    )

    received_at = readiness.odom_tf_monitor._observations[-1]['received_at']
    assert readiness.odom_tf_monitor.validate(
        now_ros_ns=NOW_NS,
        now_monotonic=received_at,
        publisher_identities={},
        expected_identities={RF2O_IDENTITY},
        fallback_owner_identities={RF2O_IDENTITY},
    ) == []
    assert readiness.map_tf_monitor.validate(
        now_ros_ns=NOW_NS,
        now_monotonic=received_at,
        publisher_identities={},
        expected_identities={SLAM_IDENTITY},
        fallback_owner_identities={SLAM_IDENTITY},
        require_fresh_timestamp=False,
    ) == []


@pytest.mark.parametrize(
    ('frame_id', 'width', 'height', 'resolution', 'data'),
    [
        ('odom', 2, 2, 0.05, [0, 100, -1, 0]),
        ('map', 0, 2, 0.05, []),
        ('map', 2, 2, float('nan'), [0, 100, -1, 0]),
        ('map', 2, 2, 0.05, [0, 100, -1]),
    ],
)
def test_mapping_readiness_rejects_malformed_occupancy_grid(
    frame_id,
    width,
    height,
    resolution,
    data,
):
    grid = SimpleNamespace(
        header=SimpleNamespace(frame_id=frame_id),
        info=SimpleNamespace(
            width=width,
            height=height,
            resolution=resolution,
        ),
        data=data,
    )
    assert not valid_occupancy_grid(grid)


def test_missing_transform_is_not_inferred_from_publisher_endpoints():
    monitor = OdomTransformMonitor()

    assert any('No recent actual' in error for error in errors(
        monitor,
        {RF2O_IDENTITY},
    ))


def test_readiness_checks_each_recent_scan_stamp_for_odom_tf():
    stamps = [NOW_NS - 20_000_000, NOW_NS - 10_000_000, NOW_NS]
    looked_up = []

    errors = scan_timestamp_tf_errors(
        stamps,
        lambda stamp_ns: looked_up.append(stamp_ns) or True,
    )

    assert errors == []
    assert looked_up == stamps


def test_readiness_checks_only_scan_stamps_covered_by_latest_tf_sample():
    stamps = [NOW_NS - 20, NOW_NS - 10, NOW_NS]
    looked_up = []

    result = scan_timestamp_tf_errors(
        stamps,
        lambda stamp_ns: looked_up.append(stamp_ns) or True,
        latest_transform_stamp_ns=NOW_NS - 10,
    )

    assert result == []
    assert looked_up == stamps[:2]


def test_readiness_retains_recent_scans_while_tf_timestamp_lags():
    readiness = object.__new__(SlamReadiness)
    readiness.scan_stamps = deque()
    readiness.scan_seen = None
    readiness.scan_stamp_invalid = False
    stamps = [
        NOW_NS - 110_000_000 + index * 10_000_000
        for index in range(12)
    ]

    for stamp_ns in stamps:
        readiness._scan(SimpleNamespace(
            header=SimpleNamespace(
                stamp=SimpleNamespace(
                    sec=stamp_ns // 1_000_000_000,
                    nanosec=stamp_ns % 1_000_000_000,
                ),
            ),
        ))

    recent_stamps = [
        stamp_ns
        for stamp_ns, _received_at in readiness.scan_stamps
    ]
    result = scan_timestamp_tf_errors(
        recent_stamps,
        lambda _stamp_ns: True,
        latest_transform_stamp_ns=stamps[4],
    )

    assert len(recent_stamps) == len(stamps)
    assert result == []


def test_readiness_rejects_when_no_scan_stamp_is_covered_by_tf():
    stamps = [NOW_NS - 10, NOW_NS]

    result = scan_timestamp_tf_errors(
        stamps,
        lambda _stamp_ns: True,
        latest_transform_stamp_ns=NOW_NS - 20,
    )

    assert result == [
        'No recent /scan timestamp is covered by the latest '
        'odom -> base_link TF sample.'
    ]


def test_readiness_reports_missing_transform_at_exact_scan_stamp():
    stamps = [NOW_NS - 20_000_000, NOW_NS - 10_000_000, NOW_NS]

    errors = scan_timestamp_tf_errors(
        stamps,
        lambda stamp_ns: stamp_ns != stamps[1],
    )

    assert errors == [
        f'No odom -> base_link TF is available at /scan timestamp {stamps[1]}.'
    ]


def test_readiness_requires_scan_timestamp_samples_before_mapping():
    assert scan_timestamp_tf_errors([], lambda _stamp_ns: True) == [
        'No valid /scan timestamps are available for TF validation.'
    ]


def test_stale_transform_stamp_is_rejected_even_when_recently_received():
    monitor = OdomTransformMonitor()
    record(
        monitor,
        RF2O_GID,
        transform(stamp_ns=NOW_NS - 4_000_000_000),
    )

    assert any('timestamp is stale' in error for error in errors(
        monitor,
        {RF2O_IDENTITY},
    ))


def test_two_publishers_sending_the_same_edge_are_conflicting():
    monitor = OdomTransformMonitor()
    record(monitor, RF2O_GID, transform())
    record(monitor, EKF_GID, transform())

    assert any('Conflicting publishers' in error for error in errors(
        monitor,
        {EKF_IDENTITY},
    ))


def test_duplicate_transform_message_is_rejected():
    monitor = OdomTransformMonitor()
    record(monitor, RF2O_GID, transform())
    record(monitor, RF2O_GID, transform())

    assert any('Duplicate odom -> base_link' in error for error in errors(
        monitor,
        {RF2O_IDENTITY},
    ))


@pytest.mark.parametrize(
    ('parent', 'child'),
    [
        ('odom', 'base_footprint'),
        ('map', 'base_link'),
    ],
)
def test_incorrect_parent_or_child_frame_is_rejected(parent, child):
    monitor = OdomTransformMonitor()
    record(monitor, RF2O_GID, transform(parent=parent, child=child))

    result = errors(monitor, {RF2O_IDENTITY})

    assert any('Unexpected TF edge' in error for error in result)
    assert any('No recent actual odom -> base_link' in error for error in result)
