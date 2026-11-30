from types import SimpleNamespace

from pengro_object_detection.object_tracking import ObjectTracker


def measurement(x, y=0.0, length=1.2, width=0.75, angle=0.0):
    return SimpleNamespace(
        center_x=x,
        center_y=y,
        length=length,
        width=width,
        angle=angle,
    )


def test_tracker_keeps_ids_stable_and_matches_objects_one_to_one():
    tracker = ObjectTracker()
    initial = tracker.update(
        [measurement(0.0), measurement(1.0)],
        'laser_frame',
        now=10.0,
    )
    updated = tracker.update(
        [measurement(1.05), measurement(0.04)],
        'laser_frame',
        now=10.2,
    )

    assert initial == ['object_000001', 'object_000002']
    assert updated == ['object_000002', 'object_000001']


def test_tracker_expires_stale_tracks_without_fabricating_motion():
    tracker = ObjectTracker(max_age_seconds=1.0)
    first = tracker.update([measurement(0.0)], 'laser_frame', now=1.0)
    tracker.update([], 'laser_frame', now=2.1)
    after_expiry = tracker.update(
        [measurement(0.0)],
        'laser_frame',
        now=2.2,
    )

    assert first == ['object_000001']
    assert after_expiry == ['object_000002']


def test_tracker_resets_associations_when_the_coordinate_frame_changes():
    tracker = ObjectTracker()
    first = tracker.update([measurement(0.0)], 'laser_frame', now=1.0)
    changed_frame = tracker.update([measurement(0.0)], 'base_link', now=1.1)

    assert first == ['object_000001']
    assert changed_frame == ['object_000002']


def test_table_candidate_requires_consecutive_scans_and_keeps_a_stable_id():
    tracker = ObjectTracker()
    identifiers = []
    for scan_index in range(3):
        identifiers = tracker.update(
            [measurement(0.01 * scan_index)],
            'laser_frame',
            now=10.0 + scan_index * 0.1,
            table_candidates=[True],
        )
        assert identifiers == ['object_000001']
        assert tracker.table_candidate_hits(identifiers[0]) == scan_index + 1

    tracker.update([], 'laser_frame', now=10.4, table_candidates=[])
    assert tracker.table_candidate_hits('object_000001') == 0

    resumed = tracker.update(
        [measurement(0.04)],
        'laser_frame',
        now=10.5,
        table_candidates=[True],
    )
    assert resumed == identifiers
    assert tracker.table_candidate_hits(resumed[0]) == 1


def test_tracker_rejects_mismatched_table_candidate_flags():
    tracker = ObjectTracker()

    try:
        tracker.update(
            [measurement(0.0)],
            'laser_frame',
            now=1.0,
            table_candidates=[],
        )
    except ValueError as error:
        assert 'one flag per measurement' in str(error)
    else:
        raise AssertionError('Expected table candidate flag length validation')
