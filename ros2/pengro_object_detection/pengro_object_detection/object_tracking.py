"""Short-lived, sensor-frame tracking for validated LiDAR objects."""

from dataclasses import dataclass
import math
import time


@dataclass
class _Track:
    object_id: str
    x: float
    y: float
    length: float
    width: float
    angle: float
    last_seen: float
    table_candidate_hits: int = 0


class ObjectTracker:
    """
    Keep IDs stable across scans while a sensor-frame match is plausible.

    Matching assumes the sensor frame has not moved farther than the configured
    association gate between observations. This tracker does not estimate or
    synthesize robot motion.
    """

    def __init__(self, max_match_distance=0.45, max_age_seconds=1.5,
                 max_dimension_delta=0.35,
                 max_orientation_difference=math.radians(30)):
        values = (
            max_match_distance,
            max_age_seconds,
            max_dimension_delta,
            max_orientation_difference,
        )
        if not all(math.isfinite(value) and value > 0 for value in values):
            raise ValueError('tracking limits must be finite and positive')
        self.max_match_distance = max_match_distance
        self.max_age_seconds = max_age_seconds
        self.max_dimension_delta = max_dimension_delta
        self.max_orientation_difference = max_orientation_difference
        self._tracks = {}
        self._next_id = 1
        self._frame_id = None

    def update(self, measurements, frame_id, now=None, table_candidates=None):
        """Return one stable ID per valid fit in the current sensor frame."""
        now = time.monotonic() if now is None else float(now)
        if not math.isfinite(now):
            raise ValueError('now must be finite')
        frame_id = str(frame_id or '')
        if self._frame_id is not None and frame_id != self._frame_id:
            self._tracks.clear()
        self._frame_id = frame_id
        self._tracks = {
            object_id: track
            for object_id, track in self._tracks.items()
            if now >= track.last_seen
            and now - track.last_seen <= self.max_age_seconds
        }

        candidates = [
            self._measurement_values(measurement)
            for measurement in measurements
        ]
        if table_candidates is None:
            table_candidate_flags = [False] * len(candidates)
        else:
            table_candidate_flags = list(table_candidates)
            if len(table_candidate_flags) != len(candidates):
                raise ValueError(
                    'table_candidates must contain one flag per measurement'
                )
            table_candidate_flags = [bool(value) for value in table_candidate_flags]

        matches = []
        for object_id, track in self._tracks.items():
            for index, values in enumerate(candidates):
                if values is None:
                    continue
                distance = math.hypot(values[0] - track.x, values[1] - track.y)
                length_delta = abs(values[2] - track.length)
                width_delta = abs(values[3] - track.width)
                angle_delta = _axis_angle_difference(values[4], track.angle)
                if (
                    distance <= self.max_match_distance
                    and length_delta <= self.max_dimension_delta
                    and width_delta <= self.max_dimension_delta
                    and angle_delta <= self.max_orientation_difference
                ):
                    cost = (
                        distance
                        + 0.25 * (length_delta + width_delta)
                        + 0.1 * angle_delta
                    )
                    matches.append((cost, object_id, index))

        assigned_tracks = set()
        assigned_measurements = set()
        identifiers = [None] * len(candidates)
        for _, object_id, index in sorted(matches):
            if object_id in assigned_tracks or index in assigned_measurements:
                continue
            identifiers[index] = object_id
            assigned_tracks.add(object_id)
            assigned_measurements.add(index)

        for index, values in enumerate(candidates):
            if values is None:
                continue
            object_id = identifiers[index]
            if object_id is None:
                object_id = f'object_{self._next_id:06d}'
                self._next_id += 1
                identifiers[index] = object_id
            previous_track = self._tracks.get(object_id)
            candidate_hits = (
                previous_track.table_candidate_hits + 1
                if table_candidate_flags[index]
                and object_id in assigned_tracks
                and previous_track is not None
                else 1 if table_candidate_flags[index] else 0
            )
            self._tracks[object_id] = _Track(
                object_id=object_id,
                x=values[0],
                y=values[1],
                length=values[2],
                width=values[3],
                angle=values[4],
                last_seen=now,
                table_candidate_hits=candidate_hits,
            )
        current_ids = {object_id for object_id in identifiers if object_id}
        for object_id, track in self._tracks.items():
            if object_id not in current_ids:
                track.table_candidate_hits = 0
        return identifiers

    def table_candidate_hits(self, object_id):
        """Return consecutive table-candidate observations for a track."""
        track = self._tracks.get(object_id)
        return track.table_candidate_hits if track is not None else 0

    @staticmethod
    def _measurement_values(measurement):
        values = (
            measurement.center_x,
            measurement.center_y,
            measurement.length,
            measurement.width,
            measurement.angle,
        )
        if not all(math.isfinite(value) for value in values):
            return None
        if measurement.length <= 0 or measurement.width <= 0:
            return None
        return (
            float(measurement.center_x),
            float(measurement.center_y),
            float(measurement.length),
            float(measurement.width),
            float(measurement.angle),
        )


def _axis_angle_difference(first, second):
    return abs((first - second + math.pi / 2) % math.pi - math.pi / 2)
