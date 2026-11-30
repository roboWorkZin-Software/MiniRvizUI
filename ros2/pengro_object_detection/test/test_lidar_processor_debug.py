import numpy as np

from pengro_object_detection.lidar_processor import LidarProcessor
from pengro_object_detection.rectangle_geometry import fit_rectangle


class CapturingLogger:
    def warning(self, message):
        self.messages.append(message)

    def info(self, message):
        self.messages.append(message)

    def __init__(self):
        self.messages = []


class LoggerHarness:
    def __init__(self):
        self.logger = CapturingLogger()
        self._last_diagnostic_log_time = 0.0
        self.diagnostics_log_interval = 1.0

    def get_logger(self):
        return self.logger


def test_rejected_cluster_debug_reports_geometry_without_dumping_points():
    x = np.linspace(-0.6, 0.6, 20)
    points = np.vstack((
        np.column_stack((x, np.full_like(x, -0.375))),
        np.column_stack((x, np.full_like(x, 0.375))),
    ))
    fit = fit_rectangle(points)
    harness = LoggerHarness()

    assert fit is not None and not fit.rectangle_valid
    LidarProcessor._log_rejected_cluster(harness, 7, points, fit)

    message = harness.logger.messages[0]
    assert 'REJECTED CLUSTER 7 | Points=40' in message
    assert 'ObservedSides=' in message
    assert 'SideDiagnostics=[' in message
    assert 'band=' in message and 'interior=' in message
    assert 'Rejection reason: ' in message
    assert fit.failure_reasons[0] in message
    assert 'Cluster points (x, y)' not in message


def test_pipeline_summary_reports_stage_counts_and_exact_reason_counts():
    harness = LoggerHarness()
    LidarProcessor._log_detection_pipeline(
        harness,
        scan_points=270,
        clusters=6,
        rectangular_candidates=2,
        table_candidates=1,
        pending_table_candidates=1,
        published_detections=2,
        possible_tables=0,
        rectangular_objects=2,
        geometry_rejected=3,
        table_candidate_rejected=1,
        out_of_range=1,
        rejected_clusters=4,
        serialization_rejected=0,
        rejection_reasons={
            'geometry: not enough sides': 3,
            'table gate: width below minimum': 1,
        },
        object_diagnostics=[
            'object_000001:Rectangular Object L=0.84m W=0.11m',
        ],
    )

    message = harness.logger.messages[0]
    assert 'RawLiDARPoints=270 Clusters=6' in message
    assert 'RectangularCandidates=2' in message
    assert 'PossibleTables=0 RectangularObjects=2' in message
    assert 'RejectedCandidates=8' in message
    assert 'table gate: width below minimum x1' in message
