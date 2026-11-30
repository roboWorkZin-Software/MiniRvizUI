"""Semantic classification of geometrically validated LiDAR objects."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class TableClassificationConfig:
    """Configurable geometric envelope for a preliminary table label."""

    min_length: float = 0.75
    max_length: float = 1.40
    min_width: float = 0.60
    max_width: float = 0.95
    min_aspect_ratio: float = 1.0
    max_aspect_ratio: float = 2.2
    min_perimeter: float = 2.7
    max_perimeter: float = 4.7
    min_geometry_confidence: float = 0.35
    min_observed_sides: int = 2

    def __post_init__(self):
        ranges = (
            (self.min_length, self.max_length, 'length'),
            (self.min_width, self.max_width, 'width'),
            (self.min_aspect_ratio, self.max_aspect_ratio, 'aspect ratio'),
            (self.min_perimeter, self.max_perimeter, 'perimeter'),
        )
        for minimum, maximum, name in ranges:
            if (not math.isfinite(minimum) or not math.isfinite(maximum)
                    or minimum <= 0 or maximum < minimum):
                raise ValueError(f'{name} range must be finite and positive')
        if (not math.isfinite(self.min_geometry_confidence)
                or not 0 <= self.min_geometry_confidence <= 1):
            raise ValueError('min_geometry_confidence must be in [0, 1]')
        if not 1 <= self.min_observed_sides <= 4:
            raise ValueError('min_observed_sides must be in [1, 4]')


def classify_fit(fit, config=None):
    """Classify a fit without asserting semantic certainty from geometry."""
    config = config_or_default(config)
    if fit is None:
        return 'Unknown'
    if not fit.rectangle_valid:
        return 'Other Object'

    return (
        'Possible Table'
        if not table_candidate_rejection_reasons(fit, config)
        else 'Rectangular Object'
    )


def table_candidate_rejection_reasons(fit, config=None):
    """Explain which configured table-candidate checks a fit did not pass."""
    config = config_or_default(config)
    if fit is None:
        return ('rectangle fit unavailable',)
    if not fit.rectangle_valid:
        return fit.failure_reasons or ('rectangle geometry is invalid',)

    length = max(fit.length, fit.width)
    width = min(fit.length, fit.width)
    if width <= 0 or not math.isfinite(length) or not math.isfinite(width):
        return ('dimensions must be finite and positive',)
    reasons = []
    if fit.observed_side_count < config.min_observed_sides:
        reasons.append(
            f'observed sides {fit.observed_side_count} below '
            f'minimum {config.min_observed_sides}'
        )
    if not config.min_length <= length <= config.max_length:
        reasons.append(
            f'length {length:.3f} m outside '
            f'[{config.min_length:.3f}, {config.max_length:.3f}] m'
        )
    if not config.min_width <= width <= config.max_width:
        reasons.append(
            f'width {width:.3f} m outside '
            f'[{config.min_width:.3f}, {config.max_width:.3f}] m'
        )
    aspect_ratio = length / width
    if not config.min_aspect_ratio <= aspect_ratio <= config.max_aspect_ratio:
        reasons.append(
            f'aspect ratio {aspect_ratio:.3f} outside '
            f'[{config.min_aspect_ratio:.3f}, {config.max_aspect_ratio:.3f}]'
        )
    perimeter = 2.0 * (length + width)
    confidence = getattr(fit, 'geometry_confidence', 0.0)
    if not config.min_perimeter <= perimeter <= config.max_perimeter:
        reasons.append(
            f'perimeter {perimeter:.3f} m outside '
            f'[{config.min_perimeter:.3f}, {config.max_perimeter:.3f}] m'
        )
    if not math.isfinite(confidence):
        reasons.append('geometry confidence is not finite')
    elif confidence < config.min_geometry_confidence:
        reasons.append(
            f'geometry confidence {confidence:.3f} below '
            f'minimum {config.min_geometry_confidence:.3f}'
        )
    return tuple(reasons)


def config_or_default(config):
    return config if config is not None else TableClassificationConfig()
