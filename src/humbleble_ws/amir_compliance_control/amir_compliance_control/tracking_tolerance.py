"""Physical position tracking policy; solver accuracy and safety bounds are separate."""
import math

POSITION_TRACKING_TOLERANCE_M = .01


def position_tolerance(value=POSITION_TRACKING_TOLERANCE_M):
    value = float(value)
    if not math.isfinite(value) or not 0 < value <= POSITION_TRACKING_TOLERANCE_M:
        raise ValueError('position tracking tolerance must be in (0, 0.01] m')
    return value


def position_error_exceeded(error, tolerance):
    """Accept the boundary; reject missing/nonfinite physical measurements."""
    error, limit = float(error), position_tolerance(tolerance)
    # Subtraction of measured world positions can put an exact 10-mm
    # displacement a few floating-point ulps above the limit (1 pm allowance).
    return (not math.isfinite(error) or error < 0 or
            (error > limit and not math.isclose(error,limit,rel_tol=0.,abs_tol=1e-12)))


def position_error_within(error, tolerance):
    return not position_error_exceeded(error,tolerance)
