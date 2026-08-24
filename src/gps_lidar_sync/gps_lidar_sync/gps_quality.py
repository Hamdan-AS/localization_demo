import math


def gps_quality_reason(status, covariance_type, covariance, latitude, longitude,
                       altitude, max_covariance, require_known_covariance=True):
    if status == -1:
        return "no_fix"
    if not (-90.0 <= latitude <= 90.0) or not (-180.0 <= longitude <= 180.0):
        return "invalid_position"
    if not all(math.isfinite(value) for value in (latitude, longitude, altitude)):
        return "invalid_position"
    if require_known_covariance and covariance_type == 0:
        return "unknown_covariance"
    if covariance_type != 0:
        horizontal = (covariance[0], covariance[4])
        if any(not math.isfinite(value) or value < 0.0 for value in horizontal):
            return "invalid_covariance"
        if max(horizontal) > max_covariance:
            return "high_covariance"
    return None
