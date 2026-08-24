from dataclasses import dataclass
from enum import Enum
import math


class MatchStatus(Enum):
    ACCEPTED = "accepted"
    REJECTED_RESIDUAL = "rejected_residual"
    REJECTED_AGE = "rejected_age"
    NO_GPS = "no_gps"


@dataclass
class GpsSample:
    stamp_sec: float
    msg: object
    used_count: int = 0
    arrival_sec: float = 0.0
    size_bytes: int = 0


@dataclass
class LidarFrame:
    stamp_sec: float
    msg: object
    arrival_sec: float = 0.0
    size_bytes: int = 0


@dataclass
class VelocitySample:
    stamp_sec: float
    msg: object
    arrival_sec: float = 0.0
    size_bytes: int = 0


@dataclass
class Association:
    lidar_stamp: float
    gps_stamp_raw: float
    gps_stamp_corrected: float
    residual: float
    gps_age: float
    offset_applied: float
    status: MatchStatus
    reused: bool
    gps: GpsSample | None = None


class Matcher:
    def __init__(self, offset_sec=0.0, max_residual_sec=0.1, max_gps_age_sec=1.0):
        self.offset_sec = offset_sec
        self.max_residual_sec = max_residual_sec
        self.max_gps_age_sec = max_gps_age_sec

    def update(self, offset_sec, max_residual_sec, max_gps_age_sec):
        self.offset_sec = offset_sec
        self.max_residual_sec = max_residual_sec
        self.max_gps_age_sec = max_gps_age_sec

    def match(self, lidar: LidarFrame, gps_queue) -> Association:
        lidar_t = lidar.stamp_sec
        candidates = []
        for gps in gps_queue:
            corrected = gps.stamp_sec + self.offset_sec
            if corrected > lidar_t:
                continue
            age = lidar_t - corrected
            candidates.append((age, gps))
        if not candidates:
            return Association(lidar_t, math.nan, math.nan, math.nan, math.nan,
                               self.offset_sec, MatchStatus.NO_GPS, False)
        age, gps = min(candidates, key=lambda item: item[0])
        if age > self.max_gps_age_sec:
            return Association(lidar_t, gps.stamp_sec, gps.stamp_sec + self.offset_sec,
                               age, age, self.offset_sec, MatchStatus.REJECTED_AGE,
                               gps.used_count > 0, gps)
        if age > self.max_residual_sec:
            return Association(lidar_t, gps.stamp_sec, gps.stamp_sec + self.offset_sec,
                               age, age, self.offset_sec, MatchStatus.REJECTED_RESIDUAL,
                               gps.used_count > 0, gps)
        corrected = gps.stamp_sec + self.offset_sec
        reused = gps.used_count > 0
        gps.used_count += 1
        return Association(lidar_t, gps.stamp_sec, corrected, age, age,
                           self.offset_sec, MatchStatus.ACCEPTED, reused, gps)
