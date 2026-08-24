from gps_lidar_sync.time_utils import offset_stamp_parts


def test_offset_stamp_normalizes_nanoseconds():
    assert offset_stamp_parts(10, 900_000_000, 0.2) == (11, 100_000_000)


def test_offset_stamp_supports_negative_offset():
    assert offset_stamp_parts(10, 100_000_000, -0.2) == (9, 900_000_000)
