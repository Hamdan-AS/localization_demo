import math


def gps_to_enu(lat, lon, alt, ref_lat, ref_lon, ref_alt):
    radius = 6378137.0
    east = math.radians(lon - ref_lon) * radius * math.cos(math.radians(ref_lat))
    north = math.radians(lat - ref_lat) * radius
    return east, north, alt - ref_alt


def static_distance(lat, lon, alt, ref_lat, ref_lon, ref_alt):
    east, north, up = gps_to_enu(lat, lon, alt, ref_lat, ref_lon, ref_alt)
    horizontal = math.hypot(east, north)
    return {"east_m": east, "north_m": north, "up_m": up,
            "horizontal_m": horizontal,
            "distance_3d_m": math.sqrt(east * east + north * north + up * up)}
