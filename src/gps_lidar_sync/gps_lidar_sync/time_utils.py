def offset_stamp_parts(sec, nanosec, offset_sec):
    total_ns = sec * 1_000_000_000 + nanosec + round(offset_sec * 1e9)
    return divmod(total_ns, 1_000_000_000)
