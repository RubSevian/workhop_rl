## @file camera_timing.py
# @brief SDK capture and host receipt times are distinct observations.
"""SDK capture and host receipt times are distinct observations."""


## @brief Extract camera capture-clock observations separately from host receipt timestamps.
# @param timing Local wall/thread-CPU measurements and original health publication stamps.
# @return The computed or retained `values` value.
# @throws ValueError when `CAMERA_CAPTURE_TIMESTAMP_UNAVAILABLE`.
def capture_times(timing):
    values=tuple((timing or {}).get(k) for k in ('color_global_ns','depth_global_ns'))
    if any(type(v) is not int or v<=0 for v in values):
        raise ValueError('CAMERA_CAPTURE_TIMESTAMP_UNAVAILABLE')
    return values
