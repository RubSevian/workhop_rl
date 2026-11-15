"""SDK capture and host receipt times are distinct observations."""


def capture_times(timing):
    values=tuple((timing or {}).get(k) for k in ('color_global_ns','depth_global_ns'))
    if any(type(v) is not int or v<=0 for v in values):
        raise ValueError('CAMERA_CAPTURE_TIMESTAMP_UNAVAILABLE')
    return values
