## @file r3_manual_lib.py
# @brief Pure offline helpers; imports no ROS or robot SDK.
"""Pure offline helpers; imports no ROS or robot SDK."""
import math

## @brief Validate an explicit bounded manual velocity request and duration offline.
# @param command Explicit requested or observed velocity components, subject to the stated bounds.
# @param duration Requested operation/sample interval in seconds.
# @param bounds Maximum absolute manual velocity components in m/s and rad/s.
# @param max_duration Maximum permitted manual-command duration in seconds.
# @return The result produced by `tuple` after the preceding validation/projection steps.
# @throws ValueError when `three finite values required`.
# @throws ValueError when `one axis at a time`.
# @throws ValueError when `commissioning bounds exceeded`.
# @throws ValueError when `explicit bounded duration required`.
def validate(command, duration, bounds=(.20, .10, .10), max_duration=1.0):
    if len(command) != 3 or any(not math.isfinite(x) for x in command):
        raise ValueError('three finite values required')
    if sum(x != 0 for x in command) > 1:
        raise ValueError('one axis at a time')
    if any(abs(x) > b for x, b in zip(command, bounds)):
        raise ValueError('commissioning bounds exceeded')
    if not math.isfinite(duration) or not 0 < duration <= max_duration:
        raise ValueError('explicit bounded duration required')
    return tuple(command)

## @brief Require a fresh compatible native status before admitting a manual request.
# @param status Published native/owner status whose source age remains independently checked. Reads `get`.
# @param received Original host-monotonic status receipt time in seconds.
# @param now Current host-monotonic time in seconds, unless the surrounding simulation callback supplies
#   its own clock.
# @return Boolean result of the stated validation predicate.
def eligible(status, received, now):
    return (0 <= now-received <= .25 and
            status.get('legacy_state', status.get('state')) in ('RL_ZERO', 'RL_ACTIVE') and
            status.get('state') not in ('CONTROLLED_STOP', 'EMERGENCY_FAULT') and
            status.get('read_only') is False and status.get('output_enabled') is True and
            status.get('fault_latched') is False and not status.get('blockers', ['unknown']))
