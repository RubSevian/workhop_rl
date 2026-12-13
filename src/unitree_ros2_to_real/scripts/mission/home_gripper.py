## @file home_gripper.py
# @brief Measured owner evidence for HOME; never starts or restores a grip regulator.
"""Measured owner evidence for HOME; never starts or restores a grip regulator."""
import math

from .gripper_measurement import gripper_start_error


FIELDS = ('observed_ns', 'frame_received_ns', 'owner_session_id', 'feedback_ready',
          'target_valid', 'gripper_command_active', 'gripper_hold_target',
          'grasp_assessment', 'grasp_assessment_reason')


## @brief Retain measured owner grip evidence for a HOME request without starting a regulator.
# @param owner Measured arm-owner status, including feedback validity, sessions and grip evidence. Reads
#   `get`.
# @return The computed or retained `result` value.
def snapshot(owner):
    result = {key: owner.get(key) for key in FIELDS}
    result['q'] = list(owner.get('q', []))
    return result


## @brief Check current owner identity and feedback while retaining the requested grip condition.
# @param sample Measured scene/owner sample used for geometry admission.
# @param expected Expected same-session measured identity or reference transform.
# @param cfg Validated mission configuration containing the limits and operation settings used here. Reads
#   `execution`, `limits`.
# @param now_ns Current host MONOTONIC time in nanoseconds.
# @return The computed or retained `owner` value.
# @throws ValueError when `HOME_OWNER_SNAPSHOT_MISSING`.
# @throws ValueError when `HOME_OWNER_SESSION_CHANGED`.
# @throws ValueError when the explicit error branch is reached.
# @throws ValueError when `HOME_OWNER_FEEDBACK_INVALID`.
# @throws ValueError when `HOME_OWNER_POSITION_INVALID`.
def live_owner(sample, expected, cfg, now_ns):
    """Check the CURRENT owner, while retaining the requested grip state."""
    owner = sample.get('home_owner')
    if not isinstance(owner, dict):
        raise ValueError('HOME_OWNER_SNAPSHOT_MISSING')
    if owner.get('owner_session_id') != sample['owner_session_id']:
        raise ValueError('HOME_OWNER_SESSION_CHANGED')
    for key, ttl in (('observed_ns', cfg['execution']['heartbeat_ttl_s']),
                     ('frame_received_ns', cfg['limits']['arm_age_s'])):
        stamp = owner.get(key)
        if type(stamp) is not int or stamp <= 0 or not 0 <= now_ns-stamp <= round(ttl*1e9):
            raise ValueError('HOME_OWNER_STALE:'+key)
    if owner.get('feedback_ready') is not True or owner.get('target_valid') is not True:
        raise ValueError('HOME_OWNER_FEEDBACK_INVALID')
    q = owner.get('q')
    if not isinstance(q, (list, tuple)) or len(q) != 7 or not all(
            type(v) in (int, float) and math.isfinite(v) for v in q):
        raise ValueError('HOME_OWNER_POSITION_INVALID')
    active = owner.get('gripper_command_active')
    if type(active) is not bool:
        raise ValueError('HOME_HOLD_STATE_INVALID')
    was_active = expected.get('gripper_command_active') is True
    if was_active and not active:
        raise ValueError('HOME_GRIP_HOLD_LOST')
    if active and not was_active:
        raise ValueError('HOME_HOLD_STATE_CHANGED')
    if active:
        target = owner.get('gripper_hold_target')
        if type(target) not in (int, float) or not math.isfinite(target):
            raise ValueError('HOME_HOLD_TARGET_INVALID')
        assessment = owner.get('grasp_assessment')
        if assessment not in ('GRASPED', 'NOT_GRASPED'):
            raise ValueError('HOME_GRASP_UNCONFIRMED')
        previous = expected.get('grasp_assessment')
        if previous == 'GRASPED' and assessment != previous:
            raise ValueError('HOME_GRASP_LOST')
        if previous == 'NOT_GRASPED' and assessment != previous:
            raise ValueError('HOME_GRASP_STATE_CHANGED')
    return owner


## @brief Detect whether the measured gripper start differs from the checked trajectory start.
# @param owner Measured arm-owner status, including feedback validity, sessions and grip evidence. Reads
#   `gripper_command_active`, `gripper_hold_target`, `q`.
# @param trajectory Ordered checked joint-motion samples and their original request/scene provenance.
# @param cfg Validated mission configuration containing the limits and operation settings used here. Reads
#   `collision`, `execution`.
# @return Boolean result of the stated validation predicate.
def start_changed(owner, trajectory, cfg):
    # A loaded grip has a regulated target distinct from the measured jaw angle.
    current = (owner['gripper_hold_target'] if owner['gripper_command_active'] else owner['q'][6])
    planned = trajectory['points'][0][6]
    error = (abs(current-planned) if owner['gripper_command_active'] else
             gripper_start_error(current, planned, cfg['collision']['gripper_closed_measurement_tolerance_rad']))
    return error > cfg['execution']['start_tolerance_rad'] + 1e-9
