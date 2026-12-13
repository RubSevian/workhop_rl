## @file gripper_measurement.py
# @brief Closed-zero interpretation for geometry/admission only, never MIT feedback.
"""Closed-zero interpretation for geometry/admission only, never MIT feedback."""
import math


## @brief Interpret the measured symmetric closed-zero band without changing a motor target.
# @param angle Measured or candidate angle in radians.
# @param tolerance Numerical/measurement allowance in the units of the compared quantity.
# @return The selected success/available result or the explicit fallback from the conditional branch.
# @throws ValueError when `INVALID_GRIPPER_MEASUREMENT_TOLERANCE`.
def closed_zero(angle, tolerance):
    if not math.isfinite(angle) or not math.isfinite(tolerance) or not 0 <= tolerance <= math.radians(5) + 1e-12:
        raise ValueError('INVALID_GRIPPER_MEASUREMENT_TOLERANCE')
    # Match float32 SDK boundary roundoff in the C++ owner.
    return 0. if abs(angle) <= tolerance + 1e-9 else angle


## @brief Compare commanded and measured linkage angles after closed-zero interpretation.
# @param measured Original measured joint configuration or pose used as the admission reference.
# @param commanded Original commanded gripper linkage angle in radians.
# @param tolerance Numerical/measurement allowance in the units of the compared quantity.
# @return Computed numeric value in the units of the corresponding input fields.
def gripper_start_error(measured, commanded, tolerance):
    return abs(closed_zero(measured, tolerance) - closed_zero(commanded, tolerance))


## @brief Recognize the owner evidence for an empty gripper at the closed stop.
# @param owner Measured arm-owner status, including feedback validity, sessions and grip evidence. Reads
#   `get`.
# @return Boolean result of the stated validation predicate.
def empty_at_closed_stop(owner):
    return (owner.get('grasp_assessment') == 'NOT_GRASPED'
            and owner.get('grasp_assessment_reason') == 'EMPTY_AT_CLOSED_STOP')
