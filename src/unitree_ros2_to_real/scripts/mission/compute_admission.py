## @file compute_admission.py
# @brief Compute receipt identity; acknowledgements never authorize arm motion.
"""Compute receipt identity; acknowledgements never authorize arm motion."""
import math
import json

IDENTITY = ('id', 'session_id', 'navigation_session_id', 'owner_session_id', 'goal_revision')


## @brief Copy the operation-specific request segment, serialize it and only then sample its host-monotonic
#   transport stamp.
# @param request Identified compute/service request for the current operation.
# @param now_ns Zero-argument callable returning current host MONOTONIC nanoseconds; sampled after JSON
#   serialization.
# @return Pair (serialized operation-specific request JSON, sampled host-monotonic nanoseconds), with the
#   same stamp embedded as observed_ns.
def encode_request(request, now_ns):
    """Send only the approved segment consumed by this operation, without mutation.

    All world-anchor/context/start validations remain in Planning.execute.
    Stamp after serialization: local JSON work is not transport age.
    """
    body={k:v for k,v in request.items() if k!='observed_ns'}
    plan=body.get('grasp_plan')
    op=body.get('operation')
    if isinstance(plan,dict) and op=='home':
        # HOME builds and validates its own trajectory against the live owner
        # and scene. Only a return from confirmed scan uses the saved scan_q;
        # completed grasp segments are never consumed by HOME.
        body['grasp_plan']=({key:plan[key] for key in ('scan_q',) if key in plan}
                            if request.get('home_from_scan') else {})
    elif isinstance(plan,dict) and op in ('pregrasp','approach','retreat','close') and plan.get('approved_segments'):
        body['grasp_plan']=dict(plan,approved_segments={op:plan['approved_segments'][op]})
    encoded=json.dumps(body,allow_nan=False,separators=(',',':'))
    stamp=now_ns()
    return encoded[:-1]+',"observed_ns":'+str(stamp)+'}',stamp


## @brief Read the configured bounded planning-request acceptance timeout.
# @param cfg Validated mission configuration containing the limits and operation settings used here. Reads
#   `execution`.
# @return Positive finite compute-request acceptance timeout in seconds.
# @throws ValueError when `INVALID_COMPUTE_ACCEPTANCE_TIMEOUT`.
def acceptance_timeout(cfg):
    value = cfg['execution']['compute_acceptance_timeout_s']
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError('INVALID_COMPUTE_ACCEPTANCE_TIMEOUT')
    return float(value)


## @brief Read the maximum original compute-request age allowed at admission.
# @param cfg Validated mission configuration containing the limits and operation settings used here. Reads
#   `execution`.
# @return Positive finite maximum original compute-request age in seconds, strictly below the acceptance
#   timeout.
# @throws ValueError when `INVALID_COMPUTE_REQUEST_MAX_AGE`.
def request_max_age(cfg):
    value=cfg['execution']['compute_request_max_age_s']
    if type(value) not in (int,float) or not math.isfinite(value) or not 0<value<acceptance_timeout(cfg):
        raise ValueError('INVALID_COMPUTE_REQUEST_MAX_AGE')
    return float(value)


## @brief Build a timestamped compute acceptance/rejection receipt with matching request identity.
# @param request Identified compute/service request for the current operation.
# @param accepted Whether this diagnostic receipt records admission.
# @param reason Retained diagnostic/rejection reason code.
# @param now_ns Current host MONOTONIC time in nanoseconds.
# @return Receipt mapping carrying the complete request identity plus operation, admission flag/reason,
#   receipt monotonic ns and original request-stamp ns.
def receipt(request, accepted, reason, now_ns):
    return dict({k: request[k] for k in IDENTITY}, operation=request['operation'],
                accepted=accepted, reason=reason, observed_ns=now_ns,
                request_stamp_ns=request['observed_ns'])


## @brief Compare all request/session/revision identity fields before applying a compute receipt.
# @param ack Compute acceptance/rejection receipt matched against the pending request identity.
# @param pending Current pending operation identity and dispatch state.
# @param session Identity of this component execution session.
# @param nav_session Expected navigation/localization session identity.
# @param owner_session Expected arm-owner session identity.
# @param revision Expected current goal revision.
# @return Boolean result of the stated validation predicate.
def matches(ack, pending, session, nav_session, owner_session, revision):
    return (pending is not None and pending.get('kind') == 'compute'
            and all(ack.get(k) == v for k, v in zip(IDENTITY,
                (pending['id'], session, nav_session, owner_session, revision)))
            and ack.get('operation') == pending['operation'])
