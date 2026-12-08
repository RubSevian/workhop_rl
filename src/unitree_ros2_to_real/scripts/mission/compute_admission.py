"""Compute receipt identity; acknowledgements never authorize arm motion."""
import math
import json

IDENTITY = ('id', 'session_id', 'navigation_session_id', 'owner_session_id', 'goal_revision')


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


def acceptance_timeout(cfg):
    value = cfg['execution']['compute_acceptance_timeout_s']
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError('INVALID_COMPUTE_ACCEPTANCE_TIMEOUT')
    return float(value)


def request_max_age(cfg):
    value=cfg['execution']['compute_request_max_age_s']
    if type(value) not in (int,float) or not math.isfinite(value) or not 0<value<acceptance_timeout(cfg):
        raise ValueError('INVALID_COMPUTE_REQUEST_MAX_AGE')
    return float(value)


def receipt(request, accepted, reason, now_ns):
    return dict({k: request[k] for k in IDENTITY}, operation=request['operation'],
                accepted=accepted, reason=reason, observed_ns=now_ns,
                request_stamp_ns=request['observed_ns'])


def matches(ack, pending, session, nav_session, owner_session, revision):
    return (pending is not None and pending.get('kind') == 'compute'
            and all(ack.get(k) == v for k, v in zip(IDENTITY,
                (pending['id'], session, nav_session, owner_session, revision)))
            and ack.get('operation') == pending['operation'])
