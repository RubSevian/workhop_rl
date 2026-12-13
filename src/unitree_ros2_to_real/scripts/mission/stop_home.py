## @file stop_home.py
# @brief Controlled-stop HOME handshake. Does not grant actuator authority.
"""Controlled-stop HOME handshake. Does not grant actuator authority."""
from .health_contract import CONTROLLED_HOME_PHASES
import math


## @brief Read the controller-owned HOME deadline while reserving the execution interval.
# @param r3 Native locomotion-controller status; source age and ownership remain separate checks.
# @param now_ns Current host MONOTONIC time in nanoseconds.
# @return The computed or retained `deadline` value.
# @throws ValueError when `HOME_DEADLINE_UNAVAILABLE_OR_EXHAUSTED`.
def home_deadline(r3, now_ns):
    """Controller-owned monotonic deadline; five seconds reserved for execution."""
    deadline=r3.get('stop_home_deadline_ns')
    if type(deadline) is not int or deadline <= now_ns + 5_000_000_000:
        raise ValueError('HOME_DEADLINE_UNAVAILABLE_OR_EXHAUSTED')
    return deadline


## @brief Check whether a planned HOME result fits before its unchanged stop deadline.
# @param request Identified compute/service request for the current operation.
# @param trajectory Ordered checked joint-motion samples and their original request/scene provenance.
# @param now_ns Current host MONOTONIC time in nanoseconds.
# @return Boolean result of the stated validation predicate.
def home_result_fits(request, trajectory, now_ns):
    deadline=request.get('stop_home_deadline_ns')
    rate=trajectory.get('collision_context',{}).get('command_rate_hz')
    points=trajectory.get('points',[])
    return (type(deadline) is int and type(rate) in (int,float) and math.isfinite(rate)
            and rate>0 and len(points)>=2
            and now_ns + int((len(points)/rate + .5)*1e9) < deadline)


## @brief Require the controlled-stop phase and ready geometry before dispatching HOME work.
# @param controlled_stop Whether the native controller is in the existing controlled-stop sequence.
# @param phase Current controller/mission phase used to interpret diagnostics or admission.
# @param cancel_complete Whether task-inference cancellation has been acknowledged.
# @param backend_ready Whether the retained geometry backend is ready for HOME planning.
# @param scene_error Current measured-scene rejection reason, empty only when the original scene checks
#   pass.
# @param reloading Whether task models are currently reloading and cannot supply normal task readiness.
# @return Boolean predicate result for the supplied evidence.
def geometry_home_ready(*, controlled_stop, phase, cancel_complete, backend_ready,
                        scene_error, reloading=False):
    return bool(controlled_stop and phase in CONTROLLED_HOME_PHASES and cancel_complete
                and backend_ready and not scene_error and not reloading)


## @brief Check current owner/controller/service evidence before sending a controlled-stop HOME request.
# @param engine Pure mission engine whose accepted samples and queued effects are inspected.
# @param now Current host-monotonic time in seconds, unless the surrounding simulation callback supplies
#   its own clock.
# @param physical Whether this explicit execution is configured for physical owner admission.
# @param blockers Current configuration/admission rejection conditions; none are silently bypassed.
# @param cancel_ack Current task-cancellation acknowledgment required before HOME dispatch.
# @param services_ready Availability of the existing required owner/cancel/HOME service interfaces.
# @param unique_publishers Current evidence that required authoritative topics have unique publishers.
# @return The terminal/diagnostic value `'OUTSIDE_HOME_PHASE'` for the reached branch. The
#   terminal/diagnostic value `'FAULT_LATCHED'` for the reached branch. The terminal/diagnostic value
#   `'PHYSICAL_NOT_READY'` for the reached branch. The computed or retained `'STALE_' + source.upper()`
#   value. The terminal/diagnostic value `'SERVICE_OR_PUBLISHER_NOT_READY'` for the reached branch. The
#   terminal/diagnostic value `'WAIT_CANCEL_ACK'` for the reached branch. The terminal/diagnostic value
#   `'WAIT_OWNER_HOME_REQUEST'` for the reached branch. The terminal/diagnostic value
#   `'OWNER_FEEDBACK_NOT_READY'` for the reached branch. The computed or retained `'WAIT_GEOMETRY_READY:' +
#   str(p.get('reason', 'UNKNOWN'))` value. The terminal/diagnostic value `'WAIT_PLANNER_IDLE'` for the
#   reached branch. The terminal/diagnostic value `''` for the reached branch.
def home_dispatch_blocker(engine, now, *, physical, blockers, cancel_ack, services_ready,
                          unique_publishers):
    r3=engine.inputs.get('r3',{});owner=engine.inputs.get('owner',{})
    p=engine.inputs.get('perception',{})
    if r3.get('state')!='CONTROLLED_STOP' or r3.get('phase') not in CONTROLLED_HOME_PHASES:return 'OUTSIDE_HOME_PHASE'
    if r3.get('fault_latched'):return 'FAULT_LATCHED'
    if not physical or blockers:return 'PHYSICAL_NOT_READY'
    for source in ('r3','owner','perception','nav'):
        if not engine.fresh(source,now):return 'STALE_'+source.upper()
    if not services_ready or not unique_publishers:return 'SERVICE_OR_PUBLISHER_NOT_READY'
    if not cancel_ack:return 'WAIT_CANCEL_ACK'
    if not owner.get('home_requested'):return 'WAIT_OWNER_HOME_REQUEST'
    if not all(owner.get(k) is True for k in ('mission_capable','feedback_ready','target_valid')):return 'OWNER_FEEDBACK_NOT_READY'
    if not p.get('home_compute_ready'):return 'WAIT_GEOMETRY_READY:'+str(p.get('reason','UNKNOWN'))
    if p.get('busy',True):return 'WAIT_PLANNER_IDLE'
    return ''


## @brief Retry unacknowledged publication with SAME identity; worker deduplicates it.
class HomeDispatch:
    """Retry unacknowledged publication with SAME identity; worker deduplicates it."""
    ## @brief Initialize one-shot HOME compute dispatch and acceptance bookkeeping.
    def __init__(self):
        self.request=None;self.sent_at=None;self.accepted=False;self.finished=False
    ## @brief Rate-limit HOME compute dispatch while retaining the original stop deadline.
    # @param now Current host-monotonic time in seconds, unless the surrounding simulation callback
    #   supplies its own clock.
    # @param perception Current perception readiness/acceptance observation with its original source stamp.
    # @param allowed Whether the surrounding admission checks currently permit a bounded dispatch attempt.
    # @return The terminal/diagnostic value `False` for the reached branch. Boolean predicate result for
    #   the supplied evidence.
    def due(self, now, perception, allowed):
        if self.request is None or self.finished:return False
        if (perception.get('active_request_id')==self.request['id']
                and perception.get('active_request_session')==self.request['session_id']):
            self.accepted=True
        return bool(allowed and not self.accepted and (self.sent_at is None or now-self.sent_at>=.5))
