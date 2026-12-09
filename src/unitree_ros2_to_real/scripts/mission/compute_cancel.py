## @file compute_cancel.py
# @brief Per-request cancellation; terminal status never revives an old result.
"""Per-request cancellation; terminal status never revives an old result."""
import threading

## @brief Track per-request cancellation independently of terminal result transport.
class ComputeCancellation:
    ## @brief Create the lock-protected active-request and cancellation records.
    def __init__(self):
        self.lock=threading.Lock()
        self.active=None
        self.cancelled=False

    ## @brief Bind cancellation tracking to a newly admitted compute request.
    # @param request Identified compute/service request for the current operation.
    def begin(self, request):
        with self.lock:
            self.active=dict(request)
            self.cancelled=False

    ## @brief Observe current coordinator state and revoke work whose identity is no longer live.
    # @param status Published native/owner status whose source age remains independently checked. Reads
    #   `get`.
    # @return The terminal/diagnostic value `False` for the reached branch. The computed or retained
    #   `self.cancelled` value.
    def observe(self, status):
        with self.lock:
            r=self.active
            if (r is None or r.get('operation')=='home'
                    or status.get('session_id')!=r['session_id']
                    or status.get('observed_ns',0)<r['observed_ns']):return False
            if status.get('state') in ('BLOCKED','CANCELLED'):
                self.cancelled=True
            return self.cancelled

    ## @brief Raise the current request-cancellation failure at a worker checkpoint.
    # @throws CollisionCancelled when `COLLISION_CANCELLED:MISSION_CANCELLED`.
    def check(self):
        with self.lock:
            cancelled=self.cancelled
        if cancelled:
            from .collision import CollisionCancelled
            raise CollisionCancelled('COLLISION_CANCELLED:MISSION_CANCELLED')

    ## @brief Reject completions whose request has been cancelled or superseded.
    # @param result Completed planning or diagnostic result to validate, project or record.
    # @return Boolean result of the stated validation predicate.
    def allows(self, result):
        with self.lock:
            return (not self.cancelled and self.active is not None
                    and result.get('id')==self.active['id']
                    and result.get('session_id')==self.active['session_id'])
