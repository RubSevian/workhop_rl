## @file camera_intent.py
# @brief Camera lifetime follows mission phase; this grants no motion authority.
"""Camera lifetime follows mission phase; this grants no motion authority."""
from .core import ARM_PHASES


## @brief Derive camera-lifecycle intent from the published mission phase.
# @param status Published native/owner status whose source age remains independently checked. Reads `get`.
# @return Boolean result of the stated validation predicate.
def camera_requested(status):
    state = status.get('state')
    if status.get('task_mode') == 'christmas':
        pending = status.get('pending') or {}
        if pending.get('kind') == 'motion':
            return False
    if state == 'ARM_SCAN_POSE':
        pending = status.get('pending')
        # Camera startup and geometry share the planning worker. Open during
        # the checked arm trajectory, after scan_pose computation completes.
        return (isinstance(pending, dict) and pending.get('kind') == 'motion'
                and pending.get('operation') == 'scan_pose')
    return state in ARM_PHASES - {'BASE_SETTLE', 'RETURN_HOME'}
