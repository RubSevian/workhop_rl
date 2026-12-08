"""Camera lifetime follows mission phase; this grants no motion authority."""
from .core import ARM_PHASES


def camera_requested(status):
    state = status.get('state')
    if state == 'ARM_SCAN_POSE':
        pending = status.get('pending')
        # Camera startup and geometry share the planning worker. Open during
        # the checked arm trajectory, after scan_pose computation completes.
        return (isinstance(pending, dict) and pending.get('kind') == 'motion'
                and pending.get('operation') == 'scan_pose')
    return state in ARM_PHASES - {'BASE_SETTLE', 'RETURN_HOME'}
