"""Camera lifetime follows mission phase; this grants no motion authority."""
from .core import ARM_PHASES


def camera_requested(status):
    if status.get('task_mode')=='christmas' and (status.get('pending') or {}).get('kind')=='motion':
        return False
    # HOME closes the camera; a second full attempt reopens at BASE_SETTLE/scan.
    return status.get('state') in ARM_PHASES - {'RETURN_HOME'}
