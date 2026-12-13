## @file startup.py
# @brief Preload completion protocol. It releases launch actions, never actuators.
"""Preload completion protocol. It releases launch actions, never actuators."""
MARKER='GO2_MISSION_PRELOAD_READY_V1'
CHECKS=('geometry','yolo','graspnet','camera')

## @brief Check the staged preload-completion record before releasing dependent launch actions.
# @param checks Staged preload evidence that must satisfy the existing completion protocol.
# @return Boolean predicate result for the supplied evidence.
def verified(checks):
    return all(checks.get(name) is True for name in CHECKS if name!='graspnet' or checks.get('task_mode')!='christmas')

## @brief ROS launch stdout arrives as arbitrary byte chunks; release once only.
class StartupRelease:
    """ROS launch stdout arrives as arbitrary byte chunks; release once only."""
    ## @brief Initialize the partial-output parser with no verified preload release.
    def __init__(self):self.pending=b'';self.released=False
    ## @brief Consume preload output chunks and recognize one verified completion marker.
    # @param chunk Actual preload stdout bytes/text appended to the incremental marker parser.
    # @return Boolean predicate result for the acceptance/matching conditions stated above.
    def feed(self,chunk):
        if self.released:return False
        self.pending+=chunk
        while b'\n' in self.pending:
            line,self.pending=self.pending.split(b'\n',1)
            if line.strip()==MARKER.encode():
                self.released=True;return True
        self.pending=self.pending[-4096:]
        return False
