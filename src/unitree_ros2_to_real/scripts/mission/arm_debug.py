## @file arm_debug.py
# @brief Bounded, replaceable planning snapshot; never participates in admission.
"""Bounded, replaceable planning snapshot; never participates in admission."""
import copy
import json
from pathlib import Path
import queue
import threading
import time
from .leg_plan_trace import diagnostic_json


## @brief Write replaceable arm-planning snapshots asynchronously, outside admission and ROS callbacks.
class ArmDebug:
    ## @brief Create a bounded latest-snapshot writer for the selected diagnostic directory.
    # @param directory Directory for bounded asynchronous diagnostics or cached geometry.
    def __init__(self, directory):
        self.path = Path(directory) / 'latest_arm.json'
        self.queue = queue.Queue(maxsize=1)
        self.error = ''
        self.closed = False
        self.thread = threading.Thread(target=self._write, daemon=True, name='arm-debug')
        self.thread.start()

    ## @brief Queue an isolated copy of the latest arm-planning snapshot without blocking the producer.
    # @param snapshot Saved measured/planning snapshot; this reader does not acquire a new hardware sample.
    def submit(self, snapshot):
        if self.closed:
            return
        try:
            item = copy.deepcopy(dict(snapshot, saved_wall_ns=time.time_ns()))
            try:
                self.queue.put_nowait(item)
            except queue.Full:
                try:
                    self.queue.get_nowait()
                except queue.Empty:
                    pass
                self.queue.put_nowait(item)
        except Exception as error:
            self.error = str(error)

    ## @brief Replace the saved arm snapshot from queued diagnostic data and retain writer failures.
    def _write(self):
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            while True:
                item = self.queue.get()
                if item is None:
                    return
                temp = self.path.with_suffix('.tmp')
                temp.write_text(json.dumps(item, default=diagnostic_json))
                temp.replace(self.path)
        except Exception as error:
            self.error = str(error)

    ## @brief Release the resources owned by this component and stop its background work.
    def close(self):
        self.closed = True
        ## @brief Finalize the retained run observations and release this evaluator work.
        def finish():
            while self.thread.is_alive():
                try:
                    self.queue.put(None, timeout=.1)
                    return
                except queue.Full:
                    pass
        threading.Thread(target=finish, daemon=True).start()
        self.thread.join(timeout=2.)


## @brief Only display fields, without full solver attempts/images or collision scenes.
# @param request Identified compute/service request for the current operation.
# @param urdf Robot-description path supplying the existing kinematic frame chain.
# @param current_q Measured current joint angles in radians.
# @param camera_to_arm Transform expressing camera geometry in the arm-base frame.
# @param audit Recorded geometric admission evidence copied into the read-only snapshot.
# @param calls Bounded recorded planning/solver calls used only by the diagnostic snapshot.
# @param status Published native/owner status whose source age remains independently checked.
# @return New dictionary with `request_id`, `session_id`, `frame`, `urdf`, `current_q`, `camera_to_arm`,
#   `status`, `candidates`, `ik`, `selected`, `target_center`, `note` fields.
def planning_snapshot(request, urdf, current_q, camera_to_arm, audit, calls, status):
    """Only display fields, without full solver attempts/images or collision scenes."""
    fields = ('candidate', 'stage', 'waypoint', 'success', 'joints',
              'position_error_m', 'orientation_error_rad')
    return dict(request_id=request['id'], session_id=request.get('session_id'),
                frame='base_link', urdf=str(urdf), current_q=list(current_q[:6]),
                camera_to_arm=camera_to_arm.tolist(), status=status,
                candidates=audit.get('orientations', []),
                ik=[{key:call[key] for key in fields if key in call} for call in calls],
                selected=audit.get('selected'),target_center=audit.get('target_center'),
                note='Saved planning state, not live motion. Failed IK is not an executable pose.')
