## @file camera_lifecycle.py
# @brief Serialize camera lifecycle calls on a thread created before planner niceness.
"""Serialize camera lifecycle calls on a thread created before planner niceness.

No USB access happens here: CameraProcess still owns the isolated SDK child.
Only open/probe/close use this worker; frame data keeps its existing IPC path.
"""
from concurrent.futures import ThreadPoolExecutor
from .compute_scheduling import inference_thread_status


## @brief Serialize camera lifecycle operations on the thread created before planner niceness changes.
class CameraLifecycle:
    ## @brief Create the dedicated lifecycle executor before planning-thread niceness is lowered.
    def __init__(self):
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='camera-lifecycle')
        try:
            # Executors start lazily. Force creation BEFORE the planner lowers
            # its priority, including when the first camera open happens later.
            self.scheduling = self.executor.submit(inference_thread_status).result()
        except BaseException:
            self.executor.shutdown(wait=True)
            raise

    ## @brief Execute one camera-lifecycle operation on the dedicated lifecycle thread.
    # @param operation Named compute or motion operation within the current mission phase.
    # @return The result produced by `self.executor.submit(operation).result` after the preceding
    #   validation/projection steps.
    def call(self, operation):
        return self.executor.submit(operation).result()

    ## @brief Stop the lifecycle worker and reject further camera operations.
    def close(self):
        self.executor.shutdown(wait=True)
