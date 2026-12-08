"""Serialize camera lifecycle calls on a thread created before planner niceness.

No USB access happens here: CameraProcess still owns the isolated SDK child.
Only open/probe/close use this worker; frame data keeps its existing IPC path.
"""
from concurrent.futures import ThreadPoolExecutor
from .compute_scheduling import inference_thread_status


class CameraLifecycle:
    def __init__(self):
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='camera-lifecycle')
        try:
            # Executors start lazily. Force creation BEFORE the planner lowers
            # its priority, including when the first camera open happens later.
            self.scheduling = self.executor.submit(inference_thread_status).result()
        except BaseException:
            self.executor.shutdown(wait=True)
            raise

    def call(self, operation):
        return self.executor.submit(operation).result()

    def close(self):
        self.executor.shutdown(wait=True)
