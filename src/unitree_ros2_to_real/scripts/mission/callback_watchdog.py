## @file callback_watchdog.py
# @brief Optional stall trace with one persistent thread; grants no control authority.
"""Optional stall trace with one persistent thread; grants no control authority.

Avoid restarting faulthandler's native watchdog on every 50 Hz health tick.
This diagnostic needs the Python GIL; it cannot dump during a C extension call
that monopolizes it. Freshness/actuator watchdogs are independent and unchanged.
"""
import faulthandler
import math
from pathlib import Path
import threading
import time


## @brief Trace stalled callbacks from one optional diagnostic thread without granting control authority.
class CallbackWatchdog:
    ## @brief Start the optional stack-trace watchdog with an injectable clock and diagnostic dump sink.
    # @param path Input/output file or resource path explicitly selected by the caller.
    # @param timeout_s Bounded timeout in seconds.
    # @param clock Zero-argument callable returning host-monotonic seconds; injectable for offline timing
    #   checks.
    # @param dump Diagnostic stack-dump callable used only after an observed callback stall.
    # @throws ValueError when `invalid callback watchdog timeout`.
    def __init__(self, path, timeout_s, *, clock=time.monotonic, dump=faulthandler.dump_traceback):
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError('invalid callback watchdog timeout')
        self.timeout_s = timeout_s
        self.clock, self.dump = clock, dump
        # Match the original diagnostic: arm only once the executor has ticked.
        # Loading the node/models before that is not a missed callback.
        self.last_beat = None
        self.reported_beat = None
        self.error = ''
        self.stop = threading.Event()
        self.thread = None
        self.file = None
        try:
            path = Path(path)
            path.parent.mkdir(parents=True, exist_ok=True)
            self.file = path.open('a')
        except OSError as error:
            self.error = str(error)
            return  # Diagnostics must not prevent perception startup.
        self.thread = threading.Thread(target=self._run, daemon=True, name='callback-watchdog')
        self.thread.start()

    ## @brief Record actual callback progress for the diagnostic watchdog.
    def beat(self):
        self.last_beat = self.clock()

    ## @brief Detect a diagnostic callback stall against the configured monotonic timeout.
    def check(self):
        stamp = self.last_beat
        if stamp is None:
            return
        age = self.clock() - stamp
        if self.file is None or age < self.timeout_s or self.reported_beat == stamp:
            return
        self.reported_beat = stamp
        try:
            self.file.write(f'Callback heartbeat stalled for {age:.3f} s\n')
            self.file.flush()
            self.dump(file=self.file, all_threads=True)
        except Exception as error:
            self.error = str(error)

    ## @brief Wait for diagnostic stall checks until the watchdog is closed.
    def _run(self):
        try:
            while not self.stop.wait(self.timeout_s / 2):
                self.check()
        finally:
            self.file.close()

    ## @brief Stop and join the diagnostic watchdog thread.
    def close(self):
        self.stop.set()
        if self.thread is not None:
            self.thread.join(timeout=self.timeout_s)
            if self.thread.is_alive():
                self.error = self.error or 'CALLBACK_WATCHDOG_SHUTDOWN_TIMEOUT'
