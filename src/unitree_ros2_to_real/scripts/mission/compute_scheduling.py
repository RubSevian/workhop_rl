## @file compute_scheduling.py
# @brief Linux per-thread CFS niceness; never change FIFO policy or other threads.
"""Linux per-thread CFS niceness; never change FIFO policy or other threads."""
import os
import resource
import threading
import time
from pathlib import Path


## @brief Read optional per-thread kernel scheduling counters without interpreting missing counters as zero.
# @param context_switches Whether optional kernel context-switch counters are requested for diagnostics.
# @return The computed or retained `row` value.
def thread_counters(*,context_switches=False):
    """Optional kernel counters; disabled/missing schedstats is NOT zero wait."""
    row=dict(wall_ns=time.monotonic_ns(),cpu_ns=time.thread_time_ns())
    if context_switches:
        usage=resource.getrusage(resource.RUSAGE_THREAD)
        row.update(voluntary_switches=usage.ru_nvcsw,involuntary_switches=usage.ru_nivcsw)
    try:
        enabled=Path('/proc/sys/kernel/sched_schedstats').read_text().strip()=='1'
        if enabled:
            values=Path('/proc/self/task/'+str(threading.get_native_id())+'/schedstat').read_text().split()
            row['runqueue_ns']=int(values[1])
    except (OSError,ValueError,IndexError):pass
    return row


## @brief Compute elapsed planning-thread scheduling counters from an earlier snapshot.
# @param before Earlier kernel/scheduler measurement snapshot used to compute an elapsed interval.
# @return The computed or retained `result` value.
def thread_elapsed(before):
    after=thread_counters(context_switches='voluntary_switches' in before)
    wall=(after['wall_ns']-before['wall_ns'])/1e9
    cpu=(after['cpu_ns']-before['cpu_ns'])/1e9
    wait=((after['runqueue_ns']-before['runqueue_ns'])/1e9
          if 'runqueue_ns' in after and 'runqueue_ns' in before else None)
    result=dict(elapsed_s=wall,thread_cpu_s=cpu,off_cpu_s=max(0.,wall-cpu),
                runqueue_wait_s=wait,schedstats_available=wait is not None)
    for key in ('voluntary_switches','involuntary_switches'):
        if key in before:result[key]=after[key]-before[key]
    return result

## @brief Change only the calling CFS planning thread niceness within the validated range.
# @param level Requested CFS niceness level for the calling inference thread.
# @return The result produced by `os.getpriority` after the preceding validation/projection steps.
# @throws ValueError when `Invalid inference niceness`.
def inference_thread_nice(level):
    if type(level) is not int or not 0<=level<=19:raise ValueError('Invalid inference niceness')
    tid=threading.get_native_id()
    current=os.getpriority(os.PRIO_PROCESS,tid)
    # Only lower our own scheduling weight; never require a privileged raise.
    if level>current:os.setpriority(os.PRIO_PROCESS,tid,level)
    return os.getpriority(os.PRIO_PROCESS,tid)


## @brief Describe the calling planning thread scheduler and niceness without modifying it.
# @return New dictionary with `pid`, `tid`, `name`, `nice`, `cpu_affinity`, `scheduler`,
#   `numeric_thread_limits` fields.
def inference_thread_status():
    """Describe the actual planning thread; never change ROS/FIFO scheduling."""
    tid=threading.get_native_id()
    return dict(pid=os.getpid(),tid=tid,name=threading.current_thread().name,
                nice=os.getpriority(os.PRIO_PROCESS,tid),
                cpu_affinity=sorted(os.sched_getaffinity(tid)),
                scheduler=os.sched_getscheduler(tid),
                numeric_thread_limits={key:os.environ.get(key) for key in
                    ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS')})
