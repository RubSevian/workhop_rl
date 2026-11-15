"""Linux per-thread CFS niceness; never change FIFO policy or other threads."""
import os
import threading
import time
from pathlib import Path


def thread_counters():
    """Optional kernel counters; disabled/missing schedstats is NOT zero wait."""
    row=dict(wall_ns=time.monotonic_ns(),cpu_ns=time.thread_time_ns())
    try:
        enabled=Path('/proc/sys/kernel/sched_schedstats').read_text().strip()=='1'
        values=Path('/proc/self/task/'+str(threading.get_native_id())+'/schedstat').read_text().split()
        if enabled:row['runqueue_ns']=int(values[1])
    except (OSError,ValueError,IndexError):pass
    return row


def thread_elapsed(before):
    after=thread_counters()
    wall=(after['wall_ns']-before['wall_ns'])/1e9
    cpu=(after['cpu_ns']-before['cpu_ns'])/1e9
    wait=((after['runqueue_ns']-before['runqueue_ns'])/1e9
          if 'runqueue_ns' in after and 'runqueue_ns' in before else None)
    return dict(elapsed_s=wall,thread_cpu_s=cpu,off_cpu_s=max(0.,wall-cpu),
                runqueue_wait_s=wait,schedstats_available=wait is not None)

def inference_thread_nice(level):
    if type(level) is not int or not 0<=level<=19:raise ValueError('Invalid inference niceness')
    tid=threading.get_native_id()
    current=os.getpriority(os.PRIO_PROCESS,tid)
    # Only lower our own scheduling weight; never require a privileged raise.
    if level>current:os.setpriority(os.PRIO_PROCESS,tid,level)
    return os.getpriority(os.PRIO_PROCESS,tid)


def inference_thread_status():
    """Describe the actual planning thread; never change ROS/FIFO scheduling."""
    tid=threading.get_native_id()
    return dict(pid=os.getpid(),tid=tid,name=threading.current_thread().name,
                nice=os.getpriority(os.PRIO_PROCESS,tid),
                cpu_affinity=sorted(os.sched_getaffinity(tid)),
                scheduler=os.sched_getscheduler(tid),
                numeric_thread_limits={key:os.environ.get(key) for key in
                    ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS')})
