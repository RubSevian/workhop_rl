## @file collision_process.py
# @brief Isolate cancellable collision checking behind bounded worker IPC without actuator ownership.
import math
"""Isolated geometry checks. No ROS participants, camera, serial SDK or motors.

The parent retains scene admission, cancellation/budget hooks and result
validation. A reply is evidence only for its exact request, never permission
to execute. Missing/failed workers fail closed; requests are never replayed.
"""
import importlib
import multiprocessing as mp
import os
import queue
import signal
import threading
import time
from .collision import Collision,CollisionCancelled,CollisionComputeTimeout
from .config import environment_checks_enabled,payload_checks_enabled


## @brief Hold per-request collision supervision state independently of the isolated geometry worker.
class CollisionSupervisor:
    """Original admission/deadline methods without loading meshes in the parent."""
    check_deadline=Collision.check_deadline
    validated_scene=Collision.validated_scene
    failure=Collision.failure

    ## @brief Initialize cancellation, deadline and optional collision-profiling state from configuration.
    # @param cfg Validated mission configuration containing the limits and operation settings used here.
    #   Reads `collision`.
    def __init__(self,cfg):
        self.cfg=cfg;self._profiling=False
        self._check_deadline_ns=None;self.work_deadline_ns=None
        self.check_timeout_s=cfg['collision']['check_timeout_s']
        self.cancel_reason='';self.cancel_check=None
        self.last_stats={};self.last_failure={};self.last_reason=''
        self.environment_enabled=environment_checks_enabled(cfg['collision'])
        self.payload_enabled=payload_checks_enabled(cfg['collision'])
        self.floor=cfg['collision'].get('floor_z_in_map_m')
        self.cache_hits=0;self.cache_misses=0


## @brief Construct the configured geometry checker without creating an actuator owner.
# @param cfg Validated mission configuration containing the limits and operation settings used here.
# @param geometry Validated robot/gripper geometry adapter.
# @return The result produced by `Collision` after the preceding validation/projection steps.
def make_checker(cfg, geometry):
    from .collision import Collision
    from rars01_graspnet.gripper_geometry import RarsGripperGeometry
    return Collision(cfg,RarsGripperGeometry(**geometry))


## @brief Service bounded collision IPC requests in the identity-bound child process.
# @param pipe Existing IPC endpoint carrying bounded requests and replies.
# @param cfg Validated mission configuration containing the limits and operation settings used here. Reads
#   `compute`.
# @param geometry Validated robot/gripper geometry adapter.
# @param cancel Per-request cancellation state checked by the isolated worker.
# @param factory Import path or callable constructing the isolated worker/backend resource.
# @param parent_pid Expected parent process ID used to bind child lifetime.
def _child(pipe,cfg,geometry,cancel,factory,parent_pid):
    signal.signal(signal.SIGINT,signal.SIG_IGN)
    if os.name=='posix' and __import__('sys').platform.startswith('linux'):
        import ctypes
        if ctypes.CDLL(None).prctl(1,signal.SIGTERM,0,0,0) or os.getppid()!=parent_pid:
            pipe.close();return
    try:
        from .compute_scheduling import inference_thread_nice
        inference_thread_nice(cfg['compute']['inference_nice'])
        module,name=factory.split(':')
        checker=getattr(importlib.import_module(module),name)(cfg,geometry)
        pipe.send(('ready',dict(cache_hits=getattr(checker,'cache_hits',0),cache_misses=getattr(checker,'cache_misses',0))))
        while True:
            command=pipe.recv()
            if command[0]=='close':break
            _,identity,points,scene,payload,reference,deadline=command
            last_progress=0
            ## @brief Abort a cancelled parent request or send progress at most every 100 milliseconds of
            #   monotonic worker time.
            # @throws CollisionCancelled when `COLLISION_CANCELLED:PARENT`.
            def check_cancel():
                nonlocal last_progress
                if cancel.is_set():raise CollisionCancelled('COLLISION_CANCELLED:PARENT')
                now=time.monotonic_ns()
                if now-last_progress>=100_000_000:
                    last_progress=now
                    pipe.send(('progress',identity,dict(checker.last_stats)))
            checker.cancel_check=check_cancel
            checker.cancel_reason='';checker.work_deadline_ns=deadline
            try:
                ok=checker.check(points,scene,payload,reference_ns=reference)
                kind,reason='result',checker.last_reason
            except CollisionCancelled as error:kind,reason,ok='cancelled',str(error),False
            except CollisionComputeTimeout as error:kind,reason,ok='timeout',str(error),False
            except Exception as error:kind,reason,ok='error',str(error),False
            pipe.send((kind,identity,ok,reason,dict(checker.last_failure),dict(checker.last_stats)))
    except (EOFError,BrokenPipeError,OSError):pass
    except BaseException as error:
        try:pipe.send(('error',str(error)))
        except (EOFError,BrokenPipeError,OSError):pass
    finally:pipe.close()


## @brief Proxy cancellable geometry checks through one owned worker and serialized IPC channel.
class CollisionProcess:
    ## @brief Start the isolated checker and configure bounded polling, startup and shutdown waits.
    # @param local Existing in-process collision checker whose configuration/diagnostics are proxied.
    # @param cfg Validated mission configuration containing the limits and operation settings used here.
    #   Reads `compute`, `startup`.
    # @param geometry Validated robot/gripper geometry adapter.
    # @param factory Import path or callable constructing the isolated worker/backend resource.
    # @param startup_s Startup interval or time value in seconds.
    # @throws ValueError when `Invalid collision process timing configuration`.
    # @throws ValueError when `COLLISION_PROCESS_START_EXITED`.
    # @throws ValueError when `COLLISION_PROCESS_START_TIMEOUT`.
    # @throws ValueError when the explicit error branch is reached.
    def __init__(self,local,cfg,geometry,*,factory='mission.collision_process:make_checker',startup_s=None):
        self.poll_s=cfg['compute']['collision_ipc_poll_s']
        self.stop_timeout_s=cfg['compute']['collision_stop_timeout_s']
        self.io_join_s=cfg['compute']['collision_io_join_timeout_s']
        if any(not isinstance(v,(int,float)) or not math.isfinite(v) or v<=0 for v in (self.poll_s,self.stop_timeout_s,self.io_join_s)):
            raise ValueError('Invalid collision process timing configuration')
        self.local=local
        self._closed=False;self._error='';self._reply=None;self._identity=0
        self._condition=threading.Condition();self._busy=threading.Lock()
        self._commands=queue.Queue(maxsize=1)
        context=mp.get_context('spawn');self._cancel=context.Event()
        self._pipe,child=context.Pipe()
        self.process=context.Process(target=_child,args=(child,cfg,geometry,self._cancel,factory,os.getpid()),
            daemon=True,name='collision-geometry')
        self._io_thread=None
        try:
            self.process.start();child.close()
            deadline=time.monotonic()+(startup_s if startup_s is not None else cfg['startup']['model_timeout_s'])
            while not self._pipe.poll(self.poll_s):
                if not self.process.is_alive():raise ValueError('COLLISION_PROCESS_START_EXITED')
                if time.monotonic()>=deadline:raise ValueError('COLLISION_PROCESS_START_TIMEOUT')
            startup=self._pipe.recv()
            if len(startup)!=2 or startup[0]!='ready':raise ValueError('COLLISION_PROCESS_START_FAILED:'+str(startup))
            self.local.cache_hits=startup[1]['cache_hits'];self.local.cache_misses=startup[1]['cache_misses']
            self._io_thread=threading.Thread(target=self._io,daemon=True,name='collision-ipc')
            self._io_thread.start()
        except BaseException:
            child.close();self.close();raise

    # Keep existing parent deadline/generation hooks and diagnostics semantics.
    ## @brief Forward the requested attribute to the owned adapter while retaining its normal error
    #   behavior.
    # @param name Source, topic, operation or field identifier selecting the retained state entry.
    # @return The result produced by `getattr` after the preceding validation/projection steps.
    def __getattr__(self,name):return getattr(self.local,name)
    ## @brief Read or replace the local cancellation checkpoint shared with the collision request adapter.
    # @return The result produced by `getattr` after the preceding validation/projection steps.
    @property
    def cancel_check(self):return getattr(self.local,'cancel_check',None)
    ## @brief Read or replace the local cancellation checkpoint shared with the collision request adapter.
    # @param value Measured/configured value checked or projected by this helper.
    @cancel_check.setter
    def cancel_check(self,value):self.local.cancel_check=value
    ## @brief Read or retain the current local collision-cancellation reason.
    # @return The result produced by `getattr` after the preceding validation/projection steps.
    @property
    def cancel_reason(self):return getattr(self.local,'cancel_reason','')
    ## @brief Read or retain the current local collision-cancellation reason.
    # @param value Measured/configured value checked or projected by this helper.
    @cancel_reason.setter
    def cancel_reason(self,value):self.local.cancel_reason=value
    ## @brief Read or retain the original monotonic deadline for the active geometry request.
    # @return The computed or retained `self.local.work_deadline_ns` value.
    @property
    def work_deadline_ns(self):return self.local.work_deadline_ns
    ## @brief Read or retain the original monotonic deadline for the active geometry request.
    # @param value Measured/configured value checked or projected by this helper.
    @work_deadline_ns.setter
    def work_deadline_ns(self,value):self.local.work_deadline_ns=value
    ## @brief Read or replace the retained diagnostic statistics of the latest geometry check.
    # @return The computed or retained `self.local.last_stats` value.
    @property
    def last_stats(self):return self.local.last_stats
    ## @brief Read or replace the retained diagnostic statistics of the latest geometry check.
    # @param value Measured/configured value checked or projected by this helper.
    @last_stats.setter
    def last_stats(self,value):self.local.last_stats=value

    ## @brief Check whether the owned collision worker is still alive and available for requests.
    # @return Boolean result of the stated validation predicate.
    def is_alive(self):
        return not self._closed and not self._error and self.process.is_alive()

    ## @brief Serialize queued geometry requests and replies on the owned IPC channel.
    # @throws ValueError when `COLLISION_PROCESS_REPLY_ID`.
    def _io(self):
        try:
            while not self._closed:
                try:command=self._commands.get(timeout=.05)
                except queue.Empty:continue
                # Blocking pipe IO stays off BOTH ROS and planning threads.
                self._pipe.send(command)
                while not self._closed:
                    reply=self._pipe.recv()
                    if len(reply)<2 or reply[1]!=command[1]:raise ValueError('COLLISION_PROCESS_REPLY_ID')
                    with self._condition:
                        if reply[0]=='progress':self.local.last_stats=reply[2]
                        else:self._reply=reply
                        self._condition.notify_all()
                    if reply[0]!='progress':break
        except Exception as error:
            with self._condition:
                self._error='COLLISION_PROCESS_IO:'+str(error)
                self._condition.notify_all()

    ## @brief Drain or discard the identified stale worker completion without admitting it as a new result.
    # @param identity Exact worker/request identity whose stale reply must be discarded.
    def _discard(self,identity):
        # Normal cancellation drains the exact old reply before clearing Event.
        # An unresponsive worker is terminated and remains unavailable, never
        # replaced under an unvalidated in-flight request.
        deadline=time.monotonic()+.5
        with self._condition:
            while (not self._closed and not self._error and self._reply is None
                    and time.monotonic()<deadline):
                self._condition.wait(min(self.poll_s,max(0.,deadline-time.monotonic())))
            done=self._reply is not None and self._reply[1]==identity
        if not done and not self._closed:
            self._error=self._error or 'COLLISION_PROCESS_CANCEL_TIMEOUT'
            self.close()

    ## @brief Check the supplied measured/configured evidence against the local predicate.
    # @param points Ordered trajectory or geometry samples used by the stated checker.
    # @param scene Coherent measured body, arm and leg geometry with original source stamps.
    # @param payload Whether the trajectory collision model includes the held-object payload.
    # @param reference_ns Original reference timestamp in nanoseconds; None selects the operation default.
    # @return True for a checked collision-free path; false for geometry/IPC rejection with last_reason and
    #   last_failure retained. Cancellation and deadlines raise their original exceptions.
    # @throws CollisionComputeTimeout when `COLLISION_COMPUTE_TIMEOUT`.
    # @throws CollisionCancelled when `COLLISION_CANCELLED:SHUTDOWN`.
    # @throws CollisionCancelled when the explicit error branch is reached.
    # @throws CollisionComputeTimeout when the explicit error branch is reached.
    def check(self,points,scene,payload=False,*,reference_ns=None):
        if not self._busy.acquire(blocking=False):return self.local.failure('COLLISION_PROCESS_BUSY')
        started=time.monotonic_ns();identity=None;submitted=False
        try:
            self.local.check_deadline()
            if not self.is_alive():return self.local.failure(self._error or 'COLLISION_PROCESS_EXITED')
            deadline=self.local.work_deadline_ns
            timeout=self.local.check_timeout_s
            if timeout is not None:
                limit=started+round(timeout*1e9)
                deadline=limit if deadline is None else min(deadline,limit)
            self._identity+=1;identity=self._identity
            with self._condition:self._reply=None
            self._cancel.clear()
            self._commands.put_nowait(('check',identity,points,scene,payload,reference_ns,deadline))
            submitted=True
            while True:
                self.local.check_deadline()
                if deadline is not None and time.monotonic_ns()>=deadline:
                    raise CollisionComputeTimeout('COLLISION_COMPUTE_TIMEOUT')
                with self._condition:
                    if self._closed:raise CollisionCancelled('COLLISION_CANCELLED:SHUTDOWN')
                    if self._error:
                        reason=self._error;self.close()
                        return self.local.failure(reason)
                    reply=self._reply
                    if reply is None:
                        self._condition.wait(.01);continue
                kind,reply_id,ok,reason,failure,stats=reply
                if reply_id!=identity:return self.local.failure('COLLISION_PROCESS_REPLY_ID')
                self.local.last_stats=stats
                self.local.last_stats['ipc_parent_elapsed_s']=(time.monotonic_ns()-started)/1e9
                self.local.last_reason=reason;self.local.last_failure=failure
                if kind=='cancelled':raise CollisionCancelled(reason)
                if kind=='timeout':raise CollisionComputeTimeout(reason)
                if kind=='error':return self.local.failure('COLLISION_PROCESS_ERROR:'+reason)
                if kind!='result':return self.local.failure('COLLISION_PROCESS_PROTOCOL')
                self.local.check_deadline()
                if deadline is not None and time.monotonic_ns()>=deadline:
                    raise CollisionComputeTimeout('COLLISION_COMPUTE_TIMEOUT')
                self.local.last_stats.update(execution='process',worker_pid=self.process.pid)
                return bool(ok)
        except BaseException as error:
            # Generation budget hooks can raise their own exception types.
            # Drain any submitted work before another request can reuse the
            # pipe, while preserving the caller's original exception.
            if submitted:
                self._cancel.set()
                self._discard(identity)
            self.local.failure(str(error));raise
        finally:self._busy.release()

    ## @brief Release the resources owned by this component and stop its background work.
    def close(self):
        with self._condition:
            if self._closed:return
            self._closed=True;self._cancel.set();self._condition.notify_all()
        # This process owns geometry only, so termination has no actuator effect.
        if self.process.pid is not None:
            self.process.terminate();self.process.join(timeout=self.stop_timeout_s)
            if self.process.is_alive():self.process.kill();self.process.join(timeout=self.stop_timeout_s)
        self._pipe.close()
        if self._io_thread is not None:self._io_thread.join(timeout=self.io_join_s)
