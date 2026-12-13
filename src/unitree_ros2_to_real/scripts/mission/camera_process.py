## @file camera_process.py
# @brief Camera SDK isolation: only the spawned child opens USB; no actuator access.
"""Camera SDK isolation: only the spawned child opens USB; no actuator access.

The ROS process never executes SDK open/read/close, even in a Python thread.
Original exposure timestamps accompany every frame and freshness observation.
"""
import math
import importlib
import os
import multiprocessing as mp
import signal
import threading
import time


## @brief Detect Linux before applying platform-specific camera-child lifetime handling.
# @return The result produced by `sys.platform.startswith` after the preceding validation/projection steps.
def sys_platform_linux():
    import sys
    return sys.platform.startswith("linux")


## @brief Open and service the camera only in the isolated child process.
# @param pipe Existing IPC endpoint carrying bounded requests and replies.
# @param grasp Selected grasp/camera configuration or candidate geometry.
# @param stop_timeout Maximum camera-child stop wait in seconds.
# @param mode Configured camera/adapter processing mode.
# @param factory Import path or callable constructing the isolated worker/backend resource.
# @param parent_pid Expected parent process ID used to bind child lifetime.
# @param frame_wait_timeout_s Maximum camera frame wait in seconds.
# @param ipc_poll_s Camera IPC polling interval in seconds.
def _camera_child(pipe, grasp, stop_timeout, mode, factory, parent_pid, frame_wait_timeout_s, ipc_poll_s):
    # Linux camera child must not retain USB if the owning process disappears.
    if sys_platform_linux():
        import ctypes
        if ctypes.CDLL(None).prctl(1, signal.SIGTERM, 0, 0, 0) or os.getppid()!=parent_pid:
            pipe.close();return
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    pump = source = None
    try:
        from .compute_scheduling import inference_thread_status
        pipe.send(('scheduling', inference_thread_status()))
        module, name = factory.split(':')
        source = getattr(importlib.import_module(module), name)(grasp)
        source.open()
        from .planning import CameraPump
        pump = CameraPump(source, stop_timeout, mode, frame_wait_timeout_s)
        pipe.send(('ready', pump.K))
        pipe.send(('distortion', pump.D))
        frame_wait_s=frame_send_s=max_frame_wait_s=max_frame_send_s=0.
        while True:
            if pipe.poll(ipc_poll_s):
                command = pipe.recv()
                if command == 'close':break
                if command == 'frame':
                    try:
                        started=time.monotonic_ns()
                        color, depth = pump.get_frame()
                        frame_wait_s=(time.monotonic_ns()-started)/1e9
                        max_frame_wait_s=max(max_frame_wait_s,frame_wait_s)
                        started=time.monotonic_ns()
                        pipe.send(('frame', (color, depth, pump.last_frame_timing)))
                        frame_send_s=(time.monotonic_ns()-started)/1e9
                        max_frame_send_s=max(max_frame_send_s,frame_send_s)
                    except Exception as error:pipe.send(('frame_error', str(error)))
            with pump.condition:
                timing = (pump.raw_timing if mode == 'latest_raw' else
                          pump.latest[2] if pump.latest else None)
                valid = pump.decode_valid if mode == 'latest_raw' else pump.latest is not None
                health = (dict(timing) if timing else None, valid, pump.error)
                acquisition=pump.acquisition_snapshot()
            pipe.send(('acquisition',dict(acquisition,sent_mono_ns=time.monotonic_ns(),
                frame_wait_s=frame_wait_s,max_frame_wait_s=max_frame_wait_s,
                frame_send_s=frame_send_s,max_frame_send_s=max_frame_send_s)))
            pipe.send(('health', health))
    except (EOFError, BrokenPipeError):pass
    except BaseException as error:
        try:pipe.send(('error', str(error)))
        except (EOFError, BrokenPipeError):pass
    finally:
        try:
            if pump is not None:pump.close()
            elif source is not None:source.close()
        finally:pipe.close()


## @brief Own camera IPC and child lifetime without direct actuator access.
class CameraProcess:
    ## @brief Spawn the isolated camera owner and wait for its bounded startup/metadata handshake.
    # @param grasp Selected grasp/camera configuration or candidate geometry.
    # @param start_timeout_s Maximum worker/camera startup wait in seconds.
    # @param stop_timeout_s Maximum resource shutdown wait in seconds.
    # @param processing_mode Configured camera processing mode; the caller retains lifecycle ownership.
    # @param factory Import path or callable constructing the isolated worker/backend resource.
    # @param frame_wait_timeout_s Maximum camera frame wait in seconds.
    # @param ipc_poll_s Camera IPC polling interval in seconds.
    # @throws ValueError when `Invalid configured camera process timing`.
    # @throws ValueError when `CAMERA_OPEN_TIMEOUT`.
    # @throws ValueError when the explicit error branch is reached.
    def __init__(self, grasp, start_timeout_s, stop_timeout_s, processing_mode,
                 factory='drivers.camera:make_camera', *, frame_wait_timeout_s, ipc_poll_s):
        if any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in (start_timeout_s,stop_timeout_s,frame_wait_timeout_s,ipc_poll_s)):
            raise ValueError('Invalid configured camera process timing')
        self.condition=threading.Condition();self.send_lock=threading.Lock()
        self.K=None;self.D=None;self.last_frame_timing=None;self.health=None;self.error=''
        self.frame=None;self.frame_error='';self.pending=False;self.closed=False
        self.stop_timeout_s=stop_timeout_s;self.frame_wait_timeout_s=frame_wait_timeout_s
        ctx=mp.get_context('spawn')
        self.pipe, child=ctx.Pipe()
        self.process=ctx.Process(target=_camera_child,
            args=(child,grasp,stop_timeout_s,processing_mode,factory,os.getpid(),frame_wait_timeout_s,ipc_poll_s),daemon=True,name='rgbd-sdk')
        self.process.start();child.close()
        self.receiver=threading.Thread(target=self._receive,daemon=True,name='rgbd-ipc')
        self.receiver.start()
        try:
            with self.condition:
                if not self.condition.wait_for(lambda:self.K is not None or self.error, start_timeout_s):
                    raise ValueError('CAMERA_OPEN_TIMEOUT')
                if self.error:raise ValueError('CAMERA_PROCESS:'+self.error)
        except BaseException:
            self.close();raise

    ## @brief Decode bounded camera IPC replies and preserve capture/acquisition timing.
    def _receive(self):
        try:
            from .compute_scheduling import inference_thread_status
            self.receiver_scheduling=inference_thread_status()
            while True:
                kind, value=self.pipe.recv()
                received_ns=time.monotonic_ns()
                with self.condition:
                    self.receiver_lock_wait_s=(time.monotonic_ns()-received_ns)/1e9
                    self.max_receiver_lock_wait_s=max(getattr(self,'max_receiver_lock_wait_s',0.),self.receiver_lock_wait_s)
                    if kind=='ready':self.K=value
                    elif kind=='distortion':self.D=value
                    elif kind=='scheduling':self.process_scheduling=value
                    elif kind=='acquisition':
                        self.acquisition=value
                        self.acquisition_transport_s=max(0.,(received_ns-value['sent_mono_ns'])/1e9)
                        self.max_acquisition_transport_s=max(getattr(self,'max_acquisition_transport_s',0.),self.acquisition_transport_s)
                    elif kind=='health':
                        previous=getattr(self,'health_received_ns',None)
                        self.health_receive_gap_s=(received_ns-previous)/1e9 if previous else 0.
                        self.max_health_receive_gap_s=max(getattr(self,'max_health_receive_gap_s',0.),self.health_receive_gap_s)
                        self.health=value;self.health_received_ns=received_ns
                    elif kind=='error':self.error=value
                    elif kind=='frame':self.frame=value;self.pending=False
                    elif kind=='frame_error':self.frame_error=value;self.pending=False
                    self.condition.notify_all()
        except (EOFError, OSError):
            with self.condition:
                if not self.closed and not self.error:self.error='CAMERA_PROCESS_EXITED'
                self.condition.notify_all()

    ## @brief Describe camera acquisition and IPC age without treating a getter as a new frame.
    # @param ttl Maximum permitted source/acquisition age in seconds.
    # @return New dictionary with `ready`, `reason`, `process_alive`, `scheduling`, `acquisition`,
    #   `ipc_timing`, `error`, `decode_valid`, `ttl_s`, `observed_wall_ns`, `source_timestamps`,
    #   `color_age_s`, `depth_age_s`, `ipc_health_age_s` fields.
    def diagnostics(self, ttl):
        with self.condition:
            now=time.time_ns();alive=self.process.is_alive()
            timing,valid,error=self.health if self.health else (None,False,'')
            ages={key:(now-timing[key])/1e9 if timing and type(timing.get(key)) is int and timing[key]>0 else None
                  for key in ('color_global_ns','depth_global_ns')}
            reason=('CAMERA_CLOSED' if self.closed else
                    'CAMERA_PROCESS_ERROR' if self.error else
                    'CAMERA_PROCESS_EXITED' if not alive else
                    'CAMERA_HEALTH_MISSING' if not self.health else
                    'CAMERA_DECODE_INVALID' if not valid else
                    'CAMERA_ACQUISITION_ERROR' if error else
                    'CAMERA_CAPTURE_TIMESTAMP_UNAVAILABLE' if any(v is None for v in ages.values()) else
                    'CAMERA_TIMESTAMP_FUTURE' if any(v<0 for v in ages.values()) else
                    'CAMERA_FRAME_STALE' if any(v>ttl for v in ages.values()) else 'READY')
            received=getattr(self,'health_received_ns',None)
            return dict(ready=reason=='READY',reason=reason,process_alive=alive,
                scheduling=dict(process=getattr(self,'process_scheduling',{}),
                                receiver=getattr(self,'receiver_scheduling',{})),
                acquisition=dict(getattr(self,'acquisition',{})),
                ipc_timing={name:getattr(self,name,None) for name in (
                    'acquisition_transport_s','max_acquisition_transport_s',
                    'health_receive_gap_s','max_health_receive_gap_s',
                    'receiver_lock_wait_s','max_receiver_lock_wait_s')},
                error=self.error or error,decode_valid=bool(valid),ttl_s=ttl,
                observed_wall_ns=now,source_timestamps=dict(timing or {}),
                color_age_s=ages['color_global_ns'],depth_age_s=ages['depth_global_ns'],
                ipc_health_age_s=(time.monotonic_ns()-received)/1e9 if received else None)

    ## @brief Check whether the latest acquired camera frame satisfies the caller TTL.
    # @param ttl Maximum permitted source/acquisition age in seconds.
    # @return The computed or retained `self.diagnostics(ttl)['ready']` value.
    def fresh(self, ttl):
        return self.diagnostics(ttl)['ready']

    ## @brief Return the current decoded RGB-D frame or propagate camera-process failure.
    # @return Tuple of `color`, `depth`.
    # @throws ValueError when `RGBD_CLOSED`.
    # @throws ValueError when the explicit error branch is reached.
    # @throws ValueError when `RGBD_TIMEOUT`.
    def get_frame(self):
        with self.condition:
            if self.closed:raise ValueError('RGBD_CLOSED')
            if self.error:raise ValueError('RGBD_ACQUISITION_FAILED:'+self.error)
            if self.frame is None and not self.pending and not self.frame_error:
                self.pending=True
                with self.send_lock:self.pipe.send('frame')
            if not self.condition.wait_for(lambda:self.frame is not None or self.frame_error or self.error or self.closed,self.frame_wait_timeout_s):
                raise ValueError('RGBD_TIMEOUT')
            if self.closed:raise ValueError('RGBD_CLOSED')
            if self.error:raise ValueError('RGBD_ACQUISITION_FAILED:'+self.error)
            if self.frame_error:
                error=self.frame_error;self.frame_error='';raise ValueError(error)
            color,depth,self.last_frame_timing=self.frame;self.frame=None
            return color,depth

    ## @brief Stop camera acquisition and release the isolated worker with bounded waits.
    # @throws RuntimeError when `CAMERA_PROCESS_STOP_TIMEOUT`.
    def close(self):
        with self.condition:
            if self.closed:return
            self.closed=True;self.condition.notify_all()
        try:
            with self.send_lock:self.pipe.send('close')
        except (OSError, BrokenPipeError):pass
        self.process.join(self.stop_timeout_s)
        # Only this camera child, never a robot owner or ROS controller.
        if self.process.is_alive():self.process.terminate();self.process.join(self.stop_timeout_s)
        if self.process.is_alive():self.process.kill();self.process.join(self.stop_timeout_s)
        self.pipe.close();self.receiver.join(self.stop_timeout_s)
        if self.process.is_alive() or self.receiver.is_alive():raise RuntimeError('CAMERA_PROCESS_STOP_TIMEOUT')
        with self.condition:self.frame=None;self.health=None
