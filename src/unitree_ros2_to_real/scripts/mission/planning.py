## @file planning.py
# @brief Read-only adapters around existing real GraspNet/IK/trajectory mathematics.
"""Read-only adapters around existing real GraspNet/IK/trajectory mathematics.

No GraspDriver/RarsArmAdapter instance is constructed: this process never opens
serial. All motor execution belongs to rars_r3_owner.
"""
from .startup import verified as startup_verified
from pathlib import Path
from types import SimpleNamespace
import sys
import copy
import time
import numpy as np
from .transforms import EyeInHand, fixed_joint
from .collision import Collision
from .scene import FrameChain, WorldGraspAnchor, WorldObjectAnchor
from .approved_motion import reverse_segment
from .planning_metrics import planning_stage
from .gripper_measurement import gripper_start_error, closed_zero, empty_at_closed_stop
from .scene_wait import select_camera_frame
from .config import environment_checks_enabled, search_angles
from .home_gripper import live_owner as live_home_owner, snapshot as home_owner_snapshot, start_changed as home_gripper_changed

## @brief A geometrically rejected candidate, not a stale-state/backend failure.
class CandidatePathRejected(ValueError):
    """A geometrically rejected candidate, not a stale-state/backend failure."""

## @brief Own camera acquisition and a latest-frame cache independently of planning execution.
class CameraPump:
    """Acquisition continues while GraspNet is pending; stamps stay with pixels."""
    ## @brief Bind camera acquisition mode, frame-wait limits and stop coordination to the pump worker.
    # @param camera Camera acquisition interface owned by the surrounding lifecycle/pump.
    # @param stop_timeout_s Maximum resource shutdown wait in seconds.
    # @param processing_mode Configured camera processing mode; the caller retains lifecycle ownership.
    # @param frame_wait_timeout_s Maximum camera frame wait in seconds.
    # @throws ValueError when `Invalid configured camera frame wait`.
    # @throws ValueError when `CAMERA_PROCESSING_MODE`.
    # @throws ValueError when `CAMERA_RAW_INTERFACE_UNAVAILABLE`.
    def __init__(self, camera, stop_timeout_s, processing_mode, frame_wait_timeout_s):
        self.frame_wait_timeout_s=frame_wait_timeout_s
        if not np.isfinite(frame_wait_timeout_s) or frame_wait_timeout_s<=0:raise ValueError("Invalid configured camera frame wait")
        import threading
        if processing_mode not in ('continuous','latest_raw'):raise ValueError('CAMERA_PROCESSING_MODE')
        if processing_mode=='latest_raw' and not all(callable(getattr(camera,k,None)) for k in ('acquire_frames','decode_frames','frame_timing')):
            raise ValueError('CAMERA_RAW_INTERFACE_UNAVAILABLE')
        self.source=camera;self.K=camera.K.copy();self.D=getattr(camera,'D',None);self.last_frame_timing=None
        self.condition=threading.Condition();self.latest=None;self.sequence=0;self.consumed=0
        self.processing_mode=processing_mode;self.requested=0;self.completed=0
        self.raw_timing=None;self.decode_valid=False
        self.acquire_started_ns=0;self.acquire_completed_ns=0;self.acquire_wall_s=0.;self.max_acquire_wall_s=0.
        self.acquire_attempts=0;self.acquire_failures=0;self.consecutive_failures=0
        self.last_acquire_error='';self.last_raw_timing=None;self.scheduling={}
        self.raw_frames=0;self.processed_frames=0;self.acquisition_cpu_s=0.;self.processing_cpu_s=0.
        self.running=True
        self.stop_timeout_s=stop_timeout_s
        self.error=''
        self.thread=threading.Thread(target=self.run,daemon=True,name='rgbd-acquisition')
        self.thread.start()
    ## @brief Acquire processed camera frames until the pump is stopped.
    def run(self):
        try:
            from .compute_scheduling import inference_thread_status
            self.scheduling=inference_thread_status()
            if self.processing_mode=='latest_raw':
                self.run_raw()
                return
            while self.running:
                cpu=time.thread_time()
                color,depth=self.source.get_frame();timing=getattr(self.source,'last_frame_timing',None)
                self.processing_cpu_s+=time.thread_time()-cpu
                if color is not None and depth is not None and timing:
                    with self.condition:
                        self.processed_frames+=1
                        self.latest=(color,depth,dict(timing));self.sequence+=1;self.condition.notify_all()
        except Exception as error:
            with self.condition:self.error=str(error);self.condition.notify_all()
    ## @brief Acquire raw camera frames while recording original acquisition completion times.
    # @throws RuntimeError when `RGBD_RAW_ACQUISITION_FAILED`.
    def run_raw(self):
        while self.running:
            cpu=time.thread_time()
            with self.condition:
                self.acquire_started_ns=time.monotonic_ns()
                self.acquire_attempts+=1
            try:
                frames=self.source.acquire_frames()
                timing=self.source.frame_timing(frames)
            except Exception as error:
                self._acquisition_completed(None,str(error) or type(error).__name__)
                self.acquisition_cpu_s+=time.thread_time()-cpu
                if self.consecutive_failures>=self.source._FRAME_FAIL_LIMIT:raise
                continue
            self.acquisition_cpu_s+=time.thread_time()-cpu
            if (not timing or timing['color_system_ns']<=0 or timing['depth_system_ns']<=0
                    or abs(timing['color_system_ns']-timing['depth_system_ns'])>1e9/self.source._fps):
                self._acquisition_completed(timing,'RGBD_RAW_TIMING_INVALID')
                if self.consecutive_failures>=self.source._FRAME_FAIL_LIMIT:raise RuntimeError('RGBD_RAW_ACQUISITION_FAILED')
                continue
            with self.condition:
                self._acquisition_completed(timing,'')
                self.raw_frames+=1;self.raw_timing=dict(timing)
                request=self.requested
                wanted=request>self.completed
            if not wanted:continue
            # The SDK frameset remains strongly owned by this thread through
            # decode. There is one latest raw sample, no queue of image arrays.
            cpu=time.thread_time()
            color,depth=self.source.decode_frames(frames)
            self.processing_cpu_s+=time.thread_time()-cpu
            timing=getattr(self.source,'last_frame_timing',None)
            with self.condition:
                self.decode_valid=color is not None and depth is not None and bool(timing)
                if self.decode_valid:
                    self.processed_frames+=1
                    self.latest=(color,depth,dict(timing));self.sequence+=1;self.completed=request
                    self.condition.notify_all()

    ## @brief Record one actual acquisition completion or failure without creating a synthetic exposure.
    # @param timing Local wall/thread-CPU measurements and original health publication stamps.
    # @param error Observed camera/worker failure or numeric residual retained by the surrounding
    #   operation.
    def _acquisition_completed(self,timing,error):
        with self.condition:
            self.acquire_completed_ns=time.monotonic_ns()
            self.acquire_wall_s=(self.acquire_completed_ns-self.acquire_started_ns)/1e9
            self.max_acquire_wall_s=max(self.max_acquire_wall_s,self.acquire_wall_s)
            self.last_raw_timing=dict(timing) if timing else None
            if error:
                self.acquire_failures+=1;self.consecutive_failures+=1
                self.last_acquire_error=error
            else:self.consecutive_failures=0

    ## @brief Copy current camera acquisition health with its original timing.
    # @return New dictionary with `acquire_started_ns`, `acquire_completed_ns`, `acquire_wall_s`,
    #   `max_acquire_wall_s`, `raw_frames`, `acquire_attempts`, `acquire_failures`, `consecutive_failures`,
    #   `last_acquire_error`, `last_raw_timing`, `scheduling` fields.
    def acquisition_snapshot(self):
        with self.condition:
            return dict(acquire_started_ns=self.acquire_started_ns,acquire_completed_ns=self.acquire_completed_ns,
                acquire_wall_s=self.acquire_wall_s,max_acquire_wall_s=self.max_acquire_wall_s,
                raw_frames=self.raw_frames,acquire_attempts=self.acquire_attempts,
                acquire_failures=self.acquire_failures,consecutive_failures=self.consecutive_failures,
                last_acquire_error=self.last_acquire_error,last_raw_timing=self.last_raw_timing,
                scheduling=self.scheduling)
    ## @brief Copy camera-pump counters and acquisition timing.
    # @return New dictionary with `processing_mode`, `raw_frames`, `processed_frames`, `acquisition_cpu_s`,
    #   `processing_cpu_s` fields.
    def stats(self):
        with self.condition:
            return dict(processing_mode=self.processing_mode,raw_frames=self.raw_frames,
                processed_frames=self.processed_frames,acquisition_cpu_s=self.acquisition_cpu_s,
                processing_cpu_s=self.processing_cpu_s)
    ## @brief Check original camera-frame age against a requested TTL.
    # @param ttl Maximum permitted source/acquisition age in seconds.
    # @return The terminal/diagnostic value `False` for the reached branch. The computed or retained `not
    #   self.error and self.decode_valid and (self.raw_timing is not None) and (0 <= (time.time_ns() -
    #   color_stamp) / 1000000000.0 <= ttl) and (0 <= (time.time_ns() - depth_stamp) / 1000000000.0 <= ttl)`
    #   value. The computed or retained `not self.error and self.latest is not None and (0 <= (time.time_ns()
    #   - color_stamp) / 1000000000.0 <= ttl) and (0 <= (time.time_ns() - depth_stamp) / 1000000000.0 <=
    #   ttl)` value.
    def fresh(self,ttl):
        with self.condition:
            from .camera_timing import capture_times
            timing=self.raw_timing if self.processing_mode=='latest_raw' else (self.latest[2] if self.latest else None)
            try:color_stamp,depth_stamp=capture_times(timing)
            except ValueError:return False
            if self.processing_mode=='latest_raw':
                return (not self.error and self.decode_valid and self.raw_timing is not None
                    and 0<=(time.time_ns()-color_stamp)/1e9<=ttl
                    and 0<=(time.time_ns()-depth_stamp)/1e9<=ttl)
            return (not self.error and self.latest is not None and 0<=(time.time_ns()-color_stamp)/1e9<=ttl
                and 0<=(time.time_ns()-depth_stamp)/1e9<=ttl)
    ## @brief Read the latest acquired RGB-D frame without renewing its capture time.
    # @return Tuple of `color`, `depth`.
    # @throws ValueError when `RGBD_TIMEOUT`.
    # @throws ValueError when the explicit error branch is reached.
    # @throws ValueError when `RGBD_CLOSED`.
    def get_frame(self):
        with self.condition:
            request=0
            if self.processing_mode=='latest_raw':
                self.requested+=1;request=self.requested
            if not self.condition.wait_for(lambda:(self.completed>=request if request else self.sequence>self.consumed) or self.error or not self.running,timeout=self.frame_wait_timeout_s):raise ValueError('RGBD_TIMEOUT')
            if self.error:raise ValueError('RGBD_ACQUISITION_FAILED:'+self.error)
            if not self.running:raise ValueError('RGBD_CLOSED')
            self.consumed=self.sequence;color,depth,self.last_frame_timing=self.latest
            return color,depth
    ## @brief Stop acquisition and close the camera within configured shutdown limits.
    # @throws RuntimeError when `RGBD_ACQUISITION_STOP_TIMEOUT`.
    def close(self):
        with self.condition:self.running=False;self.condition.notify_all()
        self.thread.join(timeout=self.stop_timeout_s)
        if self.thread.is_alive():raise RuntimeError('RGBD_ACQUISITION_STOP_TIMEOUT')
        self.source.close()
        with self.condition:self.latest=None;self.last_frame_timing=None;self.raw_timing=None

## @brief Compose existing GraspNet, IK and collision mathematics behind cancellable read-only planning
#   adapters.
class Planning:
    ## @brief Load configured read-only kinematics/collision resources and optionally preload task
    #   perception.
    # @param cfg Validated mission configuration containing the limits and operation settings used here.
    #   Reads `paths`, `search`, `frames`, `compute`.
    # @param initialize_perception Whether to load task inference resources during backend construction.
    # @param progress Optional planning-stage diagnostic sink, not motion-admission evidence.
    # @param startup_checks Staged startup evidence populated during resource preload.
    # @param camera_lifecycle Dedicated lifecycle worker owning camera start/stop calls.
    # @throws ValueError when `YOLO_WORKER_TIMEOUT_INVALID`.
    # @throws ValueError when `scan limits/attempts disagree`.
    def __init__(self, cfg, initialize_perception=True, progress=None, startup_checks=None, *, camera_lifecycle=None):
        report=progress or (lambda stage:None)
        report('geometry_imports')
        self.cfg=cfg;self.compute_metrics={};self._closed=False
        self.box_plane=None
        self.camera_lifecycle=camera_lifecycle
        self.startup_checks=startup_checks if startup_checks is not None else dict(geometry=False,yolo=False,graspnet=False,camera=False)
        if cfg.get('task_mode')=='christmas':self.startup_checks['task_mode']='christmas'
        self.camera_mode='unverified';self.camera=None;self.camera_error=''
        self.frames=FrameChain(cfg)
        sys.path.insert(0,cfg['paths']['grasp_root'])
        __import__('os').environ['GRASPNET_ROOT']=cfg['paths']['graspnet_root']
        # Load CPU grasp containers/geometry before readiness; Torch stays in the worker.
        from utils import grasp_geometry
        from rars01_graspnet.real_grasp_selection import _select_executable_grasp
        from rars01_graspnet.config import load_config
        from rars01_graspnet.kinematics import RarsKinematics
        from rars01_graspnet.gripper_geometry import RarsGripperGeometry
        from rars01_graspnet.real_grasp_ik import IkChecker
        self.grasp=load_config(cfg['paths']['grasp_config'])
        timeout=self.grasp['yolo']['worker_timeout_s']
        if type(timeout) not in (int,float) or not np.isfinite(timeout) or timeout<=0:
            raise ValueError('YOLO_WORKER_TIMEOUT_INVALID')
        self.fk=RarsKinematics(cfg['paths']['arm_urdf'],'base_link','End_link')
        gcfg=self.grasp['robot']['gripper']['rars01']
        geometry_fields=('linkage_radius_m','connecting_rod_length_m','carriage_width_m','jaw_center_End_link_m','jaw_depth_m','jaw_height_m','R_grasp_End_link')
        self.geometry=RarsGripperGeometry(**{k:gcfg[k] for k in geometry_fields},maximum_width_m=self.grasp['robot']['rars01']['max_grasp_width_m'],motor_angle_limit_rad=abs(gcfg['angle_open']))
        self.angles=np.asarray(search_angles(cfg['search']))
        if len(self.angles)!=cfg['search']['max_attempts']:raise ValueError('scan limits/attempts disagree')
        self.joints=np.zeros(6)
        ## @brief Expose configuration-only kinematics to the existing driver without opening its hardware
        #   transport.
        class ConfigOnlyArm:
            groups={'arm':SimpleNamespace(num_joints=6)}
            ## @brief Load the configured kinematic description for FK/IK without enabling motors.
            # @param inner Configuration-only arm adapter instance bound as the method receiver.
            # @return The result produced by `pinocchio.buildModelFromUrdf` after the preceding
            #   validation/projection steps.
            def load_kinematic_model(inner):
                import pinocchio
                return pinocchio.buildModelFromUrdf(cfg['paths']['arm_urdf'])
            ## @brief Return the adapter state in the schema expected by existing planning mathematics.
            # @param inner Configuration-only arm adapter instance bound as the method receiver.
            # @param request_feedback Whether the compatibility interface requests feedback; offline
            #   adapters retain their measured/configured state.
            # @return Tuple of `self.joints.copy()`, `np.zeros(6)`.
            def get_state(inner,request_feedback=False):return self.joints.copy(),np.zeros(6)
        ikcfg=self.grasp['grasp_pipeline']['grasp']
        cart=ikcfg['cartesian_ik']
        report('ik_solver_prepare')
        self.ik=IkChecker(ConfigOnlyArm(),ikcfg['ik_retry_count'],cart['ik_position_tolerance_m'],np.deg2rad(cart['ik_orientation_tolerance_deg']),
                          bounded_fallback=ikcfg.get('ik_bounded_fallback_enabled',False))
        report('ik_solver_ready '+str(self.ik.solver_preparation))
        nav=__import__('yaml').safe_load(Path(cfg['paths']['navigation']).read_text())
        self.feedback_ttl=self.grasp['robot']['motion']['motion_feedback']['max_feedback_age_s']
        self.nav_ttl=nav['bridge'].get('tf_timeout_s',nav['bridge']['sensor_timeout_s'])
        self.eye=EyeInHand(cfg['paths']['hand_eye'],self.fk,cfg['frames']['vehicle_to_mount'],self.feedback_ttl,fixed_joint(cfg['paths']['arm_description'],'arm_mount_to_base_link'),self.frames,compensation=self.grasp.get('calibration',{}).get('hand_eye_compensation_m',{}))
        self.eye.odom_max_age_ns=int(self.nav_ttl*1e9)
        report('collision_geometry')
        if initialize_perception and cfg['compute'].get('collision_process',False):
            from .collision_process import CollisionProcess,CollisionSupervisor
            parameters={key:gcfg[key] for key in geometry_fields}
            parameters.update(maximum_width_m=self.grasp['robot']['rars01']['max_grasp_width_m'],
                              motor_angle_limit_rad=abs(gcfg['angle_open']))
            self.collision=CollisionProcess(CollisionSupervisor(cfg),cfg,parameters)
        else:self.collision=Collision(cfg,self.geometry)
        self.startup_checks['geometry']=True
        report(f'collision_geometry_ready cache_hits={self.collision.cache_hits} cache_misses={self.collision.cache_misses}')
        self.last_detection=None;self.scan_joints=None;self.last_frame_mono_ns=0
        if not initialize_perception:return
        try:
            self._preload_perception(report)
        except Exception:
            self.close()
            raise

    ## @brief Load task inference resources and record staged startup readiness.
    # @param report Optional callable receiving actual initialization-stage names for diagnostic progress.
    # @return No value; reports initialization progress and prepares the configured
    #   model/kinematics/collision components.
    # @throws ValueError when `YOLO_MODEL_MISSING_NO_AUTODOWNLOAD`.
    def _preload_perception(self,report):
        cfg=self.cfg
        from utils.yolo_utils import resolve_yolo_model_path
        from utils.yolo_worker import YoloWorker
        import cv2
        cv2.setNumThreads(cfg['compute']['cpu_threads'])
        from utils.graspnet_worker import GraspNetWorker
        if not resolve_yolo_model_path(self.grasp['yolo']['model_name'],Path(cfg['paths']['grasp_root'])).is_file():
            raise ValueError('YOLO_MODEL_MISSING_NO_AUTODOWNLOAD')
        report('yolo_worker_load_and_warmup')
        self.yolo_worker=YoloWorker(self.grasp,cfg['paths']['grasp_root'],
            [cfg['object_class'],*cfg['object_class_aliases']],
            cfg['compute']['cpu_threads'],cfg['startup']['model_timeout_s'])
        self.startup_checks['yolo']=True
        self.worker=None
        if cfg.get('task_mode')!='christmas':
            checkpoint=Path(cfg['paths']['grasp_root'])/self.grasp['graspnet']['checkpoint']
            report('graspnet_worker_start')
            self.worker=GraspNetWorker(checkpoint,300,cfg['startup']['model_timeout_s'])
            report('graspnet_warmup')
            self.worker.warmup(self.grasp['graspnet']['num_point'],cfg['startup']['model_timeout_s'])
            self.startup_checks['graspnet']=True
        report('camera_probe')
        self.resume_camera()
        self.startup_checks['camera']=True
        self.pause_camera()
        report('camera_standby')
        self.last_detection=None;self.scan_joints=None;self.last_frame_mono_ns=0

    ## @brief Serialize camera resume through the dedicated lifecycle owner.
    # @return The selected success/available result or the explicit fallback from the conditional branch.
    def resume_camera(self):
        lifecycle=getattr(self,'camera_lifecycle',None)
        return lifecycle.call(self._resume_camera) if lifecycle is not None else self._resume_camera()

    ## @brief Create or resume camera acquisition and verify the configured probe frames.
    # @throws ValueError when `PERCEPTION_CLOSED`.
    # @throws ValueError when the explicit error branch is reached.
    # @throws ValueError when `CAMERA_PROBE_INVALID_FRAME`.
    def _resume_camera(self):
        if getattr(self,'_closed',False):raise ValueError('PERCEPTION_CLOSED')
        if self.camera_mode=='active':return
        from .camera_process import CameraProcess
        self.camera_mode='starting';self.camera_start_ns=time.monotonic_ns();self.camera_error=''
        try:
            self.camera=CameraProcess(self.grasp,self.cfg['startup']['camera_probe_timeout_s'],
                self.cfg['startup']['camera_stop_timeout_s'],
                self.grasp['camera']['processing_mode'],frame_wait_timeout_s=self.cfg['startup']['camera_frame_wait_timeout_s'],ipc_poll_s=self.cfg['startup']['camera_ipc_poll_s'])
            deadline=self.camera_start_ns/1e9+self.cfg['startup']['camera_probe_timeout_s']
            count=0;last=0
            timestamp_error=''
            while count<self.cfg['startup']['camera_probe_frames']:
                if time.monotonic()>deadline:raise ValueError(timestamp_error or 'CAMERA_PROBE_TIMEOUT')
                try:color,depth=self.camera.get_frame()
                except ValueError as error:
                    if str(error)=='RGBD_TIMEOUT':continue
                    raise
                timing=self.camera.last_frame_timing
                from .camera_timing import capture_times
                try:stamp,depth_stamp=capture_times(timing)
                except ValueError as error:
                    timestamp_error=str(error);continue
                timestamp_error=''
                wall=time.time_ns()
                if (stamp<=last or any(not 0<=(wall-s)/1e9<=self.cfg['execution']['camera_max_age_s'] for s in (stamp,depth_stamp))
                        or abs(stamp-depth_stamp)>1e9/self.grasp['camera']['fps']):continue
                if (color.ndim!=3 or color.shape[2]!=3 or depth.shape!=color.shape[:2]
                        or not np.isfinite(color).all() or not np.isfinite(depth).all()
                        or not np.isfinite(self.camera.K).all() or self.camera.K.shape!=(3,3)
                        or self.camera.K[0,0]<=0 or self.camera.K[1,1]<=0):
                    raise ValueError('CAMERA_PROBE_INVALID_FRAME')
                last=stamp;count+=1
            self.camera_mode='active'
            self.startup_checks['camera']=True
        except Exception as error:
            self.startup_checks['camera']=False
            self.camera_error=str(error);self.camera_mode='failed'
            if self.camera is not None:self.camera.close()
            raise

    ## @brief Serialize camera pause through the dedicated lifecycle owner.
    # @return The selected success/available result or the explicit fallback from the conditional branch.
    def pause_camera(self):
        lifecycle=getattr(self,'camera_lifecycle',None)
        return lifecycle.call(self._pause_camera) if lifecycle is not None else self._pause_camera()

    ## @brief Stop acquisition and release the active camera while retaining planning geometry.
    def _pause_camera(self):
        camera=self.camera
        # Publish intentional standby before close() blocks/sets CAMERA_CLOSED.
        # The worker remains busy until close returns; no new job can start.
        self.camera_mode='standby';self.camera=None;self.last_detection=None
        try:
            if camera is not None:camera.close()
        except Exception as error:
            self.camera_error=str(error);self.camera_mode='failed'
            raise

    ## @brief Release task inference workers while keeping the geometry needed by controlled-stop HOME.
    def stop_task_perception(self):
        # Called off the ROS executor; this affects only our inference child/camera.
        if getattr(self,'worker',None) is not None:self.worker.close(force=True)
        if getattr(self,'cfg',{}).get('task_mode')!='christmas' and getattr(self,'yolo_worker',None) is not None:self.yolo_worker.close(force=True)
        self.pause_camera()
        self.geometry_only_controlled_stop=True

    ## @brief Describe loaded planning resources and current camera readiness.
    # @return New dictionary with `ready`, `reason` fields. The result produced by
    #   `self.camera.diagnostics` after the preceding validation/projection steps.
    def readiness(self):
        collision=getattr(self,'collision',None)
        if (not getattr(self,'_closed',False) and hasattr(collision,'is_alive')
                and not collision.is_alive()):
            return dict(ready=False,reason='COLLISION_PROCESS_EXITED')
        if getattr(self,'geometry_only_controlled_stop',False):
            ready=not getattr(self,'_closed',False) and self.startup_checks.get('geometry') is True and (self.camera_mode=='standby' or (self.cfg.get('task_mode')=='christmas' and self.camera_mode in ('starting','active')))
            return dict(ready=ready,reason='READY' if ready else 'CONTROLLED_STOP_GEOMETRY_NOT_READY')
        reason=('PERCEPTION_CLOSED' if getattr(self,'_closed',False) else
                'PERCEPTION_STARTUP_INCOMPLETE' if not startup_verified(self.startup_checks) else
                'GRASPNET_WORKER_EXITED' if self.cfg.get('task_mode')!='christmas' and not self.worker.is_alive() else
                'YOLO_WORKER_EXITED' if not self.yolo_worker.is_alive() else '')
        if reason:return dict(ready=False,reason=reason)
        if self.camera_mode=='standby':return dict(ready=True,reason='READY')
        if self.camera_mode=='starting':
            ready=(time.monotonic_ns()-self.camera_start_ns)/1e9<=self.cfg['startup']['camera_probe_timeout_s']
            return dict(ready=ready,reason='READY' if ready else 'CAMERA_START_TIMEOUT')
        if self.camera_mode!='active' or self.camera is None:return dict(ready=False,reason='CAMERA_NOT_ACTIVE')
        ttl=self.cfg['execution']['camera_max_age_s']
        if hasattr(self.camera,'diagnostics'):
            return self.camera.diagnostics(ttl)
        ready=self.camera.fresh(ttl)
        return dict(ready=ready,reason='READY' if ready else 'CAMERA_NOT_READY')

    ## @brief Check camera/acquisition readiness without commanding hardware motion.
    # @return The computed or retained `self.readiness()['ready']` value.
    def sensors_ready(self):
        return self.readiness()['ready']

    ## @brief Select a supported RGB-D observation within bounded frame-admission attempts.
    # @param context Callable accepting (capture host-monotonic ns, SDK global/system ns), or (None,None)
    #   for current measured scene admission; original evidence timestamps are retained.
    # @return Admitted RGB-D tuple (color, depth, measured scene), after at most the configured
    #   camera-admission retry count.
    def frame(self, context):
        # A delayed/discarded exposure does not invalidate the next real frame.
        # Each attempt must independently satisfy the original camera/scene TTL;
        # the surrounding operation deadline still bounds the whole request.
        attempts=self.cfg['execution']['camera_admission_attempts']
        for attempt in range(attempts):
            self.collision.check_deadline()
            try:
                count=self.cfg['execution']['camera_admission_candidates']
                if count==1:return self._frame_once(context)
                frames=[]
                for _ in range(count):
                    self.collision.check_deadline()
                    frame=self._capture_frame()
                    frames.append((frame[2],frame))
                self.compute_metrics['camera_candidate_frames']=self.compute_metrics.get('camera_candidate_frames',0)+len(frames)
                return select_camera_frame(frames,
                    lambda frame:self._admit_frame(frame,lambda cap,ros:context(cap,ros,wait=False)),
                    self.collision.check_deadline,self.cfg['execution']['camera_max_age_s'],self.cfg['execution']['tick_s'])
            except ValueError as error:
                if str(error) not in ('RGBD_STALE_OR_REPEATED','RGBD_SCENE_UNMATCHABLE',
                        'CAMERA_CAPTURE_TIMESTAMP_UNAVAILABLE','RGBD_CLOCK_SAMPLE_UNCERTAIN'):raise
                metrics=self.compute_metrics
                metrics['camera_admission_discarded']=metrics.get('camera_admission_discarded',0)+1
                if attempt+1==attempts:raise

    ## @brief Try one camera-frame acquisition and measured-context admission.
    # @param context Callable accepting (capture host-monotonic ns, SDK global/system ns), or (None,None)
    #   for current measured scene admission; original evidence timestamps are retained.
    # @return One freshly acquired RGB-D tuple with its measured context admitted against the original
    #   exposure timestamps.
    def _frame_once(self, context):
        return self._admit_frame(self._capture_frame(),context)

    ## @brief Read a camera observation with its original SDK timing.
    # @return Tuple (color image, depth image, mapped capture host-monotonic ns, original SDK global/system
    #   ns, copied SDK timing metadata) for one admitted original frame.
    # @throws ValueError when `RGBD_TIMESTAMPS_MISSING`.
    # @throws ValueError when `RGBD_PAIR_SKEW`.
    # @throws ValueError when `RGBD_CLOCK_SAMPLE_UNCERTAIN`.
    # @throws ValueError when `RGBD_STALE_OR_REPEATED`.
    def _capture_frame(self):
        started=time.monotonic()
        try:color,depth=self.camera.get_frame()
        finally:
            metrics=getattr(self,'compute_metrics',{})
            metrics['frame_capture_wait_s']=metrics.get('frame_capture_wait_s',0.)+time.monotonic()-started
        timing=getattr(self.camera,'last_frame_timing',None)
        if color is None or depth is None or timing is None:raise ValueError('RGBD_TIMESTAMPS_MISSING')
        from .camera_timing import capture_times
        stamp,depth_stamp=capture_times(timing)
        # Both timestamps must identify the same paired frame. The tolerance is
        # one configured camera period, not an invented fresh stamp after CUDA.
        if abs(stamp-depth_stamp)>1e9/self.grasp['camera']['fps']:raise ValueError('RGBD_PAIR_SKEW')
        mono_before=time.monotonic_ns();wall=time.time_ns();mono_after=time.monotonic_ns()
        span=mono_after-mono_before
        if not 0<=span<=round(self.cfg['frames']['max_state_skew_s']*1e9):
            raise ValueError('RGBD_CLOCK_SAMPLE_UNCERTAIN')
        mono=(mono_before+mono_after)//2
        metrics=getattr(self,'compute_metrics',{})
        metrics['camera_timing']=dict(capture_source='sdk_global',color_global_ns=stamp,
            depth_global_ns=depth_stamp,color_system_ns=timing.get('color_system_ns'),
            depth_system_ns=timing.get('depth_system_ns'),color_device_us=timing.get('color_device_us'),
            depth_device_us=timing.get('depth_device_us'),application_wall_ns=wall,application_mono_ns=mono,
            host_clock_pair_span_ns=span,host_clock_offset_ns=wall-mono,
            capture_to_application_s=(wall-stamp)/1e9,
            capture_to_sdk_receive_s=None if not timing.get('color_system_ns') else (timing['color_system_ns']-stamp)/1e9)
        device=timing.get('color_device_us');previous=getattr(self,'_camera_clock_sample',None)
        sample=(id(self.camera),device,stamp)
        if previous and previous[0]==sample[0] and type(device) is int and type(previous[1]) is int:
            metrics['camera_timing']['mapping_offset_change_ns']=(stamp-previous[2])-1000*(device-previous[1])
        self._camera_clock_sample=sample
        capture_mono=mono-(wall-stamp)
        if (capture_mono<=self.last_frame_mono_ns
                or any(not 0<=(wall-s)/1e9<=self.cfg['execution']['camera_max_age_s'] for s in (stamp,depth_stamp))):
            raise ValueError('RGBD_STALE_OR_REPEATED')
        self.last_frame_mono_ns=capture_mono
        return color,depth,capture_mono,stamp,dict(timing)

    ## @brief Validate RGB-D freshness and measured transform/feedback support for an exposure.
    # @param frame Camera/transport frame carrying the original acquisition metadata.
    # @param context Callable accepting (capture host-monotonic ns, SDK global/system ns), or (None,None)
    #   for current measured scene admission; original evidence timestamps are retained.
    # @return Tuple (color, depth, admitted measured scene mapping) with original capture clocks,
    #   eye-in-hand transforms and actual frame age in seconds.
    def _admit_frame(self,frame,context):
        color,depth,capture_mono,stamp,timing=frame
        started=time.monotonic()
        try:sample=context(capture_mono,stamp)
        finally:
            metrics=getattr(self,'compute_metrics',{})
            metrics['frame_scene_wait_s']=metrics.get('frame_scene_wait_s',0.)+time.monotonic()-started
        arm_camera,odom_arm=self.eye.chain(capture_mono,sample['feedback_ns'],sample['q'],
            sample['odom_mono_ns'],sample['odom_vehicle'])
        self.joints=np.asarray(sample['q'])
        return color,depth,dict(sample,frame_timing=timing,arm_camera=arm_camera,odom_arm=odom_arm,capture_mono_ns=capture_mono,capture_ros_ns=stamp,frame_age_s=(time.monotonic_ns()-capture_mono)/1e9)

    ## @brief Collect the configured number of admitted target observations.
    # @param context Callable accepting (capture host-monotonic ns, SDK global/system ns), or (None,None)
    #   for current measured scene admission; original evidence timestamps are retained.
    # @param count Requested number of observations, attempts or samples.
    # @param required Optional minimum required observation count.
    # @return Confirmed detection tuple retained as last_detection, or None when capture age, masks or
    #   required spatial confirmations fail within the bounded attempt.
    def detect(self, context, count, required=None):
        from itertools import combinations
        strict=required is None
        required=count if strict else required
        selected=[];centers=[];valid_frames=[]
        metrics=getattr(self,'compute_metrics',{});self.compute_metrics=metrics
        observations=[];metrics['detection_observations']=observations
        metrics.update(detection_required=required,detection_budget=count,detection_confirmed=False)
        for index in range(count):
            self.collision.check_deadline()
            frame_started=time.monotonic()
            color,depth,sample=self.frame(context)
            frame_wait_s=time.monotonic()-frame_started
            started=time.monotonic()
            deadline=started+self.grasp['yolo']['worker_timeout_s']
            if self.cfg['search']['timeout_s'] is not None:
                deadline=min(deadline,started+self.cfg['search']['timeout_s'])
            if self.collision.work_deadline_ns is not None:
                deadline=min(deadline,self.collision.work_deadline_ns/1e9)
            response=self.yolo_worker.detect(color,sample['capture_mono_ns'],deadline,
                                             self.collision.check_deadline)
            detections=response['detections']
            metrics['yolo_worker_timing']={k:response[k] for k in ('id','capture_ns','started_ns','completed_ns')}
            self.collision.check_deadline()
            metrics['yolo_calls']=metrics.get('yolo_calls',0)+1
            metrics['yolo_elapsed_s']=metrics.get('yolo_elapsed_s',0.)+time.monotonic()-started
            record=dict(frame=index+1,detections=[dict(class_name=d.class_name,confidence=float(d.conf),bbox_xyxy=list(d.bbox_xyxy) if hasattr(d,'bbox_xyxy') else None) for d in detections])
            record.update(yolo_s=time.monotonic()-started,frame_wait_s=frame_wait_s)
            observations.append(record)
            ## @brief Queue a diagnostic image with the original capture timestamp and current confirmation;
            #   retain writer failures as metrics.
            # @param confirmed Whether the current detector evidence has satisfied the required
            #   confirmation count.
            def debug_frame(confirmed=False):
                writer=getattr(self,'detection_debug',None)
                if writer is None:return
                try:
                    request=getattr(self,'debug_request',{})
                    writer.submit(color,dict(record,operation_id=request.get('id'),operation=request.get('operation'),
                        scan_index=request.get('scan_index'),required=required,budget=count,confirmed=confirmed,
                        capture_mono_ns=sample.get('capture_mono_ns'),
                        capture_age_at_result_s=(time.monotonic_ns()-sample['capture_mono_ns'])/1e9 if sample.get('capture_mono_ns') else None))
                except Exception as error:metrics['debug_error']=str(error)
            age=(time.monotonic_ns()-sample['capture_mono_ns'])/1e9
            if not 0<=age<=self.cfg['execution']['camera_max_age_s']:
                record['reason']='RGBD_RESULT_STALE'
                debug_frame()
                if strict:return None
                continue
            candidates=[d for d in detections if d.class_name in {self.cfg['object_class'],*self.cfg['object_class_aliases']} and d.conf>=self.cfg['search']['confidence']]
            if self.cfg.get('task_mode')=='christmas':
                from .box_geometry import candidate_mask
                candidates=[d for d in candidates if candidate_mask(d.mask,depth.shape)]
            if not candidates:
                record['reason']='NO_TARGET_ABOVE_CONFIDENCE'
                debug_frame()
                if strict:return None
                continue
            if self.cfg.get('task_mode')=='christmas' and len(candidates)!=1:
                raise ValueError('BOX_AMBIGUOUS')
            d=max(candidates,key=lambda x:x.conf)
            if d.mask is None:
                record['reason']='MASK_MISSING'
                debug_frame()
                if strict:return None
                continue
            mask=d.mask.astype(bool)
            valid=mask&(depth>0)&(depth>=1000*self.grasp['graspnet']['min_depth'])&(depth<=1000*self.grasp['graspnet']['max_depth'])
            yy,xx=np.nonzero(valid)
            if not len(xx):
                record['reason']='VALID_DEPTH_MISSING'
                debug_frame()
                if strict:return None
                continue
            center=np.array([np.median(xx),np.median(yy)])
            z=float(np.median(depth[valid]))/1000
            point=z*np.linalg.solve(self.camera.K,np.r_[center,1.])
            anchor=sample['odom_arm']@sample['arm_camera']@np.r_[point,1.]
            selected.append((color,depth,d,sample,anchor[:3]));centers.append(center);valid_frames.append(index+1)
            record.update(reason='VALID_TARGET',center_px=center.tolist(),depth_m=z)
            if not strict and len(selected)>=required:
                # Two non-consecutive valid views may confirm the target. A
                # mismatched early view must not poison a later agreeing pair.
                for indices in combinations(range(len(selected)),required):
                    if all(np.linalg.norm(centers[i]-centers[j])<=self.cfg['search']['max_center_shift_px'] for i,j in combinations(indices,2)):
                        metrics.update(detection_confirmed=True,confirmation_frames=[valid_frames[i] for i in indices])
                        debug_frame(True)
                        self.last_detection=selected[indices[-1]]
                        return self.last_detection
            debug_frame(strict and len(selected)==count and max(np.linalg.norm(c-centers[0]) for c in centers)<=self.cfg['search']['max_center_shift_px'])
        if strict and len(selected)==count and max(np.linalg.norm(c-centers[0]) for c in centers)<=self.cfg['search']['max_center_shift_px']:
            metrics['detection_confirmed']=True
            self.last_detection=selected[-1]
            return self.last_detection
        metrics['detection_reason']='INSUFFICIENT_AGREEING_FRAMES'
        return None

    ## @brief Plan gripper opening from measured HOME after closed-stop confirmation.
    # @param sample Measured scene/owner sample used for geometry admission.
    # @param owner Measured arm-owner status, including feedback validity, sessions and grip evidence.
    #   Reads `get`.
    # @return New dictionary with `trajectory` fields.
    # @throws ValueError when `HOME_UNCONFIRMED`.
    # @throws ValueError when `RETRY_RELEASE_EMPTY_UNCONFIRMED`.
    def retry_home_open(self, sample, owner):
        """Open from measured HOME after confirmation at the closed stop."""
        start=np.asarray(sample['q7'],dtype=float).copy()
        if (not owner.get('arm_home_ready') or start.shape!=(7,) or not np.isfinite(start).all()
                or np.max(np.abs(start[:6]))>self.cfg['execution']['joint_reached_tolerance_rad']):
            raise ValueError('HOME_UNCONFIRMED')
        if not owner.get('gripper_command_active') or not empty_at_closed_stop(owner):
            raise ValueError('RETRY_RELEASE_EMPTY_UNCONFIRMED')
        closed=self.grasp['robot']['gripper']['rars01']['closed_position_rad']
        band=self.cfg['collision']['gripper_closed_measurement_tolerance_rad']
        start[6]=closed+closed_zero(start[6]-closed,band)
        if start[6]!=closed:raise ValueError('RETRY_RELEASE_EMPTY_UNCONFIRMED')
        opened=self.geometry.motor_angle_for_width(self.grasp['robot']['rars01']['max_grasp_width_m'])
        velocity=self.grasp['robot']['rars01']['position_velocity_limits_rad_s'][6]
        duration=max(self.grasp['robot']['ready_pose']['duration'],1.875*abs(opened-start[6])/velocity)
        points=self.samples(start,None,duration,opened)
        # Owner still holds until release admission; retain its payload contract.
        trajectory=self.checked(points,sample,True,'release')
        trajectory.update(operation='retry_home_open',retry_release_assessment='NOT_GRASPED')
        return dict(trajectory=trajectory)

    ## @brief Generate existing joint-motion samples for an explicitly selected planning operation.
    # @param start Measured initial joint configuration in radians, including the gripper coordinate.
    # @param targets Target joint configurations in radians.
    # @param duration Requested operation/sample interval in seconds.
    # @param gripper_end Optional final gripper linkage angle in radians.
    # @param search Whether this sample sequence is part of the bounded search motion.
    # @param object_motion Whether the sample sequence moves the held object.
    # @param scan_pose Whether the target is the configured scanning pose.
    # @return Time-sampled commanded joint rows in radians, checked against joint and gripper bounds.
    # @throws ValueError when `ARM_MEASUREMENT_OUTSIDE_TOLERANCE`.
    # @throws ValueError when `INVALID_MINIMUM_MOTION_DURATION`.
    def samples(self, start, targets, duration, gripper_end=None, *, search=False, object_motion=False, scan_pose=False):
        from rars01_graspnet.real_grasp_trajectory import waypoint_motion_samples
        # Measured overshoot is valid geometry, but commanded points must stay
        # inside the unchanged owner's URDF/closed-gripper bounds.
        start=np.asarray(start,dtype=float).copy()
        if getattr(self,'_command_joint_bounds',None) is None:
            import xml.etree.ElementTree as ET
            root=ET.parse(self.cfg['paths']['arm_urdf']).getroot()
            limits=[root.find("joint[@name='joint%d']/limit"%j) for j in range(1,7)]
            self._command_joint_bounds=np.array([[float(v.get('lower')),float(v.get('upper'))] for v in limits])
        bounds=self._command_joint_bounds
        clipped=np.clip(start[:6],bounds[:,0],bounds[:,1])
        if np.any(np.abs(clipped-start[:6])>self.cfg['collision']['arm_joint_measurement_tolerance_rad']+1e-9):
            raise ValueError('ARM_MEASUREMENT_OUTSIDE_TOLERANCE')
        start[:6]=clipped
        closed=self.grasp['robot']['gripper']['rars01']['closed_position_rad']
        if start[6]<closed and closed_zero(start[6]-closed,self.cfg['collision']['gripper_closed_measurement_tolerance_rad'])==0.:
            start[6]=closed
        velocity=np.array(self.grasp['robot']['rars01']['position_velocity_limits_rad_s'][:6],dtype=float,copy=True)
        if search:
            velocity[0]=min(velocity[0],self.cfg['search']['speed_rad_s'])
        if object_motion:
            duration=self.grasp['robot']['ready_pose']['duration']
        minimum=float(self.grasp['robot']['motion']['minimum_duration_s'])
        if not np.isfinite(minimum) or minimum<=0:
            raise ValueError('INVALID_MINIMUM_MOTION_DURATION')
        duration=max(minimum,float(duration))
        # With no arm waypoints, hold the same bounded command at every sample.
        # Reusing the raw measurement would steer back out of bounds at HOME.
        if targets is None:targets=[start[:6]]
        points,_=waypoint_motion_samples(start[:6],targets,duration,1/self.grasp['robot']['rars01']['command_rate_hz'],velocity)
        p=np.vstack([start[:6],*points]);grip=np.full(len(p),start[6])
        if gripper_end is not None:
            phase=np.linspace(0,1,len(p));blend=10*phase**3-15*phase**4+6*phase**5
            grip=start[6]+blend*(gripper_end-start[6])
        return np.column_stack((p,grip))

    ## @brief Construct collision geometry from a coherent measured scene snapshot.
    # @param sample Measured scene/owner sample used for geometry admission.
    # @return New dictionary with `legs`, `legs_ns`, `feedback_ns`, `scene_snapshot`, `base_ns`,
    #   `map_body`, `owner_session_id`, `scene_revision`, `command_rate_hz`, `velocity_limits`,
    #   `navigation_session_id`, `tf_revision` fields.
    # @throws ValueError when `BODY_CONTEXT_FRAME_MISMATCH`.
    def collision_scene(self,sample):
        # NAV vehicle is not presumed to be the mechanical Go2 base.
        map_body=self.frames.body(sample['odom_vehicle'])
        if not np.allclose(map_body,sample['body'].map_body,atol=1e-12,rtol=0):
            raise ValueError('BODY_CONTEXT_FRAME_MISMATCH')
        return dict(**({'box_plane':copy.deepcopy(self.box_plane)} if getattr(self,'box_plane',None) is not None else {}),legs=list(sample['legs']),legs_ns=sample['legs_ns'],feedback_ns=sample['feedback_ns'],
            scene_snapshot=copy.deepcopy(sample['scene_snapshot']),
            base_ns=sample['odom_mono_ns'],map_body=map_body.tolist(),owner_session_id=sample['owner_session_id'],
            scene_revision=self.cfg['collision']['scene_revision'],
            command_rate_hz=self.grasp['robot']['rars01']['command_rate_hz'],
            velocity_limits=self.grasp['robot']['rars01']['position_velocity_limits_rad_s'],
            navigation_session_id=sample['body'].navigation_session_id,tf_revision=sample['body'].tf_revision)

    ## @brief Validate all trajectory samples with the existing scene, payload and collision contracts.
    # @param points Ordered trajectory or geometry samples used by the stated checker.
    # @param sample Measured scene/owner sample used for geometry admission.
    # @param payload Whether the trajectory collision model includes the held-object payload.
    # @param kind Trajectory/effect category selecting the existing validation or rendering path.
    # @param reference_ns Original reference timestamp in nanoseconds; None selects the operation default.
    # @param gripper_reference Measured/approved gripper state against which the checked path is admitted.
    # @return The computed or retained `trajectory` value.
    # @throws ValueError when `INVALID_COLLISION_PATH`.
    # @throws CandidatePathRejected when the explicit error branch is reached.
    # @throws ValueError when the explicit error branch is reached.
    def checked(self, points, sample, payload, kind='move', *, reference_ns=None, gripper_reference=None):
        payload=bool(payload and self.cfg['collision']['payload_enabled'])
        scene=self.collision_scene(sample)
        options={} if reference_ns is None else dict(reference_ns=reference_ns)
        command_points=np.asarray(points,dtype=float)
        collision_points=command_points.copy()
        if gripper_reference is not None:
            if (command_points.ndim!=2 or command_points.shape[1]!=7 or len(command_points)<2
                    or not np.isfinite(command_points).all()):raise ValueError('INVALID_COLLISION_PATH')
            collision_points[:,6]=gripper_reference['motor_angle_rad']
        if not self.collision.check(collision_points,scene,payload,**options):
            reason=self.collision.last_reason
            if reason.startswith(('COLLISION:', 'SOLID_CONTAINMENT_COLLISION', 'ENVIRONMENT_', 'PAYLOAD_COLLISION:', 'PAYLOAD_ENVIRONMENT_COLLISION')):
                raise CandidatePathRejected(str(self.collision.last_failure))
            raise ValueError(str(self.collision.last_failure))
        trajectory=dict(kind=kind,points=command_points.tolist(),collision_checked=True,
                    payload_checked=bool(payload),collision_context=scene,scene_snapshot=copy.deepcopy(sample['scene_snapshot']))
        if gripper_reference is not None:
            trajectory.update(collision_gripper_reference=copy.deepcopy(gripper_reference),
                collision_points=collision_points.tolist(),physical_geometry_qualified=False)
        return trajectory

    ## @brief Revalidate a completed planning result against current measured context and request identity.
    # @param result Completed planning or diagnostic result to validate, project or record.
    # @param context Callable accepting (capture host-monotonic ns, SDK global/system ns), or (None,None)
    #   for current measured scene admission; original evidence timestamps are retained.
    # @param request Identified compute/service request for the current operation.
    # @throws ValueError when `WORLD_ANCHOR_EPOCH_CHANGED`.
    # @throws ValueError when `HOME_OWNER_PROVENANCE_MISSING`.
    # @throws ValueError when the explicit error branch is reached.
    # @throws ValueError when `APPROVED_WORLD_GEOMETRY_CHANGED`.
    def validate_result(self,result,context,request=None):
        if result.get('grasp_plan'):
            fresh=context(None,None)
            anchor=WorldGraspAnchor(**result['grasp_plan']['world_grasp_anchor'])
            anchor.validate(fresh['body'],time.monotonic_ns(),self.cfg['execution']['mission_timeout_s'],anchor.goal_revision,self.cfg['limits']['sensor_age_s'])
        trajectory=result.get('trajectory')
        if trajectory is None:return
        fresh=context(None,None);scene=self.collision_scene(fresh)
        old=trajectory['collision_context']
        if any(old[key]!=scene[key] for key in ('owner_session_id','scene_revision','navigation_session_id','tf_revision')):
            raise ValueError('WORLD_ANCHOR_EPOCH_CHANGED')
        start_error=np.max(np.abs(np.asarray(fresh['q'])-trajectory['points'][0][:6]))
        home_owner=None
        if trajectory.get('kind')=='home':
            if 'home_owner' not in trajectory:raise ValueError('HOME_OWNER_PROVENANCE_MISSING')
            home_owner=live_home_owner(fresh,trajectory['home_owner'],self.cfg,time.monotonic_ns())
        changed_grip=home_owner is not None and home_gripper_changed(home_owner,trajectory,self.cfg)
        if start_error>self.cfg['execution']['start_tolerance_rad']+1e-9 or changed_grip:
            # Match the owner's existing start tolerance. Ordinary sensor
            # variations do not cause an equality/replan loop.
            if request is not None and not trajectory.get('reused_approval'):
                updated_request=dict(request,owner=home_owner_snapshot(home_owner)) if home_owner is not None else request
                updated=self.execute(updated_request,context)
                self.validate_result(updated,context)
                if home_owner is not None:
                    self.compute_metrics['home_replans']=1
                result.clear();result.update(updated)
                return
            raise ValueError('HOME_START_CHANGED_REPLAN_EXHAUSTED' if home_owner is not None else 'TRAJECTORY_START_CHANGED_REPLAN_REQUIRED')
        self.collision.validated_scene(scene,trajectory['payload_checked'])
        # The attempt's collision approval uses frozen leg geometry. Ordinary
        # RL_ZERO leg feedback changes are not a reason to run geometry again.
        # A moved external scene still needs checking if that scope is enabled.
        if (trajectory.get('collision_checked') is True and (environment_checks_enabled(self.cfg['collision']) or getattr(self,'box_plane',None) is not None)
                and not np.array_equal(old['map_body'],scene['map_body'])):
            if trajectory.get('reused_approval'):raise ValueError('APPROVED_WORLD_GEOMETRY_CHANGED')
            if not self.collision.check(trajectory['points'],scene,trajectory['payload_checked']):
                raise ValueError(str(self.collision.last_failure))
        trajectory.setdefault('approval_collision_context',copy.deepcopy(old))
        trajectory.setdefault('approval_scene_snapshot',copy.deepcopy(trajectory.get('scene_snapshot')))
        trajectory['collision_context']=scene
        trajectory['scene_snapshot']=fresh['scene_snapshot']

    ## @brief Execute one compute operation and return planning data without sending actuator commands.
    # @param request Identified compute/service request for the current operation.
    # @param context Callable accepting (capture host-monotonic ns, SDK global/system ns), or (None,None)
    #   for current measured scene admission; original evidence timestamps are retained.
    # @return New dictionary with `found` fields. New dictionary with `found`, `object_anchor`, `q_search`
    #   fields. New dictionary with `trajectory`, `view_retreat_used` fields. New dictionary with
    #   `observation` fields. The result produced by `self.grasp_generations` after the preceding
    #   validation/projection steps. The result produced by `self.retry_home_open` after the preceding
    #   validation/projection steps. New dictionary with `trajectory` fields.
    # @throws ValueError when `PLANNING_SESSION_CHANGED`.
    # @throws ValueError when `SCAN_POSE_IK_FAIL`.
    # @throws ValueError when `NO_SCAN_POSE`.
    # @throws ValueError when `NO_STABLE_OBJECT`.
    # @throws ValueError when `REFINE_REQUIRES_EMPTY_SCAN_POSE`.
    def execute(self, request, context):
        from utils.transforms import mat4_to_pose6d,pose6d_to_mat4
        op=request['operation'];owner=request['owner']
        self.observation_verified={}
        if hasattr(getattr(self,'ik',None),'begin_operation'):
            self.compute_metrics['ik_calls']=[]
            self.ik.begin_operation(self.compute_metrics['ik_calls'],self.collision.check_deadline)
        self.debug_request={k:request.get(k) for k in ('id','operation','scan_index','session_id')}
        camera_started_ns=time.monotonic_ns()
        if op in ('detect','observe_grasp','grasp_plan','box_approach'):
            self.resume_camera()
            self.compute_metrics['camera_resume_elapsed_s']=(time.monotonic_ns()-camera_started_ns)/1e9
        if op=='home' and self.cfg.get('task_mode')=='christmas' and self.box_plane is not None:
            from .box_planning import refresh_home_plane
            refresh_home_plane(self,context)
        sample=context(None,None)
        if op=='home':owner=live_home_owner(sample,owner,self.cfg,time.monotonic_ns())
        payload=owner.get('gripper_command_active') is True
        planning_reference_ns=None
        if op in ('scan_pose','refine') or (op in ('scan_step','scan_return') and self.cfg['refinement']['full_view_enabled']):
            # Check acquisition freshness before IK; later geometry passes use
            # this same scene/time. validate_result still admits live data.
            planning_reference_ns=time.monotonic_ns()
            self.collision.validated_scene(self.collision_scene(sample),payload,reference_ns=planning_reference_ns)
            self.compute_metrics.update(planning_reference_ns=planning_reference_ns,
                scene_body_ns=sample['body'].mono_ns,
                scene_body_age_at_accept_s=(planning_reference_ns-sample['body'].mono_ns)/1e9)
        trace=getattr(self,'plan_trace',None)
        progress=getattr(self,'short_journal',None)
        if trace is not None:trace.begin(request,sample,reference_ns=planning_reference_ns)
        if sample['owner_session_id']!=request['owner_session_id'] or sample['body'].navigation_session_id!=request['navigation_session_id']:
            raise ValueError('PLANNING_SESSION_CHANGED')
        start=np.asarray(sample['q7'],dtype=float).copy()
        if owner.get('gripper_command_active') is True:
            start[6]=float(owner['gripper_hold_target'])
        elif op=='home':
            start[6]=float(owner['q'][6])
        legs=sample['legs'];self.joints=start[:6].copy()
        motion=self.grasp['robot']['motion'];target=None;grip=None
        if self.cfg.get('task_mode')=='christmas':
            if payload or op not in ('scan_pose','box_approach','home'):
                raise ValueError('CHRISTMAS_OPERATION_FORBIDDEN')
            if op=='scan_pose':
                self.scan_joints=np.asarray(self.cfg['christmas']['scan_joints_rad'],dtype=float)
                grip=self.geometry.motor_angle_for_width(self.grasp['robot']['rars01']['max_grasp_width_m'])
                points=self.samples(start,[self.scan_joints],self.grasp['robot']['ready_pose']['duration'],grip)
                return dict(trajectory=self.checked(points,sample,False,reference_ns=planning_reference_ns))
            if op=='box_approach':
                from .box_planning import approach
                return approach(self,request,context,sample,start)

        if op=='detect':
            detection=self.detect(context,self.cfg['search']['observations'],
                required=self.cfg['search']['confirmation_frames'])
            if detection is None:return dict(found=False)
            _,_,det,at,point=detection
            anchor=WorldObjectAnchor(np.asarray(point).tolist(),at['capture_mono_ns'],at['capture_ros_ns'],
                at['body'].navigation_session_id,at['body'].tf_revision,request['goal_revision'],request['owner_session_id'],float(det.conf))
            return dict(found=True,object_anchor=anchor.data(),q_search=list(at.get('q',sample['q'])))
        if op=='scan_pose':
            ready=self.grasp['robot']['ready_pose'];pose=[ready[k] for k in ('x','y','z','roll','pitch')]+[ready.get('yaw',0.)]
            ik_started_ns=time.monotonic_ns()
            ik=self.ik.solve(*pose,reference_joints=start[:6])
            self.compute_metrics['scan_pose_ik_elapsed_s']=(time.monotonic_ns()-ik_started_ns)/1e9
            if not ik.success:raise ValueError('SCAN_POSE_IK_FAIL')
            self.scan_joints=ik.joints.copy();self.scan_joints[0]=self.angles[0]
            target=self.scan_joints;grip=self.geometry.motor_angle_for_width(self.grasp['robot']['rars01']['max_grasp_width_m'])
        elif op in ('scan_step','scan_return'):
            if self.scan_joints is None:raise ValueError('NO_SCAN_POSE')
            target=start[:6].copy()
            if (self.cfg['refinement']['full_view_enabled']
                    and np.max(np.abs(start[1:6]-self.scan_joints[1:6]))>self.cfg['execution']['start_tolerance_rad']):
                target[1:6]=self.scan_joints[1:6] # Restore a repositioned camera before the next scan yaw.
            target[0]=self.angles[0] if op=='scan_return' else self.angles[request['scan_index']]
        elif op=='refine':
            refine_started_ns=time.monotonic_ns()
            if self.last_detection is None:raise ValueError('NO_STABLE_OBJECT')
            if self.scan_joints is None or payload:raise ValueError('REFINE_REQUIRES_EMPTY_SCAN_POSE')
            difference=np.abs(start[:6]-self.scan_joints)
            full_view=self.cfg['refinement']['full_view_enabled']
            prior=getattr(self,'refined_scan_q',None)
            prior_ok=(full_view and prior is not None and np.max(np.abs(start[:6]-prior))<=self.cfg['execution']['start_tolerance_rad'])
            if not prior_ok and np.max(difference[1:6])>self.cfg['execution']['start_tolerance_rad']:
                raise ValueError('REFINE_SCAN_POSE_CHANGED')
            anchor=np.asarray(self.last_detection[4],dtype=float)
            from .refinement import select_scan_yaw
            lower,upper=self.ik.joint_limits()
            ## @brief Project the anchored world point into the predicted camera frame for one candidate
            #   first-joint angle.
            # @param yaw Candidate first arm-joint angle in radians; other measured arm joints remain
            #   fixed.
            # @return Three anchor coordinates in the predicted camera frame, in metres.
            def camera_point(yaw):
                q=start[:6].copy();q[0]=yaw
                arm_camera,odom_arm=self.eye.chain(sample['capture_ns'],sample['feedback_ns'],q,sample['odom_mono_ns'],sample['odom_vehicle'])
                return (np.linalg.inv(odom_arm@arm_camera)@np.r_[anchor,1.])[:3]
            target=start[:6].copy()
            if full_view:
                from .refinement import frame_bounds, select_full_view
                color,depth,det,at,_=self.last_detection
                opts=self.cfg['refinement']
                view=frame_bounds(det.mask,det.bbox_xyxy,depth.shape,opts['frame_margin_fraction'])
                x0,y0,x1,y1=view['bounds_px']
                valid=np.asarray(det.mask,bool)&(depth>0)&(depth>=1000*self.grasp['graspnet']['min_depth'])&(depth<=1000*self.grasp['graspnet']['max_depth'])
                if not np.any(valid):raise ValueError('INVALID_TARGET_VIEW')
                distance=float(np.median(depth[valid]))/1000.
                rays=np.array([[x0,y0,1],[x1,y0,1],[x1,y1,1],[x0,y1,1]])
                corners=np.linalg.solve(self.camera.K,rays.T).T*distance
                pose=at['odom_arm']@at['arm_camera']
                world=corners@pose[:3,:3].T+pose[:3,3]
                ## @brief Compose the candidate arm/camera chain into an odometry-frame camera transform.
                # @param q Six candidate arm joint angles in radians for camera-chain evaluation.
                # @return Rigid 4x4 odometry-to-camera transform with translation in metres.
                def camera_pose(q):
                    arm_camera,odom_arm=self.eye.chain(sample['capture_ns'],sample['feedback_ns'],q,sample['odom_mono_ns'],sample['odom_vehicle'])
                    return odom_arm@arm_camera
                target,detail=select_full_view(start[:6],camera_pose,world,self.camera.K,depth.shape,
                    lower,upper,(min(self.angles),max(self.angles)),self.scan_joints[3],
                    opts['max_yaw_rad'],None,None,
                    opts['frame_margin_fraction'],self.collision.check_deadline)
                detail['observed_view']=view
                choices=[(target,detail)]
                if request.get('view_retreat') or not detail['after']['predicted_full_view']:
                    from .refinement import distant_view_candidates
                    # Preserve the centered camera orientation, then translate it
                    # away from the observed object using the existing End_link IK.
                    ## @brief Transform a desired odometry-frame camera pose into an arm-end IK target and
                    #   solve near the supplied reference.
                    # @param desired Desired 4x4 odometry-to-camera pose; translations are metres.
                    # @param reference Six arm reference joint angles in radians for chain evaluation and
                    #   local IK preference.
                    # @return Solved arm joint vector in radians, or None when IK does not succeed.
                    def solve_camera(desired,reference):
                        arm_camera,odom_arm=self.eye.chain(sample['capture_ns'],sample['feedback_ns'],reference,sample['odom_mono_ns'],sample['odom_vehicle'])
                        end_target=np.linalg.inv(self.eye.compensation)@np.linalg.inv(odom_arm)@desired@np.linalg.inv(self.eye.end_camera)
                        solution=self.ik.solve(*mat4_to_pose6d(end_target),reference_joints=reference)
                        return solution.joints if solution.success else None
                    choices=distant_view_candidates(target,camera_pose,solve_camera,world,self.camera.K,depth.shape,
                        lower,upper,(max(min(self.angles),start[0]-opts['max_yaw_rad']),min(max(self.angles),start[0]+opts['max_yaw_rad'])),
                        opts['max_yaw_rad'],opts['frame_margin_fraction'],self.grasp['graspnet']['max_depth'],self.collision.check_deadline)
                self.compute_metrics['refinement_path_attempts']=[]
                for target,detail in choices:
                    self.collision.check_deadline()
                    points=self.samples(start,[target],self.grasp['robot']['ready_pose']['duration'],search=True)
                    try:trajectory=self.checked(points,sample,payload,'move',reference_ns=planning_reference_ns)
                    except CandidatePathRejected as error:
                        self.compute_metrics['refinement_path_attempts'].append(dict(status='COLLISION_REJECTED',reason=str(error)))
                        continue
                    self.compute_metrics['refinement_path_attempts'].append(dict(status='APPROVED'))
                    self.compute_metrics['refinement']=detail
                    self.compute_metrics['refine_prepare_elapsed_s']=(time.monotonic_ns()-refine_started_ns)/1e9
                    self.refined_scan_q=np.asarray(target).copy()
                    trajectory['operation']=op
                    return dict(trajectory=trajectory,view_retreat_used=detail.get('mode')=='farther_camera_ik')
                raise ValueError('TARGET_VIEW_UNREACHABLE')
            else:
                target[0],detail=select_scan_yaw(start[0],camera_point,
                    max(lower[0],min(self.angles)),min(upper[0],max(self.angles)),
                    self.cfg['refinement']['max_yaw_rad'],
                    self.cfg['refinement']['horizontal_tolerance_rad'])
            self.compute_metrics['refinement']=detail
            self.compute_metrics['refine_prepare_elapsed_s']=(time.monotonic_ns()-refine_started_ns)/1e9
        elif op in ('grasp_plan','observe_grasp'):
            with planning_stage(self.compute_metrics,'detection',trace,request,progress=progress):
                detection=self.detect(context,self.cfg['refinement']['fresh_frames'])
            if detection is None:
                if op=='observe_grasp':return dict(observation=dict(found=False,graspnet_called=False))
                raise ValueError('OBJECT_LOST_AFTER_REFINEMENT')
            color,depth,d,at,anchor=detection
            if self.cfg['refinement']['full_view_enabled']:
                from .refinement import frame_bounds
                view=frame_bounds(d.mask,d.bbox_xyxy,depth.shape,self.cfg['refinement']['frame_margin_fraction'])
                self.compute_metrics['target_view']=view
                if not view['full_view']:raise ValueError('TARGET_VIEW_INCOMPLETE')
            # Published independently of profiling: detection has accepted fresh,
            # geometrically consistent RGB-D for this particular request.
            self.observation_verified=dict(
                {key:request[key] for key in ('id','operation','session_id',
                 'navigation_session_id','owner_session_id','goal_revision')},
                verified_ns=time.monotonic_ns())
            return self.grasp_generations(request,context,detection,op,trace,progress)
        elif op=='retry_home_open':
            return self.retry_home_open(sample,owner)
        elif op=='retry_open':
            from .approved_motion import release_for_retry
            trajectory=release_for_retry(request['reverse_segment'],sample,self.cfg,
                open_angle=float(request['reverse_segment']['points'][-1][6]),
                rate=self.grasp['robot']['rars01']['command_rate_hz'],velocity=self.grasp['robot']['rars01']['position_velocity_limits_rad_s'][6],owner=owner)
            return dict(trajectory=trajectory)
        elif op=='reverse_search':
            known_empty=(not owner.get('gripper_command_active') or empty_at_closed_stop(owner))
            trajectory=reverse_segment(request['reverse_segment'],sample,self.cfg,known_empty=known_empty)
            return dict(trajectory=trajectory)
        elif op in ('pregrasp','approach','retreat','close') and request.get('grasp_plan',{}).get('approved_segments'):
            plan=request['grasp_plan']
            world=WorldGraspAnchor(**plan['world_grasp_anchor'])
            world.validate(sample['body'],time.monotonic_ns(),self.cfg['execution']['mission_timeout_s'],request['goal_revision'],self.cfg['limits']['sensor_age_s'])
            trajectory=copy.deepcopy(plan['approved_segments'][op])
            old=trajectory['collision_context'];fresh=self.collision_scene(sample)
            if any(old[key]!=fresh[key] for key in ('owner_session_id','scene_revision','navigation_session_id','tf_revision')):
                raise ValueError('WORLD_ANCHOR_EPOCH_CHANGED')
            from .scene import distance
            pe,re=distance(old['map_body'],fresh['map_body'])
            if pe>self.cfg['frames']['continuity_translation_m'] or re>self.cfg['frames']['continuity_rotation_rad']:
                raise ValueError('APPROVED_BODY_DISCONTINUITY')
            # Reuse the approved six-axis path. The gripper reference describes
            # only an open-jaw approximation, never actual-opening clearance.
            if np.max(np.abs(start[:6]-np.asarray(trajectory['points'][0][:6])))>self.cfg['execution']['start_tolerance_rad']+1e-9:
                raise ValueError('TRAJECTORY_START_CHANGED_REPLAN_REQUIRED')
            if op=='retreat':
                reference=trajectory.get('collision_gripper_reference',{})
                if reference.get('model')!='open_gripper_approximation':
                    raise ValueError('RETREAT_APPROXIMATION_METADATA_MISSING')
                from .collision import measured_gripper_width
                width=measured_gripper_width(self.geometry,float(sample['q7'][6]),self.cfg['collision']['gripper_closed_measurement_tolerance_rad'])
                if width < -1e-9 or width>self.grasp['robot']['rars01']['max_grasp_width_m']+1e-9:
                    raise ValueError('RETREAT_GRIPPER_OUTSIDE_EXISTING_RANGE')
                # Retain the owner's existing hold command; no automatic release.
                grip=float(start[6])
                closed=self.grasp['robot']['gripper']['rars01']['closed_position_rad']
                if grip<closed and closed_zero(grip-closed,self.cfg['collision']['gripper_closed_measurement_tolerance_rad'])==0.:grip=closed
                self.geometry.opening_width(grip) # existing motor-angle limits
                trajectory.setdefault('collision_points',copy.deepcopy(trajectory['points']))
                for point in trajectory['points']:point[6]=grip
                trajectory['physical_geometry_qualified']=False
            elif gripper_start_error(start[6],trajectory['points'][0][6],self.cfg['collision']['gripper_closed_measurement_tolerance_rad'])>self.cfg['execution']['start_tolerance_rad']+1e-9:
                raise ValueError('TRAJECTORY_START_CHANGED_REPLAN_REQUIRED')
            trajectory['operation']=op
            trajectory['reused_approval']=True
            if trace is not None:
                trace.begin(request,sample,plan_scene=trajectory.get('approval_scene_snapshot',trajectory['scene_snapshot']))
            return dict(trajectory=trajectory)
        elif op=='home':
            target=np.zeros(6)
            if request.get('home_from_scan'):
                scan=np.asarray(request.get('grasp_plan',{}).get('scan_q',[]),dtype=float)
                if scan.shape!=(6,) or not np.isfinite(scan).all() or np.max(np.abs(start[:6]-scan))>self.cfg['execution']['start_tolerance_rad']:
                    raise ValueError('SCAN_RETURN_UNCONFIRMED')
        elif op=='close':
            # Check the entire jaw sweep; contact changes command mode only in
            # the serial owner, where a bounded closing command finishes without object verification.
            closed=self.grasp['robot']['gripper']['rars01']['closed_position_rad']
            sweep=self.samples(start,[start[:6]],motion['grasp_duration_s'],closed)
            trajectory=self.checked(sweep,sample,payload,'close')
            # Keep initial positions for owner admission; its MIT close law is
            # the existing driver law, not position control through the object.
            trajectory['points']=[start.tolist(),start.tolist()]
            return dict(trajectory=trajectory)
        else:
            raise ValueError('APPROVED_SEGMENTS_REQUIRED')
        preparation_started_ns=time.monotonic_ns()
        points=self.samples(start,[target],self.grasp['robot']['ready_pose']['duration'],grip,search=op in ('scan_step','scan_return','refine'),scan_pose=op=='scan_pose')
        if (op=='home' and request.get('home_from_scan')
                and (not self.cfg['refinement']['full_view_enabled']
                     or (self.scan_joints is not None and np.max(np.abs(start[1:6]-self.scan_joints[1:6]))<=self.cfg['execution']['start_tolerance_rad']))):
            return dict(trajectory=dict(kind='home',operation='home',points=points.tolist(),
                collision_checked=False,collision_policy='scan_to_home_unchecked',
                home_owner=home_owner_snapshot(owner),
                payload_checked=bool(payload and self.cfg['collision']['payload_enabled']),
                collision_context=self.collision_scene(sample),scene_snapshot=copy.deepcopy(sample['scene_snapshot'])))
        if (op in ('refine','scan_step','scan_return') and self.cfg['refinement']['full_view_enabled']
                and np.max(np.abs(points[:,1:6]-points[0,1:6]))>1e-6):
            # New vertical motion/restoration is outside the yaw-only preset.
            try:
                trajectory=self.checked(points,sample,payload,'move',reference_ns=planning_reference_ns)
            except CandidatePathRejected:
                if op=='refine':raise ValueError('REFINE_PATH_REJECTED') from None
                raise
            trajectory['operation']=op
            return dict(trajectory=trajectory)
        if op in ('scan_pose','scan_step','scan_return','refine'):
            # Operator-approved preset search policy, NOT collision approval.
            # Freshness, epochs, start tolerance and owner limits still apply.
            self.compute_metrics.update(collision_policy='preset_search_unchecked',
                trajectory_build_elapsed_s=(time.monotonic_ns()-preparation_started_ns)/1e9)
            trajectory=dict(kind='move',points=points.tolist(),collision_checked=False,
                collision_policy='preset_search_unchecked',operation=op,
                payload_checked=bool(payload and self.cfg['collision']['payload_enabled']),
                collision_context=self.collision_scene(sample),scene_snapshot=copy.deepcopy(sample['scene_snapshot']))
            if op in ('scan_step','scan_return','refine'):trajectory['preset_operation']=op
            return dict(trajectory=trajectory)
        trajectory=self.checked(points,sample,payload,'home' if op=='home' else 'move',
            **({} if planning_reference_ns is None else dict(reference_ns=planning_reference_ns)))
        if op=='home':trajectory['home_owner']=home_owner_snapshot(owner)
        return dict(trajectory=trajectory)

    ## @brief Try bounded grasp generations on one immutable RGB-D observation.
    # @param request Identified compute/service request for the current operation.
    # @param context Callable accepting (capture host-monotonic ns, SDK global/system ns), or (None,None)
    #   for current measured scene admission; original evidence timestamps are retained.
    # @param detection Measured target detection and RGB-D support for the current observation.
    # @param op Current operation-specific planning arguments.
    # @param trace Bounded diagnostic trace sink associated with this exact planning request.
    # @param progress Optional planning-stage diagnostic sink, not motion-admission evidence.
    # @return The result produced by `run_generations` after the preceding validation/projection steps.
    def grasp_generations(self,request,context,detection,op,trace,progress):
        from .grasp_generations import run_generations,GenerationBudgetExceeded
        from .scene import distance
        opts=self.cfg['compute']
        count=opts['grasp_generation_count'] if op=='grasp_plan' else 1
        budget=opts.get('grasp_generation_budget_s')
        baseline=copy.deepcopy(context(None,None));tested=[];tested_geometry=[]
        records=self.compute_metrics['grasp_generations']=[]
        ## @brief Reject changed ownership/localization epochs, moved arm joints or discontinuous body
        #   geometry before grasp generation.
        # @throws ValueError when `WORLD_ANCHOR_EPOCH_CHANGED`.
        # @throws ValueError when `GRASP_GENERATION_ARM_MOVED`.
        # @throws ValueError when `APPROVED_BODY_DISCONTINUITY`.
        def validate_scene():
            fresh=context(None,None)
            if (fresh['owner_session_id']!=baseline['owner_session_id']
                    or fresh['body'].navigation_session_id!=detection[3]['body'].navigation_session_id
                    or fresh['body'].tf_revision!=detection[3]['body'].tf_revision):
                raise ValueError('WORLD_ANCHOR_EPOCH_CHANGED')
            if np.max(np.abs(np.asarray(fresh['q'])-baseline['q']))>self.cfg['execution']['start_tolerance_rad']:
                raise ValueError('GRASP_GENERATION_ARM_MOVED')
            pe,re=distance(baseline['body'].map_body,fresh['body'].map_body)
            if pe>self.cfg['frames']['continuity_translation_m'] or re>self.cfg['frames']['continuity_rotation_rad']:
                raise ValueError('APPROVED_BODY_DISCONTINUITY')
            self.collision.validated_scene(self.collision_scene(fresh),False,reference_ns=time.monotonic_ns())
        original_cancel=getattr(self.collision,'cancel_check',None)
        ## @brief Run one grasp generation with the remaining shared budget and the fixed measured
        #   observation.
        # @param remaining Zero-argument cancellation/deadline checkpoint returning the shared remaining
        #   generation budget in seconds.
        # @return The result produced by `self._grasp_generation` after the preceding validation/projection
        #   steps.
        def attempt(remaining):
            ## @brief Run the original cancellation checkpoint and shared generation deadline before more
            #   candidate work.
            def check_budget():
                if original_cancel is not None:original_cancel()
                # remaining calls the original deadline checker below, not this hook.
                remaining()
            self.collision.cancel_check=check_budget
            for key in ('candidate_validation','generation_novel_candidates','grasp_filter_counts'):
                self.compute_metrics.pop(key,None)
            try:
                return self._grasp_generation(request,context,detection,op,trace,progress,tested,tested_geometry,remaining)
            finally:
                self.collision.cancel_check=original_cancel
                records[-1].update(filter_counts=copy.deepcopy(self.compute_metrics.get('grasp_filter_counts',{})),
                    candidate_validation=copy.deepcopy(self.compute_metrics.get('candidate_validation',{})),
                    novel_candidates=self.compute_metrics.get('generation_novel_candidates'))
        ## @brief Combine caller cancellation with the current request deadline and candidate failure state.
        def cancel():
            # Avoid recursion through the temporary budget hook.
            hook=getattr(self.collision,'cancel_check',None)
            self.collision.cancel_check=original_cancel
            try:self.collision.check_deadline()
            finally:self.collision.cancel_check=hook
        return run_generations(attempt,validate_scene,cancel,count,budget,records)

    ## @brief Generate, bind, solve and collision-check grasp candidates under one shared budget.
    # @param request Identified compute/service request for the current operation.
    # @param context Callable accepting (capture host-monotonic ns, SDK global/system ns), or (None,None)
    #   for current measured scene admission; original evidence timestamps are retained.
    # @param detection Measured target detection and RGB-D support for the current observation.
    # @param op Current operation-specific planning arguments.
    # @param trace Bounded diagnostic trace sink associated with this exact planning request.
    # @param progress Optional planning-stage diagnostic sink, not motion-admission evidence.
    # @param tested Candidate identities already exhausted on this immutable observation.
    # @param tested_geometry Geometry signatures already checked for this observation.
    # @param remaining Zero-argument cancellation/deadline checkpoint returning the shared remaining
    #   generation budget in seconds.
    # @return Observation-only grasp-count evidence for observe_grasp, or the fully checked anchored
    #   grasp-plan mapping; unusable candidates or invalid admission raise errors.
    # @throws ValueError when `NO_TARGET_BOUND_GRASPS`.
    # @throws ValueError when `PLANNING_SESSION_CHANGED`.
    # @throws ValueError when `WORLD_ANCHOR_EPOCH_CHANGED`.
    # @throws ValueError when the explicit error branch is reached.
    # @throws ValueError when `CANDIDATE_GEOMETRY_REJECTED`.
    def _grasp_generation(self,request,context,detection,op,trace,progress,tested,tested_geometry,remaining):
        from utils.transforms import mat4_to_pose6d,pose6d_to_mat4
        color,depth,d,at,anchor=detection
        motion=self.grasp['robot']['motion']
        opts=self.grasp['graspnet'];robot=self.grasp['robot']['rars01']
        with planning_stage(self.compute_metrics,'graspnet',trace,request,progress=progress):
            result=self.worker.infer(color,depth,self.camera.K,target_mask=d.mask,mask_source=getattr(d,'mask_source','unknown'),target_roi=opts.get('target_roi'),num_point=opts['num_point'],min_depth=opts['min_depth'],max_depth=opts['max_depth'],collision_thresh=opts['collision_thresh'],voxel_size=self.cfg['compute']['grasp_worker_voxel_size_m'],bbox_xyxy=d.bbox_xyxy,target_margin_px=opts['target_margin_px'],target_expand_ratio=opts['target_expand_ratio'],max_grasp_width_m=robot['max_grasp_width_m'],max_grasp_depth_m=robot['max_grasp_depth_m'],minimum_grasp_depth_m=opts.get('minimum_grasp_depth_m',0.),cloud_collision=opts.get('cloud_collision'),timeout_s=min(opts['worker_timeout_s'],remaining()),include_diagnostics=(self.cfg['compute']['grasp_full_diagnostics'] or self.cfg['compute']['grasp_debug_enabled']))
        self.compute_metrics['grasp_filter_counts']=dict(result.get('filter_counts',{}))
        self.compute_metrics['graspnet_target_roi']=result.get('filter_parameters',{}).get('target_roi',{})
        from .target_binding import filter_target_binding
        result['depth_grasps']=np.asarray(result['grasps']).copy()
        with planning_stage(self.compute_metrics,'target_binding',trace,request,progress=progress):
            result['grasps'],binding=filter_target_binding(result['grasps'],depth,self.camera.K,d.mask,
                self.cfg['target_binding'],mask_source=getattr(d,'mask_source','unknown'),
                min_depth=opts['min_depth'],max_depth=opts['max_depth'],cancel_check=self.collision.check_deadline)
        binding.update(target_class=d.class_name,target_confidence=float(d.conf))
        result['target_mask']=np.asarray(d.mask,dtype=bool)
        result['target_binding']=binding
        result.setdefault('filter_counts',{})['after_target_binding']=len(result['grasps'])
        result.setdefault('filter_parameters',{})['target_binding']=self.cfg['target_binding']
        self.compute_metrics['target_binding']=binding
        debug=getattr(self,'grasp_debug',None)
        if debug is not None:
            debug.submit(color,depth,self.camera.K,result,dict(request_id=request['id'],
                capture_mono_ns=at['capture_mono_ns'],min_depth=opts['min_depth'],max_depth=opts['max_depth'],
                camera_to_arm=at['arm_camera'].tolist(),display_frame='base_link_at_capture'))
            self.compute_metrics['grasp_debug']=dict(path=str(debug.path),error=debug.error,dropped=debug.dropped)
        self.collision.check_deadline()
        self.compute_metrics['graspnet_worker_elapsed_s']=result.get('elapsed_s')
        filter_counts=dict(result.get('filter_counts',result.get('counts',{})))
        self.compute_metrics['grasp_filter_counts']=filter_counts
        self.compute_metrics['grasp_filter_parameters']=dict(result.get('filter_parameters',{}))
        if trace is not None:
            trace.grasps(request,result['grasps'],filter_counts,result.get('filter_parameters',{}))
        if op=='observe_grasp':
            return dict(observation=dict(found=True,confidence=float(d.conf),graspnet_called=True,grasp_count=len(result['grasps']),capture_mono_ns=at['capture_mono_ns'],capture_ros_ns=at['capture_ros_ns'],frame_age_s=at['frame_age_s'],scene_snapshot=at['scene_snapshot']))
        if binding['enabled'] and binding['input_count'] and not len(result['grasps']):
            raise ValueError('NO_TARGET_BOUND_GRASPS')
        # Inference may take seconds; rebase the RGB-D anchored transform at
        # fresh odom/feedback rather than asking for stale 'latest' TF.
        current=copy.deepcopy(context(None,None))
        planning_reference_ns=time.monotonic_ns()
        self.collision.validated_scene(self.collision_scene(current),False,reference_ns=planning_reference_ns)
        if trace is not None:trace.begin(request,current,reference_ns=planning_reference_ns)
        if current['owner_session_id']!=request['owner_session_id']:
            raise ValueError('PLANNING_SESSION_CHANGED')
        if current['body'].tf_revision!=at['body'].tf_revision or current['body'].navigation_session_id!=at['body'].navigation_session_id:
            raise ValueError('WORLD_ANCHOR_EPOCH_CHANGED')
        start=np.asarray(current['q7'],dtype=float);self.joints=start[:6].copy()
        _,odom_now=self.eye.chain(current['capture_ns'],current['feedback_ns'],current['q'],current['odom_mono_ns'],current['odom_vehicle'])
        cam_to_arm=np.linalg.inv(odom_now)@at['odom_arm']@at['arm_camera']
        from utils import grasp_geometry
        from graspnetAPI import GraspGroup
        from rars01_graspnet.real_grasp_selection import _select_executable_grasp
        if op != 'observe_grasp':
            from .grasp_generations import unseen_grasps
            signature=np.r_[start[:6],current['legs'],cam_to_arm.ravel()]
            if tested_geometry and not np.allclose(signature,tested_geometry[0],atol=1e-6,rtol=0):
                tested.clear() # A changed leg pose/rebase may make a previous rejection feasible.
            tested_geometry[:]=[signature.copy()]
            ranked=grasp_geometry.nms_grasp_group(GraspGroup(result['grasps']))
            ranked.sort_by_score()
            fresh=unseen_grasps(ranked.grasp_group_array,tested)
            fresh=fresh[:g_limit] if (g_limit:=self.grasp['grasp_pipeline']['grasp']['ik_candidate_limit']) else fresh
            result['grasps']=fresh
            tested.extend(fresh.tolist())
            self.compute_metrics['generation_novel_candidates']=len(fresh)
        geometry=self.geometry
        ## @brief Expose gripper geometry required by IK candidate checks without an actuator interface.
        class GeometryOnly:
            ## @brief Return the grasp-to-end transform calculated from the requested physical jaw opening.
            # @param inner Configuration-only arm adapter instance bound as the method receiver.
            # @param width Requested physical jaw opening in metres.
            # @return Rigid 4x4 grasp-to-end transform determined by the jaw opening.
            def grasp_tcp_transform(inner,width):return geometry.solve_opening(width).T_grasp_End_link
            ## @brief Measure the lowest jaw geometry height for the proposed grasp pose and opening.
            # @param inner Configuration-only arm adapter instance bound as the method receiver.
            # @param pose Position/orientation representation in the coordinate frame required by the
            #   surrounding geometry API.
            # @param width Requested physical jaw opening in metres.
            # @return Computed numeric value in the units of the corresponding input fields.
            def minimum_jaw_height(inner,pose,width):
                points=geometry.jaw_collision_points(width)
                return float((pose6d_to_mat4(*pose)@np.column_stack((points,np.ones(len(points)))).T)[2].min())
        g=self.grasp['grasp_pipeline']['grasp']
        from rars01_graspnet.grasp_ranking import target_shape
        shape=target_shape(depth,self.camera.K,d.mask,g['candidate_selection'],
            mask_source=getattr(d,'mask_source','unknown'),min_depth=opts['min_depth'],max_depth=opts['max_depth']) if g['candidate_selection'].get('weight_shape',0)>0 else dict(active=False,confidence=0.,reason='DISABLED')
        self.compute_metrics['target_shape']=shape
        from rars01_graspnet.target_center import target_center
        center=target_center(depth,self.camera.K,d.mask,cam_to_arm,g['candidate_selection'],
            mask_source=getattr(d,'mask_source','unknown'),min_depth=opts['min_depth'],max_depth=opts['max_depth']) if g['candidate_selection'].get('weight_center',0)>0 else dict(active=False,reason='DISABLED',frame='base_link')
        self.compute_metrics['target_center']=center
        rejected_paths=[];approved_candidates={};blocked_paths=[]
        reference_gripper=dict(model='open_gripper_approximation',opening_width_m=robot['max_grasp_width_m'],
            motor_angle_rad=float(self.geometry.motor_angle_for_width(robot['max_grasp_width_m'])))
        ## @brief Check a candidate against one frozen measured scene and retain the collision profile for
        #   the planning stage.
        # @param points Ordered trajectory or geometry samples used by the stated checker.
        # @param has_payload Whether the candidate segment carries the held-object payload.
        # @param kind Trajectory/effect category selecting the existing validation or rendering path.
        # @param open_reference Whether to use the approved open-gripper reference for this candidate.
        # @return The result produced by `self.checked` after the preceding validation/projection steps.
        def check_candidate_path(points,has_payload,kind='move',open_reference=False):
            # Freeze one coherent measured scene for the whole attempt.
            # validate_result separately checks live admission after planning.
            options=dict(reference_ns=planning_reference_ns)
            if open_reference:options['gripper_reference']=reference_gripper
            with planning_stage(self.compute_metrics,'collision_'+name,trace,request,progress=progress,
                                candidate_cost=float(candidate_cost),input_points=len(points)) as stage:
                try:
                    return self.checked(points,current,has_payload,kind,**options)
                finally:
                    stage['collision_profile']=copy.deepcopy(getattr(self.collision,'last_stats',{}))
        name='';candidate_cost=0.
        ## @brief Validate the supplied evidence against this component stated invariants.
        # @param candidate One proposed grasp or motion candidate; it is not an execution approval.
        # @param pregrasp_waypoints Optional candidate joint waypoints leading to the pregrasp pose.
        # @param return_waypoints Optional candidate joint waypoints for checked recovery/HOME return.
        # @param reverse Whether to validate/use the checked reverse direction.
        # @param local_only Whether admission is restricted to the local candidate validation path.
        # @return Boolean predicate result for the acceptance/matching conditions stated above.
        def validate(candidate, pregrasp_waypoints=None, return_waypoints=None, *, reverse=False, local_only=False):
            nonlocal name,candidate_cost
            candidate_cost=candidate.cost
            try:
                approved={}
                phases=[('pregrasp',[candidate.pregrasp_joints] if pregrasp_waypoints is None else pregrasp_waypoints,motion['pregrasp_duration_s'],False),
                        ('approach',candidate.approach_joint_waypoints,motion['grasp_duration_s'],False),
                        ('retreat',candidate.retreat_joint_waypoints,motion['retreat_duration_s'],True)]
                for name,waypoints,duration,has_payload in phases:
                    if local_only and name=='pregrasp':continue
                    begin=start.copy() if name=='pregrasp' else np.r_[candidate.pregrasp_joints if name=='approach' else candidate.grasp_joints,start[6]]
                    approved[name]=check_candidate_path(self.samples(begin,waypoints,duration,object_motion=True),has_payload,open_reference=name in ('approach','retreat'))
                    approved[name]['operation']=name
                name='close'
                closure_start=np.r_[candidate.grasp_joints,start[6]]
                closed=self.grasp['robot']['gripper']['rars01']['closed_position_rad']
                approved['close']=check_candidate_path(self.samples(closure_start,[candidate.grasp_joints],motion['grasp_duration_s'],closed),False,'close')
                approved['close']['points']=[closure_start.tolist(),closure_start.tolist()]
                if local_only:return True
                name='return_scan'
                if reverse:
                    # The first target connects withdrawal to the saved pregrasp.
                    # Include the measured scan endpoint, not only path[1:].
                    outbound=[start[:6],*(pregrasp_waypoints if pregrasp_waypoints is not None else [candidate.pregrasp_joints])]
                    return_waypoints=list(reversed(outbound))
                    if np.array_equal(candidate.retreat_joints,return_waypoints[0]):
                        return_waypoints=return_waypoints[1:]
                scan_return=check_candidate_path(self.samples(np.r_[candidate.retreat_joints,start[6]],
                    [start[:6]] if return_waypoints is None else return_waypoints,motion['retreat_duration_s']),True,open_reference=True)
                if pregrasp_waypoints is not None:
                    approved['pregrasp']['planner']='rrt_connect' if len(pregrasp_waypoints)>1 else 'checked_path'
                    approved['pregrasp']['waypoints']=[start[:6].tolist(),*[np.asarray(q).tolist() for q in pregrasp_waypoints]]
                if reverse or return_waypoints is not None:
                    approved['retreat']['return_planner']='checked_reverse' if reverse else 'rrt_connect'
                    approved['retreat']['return_waypoints']=[np.asarray(q).tolist() for q in return_waypoints]
                # One approved retreat command: withdraw, then return to the
                # measured scan pose. Completion confirms the final scan pose.
                approved['retreat']['points']+=scan_return['points'][1:]
                approved['retreat']['collision_points']+=scan_return['collision_points'][1:]
                approved['retreat']['returns_to_scan']=True
                approved['retreat']['scan_q']=start[:6].tolist()
                approved_candidates[id(candidate)]=approved
                return True
            except CandidatePathRejected as error:
                if not local_only and pregrasp_waypoints is None and return_waypoints is None and name in ('pregrasp','return_scan'):
                    blocked_paths.append((candidate,name))
                rejected_paths.append(str(error))
                self.compute_metrics.setdefault('collision_rejections',[]).append(dict(stage=name,detail=str(error)))
                return False
        rejections=[]
        self.compute_metrics['grasp_rejections']=rejections
        self.compute_metrics['ik_transform_audit']=dict(camera_to_current_arm=cam_to_arm.tolist(), current_odom_arm=odom_now.tolist(), capture_odom_arm=at['odom_arm'].tolist(), capture_arm_camera=at['arm_camera'].tolist(), tcp_frame='End_link', units='m_rad')
        self.compute_metrics['candidate_validation']={}
        audit={'target_center':center} if trace is not None or debug is not None else None
        if audit is not None:self.compute_metrics['grasp_candidate_audit']=audit
        ## @brief Publish the explicitly selected joint/gripper target through the existing adapter
        #   interface.
        # @param status Published native/owner status whose source age remains independently checked.
        def publish_arm(status):
            if debug is None:return
            try:
                from .arm_debug import planning_snapshot
                debug.arm.submit(planning_snapshot(request,self.cfg['paths']['arm_urdf'],
                    start,cam_to_arm,audit or {},self.compute_metrics.get('ik_calls',[]),status))
            except Exception as error:
                self.compute_metrics['arm_debug_error']=str(error)
        publish_arm('CALCULATING')
        candidate=None
        selection_status='INTERRUPTED_OR_ERROR'
        try:
            with planning_stage(self.compute_metrics,'selection_including_collision',trace,request,progress=progress):
                candidate=_select_executable_grasp(self.ik,GeometryOnly(),GraspGroup(result['grasps']),cam_to_arm,g['pregrasp_offset_m'],g.get('retreat_offset_m',g['pregrasp_offset_m']),g['insertion_depth_m'],robot['max_grasp_depth_m'],g['min_base_z_m'],g['min_jaw_z_m'],'rars01',True,False,np.array([g['position_compensation_base_m'][axis] for axis in 'xyz']),g['ik_candidate_limit'],g['cartesian_ik'],g['candidate_selection'],max_grasp_width_m=robot['max_grasp_width_m'],target_shape_camera=shape,target_center_base=center,ranking_robot=self.grasp['robot'],retreat_speed_scale=1.,path_validator=validate,rejection_diagnostics=rejections,local_height_filters_enabled=self.cfg['local_height_filters_enabled'],cancel_check=self.collision.check_deadline,selection_metrics=self.compute_metrics['candidate_validation'],candidate_diagnostics=audit,verbose=not self.cfg['execution']['short_journal_enabled'])
            # Exhaust the normal cost-ordered candidates before any tree search.
            rrt_cfg=self.cfg['compute']['rrt_connect']
            if candidate is None and rrt_cfg.get('enabled',False) and blocked_paths:
                from .rrt_connect import fallback_complete
                with planning_stage(self.compute_metrics,'rrt_connect_fallback',trace,request,progress=progress):
                    candidate=fallback_complete(self,start,current,planning_reference_ns,
                        blocked_paths,validate,rrt_cfg,self.compute_metrics.setdefault('rrt_connect',[]),reference_gripper)
                if candidate is not None:
                    self.compute_metrics['candidate_validation'].update(
                        selected_cost=float(candidate.cost),selected_via='rrt_connect')
                    if audit is not None:
                        audit['selected']=next((item['candidate'] for item in audit['orientations']
                            if np.allclose(item['grasp_End_link_pose6d'],candidate.grasp6d,atol=1e-9,rtol=0)),None)
            selection_status='SELECTED_COLLISION_CHECKED' if candidate is not None else 'NO_EXECUTABLE_CANDIDATE'
        finally:
            publish_arm(selection_status)
            filter_counts.update(self.compute_metrics['candidate_validation'])
            filter_counts.update({key:audit[key] for key in ('input_count','after_nms',
                'candidate_limit','after_candidate_limit','ik_feasible','rejected_depth',
                'rejected_base_height','rejected_jaw_height','rejected_ik','selected') if audit is not None and key in audit})
        if candidate is None:
            if rejected_paths:raise ValueError('NO_COLLISION_FREE_CANDIDATE: '+rejected_paths[-1])
            if any(item['reason'] in ('DEPTH_LIMIT','BASE_HEIGHT_LIMIT','JAW_HEIGHT_LIMIT') for item in rejections):
                raise ValueError('CANDIDATE_GEOMETRY_REJECTED')
            if any(item['reason']=='NO_CANDIDATES' for item in rejections):raise ValueError('NO_CANDIDATES')
            raise ValueError('IK_FAIL')
        poses_map={name:(odom_now@pose6d_to_mat4(*pose)).tolist() for name,pose in [('pregrasp',candidate.pregrasp6d),('grasp',candidate.grasp6d),('retreat',candidate.retreat6d)]}
        world=WorldGraspAnchor(poses_map['grasp'],at['capture_mono_ns'],at['capture_ros_ns'],
            at['body'].navigation_session_id,at['body'].tf_revision,request['goal_revision'],float(d.conf))
        # Preserve world poses computed in the candidate frame; refresh only
        # the scene used for final freshness/epoch validation after selection.
        final_scene=context(None,None)
        world.validate(final_scene['body'],time.monotonic_ns(),self.cfg['execution']['mission_timeout_s'],request['goal_revision'],self.cfg['limits']['sensor_age_s'])
        object_anchor=WorldObjectAnchor(np.asarray(anchor).tolist(),at['capture_mono_ns'],at['capture_ros_ns'],
            at['body'].navigation_session_id,at['body'].tf_revision,request['goal_revision'],request['owner_session_id'],float(d.conf))
        return dict(object_anchor=object_anchor.data(),grasp_plan=dict(approved_segments=approved_candidates[id(candidate)],planning_scene_snapshot=copy.deepcopy(current['scene_snapshot']),scan_q=start[:6].tolist(),pregrasp=candidate.pregrasp_joints.tolist(),approach=[q.tolist() for q in candidate.approach_joint_waypoints],retreat=[q.tolist() for q in candidate.retreat_joint_waypoints],cost=candidate.cost,object_map=anchor.tolist(),camera_to_arm=cam_to_arm.tolist(),poses_map=poses_map,world_grasp_anchor=world.data(),pose_kind='End_link_TCP'))

    ## @brief Release planning, inference, collision and camera resources.
    # @throws RuntimeError when the explicit error branch is reached.
    def close(self):
        if getattr(self,'_closed',False):return
        self._closed=True
        if getattr(self,'detection_debug',None) is not None:self.detection_debug.close()
        if getattr(self,'grasp_debug',None) is not None:self.grasp_debug.close()
        errors=[]
        try:
            self.pause_camera()
        except Exception as error:errors.append(str(error))
        finally:
            self.camera=None;self.camera_mode='closed'
        try:
            if getattr(self,'yolo_worker',None) is not None:self.yolo_worker.close(force=True)
        except Exception as error:errors.append(str(error))
        try:
            if getattr(self,'worker',None) is not None:self.worker.close(force=True)
        except Exception as error:errors.append(str(error))
        finally:
            self.worker=None;self.yolo_worker=None;self.last_detection=None
        try:
            collision=getattr(self,'collision',None)
            if hasattr(collision,'close'):collision.close()
        except Exception as error:errors.append(str(error))
        import gc
        gc.collect()
        torch=sys.modules.get('torch')
        if torch is not None and torch.cuda.is_initialized():torch.cuda.empty_cache()
        if errors:raise RuntimeError('PERCEPTION_CLOSE_FAILED:'+ ';'.join(errors))
