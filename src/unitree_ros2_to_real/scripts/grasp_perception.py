#!/usr/bin/env python3
## @file grasp_perception.py
# @brief Perception/planning process, with a bounded work queue and no serial SDK.
"""Perception/planning process, with a bounded work queue and no serial SDK.

Model inference runs in child processes; ROS health remains in this process.
"""
import json
import os
from pathlib import Path
from mission.leg_plan_trace import LegPlanTrace
from mission.compute_cancel import ComputeCancellation
from mission.camera_intent import camera_requested
from mission.stop_home import geometry_home_ready,home_result_fits
import queue
import threading
import time
import yaml
import rclpy
from mission.ros_node import MissionNode as Node
from mission.callback_watchdog import CallbackWatchdog
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from unitree_go.msg import LowState
from mission.config import apply_operator_trial,load,blockers
from mission.collision import measured_gripper_width
from mission.planning_metrics import ik_summary
from mission.health_contract import source_ttl,CONTROLLED_HOME_PHASES
from mission.scene import SceneBuffer
from mission.status_codec import decode_status
from mission.subscription_batch import take_batch, dispatch_pending
from mission.native_leg_input import NativeLegInput
from mission.scene_wait import camera_context, transient_scene_error
from mission.arm_fast_state import to_mapping_batch
from mission.leg_state_reader import LegStateReader
from mission.ros_scene import ROSBodySource, report_scene
from mission.startup import MARKER,verified
from mission.short_journal import make_short_journal
from mission.publisher_cache import EndpointCache
from mission.compute_scheduling import thread_counters,thread_elapsed

## @brief Own bounded perception/planning work and ROS status transport without owning motor output.
class Perception(Node):
    shutdown_budget_s=12. # Includes bounded model/camera worker teardown before DDS.
    ## @brief Create planning queues, producer-identity caches and timestamped scene adapters.
    # @details Uses existing ROS endpoints `/rars01/mission/perception_health`, `/rars01/mission/computed`,
    #   `/rars01/mission/compute_receipt`, `/rars01/joint_states`, `/state_estimation`,
    #   `/go2/scene/leg_samples`, `/lowstate`, `/go2/navigation/status`, `/rars01/mission/compute`,
    #   `/go2/locomotion_status`, `/go2/mission/status`.
    # @throws ValueError when `invalid test_mode`.
    # @throws ValueError when `ARM_STATE_TRANSPORT`.
    def __init__(self):
        super().__init__('rars01_grasp_perception')
        self.last_leg_tick=None
        self.leg_reader=LegStateReader()
        self.cfg=load(self.declare_parameter('mission_config_path','').value,self.declare_parameter('workspace','').value)
        mode=self.declare_parameter('test_mode','').value
        if mode not in ('','full','ready_observe'):raise ValueError('invalid test_mode')
        if mode:self.cfg['test_mode']=mode
        apply_operator_trial(self.cfg,self.declare_parameter('operator_trial',False).value)
        self.body_source=ROSBodySource(self,self.cfg);self.scene_buffer=SceneBuffer(self.cfg)
        self.leg_plan_trace=(LegPlanTrace(Path(os.environ.get('SIM2REAL_RUNTIME_DIR',str(Path(self.get_parameter('workspace').value)/'.local/state')))/'leg_plan_trace')
                             if self.cfg['execution']['diagnostic_recording_enabled'] else None)
        self.short_journal=make_short_journal(self.cfg,self.get_parameter('workspace').value,'perception',time.monotonic_ns())
        self.trace_owner={};self.home_owner=None
        self.arm_state_transport=self.declare_parameter('arm_state_transport','yaml').value
        if self.arm_state_transport not in ('yaml','typed'):raise ValueError('ARM_STATE_TRANSPORT')
        self.owner_topic='/rars01/commissioning/fast_state' if self.arm_state_transport=='typed' else '/rars01/commissioning/state'
        leg_topic='/go2/scene/leg_samples' if self.cfg['frames']['leg_state_transport']=='native_batch' else '/lowstate'
        self.publisher_cache=EndpointCache((self.owner_topic,leg_topic,'/go2/navigation/status',
            '/go2/locomotion_status','/go2/mission/status','/rars01/mission/compute','/state_estimation'),
            self.cfg['execution']['publisher_check_max_age_s'])
        self.body_source.owner_cache=self.publisher_cache
        self.odom_owner_gid=None
        self.navigation_session='';self.scene_error='';self.last_navigation_stamp=0
        self.controlled_stop=False;self.r3_output_stopped=False;self.r3_state='';self.vision_reloading=False;self.r3_phase='';self.last_r3_stamp=0;self.vision_cancel_complete=False;self.cancel_thread=None
        physical=self.declare_parameter('physical',False).value
        self.reason='READ_ONLY';self.backend=None;self.busy=False;self.started=0.;self.last_compute={}
        self.camera_wanted=False;self.camera_intent_stamp=0
        self.health_sequence=0;self.health_stage='startup';self.health_stage_ns=time.monotonic_ns()
        self.health_stage_times={}
        self.traceback_watchdog=None
        if self.short_journal is not None:
            self.traceback_watchdog=CallbackWatchdog(
                self.short_journal.path.with_suffix('.stacks.log'),source_ttl(self.cfg,'perception'))
            if self.traceback_watchdog.error:
                self.get_logger().warning('CALLBACK_TRACE_UNAVAILABLE:'+self.traceback_watchdog.error)
        self.startup_checks=dict(geometry=False,yolo=False,graspnet=False,camera=False)
        self.lock=threading.Lock();self.last_request=0;self.request_session=''
        self.compute_cancel=ComputeCancellation()
        self.jobs=queue.Queue(maxsize=1);self.completed=queue.Queue(maxsize=1)
        self.stop_event=threading.Event();self.worker_thread=None
        self.health=self.create_publisher(String,'/rars01/mission/perception_health',1)
        self.results=self.create_publisher(String,'/rars01/mission/computed',1)
        self.receipts=self.create_publisher(String,'/rars01/mission/compute_receipt',10)
        self.result_guard=self.create_guard_condition(self.publish_completed)
        self.joints=self.create_publisher(JointState,'/rars01/joint_states',1)
        owner_type=String
        if self.arm_state_transport=='typed':
            from rars01_state_interfaces.msg import ArmFastState
            owner_type=ArmFastState
        self.owner_subscription=self.create_subscription(owner_type,self.owner_topic,self.owner,self.cfg['frames']['arm_history_depth'])
        self.odometry_subscription=self.create_subscription(Odometry,'/state_estimation',self.odom,
            QoSProfile(depth=self.cfg['frames']['scene_receive_depth'],reliability=ReliabilityPolicy.BEST_EFFORT))
        self.native_leg_input=None
        if self.cfg['frames']['leg_state_transport']=='native_batch':
            from go2_scene_interfaces.msg import SceneLegBatch
            self.native_leg_input=NativeLegInput(self.scene_buffer,self.cfg)
            self.native_leg_subscription=self.create_subscription(SceneLegBatch,'/go2/scene/leg_samples',self.leg_batch,32)
        else:
            self.lowstate_subscription=self.create_subscription(LowState,'/lowstate',self.lowstate,qos_profile_sensor_data,raw=True)
        self.nav_subscription=self.create_subscription(String,'/go2/navigation/status',self.nav_status,1)
        self.request_subscription=self.create_subscription(String,'/rars01/mission/compute',self.request,1)
        self.r3_subscription=self.create_subscription(String,'/go2/locomotion_status',self.r3_status,1)
        self.mission_status_subscription=self.create_subscription(String,'/go2/mission/status',self.mission_status,1)
        self.prioritized_graph_refresh=(self.cfg['execution']['publisher_check_period_s'],self.refresh_publisher_cache)
        self.prioritized_tick_period_s=self.cfg['execution']['tick_s']
        if physical and self.cfg['physical_enabled'] and not blockers(self.cfg):
            self.reason='INITIALIZING'
            self.worker_thread=threading.Thread(target=self.work,daemon=True,name='mission-planning')
            self.worker_thread.start()
        elif physical:self.reason='PHYSICAL_NOT_READY:'+','.join(blockers(self.cfg))

    ## @brief Observe locomotion authority for perception admission without changing control state.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative. Reads
    #   `data`.
    def r3_status(self,msg):
        if not self.publisher_cache.unique('/go2/locomotion_status',time.monotonic_ns()):return
        try:
            data=decode_status(msg.data);stamp=data['observed_ns'];now=time.monotonic_ns()
            if type(stamp) is not int or stamp<=self.last_r3_stamp or not 0<=(now-stamp)/1e9<=self.cfg['execution']['heartbeat_ttl_s']:return
            self.last_r3_stamp=stamp;self.r3_phase=data.get('phase','');self.r3_state=data.get('state','')
            self.r3_output_stopped=(data.get('output_enabled') is False and data.get('output_stop_confirmed') is True and not data.get('fault_latched',True))
            if data.get('state') not in ('CONTROLLED_STOP','EMERGENCY_FAULT') or self.controlled_stop:return
            self.controlled_stop=True
            self.cancel_thread=threading.Thread(target=self.cancel_task_perception,daemon=True,name='mission-inference-cancel')
            self.cancel_thread.start()
        except (ValueError,KeyError,TypeError):return

    ## @brief Cancel task inference and retain the geometry needed for controlled HOME planning.
    def cancel_task_perception(self):
        backend=self.backend
        if backend is None:return # Startup worker checks the latch before release.
        try:
            if self.busy:backend.collision.cancel_reason='CONTROLLED_STOP'
            backend.stop_task_perception()
            self.vision_cancel_complete=True
        except Exception as error:
            self.get_logger().error('VISION_STOP_FAILED:'+str(error))

    ## @brief Request task-model reload after the controlled-stop phase ends.
    # @throws RuntimeError when `PRELOAD_CHECKS_INCOMPLETE`.
    def resume_task_perception(self):
        # Only the planning worker calls this after confirmed output stop.
        # Re-preload models for a later operator session; no actuator command.
        if (not getattr(self,'controlled_stop',False) or self.r3_state!='SYSTEM_HOLD'
                or not self.vision_cancel_complete or self.busy or not self.r3_output_stopped
                or not 0<=(time.monotonic_ns()-self.last_r3_stamp)/1e9<=self.cfg['execution']['heartbeat_ttl_s']
                or not self.publisher_cache.unique('/go2/locomotion_status',time.monotonic_ns())):return
        self.vision_reloading=True
        try:
            self.backend.geometry_only_controlled_stop=False
            for key in ('yolo','graspnet','camera'):self.backend.startup_checks[key]=False
            self.backend._preload_perception(lambda stage:self.get_logger().info('Re-preload:'+stage))
            if self.stop_event.is_set() or self.r3_state!='SYSTEM_HOLD':
                self.cancel_task_perception();return
            if not verified(self.backend.startup_checks):raise RuntimeError('PRELOAD_CHECKS_INCOMPLETE')
            self.request_session='';self.last_request=0
            self.vision_cancel_complete=False;self.controlled_stop=False
        finally:self.vision_reloading=False

    ## @brief Admit measured owner feedback into the planning scene with its original receipt time.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative.
    def owner(self,msg):
        if not self.publisher_cache.unique(self.owner_topic,time.monotonic_ns()):
            with self.lock:self.home_owner=None
            return
        try:
            batch=take_batch(getattr(self,'owner_subscription',None),msg,self.cfg['frames']['arm_history_depth'])
            values=(to_mapping_batch(batch) if getattr(self,'arm_state_transport','yaml')=='typed'
                    else [decode_status(m.data) for m in batch])
            d=values[-1]
            from mission.home_gripper import snapshot
            with self.lock:
                old=getattr(self,'home_owner',None)
                stamp=d.get('observed_ns');now=time.monotonic_ns()
                if type(stamp) is not int or not 0<=now-stamp<=round(self.cfg['execution']['heartbeat_ttl_s']*1e9):
                    self.home_owner=None
                elif old is None or d.get('owner_session_id')!=old['owner_session_id'] or stamp>old['observed_ns']:
                    self.home_owner=snapshot(d)
            self.trace_owner={k:d.get(k) for k in ('mission_id','mission_state','owner_session_id')}
            if not d['feedback_ready']:return
            with self.lock:
                for historical in values:
                    if historical.get('feedback_ready') and historical.get('owner_session_id')==d['owner_session_id']:
                        self.scene_buffer.arm(historical['q'],historical['frame_received_ns'],historical['owner_session_id'])
            if self.backend:
                q=d['q'];joint=JointState();joint.name=['joint'+str(i) for i in range(1,7)]+['gripper_left_joint','gripper_right_joint']
                width=measured_gripper_width(self.backend.geometry,q[6],self.cfg['collision']['gripper_closed_measurement_tolerance_rad']);joint.position=q[:6]+[width/2,width/2]
                age=(time.monotonic_ns()-d['frame_received_ns'])/1e9
                joint.header.stamp=Time(nanoseconds=max(0,self.get_clock().now().nanoseconds-int(age*1e9))).to_msg()
                self.joints.publish(joint)
        except (KeyError,ValueError,TypeError,yaml.YAMLError):
            with self.lock:self.home_owner=None
            return

    ## @brief Queue measured body poses for same-time transform pairing.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative.
    def odom(self,msg):
        self.body_source.push_batch(self.odometry_subscription,msg)

    ## @brief Track NAV readiness and localization-session identity for scene admission.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative. Reads
    #   `data`.
    def nav_status(self,msg):
        if not self.publisher_cache.unique('/go2/navigation/status',time.monotonic_ns()):return
        try:
            data=json.loads(msg.data)
            stamp=data['observed_ns']
            if (type(stamp) is int and stamp>getattr(self,'last_navigation_stamp',0)
                    and 0<=(time.monotonic_ns()-stamp)/1e9<=source_ttl(self.cfg,'nav')):
                self.navigation_session=data['session_id']
                self.last_navigation_stamp=stamp
        except (ValueError,KeyError,TypeError):return

    ## @brief Consume a bounded batch of typed leg measurements for coherent planning geometry.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative.
    def leg_batch(self,msg):
        if not self.publisher_cache.unique('/go2/scene/leg_samples',time.monotonic_ns()):return
        latest=None
        for batch in take_batch(self.native_leg_subscription,msg,32):
            try:
                with self.lock:self.native_leg_input.apply(batch,time.monotonic_ns())
            except (ValueError,TypeError):continue

    ## @brief Project the measured leg state required by collision geometry.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative.
    def lowstate(self,msg):
        if not self.publisher_cache.unique('/lowstate',time.monotonic_ns()):return
        try:tick,q=self.leg_reader.read(msg)
        except (ValueError,TypeError,RuntimeError):self.scene_error='INVALID_LEG_SNAPSHOT';return
        if self.last_leg_tick is not None and not 0<(tick-self.last_leg_tick)%2**32<2**31:return
        self.last_leg_tick=tick
        with self.lock:
            try:self.scene_buffer.leg(q,time.monotonic_ns())
            except ValueError:self.scene_error='INVALID_LEG_SNAPSHOT'

    ## @brief Refresh authoritative producer identities before admitting planning inputs.
    def refresh_publisher_cache(self):
        ## @brief Bind the owner snapshot to the refreshed unique publisher endpoint identity.
        # @param started Original host-monotonic operation start time in seconds.
        # @param values Observed numeric/status values used by this diagnostic or geometry calculation.
        def bind_owner(started,values):
            endpoints=values.get('/state_estimation',())
            if len(endpoints)!=1:return
            gid=bytes(endpoints[0].endpoint_gid)
            with self.lock:
                if not 0<=time.monotonic_ns()-started<=self.publisher_cache.max_age_ns:return
                if (self.odom_owner_gid is not None and self.odom_owner_gid!=gid
                        and self.body_source.provider.last is not None):
                    self.body_source.provider.fault='BODY_TF_EPOCH_CHANGED'
                self.odom_owner_gid=gid
        # DDS queries run outside the scene lock. Revoke an old epoch BEFORE
        # publishing the fresh graph row, so a worker cannot combine them.
        self.publisher_cache.refresh(self.get_publishers_info_by_topic,before_publish=bind_owner)

    ## @brief Select measured planning context at the requested camera exposure time.
    # @param capture_ns Fixed camera exposure timestamp in ROS nanoseconds; waiting must not move this
    #   timestamp.
    # @param ros_ns ROS clock time in nanoseconds, distinct from host-monotonic receipt time.
    # @param wait Whether measured-context selection may wait within the existing bounded exposure-age
    #   contract.
    # @return New dictionary with `capture_ns`, `capture_ros_ns`, `feedback_ns`, `q`, `q7`, `legs`,
    #   `legs_ns`, `owner_session_id`, `odom_mono_ns`, `odom_vehicle`, `body`, `scene_snapshot`, `home_owner`
    #   fields.
    def sample_context(self,capture_ns,ros_ns,*,wait=True):
        owner_snapshot=None
        ## @brief Read the requested source through the configured adapter without inventing a new
        #   measurement timestamp.
        # @return The result produced by `self.scene_buffer.snapshot` after the preceding
        #   validation/projection steps.
        # @throws ValueError when the explicit error branch is reached.
        def read():
            nonlocal owner_snapshot
            # Waiting for a delayed exposure remains cancellable on every poll.
            backend=getattr(self,'backend',None)
            if backend is not None:backend.collision.check_deadline()
            try:
                with self.lock:
                    owner_snapshot=getattr(self,'home_owner',None)
                    if self.body_source.provider.fault:raise ValueError(self.body_source.provider.fault)
                    graph_reason=self.publisher_cache.reason(time.monotonic_ns())
                    if graph_reason:raise ValueError(graph_reason)
                    if self.scene_error and not transient_scene_error(self.scene_error):raise ValueError(self.scene_error)
                    try:
                        return self.scene_buffer.snapshot(time.monotonic_ns(),capture_ns)
                    except ValueError:
                        # Capture the rejected tuple before another callback or
                        # live readiness check can replace the selection.
                        backend=getattr(self,'backend',None)
                        if backend is not None:
                            backend.compute_metrics['last_scene_rejection']=self.scene_buffer.diagnostics(time.monotonic_ns())
                        raise
            except ValueError as error:
                backend=getattr(self,'backend',None)
                if backend is not None:
                    counts=backend.compute_metrics.setdefault('frame_scene_rejections',{})
                    reason=str(error)
                    if reason not in counts and len(counts)>=32:reason='OTHER_SCENE_REJECTION'
                    counts[reason]=counts.get(reason,0)+1
                raise
        # None explicitly requests a coherent live scene at its body measurement.
        # Camera requests retain their exposure timestamp while delayed odometry
        # arrives. Only the planning worker waits; the ROS executor stays free.
        snapshot=(read() if capture_ns is None or not wait else
                  camera_context(read,capture_ns,self.cfg['execution']['camera_max_age_s'],self.cfg['execution']['tick_s']))
        body=snapshot.body
        if capture_ns is None:capture_ns,ros_ns=body.mono_ns,body.ros_ns
        return dict(capture_ns=capture_ns,capture_ros_ns=ros_ns,feedback_ns=snapshot.feedback_ns,
                    q=list(snapshot.q7[:6]),q7=list(snapshot.q7),legs=list(snapshot.legs),legs_ns=snapshot.legs_ns,
                    owner_session_id=snapshot.owner_session_id,odom_mono_ns=body.mono_ns,
                    odom_vehicle=body.map_vehicle,body=body,scene_snapshot=snapshot.data(),home_owner=owner_snapshot)

    ## @brief Observe coordinator status to cancel stale work and manage camera intent.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative. Reads
    #   `data`.
    def mission_status(self,msg):
        if not self.publisher_cache.unique('/go2/mission/status',time.monotonic_ns()):return
        try:
            status=json.loads(msg.data)
            stamp=status['observed_ns']
            if type(stamp) is not int or not 0<=(time.monotonic_ns()-stamp)/1e9<=self.cfg['execution']['heartbeat_ttl_s']:return
            if stamp<=self.camera_intent_stamp:return
            self.camera_intent_stamp=stamp
            self.camera_wanted=camera_requested(status)
            self.compute_cancel.observe(status)
        except (ValueError,KeyError,TypeError):return

    ## @brief Validate one compute request identity and queue only currently admissible work.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative. Reads
    #   `data`.
    # @throws ValueError when `oversized`.
    def request(self,msg):
        from mission.compute_admission import receipt,request_max_age
        callback_started_ns=time.monotonic_ns()
        try:
            if len(msg.data)>2000000:raise ValueError('oversized')
            d=json.loads(msg.data);stamp=d['observed_ns']
            decoded_ns=time.monotonic_ns()
            # Validate receipt fields before mutating the queue or cancellation identity.
            ack=receipt(d,False,'',time.monotonic_ns())
            # Rare admission: verify the graph directly, even with a warm cache.
            self.refresh_publisher_cache()
            now_ns=time.monotonic_ns()
            max_age=request_max_age(self.cfg)
            reason=('BACKEND_NOT_READY' if self.backend is None else
                    'BUSY' if self.busy else
                    self.publisher_cache.reason(now_ns) if self.publisher_cache.reason(now_ns) else
                    'CONTROLLED_STOP' if getattr(self,'controlled_stop',False) and (d.get('operation')!='home' or self.r3_phase not in CONTROLLED_HOME_PHASES or not self.vision_cancel_complete) else
                    'REQUEST_STALE' if type(stamp) is not int or not 0<=(now_ns-stamp)/1e9<=max_age else
                    'REQUEST_NOT_NEW' if d['id']<=self.last_request else
                    'SESSION_CHANGED' if self.request_session and d['session_id']!=self.request_session else
                    'QUEUE_FULL' if self.jobs.full() else '')
            ack.update(reason=reason or 'ACCEPTED',accepted=not bool(reason),observed_ns=now_ns,
                decode_s=(decoded_ns-callback_started_ns)/1e9,
                admission_s=(now_ns-decoded_ns)/1e9,
                request_age_s=(now_ns-stamp)/1e9 if type(stamp) is int else None,
                request_max_age_s=max_age)
            if reason:
                self.receipts.publish(String(data=json.dumps(ack)))
                if self.short_journal is not None:self.short_journal.put('compute_rejected',receipt=ack)
                return
            self.request_session=d['session_id'];self.last_request=d['id'];self.busy=True;self.started=time.monotonic()
            self.compute_cancel.begin(d)
            self.jobs.put_nowait(d)
            self.receipts.publish(String(data=json.dumps(ack)))
            journal=getattr(self,'short_journal',None)
            if journal is not None:
                journal.put('compute_started',request_id=d['id'],mission_session_id=d['session_id'],operation=d['operation'],
                    decode_s=ack['decode_s'],admission_s=ack['admission_s'],
                    request_age_s=ack['request_age_s'],request_max_age_s=max_age,request_bytes=len(msg.data.encode('utf-8')))
        except (ValueError,KeyError,TypeError,queue.Full):return

    ## @brief Apply the latest camera-lifecycle intent outside motor-control execution.
    def service_camera_intent(self):
        # Only this worker starts/stops the camera in normal operation.
        # No blocking camera startup inside a ROS subscription callback.
        if not self.controlled_stop:
            wanted=(self.camera_wanted and
                0<=(time.monotonic_ns()-self.camera_intent_stamp)/1e9<=self.cfg['execution']['heartbeat_ttl_s'])
            if wanted and self.backend.camera_mode=='standby':
                try:
                    self.backend.resume_camera()
                except Exception as error:
                    self.get_logger().error('CAMERA_EARLY_START_FAILED:'+str(error))
            elif not self.camera_wanted and self.backend.camera_mode=='active':
                self.backend.pause_camera()

    ## @brief Service planning jobs on the configured non-RT worker with cancellable source checks.
    # @throws RuntimeError when `PRELOAD_CHECKS_INCOMPLETE`.
    # @throws ValueError when `INVALID_COMPUTE_DEADLINE`.
    # @throws ValueError when `HOME_DEADLINE_MISSING`.
    # @throws ValueError when `HOME_EXECUTION_DEADLINE_EXCEEDED`.
    def work(self):
        camera_lifecycle=None
        try:
            from mission.camera_lifecycle import CameraLifecycle
            # Capture normal scheduling before lowering this planning thread.
            camera_lifecycle=CameraLifecycle()
            self.get_logger().info('CAMERA_LIFECYCLE_THREAD '+json.dumps(camera_lifecycle.scheduling))
            from mission.compute_scheduling import inference_thread_nice,inference_thread_status
            self.inference_nice=inference_thread_nice(self.cfg['compute'].get('inference_nice',0))
            self.inference_thread_info=inference_thread_status()
            self.get_logger().info('PLANNING_THREAD '+json.dumps(self.inference_thread_info))
            from mission.planning import Planning
            ## @brief Abort initialization on shutdown; otherwise publish the actual initialization stage to
            #   the retained reason and log.
            # @param stage Planning/health stage label retained in diagnostics.
            # @throws RuntimeError when `PERCEPTION_SHUTDOWN`.
            def progress(stage):
                if self.stop_event.is_set():raise RuntimeError('PERCEPTION_SHUTDOWN')
                self.reason='INITIALIZING:'+stage
                self.get_logger().info(self.reason)
            self.backend=Planning(self.cfg,progress=progress,startup_checks=self.startup_checks,
                                  camera_lifecycle=camera_lifecycle)
            self.backend.plan_trace=getattr(self,'leg_plan_trace',None)
            self.backend.short_journal=getattr(self,'short_journal',None)
            self.backend.collision.cancel_check=self.compute_cancel.check
            if self.cfg['execution']['detection_debug_enabled']:
                from mission.detection_debug import DetectionDebug
                self.backend.detection_debug=DetectionDebug(Path(os.environ.get('SIM2REAL_RUNTIME_DIR',str(Path(self.get_parameter('workspace').value)/'.local/state')))/'detection_debug',
                    archive=self.cfg['execution']['diagnostic_recording_enabled'])
            if self.cfg['compute']['grasp_debug_enabled']:
                from mission.grasp_debug import GraspDebug
                self.backend.grasp_debug=GraspDebug(Path(os.environ.get('SIM2REAL_RUNTIME_DIR',str(Path(self.get_parameter('workspace').value)/'.local/state')))/'grasp_debug')
            if self.stop_event.is_set():return
            if not verified(self.backend.startup_checks):raise RuntimeError('PRELOAD_CHECKS_INCOMPLETE')
            self.reason='READY'
            if getattr(self,'controlled_stop',False):self.cancel_task_perception()
            self.get_logger().info('Preload verified; camera standby; waiting for fresh coherent scene')
            print(MARKER,flush=True)
            while not self.stop_event.is_set():
                try:request=self.jobs.get(timeout=.1)
                except queue.Empty:
                    self.resume_task_perception()
                    self.service_camera_intent()
                    continue
                if self.stop_event.is_set():break
                out={k:request[k] for k in ('id','session_id','navigation_session_id','owner_session_id','goal_revision')}
                if getattr(self,'controlled_stop',False) and (request['operation']!='home' or self.r3_phase not in CONTROLLED_HOME_PHASES):
                    self.busy=False;continue
                compute_started=time.monotonic();scheduling=thread_counters()
                self.backend.compute_metrics=dict(request_to_worker_s=compute_started-request['observed_ns']/1e9)
                self.backend.observation_verified={}
                self.backend.collision.last_stats={}
                self.backend.collision.cancel_reason=''
                if getattr(self,'controlled_stop',False) and request['operation']!='home':
                    self.backend.collision.cancel_reason='CONTROLLED_STOP'
                # Bound all collision passes for this request, including a
                # candidate loop/rebuild. This does not change candidate cost.
                try:
                    budget={'detect':self.cfg['search']['timeout_s']}.get(request['operation'],self.cfg['execution']['state_timeout_s'])
                    self.backend.collision.work_deadline_ns=None if budget is None else request['observed_ns']+int(budget*1e9)
                    deadline=request.get('compute_deadline_ns')
                    if deadline is not None:
                        if type(deadline) is not int or deadline<=0:raise ValueError('INVALID_COMPUTE_DEADLINE')
                        existing=self.backend.collision.work_deadline_ns
                        self.backend.collision.work_deadline_ns=min(existing,deadline) if existing is not None else deadline
                    if getattr(self,'controlled_stop',False) and request['operation']=='home' and deadline is None:
                        raise ValueError('HOME_DEADLINE_MISSING')
                    self.backend.collision.check_deadline()
                    result=self.backend.execute(request,self.sample_context)
                    validation_started_ns=time.monotonic_ns()
                    try:self.backend.validate_result(result,self.sample_context,request)
                    finally:self.backend.compute_metrics['live_validation_elapsed_s']=(time.monotonic_ns()-validation_started_ns)/1e9
                    self.backend.collision.check_deadline()
                    if request.get('stop_home_deadline_ns') is not None and not home_result_fits(request,result.get('trajectory',{}),time.monotonic_ns()):
                        raise ValueError('HOME_EXECUTION_DEADLINE_EXCEEDED')
                    out.update(result,ok=True)
                except Exception as e:
                    out.update(ok=False,reason=str(e) or type(e).__name__)
                    if request['operation']=='grasp_plan':
                        diagnostics={key:self.backend.compute_metrics.get(key,[]) for key in ('grasp_rejections','collision_rejections')}
                        if self.cfg['execution']['short_journal_enabled']:
                            from mission.terminal_status import reason_text
                            self.get_logger().warning('[РАСЧЁТ] '+reason_text(out['reason'])+' ['+out['reason']+']')
                        else:
                            self.get_logger().warning('GRASP_PLAN_REJECTED '+json.dumps(dict(reason=out['reason'],**diagnostics),ensure_ascii=False))
                finally:
                    self.backend.compute_metrics['collision_profile']=dict(getattr(self.backend.collision,'last_stats',{}))
                    self.backend.collision.work_deadline_ns=None
                    if request['operation']=='home':self.backend.pause_camera()
                debug=getattr(self.backend,'detection_debug',None)
                if debug is not None:self.backend.compute_metrics['detection_debug']=dict(directory=str(debug.directory),error=debug.error,dropped=debug.dropped)
                compute_metrics=dict(operation=request['operation'],elapsed_s=time.monotonic()-compute_started,**self.backend.compute_metrics)
                compute_metrics['scheduling']=thread_elapsed(scheduling)
                compute_metrics['ik_summary']=ik_summary(compute_metrics.get('ik_calls',[]))
                if self.leg_plan_trace is not None:self.leg_plan_trace.result(request,out,compute_metrics)
                journal=getattr(self,'short_journal',None)
                if journal is not None:journal.compute(request,out,compute_metrics)
                # Detailed IK targets/seeds stay in the asynchronous disk trace,
                # never in periodically published ROS health/status messages.
                ik_calls=compute_metrics.pop('ik_calls',[])
                compute_metrics.pop('grasp_candidate_audit',None)
                compute_metrics['ik_summary']=ik_summary(ik_calls)
                self.last_compute=compute_metrics
                out['compute_metrics']=dict(self.last_compute)
                out['observed_ns']=time.monotonic_ns()
                if getattr(self,'controlled_stop',False) and request['operation']!='home':self.busy=False
                elif not self.compute_cancel.allows(out):self.busy=False
                elif not self.stop_event.is_set():
                    encoding_started=time.monotonic()
                    encoded=json.dumps(out,allow_nan=False)
                    self.last_compute['result_encode_s']=time.monotonic()-encoding_started
                    out['queued_ns']=time.monotonic_ns()
                    self.completed.put_nowait((out,encoded))
                    self.result_guard.trigger()
        except Exception as e:
            self.reason='PERCEPTION_INIT_FAILED:'+str(e)
            self.get_logger().error(self.reason)
        finally:
            if self.backend is not None:
                try:self.backend.close()
                except Exception as error:self.get_logger().error(str(error))
            if camera_lifecycle is not None:camera_lifecycle.close()

    ## @brief Stop planning and camera resources before destroying this ROS node.
    # @return The result produced by `super().destroy_node` after the preceding validation/projection
    #   steps.
    def destroy_node(self):
        if getattr(self,'traceback_watchdog',None) is not None:
            self.traceback_watchdog.close()
        self.stop_event.set()
        if self.backend is not None:
            self.backend.collision.cancel_reason='SHUTDOWN'
            # Only terminate our own inference worker, never an arm/leg owner.
            for name in ('worker','yolo_worker'):
                worker=getattr(self.backend,name,None)
                if worker is not None:worker.close(force=True)
        if self.worker_thread is not None:
            self.worker_thread.join(timeout=self.cfg['startup']['shutdown_timeout_s'])
            if self.worker_thread.is_alive():
                self.get_logger().warning('Perception shutdown still computing; process exit will release remaining resources')
            else:self.backend=None
        cancel_thread=getattr(self,'cancel_thread',None)
        if cancel_thread is not None:cancel_thread.join(timeout=self.cfg['startup']['shutdown_timeout_s'])
        for pending in (self.jobs,self.completed):
            while True:
                try:pending.get_nowait()
                except queue.Empty:break
        trace=getattr(self,'leg_plan_trace',None)
        if trace is not None:trace.close()
        journal=getattr(self,'short_journal',None)
        if journal is not None:journal.close()
        return super().destroy_node()

    ## @brief Publish queued planning completions without reviving cancelled request identities.
    def publish_completed(self):
        # Executor-owned: does not update scene or refresh the result timestamp.
        try:out,encoded=self.completed.get_nowait()
        except queue.Empty:return
        self.busy=False
        allowed=(not self.stop_event.is_set() and self.compute_cancel.allows(out)
                 and (not self.controlled_stop or out.get('compute_metrics',{}).get('operation')=='home'))
        published_ns=time.monotonic_ns()
        queued_ns=out.get('queued_ns',out['observed_ns'])
        if allowed:
            # Reuse the already encoded large plan; append only timing scalars.
            encoded=encoded[:-1]+',"queued_ns":'+str(queued_ns)+',"publish_started_ns":'+str(published_ns)+'}'
            self.results.publish(String(data=encoded))
        journal=getattr(self,'short_journal',None)
        if journal is not None:
            journal.put('compute_delivery',request_id=out['id'],published=allowed,
                completed_ns=out['observed_ns'],queued_ns=queued_ns,publish_started_ns=published_ns,
                queue_wait_s=(published_ns-queued_ns)/1e9)

    ## @brief Refresh planning-worker supervision between bounded heavy stages.
    # @param stage Planning/health stage label retained in diagnostics.
    def health_checkpoint(self,stage):
        now=time.monotonic_ns()
        self.health_stage_times[self.health_stage]=(now-self.health_stage_ns)/1e9
        self.health_stage=stage;self.health_stage_ns=now

    ## @brief Service completed work, camera intent and perception health publication.
    def tick(self):
        tick_started=time.monotonic_ns()
        self.health_checkpoint('subscriptions')
        self.health_stage_times={}
        if getattr(self,'traceback_watchdog',None) is not None:
            self.traceback_watchdog.beat()
        previous=getattr(self,'last_tick_started_ns',tick_started)
        self.last_tick_started_ns=tick_started
        self.tick_gap_s=(tick_started-previous)/1e9
        self.max_tick_gap_s=max(getattr(self,'max_tick_gap_s',0.),self.tick_gap_s)
        # A long callback can leave current source messages queued.
        # Ingest already-received measurements BEFORE judging their real age.
        # Revoke cancelled work first, then deliver completed work before the
        # joint/odometry/TF batches. Completion timestamps remain unchanged.
        if getattr(self,'r3_subscription',None) is not None:
            dispatch_pending(self.r3_subscription,self.r3_status)
        if getattr(self,'nav_subscription',None) is not None:
            dispatch_pending(self.nav_subscription,self.nav_status)
        dispatch_pending(self.mission_status_subscription,self.mission_status)
        self.publish_completed()
        dispatch_pending(self.owner_subscription,self.owner)
        if self.native_leg_input is not None:
            dispatch_pending(self.native_leg_subscription,self.leg_batch)
        elif getattr(self,'lowstate_subscription',None) is not None:
            dispatch_pending(self.lowstate_subscription,self.lowstate)
        dispatch_pending(self.odometry_subscription,self.odom)
        dispatch_pending(self.body_source.listener.tf_sub,self.body_source.listener.callback)
        self.health_checkpoint('scene')
        try:
            bodies=self.body_source.select_many(self.navigation_session)
            if bodies:
                with self.lock:self.scene_buffer.bodies.extend(bodies)
            # TF/odometry processing may outlast the joint freshness budget.
            # Consume real queued receipts again before validating the scene.
            dispatch_pending(self.owner_subscription,self.owner)
            with self.lock:self.scene_buffer.readiness(time.monotonic_ns())
            self.scene_error=''
        except Exception as error:self.scene_error=str(error) or type(error).__name__
        trace=getattr(self,'leg_plan_trace',None)
        if trace is not None:
            with self.lock:
                latest=self.scene_buffer.legs[-1] if self.scene_buffer.legs else None
            if latest is not None:
                trace.observe(latest[1],latest[0],busy=self.busy,r3_phase=self.r3_phase,
                    owner_status=dict(self.trace_owner))
        if getattr(self,'request_subscription',None) is not None:
            dispatch_pending(self.request_subscription,self.request)
        now=time.monotonic()
        self.health_checkpoint('readiness')
        runtime_readiness=self.backend.readiness() if self.backend else dict(ready=False,reason='PERCEPTION_NOT_INITIALIZED')
        graph_reason=self.publisher_cache.reason(time.monotonic_ns())
        home_ready=geometry_home_ready(controlled_stop=self.controlled_stop,phase=self.r3_phase,
            cancel_complete=self.vision_cancel_complete,backend_ready=runtime_readiness['ready'] and self.reason=='READY',
            scene_error=self.scene_error or graph_reason,reloading=self.vision_reloading)
        ready=(self.backend is not None and not getattr(self,'vision_reloading',False) and self.reason=='READY'
               and not self.scene_error and not graph_reason
               and (not getattr(self,'controlled_stop',False) or home_ready)
               and runtime_readiness['ready']
               and (not self.busy or self.cfg['execution']['state_timeout_s'] is None
                    or now-self.started<self.cfg['execution']['state_timeout_s']))
        reason=(self.scene_error or graph_reason or self.reason) if self.backend is not None else self.reason
        if self.backend is not None and not runtime_readiness['ready']:
            reason=runtime_readiness['reason']
        if self.controlled_stop and not self.vision_cancel_complete:
            reason='CONTROLLED_STOP_PREPARING_GEOMETRY'
        report_scene(self,reason)
        camera_mode=self.backend.camera_mode if self.backend else 'unverified'
        self.health_checkpoint('encode_publish')
        self.health_sequence+=1
        self.health.publish(String(data=json.dumps(dict(health_sequence=self.health_sequence,health_stages=dict(self.health_stage_times),observed_ns=time.monotonic_ns(),ready=bool(ready),home_compute_ready=home_ready,active_request_id=self.last_request,active_request_session=self.request_session,reason=reason,scene_error=self.scene_error,busy=self.busy,last_compute=self.last_compute,busy_elapsed_s=now-self.started if self.busy else 0.,
            callback_timing=dict(gap_s=self.tick_gap_s,max_gap_s=self.max_tick_gap_s,
                preparation_s=(time.monotonic_ns()-tick_started)/1e9,previous_tick_s=getattr(self,'last_tick_duration_s',0.)),
            model_ready=bool(self.backend is not None and self.reason=='READY' and not getattr(self,'controlled_stop',False)),
            controlled_stop_geometry_only=bool(getattr(self,'vision_cancel_complete',False)),
            camera_state={'standby':'CAMERA_STANDBY','active':'CAMERA_ACTIVE','starting':'CAMERA_STARTING','failed':'CAMERA_FAULT'}.get(camera_mode,'CAMERA_UNVERIFIED'),
            scene_ready=bool(self.backend is not None and not self.scene_error and not graph_reason),
            startup_checks=dict(self.startup_checks),
            inference_nice=getattr(self,'inference_nice',None),
            inference_thread=getattr(self,'inference_thread_info',None),
            publisher_graph=self.publisher_cache.status(time.monotonic_ns()),
            scene_readiness=dict(self.scene_buffer.readiness_stats),
            preload_ready=self.backend is not None and verified(self.backend.startup_checks),
            camera_mode=camera_mode,runtime_readiness=runtime_readiness,
            observation_verified=dict(getattr(self.backend,'observation_verified',{})),
            planning_progress=dict(self.backend.compute_metrics.get('active_stage') or {}) if self.backend else {},
            short_journal=self.short_journal.status() if getattr(self,'short_journal',None) else None,
            callback_trace_error=self.traceback_watchdog.error if getattr(self,'traceback_watchdog',None) else '',
            collision_progress=dict(getattr(self.backend.collision,'last_stats',{})) if self.backend else {},
            leg_plan_trace=dict(path=str(trace.path),error=trace.error,dropped=trace.dropped) if trace else None,
            lowstate_decode=(self.native_leg_input.status() if getattr(self,'native_leg_input',None) else self.leg_reader.status()),tf_pair=dict(self.body_source.diagnostics),streams=self.scene_buffer.diagnostics(time.monotonic_ns())))))
        self.health_checkpoint('result')
        self.last_tick_duration_s=(time.monotonic_ns()-tick_started)/1e9
        if (self.last_tick_duration_s>self.cfg['execution']['tick_s'] or
                self.tick_gap_s>self.cfg['execution']['heartbeat_ttl_s']):
            if self.short_journal is not None:
                self.short_journal.put('health_timing',sequence=self.health_sequence,
                    gap_s=self.tick_gap_s,duration_s=self.last_tick_duration_s,
                    stages=dict(self.health_stage_times),active_request_id=self.last_request)
        self.health_checkpoint('idle')

## @brief Run perception/planning through the shared ROS adapter with its bounded worker lifecycle.
def main():
    from mission.ros_main import spin
    spin(Perception)
if __name__=='__main__':main()
