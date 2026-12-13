#!/usr/bin/env python3
## @file grasp_mission.py
# @brief Non-RT coordinator. The only motion effect goes to the existing arm owner.
"""Non-RT coordinator. The only motion effect goes to the existing arm owner."""
import json
from mission.plan_wire import encode_plan
from mission.tick_timing import TickTiming
from mission.publisher_cache import EndpointCache
from pathlib import Path
import time
import uuid
import yaml
import numpy as np
import rclpy
from mission.ros_node import MissionNode as Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PointStamped
from rclpy.time import Time
from unitree_go.msg import LowState
from scipy.spatial.transform import Rotation
from mission.scene import SceneBuffer, matrix_pose
from mission.status_codec import decode_status
from mission.input_diagnostics import InputDiagnostics
from mission.subscription_batch import take_batch, dispatch_pending
from mission.native_leg_input import NativeLegInput
from mission.arm_fast_state import to_mapping_batch
from mission.leg_state_reader import LegStateReader
from mission.ros_scene import ROSBodySource, report_scene
from mission.config import apply_operator_trial, load, blockers, physical_retreat_qualified
from mission.core import Mission, TERMINAL, ARM_PHASES
from mission.health_contract import source_ttl,CONTROLLED_HOME_PHASES
from mission.short_journal import make_short_journal
from mission.stop_home import HomeDispatch,home_dispatch_blocker,home_deadline,home_result_fits

## @brief Supervise the mission through existing owner interfaces and original source freshness leases.
class Coordinator(Node):
    ## @brief Create the coordinator subscriptions, owner service clients and bounded scene/health state.
    # @details Uses existing ROS endpoints `/go2/mission/status`, `/go2/mission/health`,
    #   `/rars01/mission/compute`, `/rars01/mission/trajectory`, `/goal_point`,
    #   `/go2/mission/return_to_start`, `/rars01/mission/cancel_manipulation`,
    #   `/go2/mission/cancel_navigation`, `/go2/mission/invalidate_navigation_goal`,
    #   `/rars01/control/return_home`, `/rars01/mission/computed`, `/rars01/mission/compute_receipt`,
    #   `/go2/scene/leg_samples`, `/lowstate`, `/state_estimation`.
    # @throws ValueError when `invalid test_mode`.
    # @throws ValueError when `ARM_STATE_TRANSPORT`.
    def __init__(self):
        super().__init__('go2_grasp_mission')
        self.input_diagnostics=InputDiagnostics();self.stale_fault_reported=False
        self.last_leg_tick=None
        self.leg_reader=LegStateReader()
        self.cfg=load(self.declare_parameter('mission_config_path','').value,self.declare_parameter('workspace','').value)
        mode=self.declare_parameter('test_mode','').value
        if mode not in ('','full','ready_observe'):raise ValueError('invalid test_mode')
        if mode:self.cfg['test_mode']=mode
        apply_operator_trial(self.cfg,self.declare_parameter('operator_trial',False).value)
        self.arm_state_transport=self.declare_parameter('arm_state_transport','yaml').value
        if self.arm_state_transport not in ('yaml','typed'):raise ValueError('ARM_STATE_TRANSPORT')
        self.physical=self.declare_parameter('physical',False).value
        self.blockers=blockers(self.cfg)
        if not self.cfg['physical_enabled']:self.blockers.append('mission_physical_disabled')
        from mission.christmas import ChristmasMission
        self.engine=(ChristmasMission if self.cfg.get('task_mode') == 'christmas' else Mission)(self.cfg,uuid.uuid4().hex)
        self.short_journal=make_short_journal(self.cfg,self.get_parameter('workspace').value,'mission',self.engine.session)
        self.grip_observer=None;self.grip_log=None;self.grip_error=''
        # Diagnostics are isolated: setup or recording failure never changes readiness.
        try:
            observation=self.cfg['gripper_observation']
            if observation.get('enabled'):
                from mission.gripper_observation import GripperObservation,ObservationLog
                sdk=yaml.safe_load(Path(self.cfg['paths']['sdk_config']).read_text())
                self.grip_observer=GripperObservation(observation,sdk['robot']['gripper']['rars01'],
                    sdk['robot']['motion']['motion_feedback']['max_feedback_age_s'])
                if self.physical and self.cfg['physical_enabled'] and observation.get('recording_enabled',True):
                    directory=Path(self.get_parameter('workspace').value)/observation['directory']
                    self.grip_log=ObservationLog(directory/(self.engine.session+'.jsonl'),observation)
        except Exception as error:self.grip_error=str(error)
        self.body_source=ROSBodySource(self,self.cfg);self.scene_buffer=SceneBuffer(self.cfg);self.scene_error=''
        self.engine.request_id=time.monotonic_ns()
        self.status_pub=self.create_publisher(String,'/go2/mission/status',1)
        self.health_pub=self.create_publisher(String,'/go2/mission/health',1)
        self.compute_pub=self.create_publisher(String,'/rars01/mission/compute',1)
        self.trajectory_pub=self.create_publisher(String,'/rars01/mission/trajectory',1)
        self.return_goal_pub=self.create_publisher(PointStamped,'/goal_point',1)
        self.create_service(Trigger,'/go2/mission/return_to_start',self.return_to_start)
        if self.cfg.get('task_mode') == 'christmas':
            self.create_service(Trigger,'/go2/christmas/start_search/'+self.engine.session,self.start_box)
        self.cancel=self.create_client(Trigger,'/rars01/mission/cancel_manipulation')
        self.cancel_nav=self.create_client(Trigger,'/go2/mission/cancel_navigation')
        self.invalidate_nav=self.create_client(Trigger,'/go2/mission/invalidate_navigation_goal')
        self.home=self.create_client(Trigger,'/rars01/control/return_home')
        self.topics={'r3':'/go2/locomotion_status','nav':'/go2/navigation/status',
                     'owner':'/rars01/commissioning/state','perception':'/rars01/mission/perception_health'}
        if self.arm_state_transport=='typed':self.topics['owner']='/rars01/commissioning/fast_state'
        self.gids={};self.gid_since={};self.base_stamp=0;self.stop_home=None;self.stop_home_attempted=False;self.cancel_future=None;self.owner_cancel_ack=False
        self.home_dispatch=HomeDispatch();self.stop_home_status=None;self.stop_home_result='';self.cancel_retry_at=0.
        graph_topics=[*self.topics.values(),'/rars01/mission/computed','/rars01/mission/compute_receipt',
            '/state_estimation','/go2/scene/leg_samples' if self.cfg['frames']['leg_state_transport']=='native_batch' else '/lowstate']
        self.publisher_cache=EndpointCache(graph_topics,self.cfg['execution']['coordinator_publisher_check_max_age_s'])
        self.refresh_publisher_cache()
        self.prioritized_graph_refresh=(self.cfg['execution']['coordinator_publisher_check_period_s'],self.refresh_publisher_cache)
        self.status_subscriptions={}
        for name,topic in self.topics.items():
            kind=String
            if name=='owner' and self.arm_state_transport=='typed':
                from rars01_state_interfaces.msg import ArmFastState
                kind=ArmFastState
            depth=self.cfg['frames']['arm_history_depth'] if name=='owner' else 1
            subscription=self.create_subscription(kind,topic,lambda msg,info,n=name:self.observe(n,msg,info),depth)
            self.status_subscriptions[name]=subscription
            if name=='owner':self.owner_subscription=subscription
        self.compute_result_subscription=self.create_subscription(String,'/rars01/mission/computed',self.result,1)
        self.compute_receipt_subscription=self.create_subscription(String,'/rars01/mission/compute_receipt',self.compute_receipt,10)
        self.native_leg_input=None
        if self.cfg['frames']['leg_state_transport']=='native_batch':
            from go2_scene_interfaces.msg import SceneLegBatch
            self.native_leg_input=NativeLegInput(self.scene_buffer,self.cfg)
            self.native_leg_subscription=self.create_subscription(SceneLegBatch,'/go2/scene/leg_samples',self.leg_batch,32)
        else:
            self.create_subscription(LowState,'/lowstate',self.legs,qos_profile_sensor_data,raw=True)
        self.odometry_subscription=self.create_subscription(Odometry,'/state_estimation',self.base,
            QoSProfile(depth=self.cfg['frames']['scene_receive_depth'],reliability=ReliabilityPolicy.BEST_EFFORT))
        self.prioritized_tick_period_s=self.cfg['execution']['tick_s']
        self.get_logger().info('Mission preloaded DISARMED; physical blockers: '+', '.join(self.blockers))

    ## @brief Read publisher endpoints from the bounded graph cache rather than querying DDS in every
    #   callback.
    # @param topic_name ROS topic name used for cached publisher-identity lookup.
    # @param no_mangle Whether the underlying graph lookup should retain an unmangled ROS topic name.
    # @return The selected success/available result or the explicit fallback from the conditional branch.
    def get_publishers_info_by_topic(self,topic_name,no_mangle=False):
        # Only the refresh timer queries DDS. All admission paths retain GIDs.
        cache=getattr(self,'publisher_cache',None)
        return () if cache is None or no_mangle else cache.endpoints(topic_name,time.monotonic_ns())

    ## @brief Count cached publishers for a mission-owned topic.
    # @param topic_name ROS topic name used for cached publisher-identity lookup.
    # @return Computed numeric value in the units of the corresponding input fields.
    def count_publishers(self,topic_name):
        return len(self.get_publishers_info_by_topic(topic_name))

    ## @brief Refresh the graph evidence used to require one publisher per authoritative input.
    def refresh_publisher_cache(self):
        self.publisher_cache.refresh(lambda topic:super(Coordinator,self).get_publishers_info_by_topic(topic))
        for name,topic in self.topics.items():
            publishers=self.get_publishers_info_by_topic(topic)
            if len(publishers)!=1:
                self.engine.received.pop(name,None);continue
            gid=bytes(publishers[0].endpoint_gid);old=self.gids.get(name)
            if old is not None and old!=gid and self.engine.state not in ('IDLE',*TERMINAL):
                self.engine.cancel(time.monotonic(),'PUBLISHER_CHANGED:'+name)
            if old!=gid:
                self.gids[name]=gid
                self.gid_since[name]=time.monotonic_ns()
                self.engine.received.pop(name,None)

    def start_box(self, request, response):
        if not self.physical or self.blockers or self.publisher_cache.reason(time.monotonic_ns()):
            response.success=False;response.message='BOX_START_PHYSICAL_OR_GRAPH_NOT_READY'
        else:
            response.success,response.message=self.engine.start_box(time.monotonic())
        return response


    ## @brief Handle an explicit operator return request through the mission return state machine.
    # @param request Identified compute/service request for the current operation.
    # @param response Service response populated with the operation acceptance and diagnostic text.
    # @return The computed or retained `response` value.
    def return_to_start(self, request, response):
        if not self.physical or self.blockers:
            response.success=False;response.message='RETURN_PHYSICAL_NOT_READY';return response
        graph_reason=self.publisher_cache.reason(time.monotonic_ns())
        if graph_reason:
            response.success=False;response.message='RETURN_'+graph_reason;return response
        if not all(self.count_publishers(topic)==1 for topic in self.topics.values()):
            response.success=False;response.message='RETURN_SOURCE_OWNER_NOT_UNIQUE';return response
        if self.return_goal_pub.get_subscription_count()<2:
            response.success=False;response.message='RETURN_REQUIRES_FAR_AND_BRIDGE';return response
        response.success,response.message=self.engine.return_navigation.request(self.engine,time.monotonic())
        return response

    ## @brief Decode and admit one producer status without replacing its source timestamp.
    # @param name Source, topic, operation or field identifier selecting the retained state entry.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative. Reads
    #   `data`.
    # @param info Middleware message metadata used for producer identity or source diagnostics.
    # @throws ValueError when `oversized input`.
    # @throws ValueError when `status must be a mapping`.
    def observe(self,name,msg,info):
        callback_cpu=time.thread_time()
        started=time.monotonic();value=None;outcome='decode_error';publisher_count=None;parse_error=None
        try:
            typed=name=='owner' and getattr(self,'arm_state_transport','yaml')=='typed'
            if not typed and len(msg.data)>2000000:raise ValueError('oversized input')
            publishers=self.get_publishers_info_by_topic(self.topics[name])
            publisher_count=len(publishers)
            if len(publishers)!=1:
                outcome='publisher_count_invalid'
                self.engine.received.pop(name,None);return
            gid=bytes(publishers[0].endpoint_gid)
            old=self.gids.get(name)
            if old is not None and old!=gid and self.engine.state not in ('IDLE',*TERMINAL):
                self.engine.cancel(time.monotonic(),'PUBLISHER_CHANGED:'+name)
            if old!=gid:
                self.gid_since[name]=time.monotonic_ns()
                self.engine.received.pop(name,None)
            self.gids[name]=gid
            # NAV and perception are JSON producers; C++ arm/R3 use flow YAML.
            owner_values=[]
            if name=='owner':
                batch=take_batch(getattr(self,'owner_subscription',None),msg,self.cfg['frames']['arm_history_depth'])
                owner_values=to_mapping_batch(batch) if typed else [decode_status(m.data) for m in batch]
                value=owner_values[-1]
            else:value=json.loads(msg.data) if name in ('nav','perception') else decode_status(msg.data)
            if not isinstance(value,dict):raise ValueError('status must be a mapping')
            # Jazzy MessageInfo exposes timestamps, not the sender GID. Bind to
            # the unique graph endpoint and require a post-discovery producer
            # sample, so queued data from an old owner cannot regain authority.
            if value.get('observed_ns',0)<=self.gid_since[name]:
                outcome='predates_publisher_discovery';return
            outcome='accepted' if self.engine.observe(name,value,time.monotonic()) else 'stamp_rejected'
            if outcome=='stamp_rejected':
                stamp=value.get('observed_ns');age=time.monotonic()-stamp/1e9 if type(stamp) is int else None
                outcome=('invalid_stamp' if age is None else 'future_stamp' if age<0
                         else 'producer_stamp_stale' if age>source_ttl(self.cfg,name)
                         else 'duplicate_or_out_of_order')
            if name=='owner':self.observe_gripper(value)
            if name=='owner' and value.get('feedback_ready'):
                for historical in owner_values:
                    if (historical.get('feedback_ready')
                            and historical.get('observed_ns',0)>self.gid_since[name]
                            and historical.get('owner_session_id')==value['owner_session_id']):
                        self.scene_buffer.arm(historical['q'],historical['frame_received_ns'],historical['owner_session_id'])
        except (ValueError,TypeError,KeyError,yaml.YAMLError) as error:
            parse_error=str(error)
            outcome='invalid_input:'+type(error).__name__
            self.engine.received.pop(name,None)
        finally:
            if outcome!='accepted':
                detail=self.engine.input_rejections.get(name,{})
                detail.update(subsystem=name,source_topic=self.topics[name],publisher_count=publisher_count,
                    publisher_gid=self.gids.get(name,b'').hex(),parse_exception=parse_error,
                    receive_mono_ns=int(started*1e9),action_taken='REJECT_INPUT')
                self.engine.input_rejections[name]=detail
            diagnostics=getattr(self,'input_diagnostics',None)
            if diagnostics is not None:
                ended=time.monotonic()
                diagnostics.callback(name,started,ended,outcome,value,publisher_count)
                journal=getattr(self,'short_journal',None)
                if journal is not None and ended-started>=.025:
                    journal.put('mission_input_timing',source=name,started_ns=int(started*1e9),
                        wall_s=ended-started,thread_cpu_s=time.thread_time()-callback_cpu,outcome=outcome)

    ## @brief Project measured gripper feedback into the informational observation stream.
    # @param owner Measured arm-owner status, including feedback validity, sessions and grip evidence.
    #   Reads `get`.
    def observe_gripper(self, owner):
        try:
            if self.grip_observer is not None:
                row=self.grip_observer.observe(owner,time.monotonic_ns(),self.engine.state)
                if row is not None and self.grip_log is not None:
                    row.update(mission_session_id=self.engine.session,
                        configured_contact_target_nm=self.cfg['gripper_torque_control']['contact_torque_nm'],
                        grasp_assessment=owner.get('grasp_assessment'),
                        grasp_assessment_reason=owner.get('grasp_assessment_reason'))
                    self.grip_log.put(row)
        except Exception as error:self.grip_error=str(error)

    ## @brief Close bounded diagnostic workers before releasing this ROS node.
    # @return The result produced by `super().destroy_node` after the preceding validation/projection
    #   steps.
    def destroy_node(self):
        journal=getattr(self,'short_journal',None)
        if journal is not None:
            journal.transition(self.engine,time.monotonic());journal.close()
        if self.grip_log is not None:self.grip_log.close()
        return super().destroy_node()

    ## @brief Drain a bounded typed leg-state batch while retaining causal measurement stamps.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative.
    def leg_batch(self,msg):
        if self.count_publishers('/go2/scene/leg_samples')!=1:return
        latest=None
        for batch in take_batch(self.native_leg_subscription,msg,32):
            try:
                sample=self.native_leg_input.apply(batch,time.monotonic_ns())
                if sample is not None:latest=sample
            except (ValueError,TypeError):continue
        if latest is not None:
            stamp,q=latest
            self.engine.observe('legs',dict(observed_ns=stamp,q=list(q)),time.monotonic())

    ## @brief Update the scene with measured leg joints from the original feedback frame.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative.
    def legs(self,msg):
        if self.count_publishers('/lowstate')!=1:return
        try:tick,q=self.leg_reader.read(msg)
        except (ValueError,TypeError,RuntimeError):return
        if self.last_leg_tick is not None and not 0<(tick-self.last_leg_tick)%2**32<2**31:return
        self.last_leg_tick=tick
        stamp=time.monotonic_ns();q=list(q)
        try:self.scene_buffer.leg(q,stamp)
        except ValueError:return
        self.engine.observe('legs',dict(observed_ns=stamp,q=q),time.monotonic())

    ## @brief Admit a measured body pose and retain its localization identity.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative.
    def base(self,msg):
        self.body_source.push_batch(self.odometry_subscription,msg)

    ## @brief Select a coherent measured scene for readiness and mission decisions.
    def refresh_scene(self):
        timing=TickTiming() if getattr(self,'short_journal',None) is not None else None
        try:
            bodies=self.body_source.select_many(self.engine.inputs.get('nav',{}).get('session_id',''))
            self.scene_buffer.bodies.extend(bodies)
            if timing is not None:timing.mark('body_pairs')
            dispatch_pending(self.owner_subscription,lambda msg:self.observe('owner',msg,None))
            if timing is not None:timing.mark('owner_updates')
            scene=self.scene_buffer.snapshot(time.monotonic_ns())
            if timing is not None:timing.mark('joint_selection')
            body=scene.body
            rotation=Rotation.from_matrix(np.asarray(body.map_body)[:3,:3])
            tilt=float(np.arccos(np.clip(rotation.as_matrix()[2,2],-1,1)))
            now=time.monotonic()
            self.engine.observe('base',dict(observed_ns=body.mono_ns,pose=matrix_pose(body.map_body),tilt_rad=tilt),now)
            self.engine.observe('scene',dict(scene.data(),observed_ns=body.mono_ns),now)
            self.scene_error=''
        except Exception as error:
            self.scene_error=str(error) or type(error).__name__
            self.engine.received.pop('base',None);self.engine.received.pop('scene',None)
            if self.body_source.provider.fault and self.engine.state not in ('IDLE',*TERMINAL):
                self.engine.cancel(time.monotonic(),str(error),True)
        report_scene(self,self.scene_error or 'READY')
        if timing is not None:
            timing.mark('observations_and_report')
            self.scene_stage_timing=timing.stages

    ## @brief Match a planning receipt to the current pending request and record transport admission.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative. Reads
    #   `data`.
    def compute_receipt(self,msg):
        if not self.physical or self.blockers or self.count_publishers('/rars01/mission/compute_receipt')!=1:return
        try:
            ack=json.loads(msg.data)
            handled=self.engine.compute_receipt(ack,time.monotonic())
            if self.short_journal is not None:
                self.short_journal.put('compute_receipt',receipt=ack,handled=handled)
        except (ValueError,KeyError,TypeError):return

    ## @brief Decode a completed planning result and dispatch it only to its still-current request.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative. Reads
    #   `data`.
    def result(self,msg):
        if not self.physical or self.blockers:return
        if self.count_publishers('/rars01/mission/computed')!=1:return
        try:
            decode_started=time.monotonic()
            data=json.loads(msg.data)
            if self.stop_home and all(data.get(k)==self.stop_home.get(k) for k in ('id','session_id','navigation_session_id','owner_session_id','goal_revision')):
                pending=self.stop_home;self.stop_home=None;self.home_dispatch.finished=True
                self.stop_home_result='PLAN_READY' if data.get('ok') else 'PLAN_FAILED:'+str(data.get('reason','UNKNOWN'))
                r3=self.engine.inputs.get('r3',{})
                age=(time.monotonic_ns()-data.get('observed_ns',0))/1e9
                if data.get('ok') and not home_result_fits(pending,data.get('trajectory',{}),time.monotonic_ns()):
                    data=dict(data,ok=False,reason='HOME_EXECUTION_DEADLINE_EXCEEDED')
                if data.get('ok') and r3.get('state')=='CONTROLLED_STOP' and r3.get('phase') in CONTROLLED_HOME_PHASES and not r3.get('fault_latched') and self.engine.fresh('r3',time.monotonic()) and data.get('observed_ns',0)>0 and age>=0:
                    trajectory=dict(data['trajectory'],**{k:pending[k] for k in ('id','session_id','navigation_session_id','owner_session_id','goal_revision')},observed_ns=time.monotonic_ns())
                    self.trajectory_pub.publish(String(data=encode_plan(trajectory)))
                else:
                    self.stop_home_result='PLAN_REJECTED:'+data.get('reason','authority revoked')
                    self.get_logger().error('Controlled-stop HOME blocked: '+data.get('reason','authority revoked'))
            else:
                decode_finished=time.monotonic()
                self.engine.result(data,decode_finished)
                diagnostic=dict(self.engine.last_result_diagnostic or {})
                diagnostic.update(result_bytes=len(msg.data.encode('utf-8')),
                                  decode_s=decode_finished-decode_started,
                                  result_processing_s=time.monotonic()-decode_finished)
                for key in ('queued_ns','publish_started_ns'):
                    stamp=data.get(key)
                    if type(stamp) is int and stamp>0:
                        diagnostic[key]=stamp
                stamp=data.get('publish_started_ns')
                if type(stamp) is int and stamp>0:
                    diagnostic['publish_to_callback_s']=decode_started-stamp/1e9
                journal=getattr(self,'short_journal',None)
                if journal is not None:journal.put('compute_result_admission',**diagnostic)
                text='COMPUTE_RESULT_ADMISSION '+json.dumps(diagnostic,ensure_ascii=False,allow_nan=False)
                if diagnostic.get('accepted'):self.get_logger().info(text)
                else:self.get_logger().warning(text)
        except (ValueError,TypeError,KeyError):self.engine.cancel(time.monotonic(),'INVALID_COMPUTE_RESULT',True)

    ## @brief Publish a new readiness decision from current original source leases.
    # @param timing Local wall/thread-CPU measurements and original health publication stamps.
    # @param stage Planning/health stage label retained in diagnostics.
    # @return Tuple of `now`, `ready`.
    def publish_health(self,timing,stage=''):
        """Publish a new readiness decision from the original source leases.

        This does not step the FSM, dispatch motion or renew input timestamps.
        The decision timestamp precedes checking/encoding/publishing, so work
        or descheduling inside this method remains part of its age.
        """
        e=self.engine;journal=getattr(self,'short_journal',None)
        prefix=(stage+'_') if stage else ''
        now=time.monotonic() # Readiness uses current time after engine/diagnostics work.
        r3=e.inputs.get('r3',{})
        stop_phase=(e.fresh('r3',now) and r3.get('state')=='CONTROLLED_STOP'
                    and r3.get('phase') in CONTROLLED_HOME_PHASES and not r3.get('fault_latched'))
        perception_ready=(e.inputs.get('perception',{}).get('home_compute_ready') and e.fresh('nav',now)
                          if stop_phase else e.wait_goal_stale_since is None and e.perception_service_ready(now))
        owner=e.inputs.get('owner',{})
        readiness_checks=dict(physical=bool(self.physical),configuration=not self.blockers,
            perception_fresh=e.fresh('perception',now),perception_service=bool(perception_ready),
            owner_fresh=e.fresh('owner',now),owner_mission_capable=owner.get('mission_capable') is True,
            owner_feedback=owner.get('feedback_ready') is True,owner_target=owner.get('target_valid') is True,
            cancel_service=self.cancel.service_is_ready(),home_service=self.home.service_is_ready())
        readiness_checks['publisher_graph']=not self.publisher_cache.reason(time.monotonic_ns())
        publisher_counts={name:self.count_publishers(topic) for name,topic in self.topics.items()}
        readiness_checks.update({'publisher:'+name:count==1 for name,count in publisher_counts.items()})
        readiness_blockers=[name for name,valid in readiness_checks.items() if not valid]
        ready=not readiness_blockers
        if readiness_blockers!=getattr(self,'last_readiness_blockers',None):
            detail=dict(ready=ready,blockers=readiness_blockers,publisher_counts=publisher_counts,
                perception_reason=e.inputs.get('perception',{}).get('reason'),scene_error=self.scene_error)
            self.get_logger().info('MISSION_READINESS '+json.dumps(detail,ensure_ascii=False))
            if journal is not None:journal.put('readiness_change',**detail)
            self.last_readiness_blockers=list(readiness_blockers)
        timing.mark(prefix+'readiness')
        health=dict(observed_ns=int(now*1e9),session_id=e.session,
                    navigation_session_id=e.inputs.get('nav',{}).get('session_id',''),
                    goal_revision=e.revision,phase=e.state,ready=bool(ready),physical=bool(self.physical),base_locked=e.state in ARM_PHASES|TERMINAL,blockers=self.blockers,
                    scene_error=self.scene_error,readiness_blockers=readiness_blockers,publisher_counts=publisher_counts)
        if self.cfg.get('task_mode') == 'christmas':
            health.update(base_locked=True, task_mode='christmas', controller_session_id=e.r3_session,
                          owner_session_id=e.owner_session, box_plan_id=e.box_plan_id,
                          box_hold_q=e.box_hold_q,
                          manual_rl_allowed=e.state=='BOX_PUSH_READY' and ready and not e.hold_error(now))
        health['publisher_graph']=self.publisher_cache.status(time.monotonic_ns())
        health.update(return_request_ns=e.return_navigation.request_ns,
                      return_target=e.return_navigation.target(),
                      home_completed_ns=e.base_motion_window['home_completed_ns'],
                      arm_home_ready=e.fresh('owner',now) and e.inputs.get('owner',{}).get('arm_home_ready') is True)
        timing.health_observed_ns=health['observed_ns']
        health_message=String(data=json.dumps(health))
        timing.mark(prefix+'health_encode')
        self.health_pub.publish(health_message)
        timing.mark(prefix+'health_publish')
        self._last_health_decision_ns=health['observed_ns']
        timing.health_samples.append(dict(observed_ns=health['observed_ns'],stage=stage or 'engine',ready=bool(ready)))
        return now,ready

    ## @brief Yield a long coordinator tick to fresh supervision without a cached background keepalive.
    # @param timing Local wall/thread-CPU measurements and original health publication stamps.
    # @param stage Planning/health stage label retained in diagnostics.
    def health_checkpoint(self,timing,stage):
        """Yield long non-RT work to fresh supervision on this same executor.

        Check between bounded batches. Never run a background keepalive against
        cached permission. Each due checkpoint consumes the ordinary callbacks,
        refreshes a due graph observation, then reruns the same readiness gates.
        A single blocking operation can still expire the independent watchdog.
        """
        now_ns=time.monotonic_ns()
        period_ns=round(self.cfg['execution']['mission_health_ttl_s']*1e9/5)
        previous=getattr(self,'_last_health_decision_ns',None)
        if previous is not None and 0<=now_ns-previous<period_ns:return
        graph=getattr(self,'prioritized_graph_refresh',None)
        if graph is not None:
            observation=self.publisher_cache.observation
            if observation is None or now_ns-observation[0]>=round(graph[0]*1e9):graph[1]()
        for name,subscription in self.status_subscriptions.items():
            dispatch_pending(subscription,lambda msg,n=name:self.observe(n,msg,None))
        timing.mark(stage+'_health_inputs')
        self.publish_health(timing,stage)

    ## @brief Drain bounded input work, refresh supervision and advance the non-actuator mission engine.
    def tick(self):
        timing=TickTiming(scheduling=getattr(self,'short_journal',None) is not None)
        tick_started=time.monotonic();self.input_diagnostics.tick(tick_started)
        # Drain bounded queued source samples, never relax a freshness limit.
        for name,subscription in self.status_subscriptions.items():
            dispatch_pending(subscription,lambda msg,n=name:self.observe(n,msg,None))
            timing.mark("input_"+name)
        self.health_checkpoint(timing,'after_inputs')
        # A ready answer must not sit behind scene/TF history work. Receipts
        # and results retain their producer stamps and normal identity checks.
        dispatch_pending(getattr(self,'compute_receipt_subscription',None),lambda msg:self.compute_receipt(msg))
        dispatch_pending(getattr(self,'compute_result_subscription',None),lambda msg:self.result(msg))
        timing.mark('compute_early')
        self.health_checkpoint(timing,'after_compute_early')
        if self.native_leg_input is not None:
            dispatch_pending(self.native_leg_subscription,self.leg_batch)
        timing.mark("legs")
        self.health_checkpoint(timing,'after_legs')
        dispatch_pending(self.odometry_subscription,self.base)
        timing.mark("odometry")
        self.health_checkpoint(timing,'after_odometry')
        dispatch_pending(self.body_source.listener.tf_sub,self.body_source.listener.callback)
        timing.mark("tf")
        self.health_checkpoint(timing,'after_tf')
        self.refresh_scene()
        timing.mark("scene")
        self.health_checkpoint(timing,'after_scene')
        # Scene/TF batch processing may outlast a status lease. Consume samples
        # that actually arrived during that work before deciding freshness.
        # Keep producer stamps, graph identity and the normal callback checks.
        for name,subscription in self.status_subscriptions.items():
            dispatch_pending(subscription,lambda msg,n=name:self.observe(n,msg,None))
        dispatch_pending(getattr(self,'compute_receipt_subscription',None),lambda msg:self.compute_receipt(msg))
        dispatch_pending(getattr(self,'compute_result_subscription',None),lambda msg:self.result(msg))
        timing.mark("input_recheck")
        self.health_checkpoint(timing,'after_input_recheck')
        now=time.monotonic();e=self.engine
        effects=e.step(now,self.get_clock().now().nanoseconds) if self.physical and not self.blockers else e.drain()
        timing.mark('engine_step')
        journal=getattr(self,'short_journal',None)
        if e.stale_input_diagnostic is not None and not self.stale_fault_reported:
            detail=e.stale_input_diagnostic
            detail['callbacks']=self.input_diagnostics.snapshot(now)
            detail['scene_refresh_elapsed_s']=now-tick_started
            detail['session_id']=e.session
            self.get_logger().error('STALE_INPUT_DIAGNOSTIC '+json.dumps(detail,allow_nan=False))
            self.stale_fault_reported=True
        now,ready=self.publish_health(timing)
        if journal is not None:journal.transition(e,now)
        # X uses checked HOME, or the measured confirmed-scan HOME policy.
        # Owner acknowledges the HOME request, while R3 still waits for measured
        # HOME. B/fault cannot use this path and always revokes execution.
        if self.cancel_future is not None and self.cancel_future.done():
            try:self.owner_cancel_ack=self.cancel_future.result().success
            except Exception:self.owner_cancel_ack=False
            self.cancel_future=None
        owner=e.inputs.get('owner',{});r3=e.inputs.get('r3',{})
        if (self.physical and not self.blockers and e.fresh('r3',now)
                and r3.get('state')=='CONTROLLED_STOP' and r3.get('phase') in CONTROLLED_HOME_PHASES
                and not r3.get('fault_latched') and not self.owner_cancel_ack
                and self.cancel_future is None and now>=self.cancel_retry_at
                and self.cancel.service_is_ready() and not any(k=='cancel' for k,_ in effects)):
            self.cancel_future=self.cancel.call_async(Trigger.Request());self.cancel_retry_at=now+.5
        blocker=home_dispatch_blocker(e,now,physical=self.physical,blockers=self.blockers,
            cancel_ack=self.owner_cancel_ack,
            services_ready=self.cancel.service_is_ready() and self.home.service_is_ready(),
            unique_publishers=(not self.publisher_cache.reason(time.monotonic_ns())
                and all(self.count_publishers(topic)==1 for topic in self.topics.values())))
        if not blocker:
            try:stop_deadline=home_deadline(r3,time.monotonic_ns())
            except ValueError as error:blocker=str(error)
        if not blocker and not self.stop_home_attempted:
            self.stop_home_attempted=True
            e.request_id+=1
            self.stop_home=dict(id=e.request_id,session_id=e.session,navigation_session_id=e.inputs['nav']['session_id'],owner_session_id=owner['owner_session_id'],goal_revision=e.revision,operation='home',owner=owner,grasp_plan=None,scan_index=0,observed_ns=time.monotonic_ns(),stop_home_deadline_ns=stop_deadline,compute_deadline_ns=stop_deadline-5_000_000_000)
            scan=e.scan_home_plan()
            if scan is not None:
                self.stop_home.update(home_from_scan=True,grasp_plan=scan)
            self.home_dispatch.request=self.stop_home
        perception=e.inputs.get('perception',{})
        if self.home_dispatch.due(now,perception,not blocker):
            # Same request id: accepted work cannot be duplicated by a retry.
            self.stop_home['observed_ns']=time.monotonic_ns()
            self.stop_home['owner']=owner
            self.compute_pub.publish(String(data=json.dumps(self.stop_home)))
            self.home_dispatch.sent_at=now
        if r3.get('state')=='CONTROLLED_STOP':
            phase=self.stop_home_result or ('CALCULATING' if self.home_dispatch.accepted else
                'WAIT_COMPUTE_ACK' if self.home_dispatch.sent_at is not None else blocker)
            if self.home_dispatch.finished and owner.get('mission_id')==(self.home_dispatch.request or {}).get('id'):
                phase='OWNER_'+str(owner.get('mission_state','UNKNOWN'))
            detail=dict(phase=phase,blocker=blocker,owner_blocker=owner.get('mission_blocker',''),
                        r3_phase=r3.get('phase'),request_id=(self.home_dispatch.request or {}).get('id'))
            if detail!=self.stop_home_status:
                self.stop_home_status=detail
                self.get_logger().info('STOP_HOME '+json.dumps(detail,ensure_ascii=False))
                if journal is not None:journal.put('stop_home',**detail)
        for kind,data in effects:
            if kind in ('compute','trajectory') and not e.effect_current(kind,data):
                # A result ingested earlier in this tick may have lost its
                # pending request during the subsequent health/scene checks.
                if journal is not None:journal.put('effect_discarded',kind=kind,request_id=data.get('id'),reason='PENDING_REQUEST_REVOKED')
                continue
            if kind=='invalidate_navigation_goal':
                if self.invalidate_nav.service_is_ready():self.invalidate_nav.call_async(Trigger.Request())
            elif kind=='cancel_navigation':
                if self.cancel_nav.service_is_ready():self.cancel_nav.call_async(Trigger.Request())
            elif kind=='cancel':
                if self.cancel.service_is_ready():
                    self.owner_cancel_ack=False;self.cancel_future=self.cancel.call_async(Trigger.Request())
                if self.cancel_nav.service_is_ready():self.cancel_nav.call_async(Trigger.Request())
            elif ready:
                data['observed_ns']=time.monotonic_ns()
                if kind=='compute':
                    from mission.compute_admission import encode_request
                    encoded,data['observed_ns']=encode_request(data,time.monotonic_ns)
                    e.compute_dispatched(data,time.monotonic())
                    self.compute_pub.publish(String(data=encoded))
                elif kind=='return_navigation_goal':
                    goal=PointStamped();goal.header.frame_id='map'
                    goal.header.stamp=Time(nanoseconds=data['stamp_ns']).to_msg()
                    goal.point.x,goal.point.y,goal.point.z=map(float,data['target'])
                    self.return_goal_pub.publish(goal)
                elif kind=='trajectory':self.trajectory_pub.publish(String(data=encode_plan(data)))
            else:e.cancel(now,'MISSION_HEALTH_INVALID',True)
        timing.mark('effects_and_home')
        self.health_checkpoint(timing,'after_effects_and_home')
        now=time.monotonic()
        status=e.status(now)
        status['localization_diagnostics']=dict(tf_pair=dict(self.body_source.diagnostics),streams=self.scene_buffer.diagnostics(time.monotonic_ns()))
        status['callback_timing']=dict(tick_gap_s=self.input_diagnostics.tick_gap_s,
            max_tick_gap_s=self.input_diagnostics.max_tick_gap_s,
            tick_before_status_s=time.monotonic()-tick_started)
        status['stop_home']=self.stop_home_status
        if journal is not None:status['short_journal']=journal.status()
        status['gripper_observation']=self.grip_observer.status(time.monotonic_ns()) if self.grip_observer else {'state':'DISABLED'}
        status['gripper_observation']['error']=self.grip_error
        if self.grip_log is not None:
            status['gripper_observation']['recording']=dict(path=self.grip_log.path,error=self.grip_log.error,
                written=self.grip_log.written,dropped=self.grip_log.dropped)
        status['gripper_collision_policy']=dict(model='open_gripper_approximation',
            actual_opening_collision_free_guaranteed=False,
            retreat_physical_clearance_qualified=physical_retreat_qualified(self.cfg['collision']))
        status['payload_collision_enabled']=self.cfg['collision']['payload_enabled']
        status['environment_collision_enabled']=self.cfg['collision']['environment_enabled']
        if self.blockers or not self.physical:
            status.update(state='BLOCKED',reason='PHYSICAL_NOT_READY',blockers=self.blockers+([] if self.physical else ['read_only_launch']))
        status_message=String(data=json.dumps(status))
        timing.mark('status_encode')
        self.status_pub.publish(status_message)
        self.health_checkpoint(timing,'after_status')
        timing.finish(self)

## @brief Run the coordinator through the shared bounded ROS startup and cleanup adapter.
def main():
    from mission.ros_main import spin
    spin(Coordinator)
if __name__=='__main__':main()
