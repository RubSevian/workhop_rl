## @file ros_scene.py
# @brief Single ROS adapter for the common mechanical-base provider; publishes no TF.
"""Single ROS adapter for the common mechanical-base provider; publishes no TF."""
import hashlib
import json
import time
import threading
from collections import deque
from itertools import groupby
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener as BaseTransformListener, TransformException
from rclpy.qos import QoSProfile
from .scene import BodyPoseProvider
from .transforms import pose_matrix, rigid
from .subscription_batch import take_batch


## @brief Drain dynamic TF in bounded batches on the node's single-thread executor.
class TransformListener(BaseTransformListener):
    """Drain dynamic TF in bounded batches on the node's single-thread executor.

    Static TF retains the stock transient-local subscription. Every dynamic
    transform actually received is inserted in order, with its original stamp.
    """
    ## @brief Subscribe to bounded TF batches through the existing node and transform buffer.
    # @param buffer Existing transform buffer receiving measured TF messages.
    # @param node ROS node or compatible offline fixture providing the interfaces used by this helper.
    # @param depth Measured depth image retained with its capture timing.
    def __init__(self,buffer,node,depth=32):
        self.batch_limit=depth
        self.messages=0;self.callbacks=0;self.max_batch=0
        super().__init__(buffer,node,qos=QoSProfile(depth=depth))

    ## @brief Drain currently queued TF messages up to the configured per-callback bound.
    # @param data Status/measurement mapping accepted by the surrounding adapter.
    def callback(self,data):
        batch=take_batch(self.tf_sub,data,self.batch_limit)
        self.callbacks+=1;self.messages+=len(batch);self.max_batch=max(self.max_batch,len(batch))
        for message in batch:super().callback(message)


## @brief Convert a stamped ROS transform to the validated homogeneous-matrix representation.
# @param message Received message or diagnostic text consumed by this adapter. Reads `translation`,
#   `rotation`.
# @return The result produced by `pose_matrix` after the preceding validation/projection steps.
def transform_matrix(message):
    p,q=message.translation,message.rotation
    return pose_matrix([p.x,p.y,p.z,q.x,q.y,q.z,q.w])


## @brief Reject this revision, without invalidating another verified fresh pair.
class PairCandidateMismatch(ValueError):
    """Reject this revision, without invalidating another verified fresh pair."""


## @brief Retain measured body TF revisions and separate host receipt timestamps for exact pairing.
class BodyTransformBuffer(Buffer):
    ## @brief Create bounded transform storage and its receipt-time metadata lock.
    # @param capacity Maximum retained number of samples or entries.
    def __init__(self,capacity):
        super().__init__()
        self.samples=deque(maxlen=capacity)
        self._received={}
        self._received_lock=threading.RLock()

    ## @brief Resolve the requested body transform using the existing TF-core lookup path.
    # @param target_frame Requested destination coordinate frame.
    # @param source_frame Original coordinate frame of the requested transform.
    # @param time Requested original transform measurement time.
    # @param timeout Optional bounded lookup timeout; no source timestamps are renewed.
    # @return The result produced by `super().lookup_transform` after the preceding validation/projection
    #   steps. The result produced by `self.lookup_transform_core` after the preceding validation/projection
    #   steps.
    def lookup_transform(self,target_frame,source_frame,time,timeout=None):
        # Jazzy's zero-timeout wrapper runs can_transform and then performs
        # the same lookup again regardless of that result. The native lookup
        # already raises the original TF exception when data is unavailable.
        # Scene selection never waits; explicit waiting callers retain the
        # standard Buffer behavior. No transform or timestamp is cached here.
        if timeout is not None and timeout.nanoseconds!=0:
            return super().lookup_transform(target_frame,source_frame,time,timeout)
        return self.lookup_transform_core(target_frame,source_frame,time)

    ## @brief Build the identity key from one transform measurement stamp and frame pair.
    # @param transform Stamped rigid transform whose original measurement identity is retained.
    # @return Tuple of `transform.header.stamp.sec * 10 ** 9 + transform.header.stamp.nanosec`,
    #   `transform.header.frame_id`, `transform.child_frame_id`.
    @staticmethod
    def sample_key(transform):
        return (transform.header.stamp.sec*10**9+transform.header.stamp.nanosec,
                transform.header.frame_id,transform.child_frame_id)

    ## @brief Read the original host receipt time retained for the selected transform key.
    # @param key Retained field or transform-sample identity selecting the requested evidence.
    # @return The result produced by `self._received.get` after the preceding validation/projection steps.
    def received_at(self,key):
        with self._received_lock:return self._received.get(key)

    ## @brief Count retained transform receipt records without manufacturing new measurements.
    # @return Computed numeric value in the units of the corresponding input fields.
    def received_count(self):
        with self._received_lock:return len(self._received)

    ## @brief Store one measured TF revision and its actual host receipt metadata.
    # @param transform Stamped rigid transform whose original measurement identity is retained.
    # @param authority Producer identifier retained for transform bookkeeping.
    def set_transform(self,transform,authority):
        super().set_transform(transform,authority)
        if transform.child_frame_id=='aft_mapped' and transform.header.frame_id in ('map','camera_init'):
            with self._received_lock:
                if len(self.samples)==self.samples.maxlen:
                    old=self.samples[0];key=self.sample_key(old)
                    # Evict a revision only if it still owns the latest entry.
                    if self._received.get(key) is old:self._received.pop(key)
                self.samples.append(transform)
                self._received[self.sample_key(transform)]=transform


## @brief Persist useful changes, with bounded logging during flapping inputs.
# @param node ROS node or compatible offline fixture providing the interfaces used by this helper.
# @param reason Retained diagnostic/rejection reason code.
def report_scene(node,reason):
    """Persist useful changes, with bounded logging during flapping inputs."""
    now=time.monotonic()
    from .terminal_status import scene_status_line
    if (reason!=getattr(node,'_logged_scene_reason',None)
            and now-getattr(node,'_scene_log_time',float('-inf'))>=node.cfg['execution']['diagnostic_log_interval_s']):
        node._logged_scene_reason=reason;node._scene_log_time=now
        journal=getattr(node,'short_journal',None)
        if journal is not None and reason.startswith('SCENE_SNAPSHOT_STALE:'):
            journal.put('scene_freshness',reason=reason,
                streams=node.scene_buffer.diagnostics(time.monotonic_ns()),
                tf_pair=dict(node.body_source.diagnostics),
                arm_max_age_s=node.cfg['limits']['arm_age_s'],
                tick_gap_s=getattr(node,'tick_gap_s',None),
                previous_tick_s=getattr(node,'last_tick_duration_s',None))
        if node.cfg['execution'].get('short_journal_enabled',False):
            node.get_logger().info(scene_status_line(reason))
            return
        node.get_logger().info('Scene readiness '+json.dumps(dict(reason=reason,
            tf_pair=node.body_source.diagnostics,streams=node.scene_buffer.diagnostics(time.monotonic_ns()))))


## @brief Pair measured odometry and TF within one authoritative navigation/localization epoch.
class ROSBodySource:
    ## @brief Create the bounded odometry/TF histories and configured measured-pose provider.
    # @param node ROS node or compatible offline fixture providing the interfaces used by this helper.
    # @param cfg Validated mission configuration containing the limits and operation settings used here.
    #   Reads `frames`.
    def __init__(self,node,cfg):
        self.node,self.cfg=node,cfg
        self.buffer=BodyTransformBuffer(cfg['frames']['odometry_buffer_size'])
        self.listener=TransformListener(self.buffer,node,cfg['frames']['scene_receive_depth'])
        self.provider=BodyPoseProvider(cfg)
        self.pending=deque(maxlen=cfg['frames']['odometry_buffer_size'])
        self.last_input_stamp=0;self.input_fault=''
        self.last_clock_interval=None
        self.diagnostics=dict(reason='ODOMETRY_MISSING',detail='',queued=0,
                              latest_odom_stamp_ns=None,latest_tf_stamp_ns=None,
                              selected_stamp_ns=None,selected_age_s=None)
        self.receive_stats=dict(callbacks=0,messages=0,max_batch=0)

    ## @brief Retain a bounded causal odometry batch before choosing a measured TF pair.
    # @param subscription Existing ROS subscription handle; no new graph owner is created.
    # @param first Already-received first sample retained at the start of this bounded batch.
    def push_batch(self,subscription,first):
        batch=take_batch(subscription,first,self.cfg['frames']['scene_receive_depth'])
        self.receive_stats['callbacks']+=1
        self.receive_stats['messages']+=len(batch)
        self.receive_stats['max_batch']=max(self.receive_stats['max_batch'],len(batch))
        for message in batch:self.push(message)

    ## @brief Queue one original odometry message without renewing its header timestamp.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative. Reads
    #   `header`.
    def push(self,msg):
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if stamp<=0:self.input_fault='ODOMETRY_STAMP_INVALID';return
        if stamp<self.last_input_stamp:self.input_fault='ODOMETRY_TIME_RESET';return
        # Point-LIO can publish corrected poses at the same stamp. Preserve
        # those revisions; arrival does not change measurement freshness.
        self.last_input_stamp=stamp;self.pending.append(msg)

    ## @brief Retain intermediate verified poses, in measurement order.
    # @param navigation_session_id Navigation/localization session owning the measured pose.
    # @return Ordered list of zero entries. The computed or retained `result` value.
    # @throws ValueError when the explicit error branch is reached.
    def select_many(self,navigation_session_id):
        """Retain intermediate verified poses, in measurement order.

        Reserve one selection for a current exact pair. Historical work has a
        cooperative time budget; it must never starve live readiness. No waiting
        for future TF. One executor-owned owner observation covers the batch.
        """
        result=[];history_pairs=0;live_added=False;fallbacks=0;started=time.monotonic_ns()
        limit=self.cfg['frames']['scene_pair_batch_size']
        budget=round(self.cfg['frames']['scene_pair_batch_budget_s']*1e9)
        if self.input_fault:
            self.provider.fault=self.input_fault
            raise ValueError(self.input_fault)
        if self.provider.fault:raise ValueError(self.provider.fault)
        if self.provider.last and self.last_input_stamp<=self.provider.last.ros_ns:return []
        self._batch_odom_owner=tuple(self.owner_endpoints())
        try:
            if self.provider.last is None:
                # Bootstrap at a current pair; no camera history existed yet.
                body=self.select(navigation_session_id)
                if body is not None:result.append(body);live_added=True
            else:
                for _ in range(max(0,limit-1)):
                    if time.monotonic_ns()-started>=budget:break
                    try:body=self.select(navigation_session_id,oldest_first=True)
                    except ValueError as error:
                        # A historical sample can expire inside a descheduled
                        # lookup. It cannot prevent checking a current sample.
                        # Latched discontinuity/epoch/time-reset faults remain.
                        if str(error)!='BODY_TF_STALE_OR_UNBOUND' or self.provider.fault:raise
                        break
                    if body is None:break
                    result.append(body);history_pairs+=1
                # Mandatory even when the history budget expired. Advancing
                # through old usable pairs alone can lag forever under load.
                body=self.select(navigation_session_id)
                if body is not None:
                    fallbacks=int(not result)
                    result.append(body);live_added=True
        finally:self._batch_odom_owner=None
        last=self.provider.last
        self.diagnostics['scene_batch']=dict(count=len(result),elapsed_s=(time.monotonic_ns()-started)/1e9,
            limit=limit,budget_s=budget/1e9,current_pair_fallbacks=fallbacks,
            history_pairs=history_pairs,live_pair_added=live_added,
            selected_to_latest_odom_s=None if last is None else (self.last_input_stamp-last.ros_ns)/1e9)
        return result

    ## @brief Choose the newest available same-time pair, never renew its stamp.
    # @param navigation_session_id Navigation/localization session owning the measured pose.
    # @param oldest_first Whether to select verified pose pairs in causal oldest-first order instead of
    #   newest-first.
    # @return One newly admitted measured BodyPose with matching original odometry/TF identity, or None
    #   while no eligible coherent pair is available.
    # @throws ValueError when the explicit error branch is reached.
    def select(self,navigation_session_id,*,oldest_first=False):
        """Choose the newest available same-time pair, never renew its stamp."""
        if self.input_fault:
            self.provider.fault=self.input_fault
            raise ValueError(self.input_fault)
        if self.provider.fault:raise ValueError(self.provider.fault)
        ros_now=self.node.get_clock().now().nanoseconds
        history=int(self.cfg['frames']['odometry_history_s']*1e9)
        # Converted poses already live in SceneBuffer. select() never revisits
        # stamps <= provider.last; retaining them here rebuilds/sorts the same
        # history for every pair in a batch. Preserve all unconsumed revisions.
        consumed=self.provider.last.ros_ns if self.provider.last else 0
        while self.pending:
            stamp=self.pending[0].header.stamp.sec*10**9+self.pending[0].header.stamp.nanosec
            if stamp>consumed and ros_now-stamp<=history:break
            self.pending.popleft()
        d=self.diagnostics
        d.update(queued=len(self.pending),latest_odom_stamp_ns=self.last_input_stamp or None)
        d['odometry_receive']=dict(self.receive_stats)
        # Mocked listeners in offline TF tests have no integer counters.
        if type(getattr(self.listener,'messages',None)) is int:
            d['tf_receive']=dict(callbacks=self.listener.callbacks,
                messages=self.listener.messages,max_batch=self.listener.max_batch)
        if self.provider.last:
            d['selected_age_s']=(time.monotonic_ns()-self.provider.last.mono_ns)/1e9
        if not self.pending:
            if self.provider.last is None or self.last_input_stamp>consumed:
                d.update(reason='ODOMETRY_MISSING_OR_STALE',detail='')
            return None
        if not navigation_session_id:d.update(reason='BODY_NAV_SESSION_MISSING',detail='');return None
        newest=self.pending[-1].header.stamp
        newest_ns=newest.sec*10**9+newest.nanosec
        if self.provider.last and newest_ns<=self.provider.last.ros_ns:
            # The full search below already skips these stamps. Avoid repeated
            # TF lookups/history indexing between new odometry measurements.
            return None
        try:
            latest=self.buffer.lookup_transform('map','vehicle',Time())
        except TransformException as error:
            d.update(reason='BODY_TF_WAITING',detail=str(error));return None
        latest_stamp=latest.header.stamp.sec*10**9+latest.header.stamp.nanosec
        d['latest_tf_stamp_ns']=latest_stamp
        attempts=0
        indexed=self.cfg['frames']['tf_index_enabled']
        received=None if indexed else {self.buffer.sample_key(t):t for t in self.buffer.samples}
        d.update(tf_samples=self.buffer.received_count() if indexed else len(received),candidate_reason='',candidate_position_error_m=None,candidate_quaternion_error=None,
                 using_previous_pair=self.provider.last is not None)
        d.update(reason='BODY_TF_WAITING',detail='No fresh odometry with an available TF')
        messages=reversed(self.pending)
        if oldest_first:
            # push() enforces timestamp order. Group only the visited stamps,
            # trying their newest revisions first without sorting the queue.
            groups=groupby(self.pending,lambda msg:msg.header.stamp.sec*10**9+msg.header.stamp.nanosec)
            messages=(msg for _,revisions in groups for msg in reversed(list(revisions)))
        for msg in messages:
            stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            if stamp>latest_stamp:continue
            if self.provider.last and stamp<=self.provider.last.ros_ns:
                if oldest_first:continue
                break
            if not 0<=(ros_now-stamp)/1e9<=self.cfg['limits']['sensor_age_s']:continue
            key=(stamp,msg.header.frame_id,msg.child_frame_id)
            actual=self.buffer.received_at(key) if indexed else received.get(key)
            if actual is None:continue # lookup alone could interpolate a missing sample
            p,q=msg.pose.pose.position,msg.pose.pose.orientation
            expected=pose_matrix([p.x,p.y,p.z,q.x,q.y,q.z,q.w])
            matrix=transform_matrix(actual.transform)
            a=Rotation.from_matrix(matrix[:3,:3]).as_quat();b=Rotation.from_matrix(expected[:3,:3]).as_quat()
            pe=float(np.max(np.abs(matrix[:3,3]-expected[:3,3])))
            qe=float(min(np.max(np.abs(a-b)),np.max(np.abs(a+b))))
            if pe>self.cfg['limits']['tf_position_tolerance_m'] or qe>self.cfg['limits']['tf_quaternion_tolerance']:
                d.update(candidate_reason='TF_ODOMETRY_REVISION_MISMATCH',candidate_position_error_m=pe,candidate_quaternion_error=qe)
                continue
            attempts+=1
            try:
                body=self.read(msg,navigation_session_id)
            except (TransformException,PairCandidateMismatch) as error:
                d.update(reason='BODY_TF_WAITING',detail=str(error))
                d['candidate_reason']=str(error)
                if attempts>=self.cfg['frames']['tf_lookup_attempts_per_tick']:break
                continue
            if body:
                d.update(reason='READY',detail='',selected_stamp_ns=body.ros_ns,
                         using_previous_pair=False,
                         selected_age_s=(time.monotonic_ns()-body.mono_ns)/1e9)
                return body
        return None

    ## @brief Read the current authoritative odometry publisher identities from the existing endpoint cache.
    # @return The result produced by `self.node.get_publishers_info_by_topic` after the preceding
    #   validation/projection steps. The result produced by `cache.endpoints` after the preceding
    #   validation/projection steps.
    # @throws ValueError when the explicit error branch is reached.
    def owner_endpoints(self):
        cache=getattr(self,'owner_cache',None)
        if cache is None:return self.node.get_publishers_info_by_topic('/state_estimation')
        now=time.monotonic_ns();reason=cache.reason(now,'/state_estimation')
        if reason:raise ValueError(reason)
        return cache.endpoints('/state_estimation',now)

    ## @brief Read the requested source through the configured adapter without inventing a new measurement
    #   timestamp.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative. Reads
    #   `header`, `child_frame_id`, `pose`.
    # @param navigation_session_id Navigation/localization session owning the measured pose.
    # @return The computed or retained `body` value.
    # @throws ValueError when `ODOMETRY_STAMP_INVALID`.
    # @throws ValueError when `ODOMETRY_FRAME_MISMATCH`.
    # @throws ValueError when `ODOMETRY_OWNER_NOT_UNIQUE`.
    # @throws PairCandidateMismatch when `TF_STAMP_OR_FRAME_MISMATCH`.
    # @throws PairCandidateMismatch when `TF_ODOMETRY_REVISION_MISMATCH`.
    def read(self,msg,navigation_session_id):
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if stamp<=0:raise ValueError('ODOMETRY_STAMP_INVALID')
        if msg.header.frame_id not in ('map','camera_init') or msg.child_frame_id!='aft_mapped':
            raise ValueError('ODOMETRY_FRAME_MISMATCH')
        odom=getattr(self,'_batch_odom_owner',None)
        if odom is None:odom=self.owner_endpoints()
        if len(odom)!=1:raise ValueError('ODOMETRY_OWNER_NOT_UNIQUE')
        # Epoch follows the odometry owner and the two fixed edges used here.
        # Unrelated /tf writers (including late discovery) do not change frames.
        # Timestamped lookups below still require the actual transform chain.
        graph=[bytes(odom[0].endpoint_gid)]
        at=Time(nanoseconds=stamp)
        vehicle=self.buffer.lookup_transform('map','vehicle',at)
        state=self.buffer.lookup_transform('map','aft_mapped',at)
        map_camera_init=transform_matrix(self.buffer.lookup_transform('map','camera_init',at).transform)
        aft_vehicle=transform_matrix(self.buffer.lookup_transform('aft_mapped','vehicle',at).transform)
        for fixed in (map_camera_init,aft_vehicle):
            graph.append(np.round(fixed,12).tobytes())
        revision=hashlib.sha256(b'|'.join(graph)).hexdigest()
        if (vehicle.header.frame_id!='map' or vehicle.child_frame_id!='vehicle'
                or vehicle.header.stamp!=msg.header.stamp or state.header.stamp!=msg.header.stamp):
            raise PairCandidateMismatch('TF_STAMP_OR_FRAME_MISMATCH')
        p,q=msg.pose.pose.position,msg.pose.pose.orientation
        expected=pose_matrix([p.x,p.y,p.z,q.x,q.y,q.z,q.w])
        if msg.header.frame_id!='map':
            expected=map_camera_init@expected
        actual=transform_matrix(state.transform)
        a=Rotation.from_matrix(actual[:3,:3]).as_quat();b=Rotation.from_matrix(expected[:3,:3]).as_quat()
        if (np.max(np.abs(actual[:3,3]-expected[:3,3]))>self.cfg['limits']['tf_position_tolerance_m']
                or min(np.max(np.abs(a-b)),np.max(np.abs(a+b)))>self.cfg['limits']['tf_quaternion_tolerance']):
            raise PairCandidateMismatch('TF_ODOMETRY_REVISION_MISMATCH')
        # A thread can be descheduled between clock reads. Bracket ROS time,
        # rather than treating two sequential reads as simultaneous. Use the
        # narrowest of three bounded attempts; never retry until success.
        samples=[]
        for _ in range(3):
            before=time.monotonic_ns();ros_now=self.node.get_clock().now().nanoseconds
            after=time.monotonic_ns()
            samples.append((after-before,before-(ros_now-stamp),after-(ros_now-stamp)))
        span,lower,upper=min(samples,key=lambda item:item[0])
        self.diagnostics['clock_sample_span_ns']=span
        self.diagnostics.update(clock_measurement_lower_ns=lower,clock_measurement_upper_ns=upper)
        if span>round(self.cfg['frames']['max_state_skew_s']*1e9):
            raise PairCandidateMismatch('BODY_CLOCK_SAMPLE_UNCERTAIN')
        previous=self.last_clock_interval
        if previous and stamp>previous[0] and lower<=previous[2] and upper>=previous[1]:
            # Measurement order is not proved by overlapping intervals. Keep
            # the previous pair with its ORIGINAL age; no timestamp clamping.
            raise PairCandidateMismatch('BODY_CLOCK_SAMPLE_UNCERTAIN')
        body=self.provider.observe(rigid(transform_matrix(vehicle.transform)),stamp,
            (lower+upper)//2,time.monotonic_ns(),navigation_session_id,revision)
        if body:self.last_clock_interval=(stamp,lower,upper)
        return body
