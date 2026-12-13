## @file scene.py
# @brief Shared stamped mechanical-base and coherent scene contracts; no ROS/SDK.
"""Shared stamped mechanical-base and coherent scene contracts; no ROS/SDK."""
from collections import deque
from dataclasses import dataclass, asdict
import numpy as np
from scipy.spatial.transform import Rotation
from .transforms import rigid, xyzrpy, fixed_joint


## @brief Convert a validated homogeneous transform into XYZ and quaternion pose coordinates.
# @param t Finite rigid 4x4 transform with translation in metres.
# @return Pose as [x,y,z,qx,qy,qz,qw], with translation in metres and a unit quaternion.
def matrix_pose(t):
    t=rigid(t)
    return [*t[:3,3].tolist(), *Rotation.from_matrix(t[:3,:3]).as_quat().tolist()]


## @brief Measure translation and rotation differences between two rigid poses.
# @param a First finite rigid 4x4 pose in a common parent frame.
# @param b Second finite rigid 4x4 pose in the same parent frame.
# @return Pair (translation separation in metres, relative rotation magnitude in radians).
def distance(a,b):
    a,b=rigid(a),rigid(b)
    return float(np.linalg.norm(a[:3,3]-b[:3,3])), float(Rotation.from_matrix(a[:3,:3].T@b[:3,:3]).magnitude())


## @brief Keep the configured measured body, vehicle and arm-mount frame relationship.
class FrameChain:
    """The same T_map_B provider for coordinator, perception and collision."""
    ## @brief Validate and retain the configured fixed transforms between vehicle, body and arm mount.
    # @param cfg Validated mission configuration containing the limits and operation settings used here.
    #   Reads `frames`, `paths`.
    def __init__(self,cfg):
        self.vehicle_mount=cfg['frames']['vehicle_to_mount']
        self.body_mount=fixed_joint(cfg['paths']['full_urdf'],'go2_to_rars01_mount')
        self.mount_arm=fixed_joint(cfg['paths']['arm_description'],'arm_mount_to_base_link')
        # These calibration transforms are immutable for this provider/session.
        self.vehicle_body=xyzrpy(self.vehicle_mount)@np.linalg.inv(self.body_mount)

    ## @brief Resolve the body transform from the measured map-to-vehicle transform.
    # @param map_vehicle Homogeneous transform from vehicle coordinates into the map frame.
    # @return The result produced by `rigid` after the preceding validation/projection steps.
    def body(self,map_vehicle):
        # No analytical-candidate or identity fallback in a physical profile.
        return rigid(rigid(map_vehicle)@self.vehicle_body)

    ## @brief Resolve the arm-base transform from the measured map-to-vehicle transform.
    # @param map_vehicle Homogeneous transform from vehicle coordinates into the map frame.
    # @return The result produced by `rigid` after the preceding validation/projection steps.
    def arm(self,map_vehicle):
        return rigid(self.body(map_vehicle)@self.body_mount@self.mount_arm)


## @brief Carry one measured body/vehicle pose with separate ROS and host-monotonic timestamps.
@dataclass(frozen=True)
class BodyPose:
    ros_ns: int
    mono_ns: int
    navigation_session_id: str
    tf_revision: str
    map_vehicle: list
    map_body: list
    frame: str = 'base'
    world_frame: str = 'map'

    ## @brief Project the retained value object into its transport/diagnostic mapping.
    # @return New dictionary with `ros_ns`, `mono_ns`, `navigation_session_id`, `tf_revision`,
    #   `map_vehicle`, `map_body`, `frame`, `world_frame` fields.
    def data(self):
        # Provider owns validated list matrices. Copy their rows explicitly;
        # recursive dataclass/deepcopy traversal at every tick adds no safety.
        return dict(ros_ns=self.ros_ns,mono_ns=self.mono_ns,
            navigation_session_id=self.navigation_session_id,tf_revision=self.tf_revision,
            map_vehicle=[row[:] for row in self.map_vehicle],map_body=[row[:] for row in self.map_body],
            frame=self.frame,world_frame=self.world_frame)


## @brief Validate measured pose continuity and retain its navigation/TF epoch identity.
class BodyPoseProvider:
    ## @brief Bind frame-chain and source-continuity limits to an empty measured-pose history.
    # @param cfg Validated mission configuration containing the limits and operation settings used here.
    def __init__(self,cfg):
        self.cfg=cfg;self.chain=FrameChain(cfg);self.last=None;self.fault=''

    ## @brief Validate and retain measured pose continuity within a navigation/TF epoch.
    # @param map_vehicle Homogeneous transform from vehicle coordinates into the map frame.
    # @param ros_ns ROS clock time in nanoseconds, distinct from host-monotonic receipt time.
    # @param mono_ns Original host MONOTONIC measurement/receipt time in nanoseconds.
    # @param now_ns Current host MONOTONIC time in nanoseconds.
    # @param navigation_session_id Navigation/localization session owning the measured pose.
    # @param tf_revision Identity of the measured transform-chain epoch.
    # @return Newly retained BodyPose with original timestamps and localization identity; None for a
    #   duplicate ROS stamp. Invalid ages, ordering or continuity raise errors.
    # @throws ValueError when the explicit error branch is reached.
    # @throws ValueError when `BODY_TF_STALE_OR_UNBOUND`.
    def observe(self,map_vehicle,ros_ns,mono_ns,now_ns,navigation_session_id,tf_revision):
        if self.fault:raise ValueError(self.fault)
        if (type(ros_ns) is not int or ros_ns<=0 or type(mono_ns) is not int
                or not 0<=(now_ns-mono_ns)/1e9<=self.cfg['limits']['sensor_age_s']
                or not navigation_session_id or not tf_revision):
            raise ValueError('BODY_TF_STALE_OR_UNBOUND')
        body=self.chain.body(map_vehicle)
        if self.last:
            previous=self.last
            if ros_ns==previous.ros_ns:return None # duplicate cannot renew freshness
            if ros_ns<previous.ros_ns or mono_ns<=previous.mono_ns:
                self.fault='ODOMETRY_TIME_RESET'
            elif (navigation_session_id!=previous.navigation_session_id or tf_revision!=previous.tf_revision):
                self.fault='BODY_TF_EPOCH_CHANGED'
            else:
                pe,re=distance(previous.map_body,body)
                if pe>self.cfg['frames']['continuity_translation_m'] or re>self.cfg['frames']['continuity_rotation_rad']:
                    self.fault='ODOMETRY_DISCONTINUITY'
            if self.fault:raise ValueError(self.fault)
        self.last=BodyPose(ros_ns,mono_ns,navigation_session_id,tf_revision,
                           rigid(map_vehicle).tolist(),body.tolist())
        return self.last


## @brief Pair measured body pose, arm feedback and leg joints with their original source stamps.
@dataclass(frozen=True)
class SceneSnapshot:
    body: BodyPose
    q7: tuple
    legs: tuple
    feedback_ns: int
    legs_ns: int
    owner_session_id: str
    live_feedback_ns: int = None
    live_legs_ns: int = None
    capture_support: dict = None

    ## @brief Project the retained value object into its transport/diagnostic mapping.
    # @return The computed or retained `value` value.
    def data(self):
        value=dict(body=self.body.data(),q7=tuple(self.q7),legs=tuple(self.legs),
            feedback_ns=self.feedback_ns,legs_ns=self.legs_ns,owner_session_id=self.owner_session_id,
            live_feedback_ns=self.feedback_ns if self.live_feedback_ns is None else self.live_feedback_ns,
            live_legs_ns=self.legs_ns if self.live_legs_ns is None else self.live_legs_ns,
            frame='base',world_frame='map',anchor_ns=self.body.mono_ns)
        if self.capture_support is not None:
            import copy
            value['capture_support']=copy.deepcopy(self.capture_support)
        return value


## @brief Validate scene dimensions, source ages, sessions and supported camera timing.
# @param scene Coherent measured body, arm and leg geometry with original source stamps.
# @param cfg Validated mission configuration containing the limits and operation settings used here. Reads
#   `limits`, `frames`.
# @param now_ns Current host MONOTONIC time in nanoseconds.
# @param nav_session Expected navigation/localization session identity.
# @param owner_session Expected arm-owner session identity.
# @param camera Camera acquisition interface owned by the surrounding lifecycle/pump.
# @throws ValueError when `CAMERA_CAPTURE_SUPPORT_MISSING`.
# @throws ValueError when `SCENE_EPOCH_OR_FRAME_MISMATCH`.
# @throws ValueError when `INVALID_SCENE_JOINTS`.
# @throws ValueError when `SCENE_SNAPSHOT_STALE:body`.
# @throws ValueError when the explicit error branch is reached.
def validate_scene_data(scene,cfg,now_ns,nav_session,owner_session,*,camera=False):
    # Camera tolerance requires an explicit observation-only caller. A support
    # marker in a payload never widens collision/motion admission by itself.
    if camera and 'capture_support' not in scene:raise ValueError('CAMERA_CAPTURE_SUPPORT_MISSING')
    if 'capture_support' in scene:
        from .capture_scene import validate_capture_support
        validate_capture_support(scene,cfg,now_ns)
    body=scene['body']
    if (body['frame']!='base' or body['world_frame']!='map'
            or body['navigation_session_id']!=nav_session or not body['tf_revision']
            or scene['owner_session_id']!=owner_session):raise ValueError('SCENE_EPOCH_OR_FRAME_MISMATCH')
    rigid(body['map_body']);rigid(body['map_vehicle'])
    if (np.asarray(scene['q7']).shape!=(7,) or np.asarray(scene['legs']).shape!=(12,)
            or not np.isfinite([*scene['q7'],*scene['legs']]).all()):raise ValueError('INVALID_SCENE_JOINTS')
    stamps=[body['mono_ns'],scene['feedback_ns'],scene['legs_ns']]
    if type(stamps[0]) is not int or not 0<=(now_ns-stamps[0])/1e9<=cfg['limits']['sensor_age_s']:
        raise ValueError('SCENE_SNAPSHOT_STALE:body')
    for name,key in (('feedback_ns','live_feedback_ns'),('legs_ns','live_legs_ns')):
        stamp=scene.get(key,scene[name])
        ttl=cfg['limits'].get('legs_age_s',cfg['limits']['arm_age_s']) if name=='legs_ns' else cfg['limits']['arm_age_s']
        if type(stamp) is not int or not 0<=(now_ns-stamp)/1e9<=ttl:
            raise ValueError('SCENE_SNAPSHOT_STALE:'+key)
    if any(type(stamp) is not int or stamp<=0 or stamp>now_ns for stamp in stamps):
        raise ValueError('SCENE_SNAPSHOT_STALE:historical')
    skew_limit=cfg['frames']['camera_joint_skew_s'] if camera else cfg['frames']['max_state_skew_s']
    if (max(stamps)-min(stamps))/1e9>skew_limit:raise ValueError('SCENE_SNAPSHOT_SKEW')


## @brief Select coherent measured body, arm and leg history without renewing their stamps.
class SceneBuffer:
    """Histories are copied under the caller's lock; all picks are causal."""
    ## @brief Create bounded measured body, arm and leg histories with separate readiness-cache state.
    # @param cfg Validated mission configuration containing the limits and operation settings used here.
    def __init__(self,cfg):
        self.cfg=cfg;self.bodies=deque(maxlen=400);self.arms=deque(maxlen=400);self.legs=deque(maxlen=1000)
        self.selection={}
        self._readiness=None
        self._readiness_key=None
        self.readiness_stats=dict(rebuilds=0,reused=0)

    ## @brief Discard cached readiness evidence without modifying measurement history.
    def invalidate_readiness(self):
        self._readiness=None
        self._readiness_key=None

    ## @brief Require current arm and leg receipts in addition to the selected measured geometry.
    # @param now_ns Current host MONOTONIC time in nanoseconds.
    # @throws ValueError when the explicit error branch is reached.
    def _check_live_streams(self,now_ns):
        for name,stream in (('arm',self.arms),('legs',self.legs)):
            ttl=self.cfg['limits'].get('legs_age_s',self.cfg['limits']['arm_age_s']) if name=='legs' else self.cfg['limits']['arm_age_s']
            if not stream or not 0<=(now_ns-stream[-1][0])/1e9<=ttl:
                raise ValueError('SCENE_SNAPSHOT_STALE:live_'+name)

    ## @brief Reuse a previously proven measured tuple for health while keeping execution snapshots
    #   separate.
    # @param now_ns Current host MONOTONIC time in nanoseconds.
    # @return The result produced by `SceneSnapshot` after the preceding validation/projection steps.
    # @throws ValueError when `SCENE_SNAPSHOT_STALE:body`.
    def readiness(self,now_ns):
        """Reuse a proven tuple for health only; execution uses snapshot().

        The tuple is tied to the newest measured body and owner epoch. New
        live joint receipts renew STREAM health, never the tuple's timestamps.
        Missing/incomplete tuples are retried as data arrives. Native source
        replacement explicitly invalidates this cache.
        """
        self._check_live_streams(now_ns)
        key=(id(self.bodies[-1]) if self.bodies else None,self.arms[-1][2])
        cached=self._readiness
        if (cached is None or key!=self._readiness_key
                or (self.bodies and cached.body is not self.bodies[-1])):
            cached=self.snapshot(now_ns)
            self._readiness=cached
            self._readiness_key=key
            self.readiness_stats['rebuilds']+=1
        else:
            if not 0<=(now_ns-cached.body.mono_ns)/1e9<=self.cfg['limits']['sensor_age_s']:
                raise ValueError('SCENE_SNAPSHOT_STALE:body')
            self.readiness_stats['reused']+=1
        # The returned measured tuple keeps its original causal joint samples.
        return SceneSnapshot(cached.body,cached.q7,cached.legs,cached.feedback_ns,
            cached.legs_ns,cached.owner_session_id,self.arms[-1][0],self.legs[-1][0])

    ## @brief Append a measured arm-joint sample with its original owner identity and receipt time.
    # @param q Measured or candidate joint-angle vector in radians.
    # @param stamp Original source timestamp retained by the surrounding adapter.
    # @param owner Measured arm-owner status, including feedback validity, sessions and grip evidence.
    # @throws ValueError when `INVALID_ARM_SNAPSHOT`.
    def arm(self,q,stamp,owner):
        q=np.asarray(q,dtype=float)
        if q.shape!=(7,) or not np.isfinite(q).all() or not owner or type(stamp) is not int or stamp<=0:raise ValueError('INVALID_ARM_SNAPSHOT')
        if not self.arms or stamp>self.arms[-1][0]:self.arms.append((stamp,tuple(q),owner))

    ## @brief Append a measured twelve-joint leg sample with its original receipt time.
    # @param q Measured or candidate joint-angle vector in radians.
    # @param stamp Original source timestamp retained by the surrounding adapter.
    # @throws ValueError when `INVALID_LEG_SNAPSHOT`.
    def leg(self,q,stamp):
        q=np.asarray(q,dtype=float)
        if q.shape!=(12,) or not np.isfinite(q).all() or type(stamp) is not int or stamp<=0:raise ValueError('INVALID_LEG_SNAPSHOT')
        if not self.legs or stamp>self.legs[-1][0]:self.legs.append((stamp,tuple(q)))

    ## @brief Describe history sizes, selected stamps and live-stream measurement ages.
    # @param now_ns Current host MONOTONIC time in nanoseconds.
    # @return New dictionary with `body_samples`, `arm_samples`, `leg_samples`, `body_age_s`,
    #   `arm_stream_age_s`, `leg_stream_age_s`, `selection` fields.
    def diagnostics(self,now_ns):
        return dict(body_samples=len(self.bodies),arm_samples=len(self.arms),leg_samples=len(self.legs),
            body_age_s=(now_ns-self.bodies[-1].mono_ns)/1e9 if self.bodies else None,
            arm_stream_age_s=(now_ns-self.arms[-1][0])/1e9 if self.arms else None,
            leg_stream_age_s=(now_ns-self.legs[-1][0])/1e9 if self.legs else None,
            selection=dict(self.selection))

    ## @brief Select and validate a coherent measured scene at the requested exposure or current time.
    # @param now_ns Current host MONOTONIC time in nanoseconds.
    # @param capture_ns Fixed camera exposure timestamp in ROS nanoseconds; waiting must not move this
    #   timestamp.
    # @return The result produced by `SceneSnapshot` after the preceding validation/projection steps.
    # @throws ValueError when `RGBD_STALE_OR_REPEATED`.
    # @throws ValueError when `COHERENT_JOINT_SNAPSHOT_MISSING`.
    # @throws ValueError when `SCENE_SNAPSHOT_EPOCH_CHANGED`.
    # @throws ValueError when `SCENE_SNAPSHOT_SKEW`.
    # @throws ValueError when `RGBD_SCENE_UNMATCHABLE`.
    def snapshot(self,now_ns,capture_ns=None):
        historical=capture_ns is not None
        live=None
        if historical:
            if not 0<=(now_ns-capture_ns)/1e9<=self.cfg['execution']['camera_max_age_s']:
                raise ValueError('RGBD_STALE_OR_REPEATED')
            # A historical pose is not a substitute for a healthy live stream.
            live=self.snapshot(now_ns)
        capture_ns=now_ns if capture_ns is None else capture_ns
        reference_ns=capture_ns if historical else now_ns
        # Current stream health is independent of the age of causal samples
        # selected to match delayed odometry or a camera exposure.
        self._check_live_streams(now_ns)
        if historical and 'camera_body_window_s' in self.cfg['frames']:
            from .capture_scene import body_at_capture
            try:
                body,evidence=body_at_capture(self.bodies,capture_ns,self.cfg,now_ns)
                arm=next((a for a in reversed(self.arms) if a[0]<=capture_ns),None)
                leg=next((l for l in reversed(self.legs) if l[0]<=capture_ns),None)
                if arm is None or leg is None:raise ValueError('COHERENT_JOINT_SNAPSHOT_MISSING')
                if (body.navigation_session_id!=live.body.navigation_session_id
                        or body.tf_revision!=live.body.tf_revision or arm[2]!=live.owner_session_id
                        or arm[2]!=self.arms[-1][2]):raise ValueError('SCENE_SNAPSHOT_EPOCH_CHANGED')
                skew=(capture_ns-min(arm[0],leg[0]))/1e9
                self.selection=dict(reference_ns=capture_ns,body_ns=body.mono_ns,arm_ns=arm[0],legs_ns=leg[0],
                    skew_s=skew,body_before_ns=evidence['before']['mono_ns'],body_after_ns=evidence['after']['mono_ns'],
                    body_translation_m=evidence['translation_m'],body_rotation_rad=evidence['rotation_rad'],
                    selected_age_s=(now_ns-capture_ns)/1e9)
                if skew>self.cfg['frames']['camera_joint_skew_s']:raise ValueError('SCENE_SNAPSHOT_SKEW')
                return SceneSnapshot(body,arm[1],leg[1],arm[0],leg[0],arm[2],
                    self.arms[-1][0],self.legs[-1][0],evidence)
            except ValueError as error:
                reason=str(error)
                self.selection.update(reference_ns=capture_ns,unmatchable_reason=reason)
                if reason in ('BASE_MOVED_DURING_FRAME','BODY_CAPTURE_BRACKET_TOO_WIDE'):
                    raise ValueError('RGBD_SCENE_UNMATCHABLE') from error
                raise
        candidates=(b for b in reversed(self.bodies) if b.mono_ns<=capture_ns)
        newest=None;last_error='BODY_SNAPSHOT_MISSING';skipped=0
        # Bodies are selected newest first. Walk each joint history backwards
        # once instead of restarting its search for every candidate body.
        arm_iter,leg_iter=iter(reversed(self.arms)),iter(reversed(self.legs))
        arm,leg=next(arm_iter,None),next(leg_iter,None)
        previous_target=None
        for body in candidates:
            if newest is None:newest=body
            if (body.navigation_session_id!=newest.navigation_session_id
                    or body.tf_revision!=newest.tf_revision):
                raise ValueError('SCENE_SNAPSHOT_EPOCH_CHANGED')
            if not 0<=(reference_ns-body.mono_ns)/1e9<=self.cfg['limits']['sensor_age_s']:
                # Older candidates cannot regain freshness.
                last_error='SCENE_SNAPSHOT_STALE:body';break
            # Live requests choose the newest complete measured tuple, rather
            # than rejecting every tuple when the newest body lands in a joint
            # receipt gap. Camera requests keep their fixed exposure target.
            target=capture_ns if historical else body.mono_ns
            # Preserve behavior even for an externally supplied non-monotonic
            # body history; validated production histories take the linear path.
            if previous_target is not None and target>previous_target:
                arm_iter,leg_iter=iter(reversed(self.arms)),iter(reversed(self.legs))
                arm,leg=next(arm_iter,None),next(leg_iter,None)
            while arm is not None and arm[0]>target:arm=next(arm_iter,None)
            while leg is not None and leg[0]>target:leg=next(leg_iter,None)
            previous_target=target
            if arm is None or leg is None:
                last_error='COHERENT_JOINT_SNAPSHOT_MISSING'
            else:
                if arm[2]!=self.arms[-1][2]:raise ValueError('SCENE_SNAPSHOT_EPOCH_CHANGED')
                if live is not None and (body.navigation_session_id!=live.body.navigation_session_id
                        or body.tf_revision!=live.body.tf_revision or arm[2]!=live.owner_session_id):
                    raise ValueError('SCENE_SNAPSHOT_EPOCH_CHANGED')
                stamps=[body.mono_ns,arm[0],leg[0]]
                skew=(max(stamps)-min(stamps))/1e9
                self.selection=dict(reference_ns=reference_ns,body_ns=stamps[0],
                    arm_ns=stamps[1],legs_ns=stamps[2],skew_s=skew,
                    skipped_newer_incomplete=skipped,selected_age_s=(now_ns-body.mono_ns)/1e9)
                if any(stamp>reference_ns for stamp in stamps):raise ValueError('SCENE_SNAPSHOT_STALE:future')
                if skew<=self.cfg['frames']['max_state_skew_s']:
                    return SceneSnapshot(body,arm[1],leg[1],arm[0],leg[0],arm[2],self.arms[-1][0],self.legs[-1][0])
                last_error='SCENE_SNAPSHOT_SKEW'
            if historical:break # Do not move camera exposure to another body time.
            skipped+=1
        # Monotonic histories which have all crossed the exposure cannot
        # acquire another causal sample for it. Waiting out camera TTL cannot
        # repair this tuple; discard this frame and request a new exposure.
        if (historical and self.bodies and self.bodies[-1].mono_ns>capture_ns
                and self.arms[-1][0]>capture_ns and self.legs[-1][0]>capture_ns):
            self.selection.update(reference_ns=capture_ns,unmatchable_reason=last_error)
            raise ValueError('RGBD_SCENE_UNMATCHABLE')
        raise ValueError(last_error)



## @brief Keep object geometry anchored to a measured localization and goal identity.
@dataclass(frozen=True)
class WorldObjectAnchor:
    """Measured 3D object point, distinct from a selected 6D grasp pose."""
    point_map: list
    capture_ns: int
    capture_ros_ns: int
    navigation_session_id: str
    tf_revision: str
    goal_revision: int
    owner_session_id: str
    confidence: float

    ## @brief Project the retained value object into its transport/diagnostic mapping.
    # @return New dictionary with `point_map`, `capture_ns`, `capture_ros_ns`, `navigation_session_id`,
    #   `tf_revision`, `goal_revision`, `owner_session_id`, `confidence` fields.
    # @throws ValueError when `INVALID_OBJECT_ANCHOR`.
    def data(self):
        point=np.asarray(self.point_map,dtype=float)
        if (point.shape!=(3,) or not np.isfinite(point).all()
                or type(self.capture_ns) is not int or self.capture_ns<=0
                or type(self.capture_ros_ns) is not int or self.capture_ros_ns<=0
                or not all(isinstance(v,str) and v for v in (self.navigation_session_id,self.tf_revision,self.owner_session_id))
                or not np.isfinite(self.confidence) or not 0<=self.confidence<=1):
            raise ValueError('INVALID_OBJECT_ANCHOR')
        return dict(point_map=point.tolist(),capture_ns=self.capture_ns,capture_ros_ns=self.capture_ros_ns,
                    navigation_session_id=self.navigation_session_id,tf_revision=self.tf_revision,
                    goal_revision=self.goal_revision,owner_session_id=self.owner_session_id,confidence=self.confidence)

    ## @brief Reject an object anchor after its owner, goal or localization epoch changes.
    # @param body Measured body pose and its localization identity.
    # @param goal_revision Goal revision to which this request or geometry is bound.
    # @param owner_session_id Arm-owner identity associated with the measurement or anchor.
    # @throws ValueError when `OBJECT_ANCHOR_EPOCH_CHANGED`.
    def validate(self,body,goal_revision,owner_session_id):
        self.data()
        if (body.navigation_session_id!=self.navigation_session_id or body.tf_revision!=self.tf_revision
                or self.goal_revision!=goal_revision or self.owner_session_id!=owner_session_id):
            raise ValueError('OBJECT_ANCHOR_EPOCH_CHANGED')


## @brief Keep an approved world grasp bound to its capture, goal and measured body epoch.
@dataclass(frozen=True)
class WorldGraspAnchor:
    """A selected grasp in local map; not an object pose or a moving target."""
    map_grasp: list
    capture_ns: int
    capture_ros_ns: int
    navigation_session_id: str
    tf_revision: str
    goal_revision: int
    confidence: float
    frame: str = 'map'

    ## @brief Reject a grasp anchor whose goal, body epoch or original measurement age is no longer valid.
    # @param body Measured body pose and its localization identity.
    # @param now_ns Current host MONOTONIC time in nanoseconds.
    # @param max_age_s Maximum permitted original observation age in seconds.
    # @param goal_revision Goal revision to which this request or geometry is bound.
    # @param body_max_age_s Maximum permitted measured body-pose age in seconds.
    # @throws ValueError when `WORLD_ANCHOR_EPOCH_CHANGED`.
    # @throws ValueError when `WORLD_ANCHOR_STALE`.
    # @throws ValueError when `WORLD_ANCHOR_TF_STALE`.
    # @throws ValueError when `WORLD_ANCHOR_CONFIDENCE`.
    def validate(self,body,now_ns,max_age_s,goal_revision,body_max_age_s):
        if (self.frame!='map' or self.navigation_session_id!=body.navigation_session_id
                or self.tf_revision!=body.tf_revision or self.goal_revision!=goal_revision):
            raise ValueError('WORLD_ANCHOR_EPOCH_CHANGED')
        if now_ns<self.capture_ns or (max_age_s is not None and (now_ns-self.capture_ns)/1e9>max_age_s):raise ValueError('WORLD_ANCHOR_STALE')
        if not 0<=(now_ns-body.mono_ns)/1e9<=body_max_age_s:raise ValueError('WORLD_ANCHOR_TF_STALE')
        rigid(self.map_grasp)
        if not np.isfinite(self.confidence) or not 0<=self.confidence<=1:raise ValueError('WORLD_ANCHOR_CONFIDENCE')

    ## @brief Express a still-valid world grasp in the current measured arm-base frame.
    # @param map_arm Current measured arm-base transform in the map frame.
    # @param body Measured body pose and its localization identity.
    # @param now_ns Current host MONOTONIC time in nanoseconds.
    # @param max_age_s Maximum permitted original observation age in seconds.
    # @param goal_revision Goal revision to which this request or geometry is bound.
    # @param body_max_age_s Maximum permitted measured body-pose age in seconds.
    # @return The result produced by `rigid` after the preceding validation/projection steps.
    def rebase(self,map_arm,body,now_ns,max_age_s,goal_revision,body_max_age_s):
        self.validate(body,now_ns,max_age_s,goal_revision,body_max_age_s)
        return rigid(np.linalg.inv(rigid(map_arm))@rigid(self.map_grasp))

    ## @brief Project the retained value object into its transport/diagnostic mapping.
    # @return The result produced by `asdict` after the preceding validation/projection steps.
    def data(self):return asdict(self)
