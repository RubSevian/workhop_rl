## @file capture_scene.py
# @brief Measured brackets for a camera pose; never extrapolate or renew raw stamps.
"""Measured brackets for a camera pose; never extrapolate or renew raw stamps."""
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from .transforms import rigid


## @brief Select measured body brackets supporting a camera exposure without extrapolating them.
# @param bodies Measured body-pose history retaining original ROS and monotonic timestamps.
# @param capture_ns Fixed camera exposure timestamp in ROS nanoseconds; waiting must not move this
#   timestamp.
# @param cfg Validated mission configuration containing the limits and operation settings used here. Reads
#   `frames`, `limits`.
# @param now_ns Current host MONOTONIC time in nanoseconds.
# @return Tuple of `body`, `evidence`.
# @throws ValueError when `INVALID_CAPTURE_SUPPORT`.
# @throws ValueError when `BODY_CAPTURE_BEFORE_MISSING`.
# @throws ValueError when `BODY_CAPTURE_AFTER_PENDING`.
# @throws ValueError when `BODY_CAPTURE_BRACKET_TOO_WIDE`.
# @throws ValueError when `SCENE_SNAPSHOT_STALE:body_support`.
def body_at_capture(bodies,capture_ns,cfg,now_ns):
    from .scene import BodyPose,distance
    if type(capture_ns) is not int or capture_ns<=0:raise ValueError('INVALID_CAPTURE_SUPPORT')
    before=next((b for b in reversed(bodies) if b.mono_ns<=capture_ns),None)
    after=next((b for b in bodies if b.mono_ns>=capture_ns),None)
    if before is None:raise ValueError('BODY_CAPTURE_BEFORE_MISSING')
    if after is None:raise ValueError('BODY_CAPTURE_AFTER_PENDING')
    if (any(type(b.mono_ns) is not int or type(b.ros_ns) is not int or b.mono_ns<=0 or b.ros_ns<=0 for b in (before,after))
            or before.ros_ns>after.ros_ns):raise ValueError('INVALID_CAPTURE_SUPPORT')
    window=round(cfg['frames']['camera_body_window_s']*1e9)
    if capture_ns-before.mono_ns>window or after.mono_ns-capture_ns>window:
        raise ValueError('BODY_CAPTURE_BRACKET_TOO_WIDE')
    if any(not 0<=now_ns-b.mono_ns<=round(cfg['limits']['sensor_age_s']*1e9) for b in (before,after)):
        raise ValueError('SCENE_SNAPSHOT_STALE:body_support')
    if (before.navigation_session_id!=after.navigation_session_id
            or before.tf_revision!=after.tf_revision):raise ValueError('SCENE_SNAPSHOT_EPOCH_CHANGED')
    pe,re=distance(before.map_body,after.map_body)
    if (pe>cfg['frames']['camera_body_translation_m']+1e-12
            or re>cfg['frames']['camera_body_rotation_rad']+1e-12):
        raise ValueError('BASE_MOVED_DURING_FRAME')
    a,b=rigid(before.map_vehicle),rigid(after.map_vehicle)
    fixed=np.linalg.inv(a)@rigid(before.map_body)
    if not np.allclose(np.linalg.inv(b)@rigid(after.map_body),fixed,atol=1e-9,rtol=0):
        raise ValueError('SCENE_SNAPSHOT_EPOCH_CHANGED')
    fraction=0. if after.mono_ns==before.mono_ns else (capture_ns-before.mono_ns)/(after.mono_ns-before.mono_ns)
    vehicle=a.copy()
    if after.mono_ns!=before.mono_ns:
        vehicle[:3,3]=(1-fraction)*a[:3,3]+fraction*b[:3,3]
        vehicle[:3,:3]=Slerp([0.,1.],Rotation.from_matrix(np.stack((a[:3,:3],b[:3,:3]))))([fraction]).as_matrix()[0]
    ros_ns=before.ros_ns+round(fraction*(after.ros_ns-before.ros_ns))
    body=BodyPose(ros_ns,capture_ns,before.navigation_session_id,before.tf_revision,
        vehicle.tolist(),rigid(vehicle@fixed).tolist())
    evidence=dict(mode='measured_bracket_v1',capture_ns=capture_ns,
        before=before.data(),after=after.data(),translation_m=pe,rotation_rad=re)
    return body,evidence


## @brief Require measured scene support for the requested camera capture time.
# @param scene Coherent measured body, arm and leg geometry with original source stamps.
# @param cfg Validated mission configuration containing the limits and operation settings used here.
# @param now_ns Current host MONOTONIC time in nanoseconds.
# @throws ValueError when `INVALID_CAPTURE_SUPPORT`.
def validate_capture_support(scene,cfg,now_ns):
    from .scene import BodyPose
    try:
        evidence=scene['capture_support']
        if evidence['mode']!='measured_bracket_v1':raise ValueError('INVALID_CAPTURE_SUPPORT')
        before,after=BodyPose(**evidence['before']),BodyPose(**evidence['after'])
        if (before.frame,after.frame,before.world_frame,after.world_frame)!=('base','base','map','map'):
            raise ValueError('INVALID_CAPTURE_SUPPORT')
        body,_=body_at_capture((before,after),evidence['capture_ns'],cfg,now_ns)
        actual=scene['body']
        if (actual['mono_ns']!=body.mono_ns or actual['ros_ns']!=body.ros_ns
                or actual['navigation_session_id']!=body.navigation_session_id
                or actual['tf_revision']!=body.tf_revision
                or not np.allclose(rigid(actual['map_body']),body.map_body,atol=1e-9,rtol=0)
                or not np.allclose(rigid(actual['map_vehicle']),body.map_vehicle,atol=1e-9,rtol=0)):
            raise ValueError('INVALID_CAPTURE_SUPPORT')
    except (KeyError,TypeError,AttributeError) as error:
        raise ValueError('INVALID_CAPTURE_SUPPORT') from error
