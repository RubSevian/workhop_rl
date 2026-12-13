## @file capture_scene_test.py
# @brief Measured support, interpolation and unchanged source freshness; no ROS/SDK.
"""Measured support, interpolation and unchanged source freshness; no ROS/SDK."""
import copy
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from mission.scene import BodyPose,SceneBuffer,validate_scene_data
from mission.capture_scene import body_at_capture

T=10_000_000_000
CFG=dict(frames=dict(max_state_skew_s=.05,camera_joint_skew_s=.15,camera_body_window_s=.2,
    camera_body_translation_m=.015,camera_body_rotation_rad=np.deg2rad(2.)),
    limits=dict(sensor_age_s=2.,arm_age_s=.5,legs_age_s=.5),execution=dict(camera_max_age_s=2.))

## @brief Compute body using `BodyPose` and the supplied data.
# @param stamp Original source timestamp retained by the surrounding adapter.
# @param x Synthetic x used to exercise this fixture specified acceptance/rejection branch.
# @param yaw Yaw supplied to `Rotation.from_euler` by this helper.
# @param nav Nav supplied to `BodyPose` by this helper.
# @param epoch Epoch supplied to `BodyPose` by this helper.
# @return The result produced by `BodyPose` after the preceding validation/projection steps.
def body(stamp,x=0.,yaw=0.,nav='nav',epoch='tf'):
    t=np.eye(4);t[0,3]=x;t[:3,:3]=Rotation.from_euler('z',yaw,degrees=True).as_matrix()
    return BodyPose(stamp,stamp,nav,epoch,t.tolist(),t.tolist())


## @brief Verify that interpolates vehicle and body with original support.
def test_interpolates_vehicle_and_body_with_original_support():
    before,after=body(T-100_000_000),body(T+100_000_000,.01,1.5)
    result,evidence=body_at_capture([before,after],T,CFG,T+110_000_000)
    assert result.mono_ns==T and result.map_body[0][3]==pytest.approx(.005)
    assert Rotation.from_matrix(np.array(result.map_body)[:3,:3]).as_euler('xyz',degrees=True)[2]==pytest.approx(.75)
    assert evidence['before']['mono_ns']==before.mono_ns and evidence['after']['mono_ns']==after.mono_ns


## @brief Verify that rejects motion and epoch change.
# @param change Change supplied to `body_at_capture` by this helper.
# @param reason Retained diagnostic/rejection reason code.
@pytest.mark.parametrize('change,reason',[
    (dict(x=.0151),'BASE_MOVED'),(dict(yaw=2.01),'BASE_MOVED'),
    (dict(nav='other'),'EPOCH'),(dict(epoch='other'),'EPOCH')])
def test_rejects_motion_and_epoch_change(change,reason):
    with pytest.raises(ValueError,match=reason):
        body_at_capture([body(T-100_000_000),body(T+100_000_000,**change)],T,CFG,T+110_000_000)


## @brief Verify that boundaries missing after and no freshness renewal.
def test_boundaries_missing_after_and_no_freshness_renewal():
    a,b=body(T-200_000_000),body(T+200_000_000,.015,2.)
    body_at_capture([a,b],T,CFG,T+210_000_000)
    with pytest.raises(ValueError,match='TOO_WIDE'):body_at_capture([body(T-200_000_001),b],T,CFG,T+210_000_000)
    with pytest.raises(ValueError,match='AFTER_PENDING'):body_at_capture([a],T,CFG,T+210_000_000)
    with pytest.raises(ValueError,match='STALE'):body_at_capture([a,b],T,CFG,T+1_900_000_000)


## @brief Verify that snapshot and validation preserve support and reject tampering.
def test_snapshot_and_validation_preserve_support_and_reject_tampering():
    s=SceneBuffer(copy.deepcopy(CFG));now=T+200_000_000
    s.bodies.extend([body(T-100_000_000),body(T+100_000_000,.01,1.5)])
    for t in (T-110_000_000,T-50_000_000,T+90_000_000,T+190_000_000):
        s.arm([0.]*7,t,'owner');s.leg([0.]*12,t)
    value=s.snapshot(now,T).data()
    validate_scene_data(value,s.cfg,now,'nav','owner',camera=True)
    value['body']['map_body'][0][3]+=.001
    with pytest.raises(ValueError,match='INVALID_CAPTURE_SUPPORT'):
        validate_scene_data(value,s.cfg,now,'nav','owner',camera=True)
    with pytest.raises(ValueError,match='live_arm'):s.snapshot(now+600_000_000,T)


## @brief Verify that missing after is transient not permanent unmatchable.
def test_missing_after_is_transient_not_permanent_unmatchable():
    from mission.scene_wait import transient_scene_error
    assert transient_scene_error('BODY_CAPTURE_AFTER_PENDING')


## @brief Verify that capture equal to now still requires measured support.
def test_capture_equal_to_now_still_requires_measured_support():
    s=SceneBuffer(copy.deepcopy(CFG));s.bodies.append(body(T-10_000_000))
    s.arm([0.]*7,T-10_000_000,'owner');s.leg([0.]*12,T-10_000_000)
    with pytest.raises(ValueError,match='BODY_CAPTURE_AFTER_PENDING'):s.snapshot(T,T)


## @brief Verify that causal joints at 150 ms boundary and beyond.
def test_causal_joints_at_150_ms_boundary_and_beyond():
    s=SceneBuffer(copy.deepcopy(CFG));now=T+200_000_000
    s.bodies.extend([body(T-100_000_000),body(T+100_000_000)])
    for t in (T-150_000_000,T+90_000_000,T+190_000_000):
        s.arm([0.]*7,t,'owner');s.leg([0.]*12,t)
    assert s.snapshot(now,T).feedback_ns==T-150_000_000
    s.arms[0]=(T-150_000_001,s.arms[0][1],'owner')
    with pytest.raises(ValueError,match='SCENE_SNAPSHOT_SKEW'):s.snapshot(now,T)


## @brief Verify that nonzero fixed body offset is preserved through rotation.
def test_nonzero_fixed_body_offset_is_preserved_through_rotation():
    from dataclasses import replace
    fixed=np.eye(4);fixed[0,3]=.3
    a,b=body(T-100_000_000),body(T+100_000_000,yaw=1.)
    a=replace(a,map_body=(np.array(a.map_vehicle)@fixed).tolist())
    b=replace(b,map_body=(np.array(b.map_vehicle)@fixed).tolist())
    result,_=body_at_capture([a,b],T,CFG,T+110_000_000)
    np.testing.assert_allclose(np.array(result.map_body),np.array(result.map_vehicle)@fixed,atol=1e-12)
