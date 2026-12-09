## @file scene_cache_review_test.py
# @brief Camera/live separation and bounded ownership recovery; no robot or ROS init.
"""Camera/live separation and bounded ownership recovery; no robot or ROS init."""
import copy
import math
from pathlib import Path
import sys
import threading
from types import SimpleNamespace as NS

import numpy as np
import pytest
import yaml

sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
from mission.config import load
from mission.scene import BodyPose,SceneBuffer,validate_scene_data
from mission.publisher_cache import EndpointCache
from mission.scene_wait import transient_scene_error
from mission.compute_admission import receipt
import first_grasp_mission_test as fixtures
ROOT,CFG=fixtures.ROOT,fixtures.CFG

T=10_000_000_000


## @brief Compute body using `BodyPose` and the supplied data.
# @param stamp Original source timestamp retained by the surrounding adapter.
# @return The result produced by `BodyPose` after the preceding validation/projection steps.
def body(stamp):
    return BodyPose(stamp,stamp,'nav','tf',np.eye(4).tolist(),np.eye(4).tolist())


## @brief Verify that camera 150ms does not widen live or motion admission.
def test_camera_150ms_does_not_widen_live_or_motion_admission():
    cfg=copy.deepcopy(CFG)
    assert cfg['frames']['max_state_skew_s']==.05
    assert cfg['frames']['camera_joint_skew_s']==.15
    assert cfg['frames']['camera_body_rotation_rad']==pytest.approx(math.radians(2))
    s=SceneBuffer(cfg);s.bodies.extend([body(T-100_000_000),body(T+100_000_000)])
    for stamp in (T-100_000_000,T+90_000_000,T+190_000_000):
        s.arm([0.]*7,stamp,'owner');s.leg([0.]*12,stamp)
    now=T+200_000_000;image=s.snapshot(now,T).data()
    validate_scene_data(image,cfg,now,'nav','owner',camera=True)
    with pytest.raises(ValueError,match='SCENE_SNAPSHOT_SKEW'):
        validate_scene_data(image,cfg,now,'nav','owner')
    image.pop('capture_support')
    with pytest.raises(ValueError,match='CAMERA_CAPTURE_SUPPORT_MISSING'):
        validate_scene_data(image,cfg,now,'nav','owner',camera=True)
    live=SceneBuffer(cfg);live.bodies.append(body(T))
    live.arm([0.]*7,T-50_000_001,'owner');live.leg([0.]*12,T)
    with pytest.raises(ValueError,match='SKEW'):live.snapshot(T)


## @brief Verify that camera joint tolerance does not widen clock pair admission.
def test_camera_joint_tolerance_does_not_widen_clock_pair_admission():
    import camera_timing_test as timing_fixture
    from unittest.mock import patch
    p=timing_fixture.planner();p.cfg['frames']=copy.deepcopy(CFG['frames'])
    with patch('mission.planning.time.monotonic_ns',side_effect=[5_000_000_000,5_050_000_001]),\
            patch('mission.planning.time.time_ns',return_value=10_000_000_000):
        with pytest.raises(ValueError,match='RGBD_CLOCK_SAMPLE_UNCERTAIN'):p._capture_frame()


## @brief Verify that configuration rejects widened or invalid admission.
# @param key Retained field or transform-sample identity selecting the requested evidence.
# @param bad Synthetic bad used to exercise this fixture specified acceptance/rejection branch.
# @param tmp_path Synthetic tmp path used to exercise this fixture specified acceptance/rejection branch.
@pytest.mark.parametrize('key,bad',[
    ('max_state_skew_s',.050001),('camera_joint_skew_s',.150001),
    ('camera_body_window_s',.200001),('camera_body_translation_m',.015001),
    ('camera_body_rotation_rad',math.radians(2.001)),
    ('camera_body_rotation_rad',True),('camera_joint_skew_s',float('nan')),
    ('camera_body_window_s',0.),('camera_body_translation_m',-.001)])
def test_configuration_rejects_widened_or_invalid_admission(key,bad,tmp_path):
    raw=yaml.safe_load((ROOT/'repos/rars01_graspnet/config/jetson_orin_nano.yaml').read_text())
    raw['go2_mission']['frames'][key]=bad
    path=tmp_path/'mission.yaml';path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError,match=key):load(path,ROOT)


## @brief Verify that known second publisher does not turn into retryable expiry.
def test_known_second_publisher_does_not_turn_into_retryable_expiry():
    cache=EndpointCache(('odom',),.5)
    cache.refresh(lambda _:[NS(endpoint_gid=b'one'),NS(endpoint_gid=b'two')],lambda:T)
    assert cache.reason(T+600_000_000)=='PUBLISHER_NOT_UNIQUE:odom:2'
    assert not transient_scene_error(cache.reason(T+600_000_000))
    cache.refresh(lambda _:[NS(endpoint_gid=b'one')],lambda:T+600_000_000)
    assert not cache.reason(T+600_000_000)


## @brief Verify that perception detects odom gid change without new odometry.
def test_perception_detects_odom_gid_change_without_new_odometry():
    from grasp_perception import Perception
    node=Perception.__new__(Perception)
    node.publisher_cache=EndpointCache(('/state_estimation',),.5)
    node.body_source=NS(provider=NS(last=body(T),fault=''))
    node.lock=threading.Lock();node.odom_owner_gid=None
    node.get_publishers_info_by_topic=lambda _:[NS(endpoint_gid=b'one')]
    node.refresh_publisher_cache()
    assert not node.body_source.provider.fault
    node.get_publishers_info_by_topic=lambda _:[NS(endpoint_gid=b'two')]
    refresh=node.publisher_cache.refresh
    ## @brief Compute observe publication using `refresh` and the supplied data.
    # @param query Existing endpoint-query callable; refresh timing is recorded after the actual query.
    # @param before_publish Optional bounded supervision checkpoint before installing the refreshed graph
    #   snapshot.
    # @return The result produced by `refresh` after the preceding validation/projection steps.
    def observe_publication(query,*,before_publish):
        ## @brief Check the supplied measured/configured evidence against the local predicate.
        # @param started Original host-monotonic operation start time in seconds.
        # @param values Observed numeric/status values used by this diagnostic or geometry calculation.
        def check(started,values):
            before_publish(started,values)
            assert node.publisher_cache.observation[1]['/state_estimation'][0].endpoint_gid==b'one'
            assert node.body_source.provider.fault=='BODY_TF_EPOCH_CHANGED'
        return refresh(query,before_publish=check)
    node.publisher_cache.refresh=observe_publication
    node.refresh_publisher_cache()
    assert node.body_source.provider.fault=='BODY_TF_EPOCH_CHANGED'


## @brief Verify that latched owner fault is not hidden by cache expiry.
def test_latched_owner_fault_is_not_hidden_by_cache_expiry():
    from grasp_perception import Perception
    node=NS(backend=None,lock=threading.Lock(),
        publisher_cache=NS(reason=lambda _:'PUBLISHER_CHECK_STALE'),
        body_source=NS(provider=NS(fault='BODY_TF_EPOCH_CHANGED')))
    with pytest.raises(ValueError,match='BODY_TF_EPOCH_CHANGED'):
        Perception.sample_context(node,None,None)


## @brief Verify that stale cache rejected request retries only at rest with new identity.
def test_stale_cache_rejected_request_retries_only_at_rest_with_new_identity():
    f,request=fixtures.Integration().observation_fixture()
    request['observed_ns']=int(f.now*1e9);f.m.compute_dispatched(request,f.now)
    ack=receipt(request,False,'PUBLISHER_CHECK_STALE',int(f.now*1e9))
    assert f.m.compute_receipt(ack,f.now)
    assert not f.m.compute_receipt(ack,f.now)
    since=f.m.recovery_since;commands=f.commands
    f.perception.update(ready=False,reason='PUBLISHER_CHECK_STALE')
    for _ in range(20):assert f.tick(False)==[]
    assert f.m.state=='ARM_SEARCH' and f.m.recovery_since==since
    assert f.m.perception_service_ready(f.now)
    f.perception.update(ready=True,reason='READY')
    effects=f.tick(False);retry=next(data for kind,data in effects if kind=='compute')
    assert retry['id']>request['id'] and retry['operation']=='detect'
    assert all(kind!='trajectory' for kind,_ in effects) and f.commands==commands


## @brief Verify that stale cache wait expires without renewing deadline.
def test_stale_cache_wait_expires_without_renewing_deadline():
    f,_=fixtures.Integration().observation_fixture()
    f.perception.update(ready=False,reason='PUBLISHER_CHECK_STALE')
    assert f.tick(False)==[];since=f.m.recovery_since
    f.now=since+f.m.cfg['execution']['observation_recovery_timeout_s']+.001
    f.tick(False)
    assert f.m.state=='BLOCKED'
    assert f.m.reason=='OBSERVATION_RECOVERY_TIMEOUT:PUBLISHER_CHECK_STALE'


## @brief Verify that cache wait never resumes motion or ignores known bad owner.
# @param reason Retained diagnostic/rejection reason code.
# @param moving Synthetic moving used to exercise this fixture specified acceptance/rejection branch.
@pytest.mark.parametrize('reason,moving',[
    ('PUBLISHER_CHECK_STALE',True),('PUBLISHER_NOT_UNIQUE:odom:2',False),
    ('BODY_TF_EPOCH_CHANGED',False)])
def test_cache_wait_never_resumes_motion_or_ignores_known_bad_owner(reason,moving):
    f,_=fixtures.Integration().observation_fixture()
    if moving:
        f.m.pending.update(kind='motion',operation='scan_step')
        f.owner['mission_state']='EXECUTING'
    f.perception.update(ready=False,reason=reason)
    effects=f.tick(False)
    assert f.m.state=='BLOCKED'
    assert not any(kind in ('compute','trajectory') for kind,_ in effects)
