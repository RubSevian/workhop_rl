## @file compute_result_transport_test.py
# @brief Large-plan receipt is not a heartbeat; no ROS or hardware needed.
"""Large-plan receipt is not a heartbeat; no ROS or hardware needed."""
import copy
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).parent))
from first_grasp_mission_test import Fixture


## @brief Supply the synthetic pending behavior used by this regression fixture; delegates to `Fixture`.
# @param operation Named compute or motion operation within the current mission phase.
# @return Tuple of `f`, `result`.
def pending(operation='grasp_plan'):
    f=Fixture();f.feed()
    f.m.nav_session='nav';f.m.owner_session='arm';f.m.r3_session='r3'
    f.m.state='PLAN_GRASP';f.m.request(operation,f.now)
    request=f.m.effects[-1][1];result=f.compute(request)
    return f,result


## @brief Verify that large plan after transport delay advances to live pregrasp check.
def test_large_plan_after_transport_delay_advances_to_live_pregrasp_check():
    for delay in (.251,1.5,5.):
        f,r=pending();assert f.m.result(r,f.now+delay)
        assert f.m.state=='PREGRASP'
        assert f.m.pending['kind']=='compute' and f.m.pending['operation']=='pregrasp'
        assert not any(kind=='trajectory' for kind,_ in f.m.effects)
        assert f.m.last_result_diagnostic['accepted']


## @brief Verify that other request session and duplicate results cannot advance.
def test_other_request_session_and_duplicate_results_cannot_advance():
    for key in ('id','session_id','navigation_session_id','owner_session_id','goal_revision'):
        f,r=pending();before=copy.deepcopy(f.m.pending)
        r[key]='wrong'
        assert not f.m.result(r,f.now+1)
        assert f.m.pending==before and f.m.state=='PLAN_GRASP'
        assert f.m.last_result_diagnostic['reason']=='REQUEST_IDENTITY_MISMATCH'
    f,r=pending();assert f.m.result(r,f.now+1)
    before=copy.deepcopy(f.m.pending)
    assert not f.m.result(r,f.now+1.1) and f.m.pending==before


## @brief Verify that cancelled plan cannot be resurrected.
def test_cancelled_plan_cannot_be_resurrected():
    f,r=pending();f.m.cancel(f.now,'OPERATOR_CANCEL')
    assert not f.m.result(r,f.now+1)
    assert f.m.state=='CANCELLED'


## @brief Verify that stale observation and bad timestamps do not hang pending.
def test_stale_observation_and_bad_timestamps_do_not_hang_pending():
    f,r=pending('detect')
    assert not f.m.result(r,f.now+f.m.cfg['execution']['detection_result_ttl_s']+.001)
    assert f.m.state=='BLOCKED' and f.m.reason=='COMPUTE_RESULT_STALE'
    assert f.m.pending is None
    for stamp in (None,-1,int(1000e9)):
        f,r=pending();r['observed_ns']=stamp
        assert not f.m.result(r,f.now)
        assert f.m.state=='BLOCKED' and f.m.reason=='INVALID_COMPUTE_TIMESTAMP'


## @brief Verify that recovery timeout still blocks delayed plan.
def test_recovery_timeout_still_blocks_delayed_plan():
    f,r=pending();f.m.recovery_since=f.now-31;f.m.recovery_reason='RGBD_STALE_OR_REPEATED'
    assert not f.m.result(r,f.now+1)
    assert f.m.state=='BLOCKED'
    assert f.m.reason.startswith('OBSERVATION_RECOVERY_TIMEOUT')


## @brief Supply the synthetic scan pose failure behavior used by this regression fixture; delegates to
#   `Fixture`.
# @param reason Retained diagnostic/rejection reason code.
# @return Tuple of `f`, `request`, `result`.
# @throws AssertionError when `scan pose computation was not requested`.
def scan_pose_failure(reason='SCENE_SNAPSHOT_STALE:live_legs'):
    f=Fixture();f.start()
    for _ in range(600):
        for kind,request in f.tick(False):
            if kind=='compute' and request['operation']=='scan_pose':
                result=f.compute(request)
                del result['trajectory']
                result.update(ok=False,reason=reason)
                f.now+=.588839488;f.feed()  # Recorded 608.839488 ms reply age.
                assert abs(f.now-result['observed_ns']/1e9-.608839488)<1e-8
                return f,request,result
    raise AssertionError('scan pose computation was not requested')


## @brief Verify that delayed scene refusal retries scan only after fresh scene.
def test_delayed_scene_refusal_retries_scan_only_after_fresh_scene():
    f,original,result=scan_pose_failure()
    f.perception.update(ready=False,reason=result['reason'])
    f.m.drain()
    assert not f.m.result(result,f.now)
    assert f.m.last_result_diagnostic['action']=='REPLAN_WITH_FRESH_SCENE'
    since=f.m.recovery_since
    assert not f.m.result(result,f.now) and f.m.recovery_since==since
    f.now+=.3
    assert not f.tick(False)
    f.perception.update(ready=True,reason='READY')
    effects=f.tick(False)
    assert len(effects)==1 and effects[0][0]=='compute'
    retry=effects[0][1]
    assert retry['operation']=='scan_pose' and retry['id']!=original['id']
    assert f.m.result(f.compute(retry),f.now)
    assert [kind for kind,_ in f.m.drain()]==['trajectory']


## @brief Verify that delayed scene refusal cannot extend deadline or retry in motion.
def test_delayed_scene_refusal_cannot_extend_deadline_or_retry_in_motion():
    for case in ('hard_failure','expired','moving','foreign'):
        f,request,result=scan_pose_failure('IK_FAIL' if case=='hard_failure' else 'SCENE_SNAPSHOT_STALE:live_legs')
        if case=='expired':
            f.m.recovery_since=f.now-f.m.cfg['execution']['observation_recovery_timeout_s']-.1
            f.m.recovery_reason=result['reason']
        if case=='foreign':result['owner_session_id']='foreign'
        assert not f.m.result(result,f.now)
        if case=='moving':
            f.r3.update(phase='RL_ACTIVE',motion_command=[.1,0.,0.]);f.now+=.3
            effects=f.tick(False)
        else:effects=f.m.drain()
        assert not any(kind in ('compute','trajectory') for kind,_ in effects)
        if case=='foreign':
            assert f.m.pending['id']==request['id'] and f.m.recovery_since is None
        else:
            assert f.m.state=='BLOCKED'
            if case=='expired':assert f.m.reason.startswith('OBSERVATION_RECOVERY_TIMEOUT:')
            if case=='hard_failure':assert f.m.reason=='COMPUTE_RESULT_STALE'


## @brief Verify that repeated delayed scene refusals keep original recovery deadline.
def test_repeated_delayed_scene_refusals_keep_original_recovery_deadline():
    f,original,result=scan_pose_failure()
    assert not f.m.result(result,f.now)
    since=f.m.recovery_since
    previous=original['id']
    for _ in range(3):
        f.now+=.3
        effects=f.tick(False)
        assert [kind for kind,_ in effects]==['compute']
        retry=effects[0][1]
        assert retry['operation']=='scan_pose' and retry['id']!=previous
        previous=retry['id']
        result=f.compute(retry)
        del result['trajectory']
        result.update(ok=False,reason='SCENE_SNAPSHOT_STALE:live_legs')
        f.now+=.588839488;f.feed()
        assert not f.m.result(result,f.now)
        assert f.m.recovery_since==since
        assert not f.m.drain()
    f.now=since+f.m.cfg['execution']['observation_recovery_timeout_s']
    effects=f.tick(False)
    assert f.m.state=='BLOCKED'
    assert f.m.reason=='OBSERVATION_RECOVERY_TIMEOUT:SCENE_SNAPSHOT_STALE:live_legs'
    assert not any(kind in ('compute','trajectory') for kind,_ in effects)


## @brief Verify that scan retry continues full mission with camera phase contract.
def test_scan_retry_continues_full_mission_with_camera_phase_contract():
    from mission.camera_intent import camera_requested
    f,_,result=scan_pose_failure()
    assert not f.m.result(result,f.now)
    assert not camera_requested(f.m.status(f.now))
    checked_scan=False
    for _ in range(4000):
        effects=f.tick(False)
        for kind,data in effects:
            if kind in ('compute','trajectory'):
                assert f.m.effect_current(kind,data)
            if kind=='compute' and data['operation']=='scan_pose':
                assert not camera_requested(f.m.status(f.now))
                assert f.m.result(f.compute(data),f.now)
                assert camera_requested(f.m.status(f.now))
                checked_scan=True
            else:f.effect(kind,data)
        assert f.m.state not in ('CANCELLED','BLOCKED'),f.m.status(f.now)
        if f.m.state=='GRASP_PRESUMED_SUCCESS':break
    assert checked_scan and f.m.state=='GRASP_PRESUMED_SUCCESS'
    assert not camera_requested(f.m.status(f.now))


## @brief Verify that cancel after delayed scene refusal prevents retry and camera start.
def test_cancel_after_delayed_scene_refusal_prevents_retry_and_camera_start():
    from mission.camera_intent import camera_requested
    f,_,result=scan_pose_failure()
    assert not f.m.result(result,f.now)
    f.m.cancel(f.now,'OPERATOR_CANCEL')
    f.now+=.3
    effects=f.tick(False)
    assert f.m.state=='CANCELLED'
    assert not any(kind in ('compute','trajectory') for kind,_ in effects)
    assert not camera_requested(f.m.status(f.now))
