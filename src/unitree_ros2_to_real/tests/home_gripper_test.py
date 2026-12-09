## @file home_gripper_test.py
# @brief HOME admission under a changing grip, using the real planner without hardware.
"""HOME admission under a changing grip, using the real planner without hardware."""
import copy
import json
from unittest.mock import patch

import pytest

import architecture_planning_contract_test as contracts
from mission.home_gripper import snapshot
from mission.compute_admission import encode_request


## @brief Supply the synthetic fixture behavior used by this regression fixture; delegates to
#   `contracts.PlanningContracts().setup_planner`.
# @param active Whether the calling adapter currently has compatible active controller authority.
# @return Tuple of `p`, `sample`, `request`, `now`.
def fixture(active=True):
    p, sample = contracts.PlanningContracts().setup_planner()
    p.compute_metrics = {}
    p.grasp['robot']['ready_pose'] = {'duration': 3.5}
    now = sample['body'].mono_ns
    owner = dict(observed_ns=now, frame_received_ns=now, owner_session_id='arm',
                 feedback_ready=True, target_valid=True, q=[0.]*6+[.266],
                 gripper_command_active=active, gripper_hold_target=.163,
                 grasp_assessment='GRASPED' if active else 'UNKNOWN')
    sample['home_owner'] = snapshot(owner)
    sample['q7'][6] = owner['q'][6]
    request = dict(operation='home', owner=owner, owner_session_id='arm', navigation_session_id='nav',
                   home_from_scan=True, grasp_plan={'scan_q': sample['q'][:]})
    return p, sample, request, now


## @brief Verify that compact home request produces same checked trajectory.
# @param from_scan Whether measured completion of the saved scan pose authorizes the preset HOME policy.
# @param active Whether the calling adapter currently has compatible active controller authority.
@pytest.mark.parametrize('from_scan', [True,False])
@pytest.mark.parametrize('active', [True,False])
def test_compact_home_request_produces_same_checked_trajectory(from_scan,active):
    p,sample,request,now=fixture(active)
    request['home_from_scan']=from_scan
    request['grasp_plan']['approved_segments']={'retreat':{'points':[[9.]*7]*1000}}
    request['grasp_plan']['world_grasp_anchor']={'historical':'not a HOME input'}
    encoded,_=encode_request(request,lambda:now);compact=json.loads(encoded)
    checks=[]
    p.collision.check=lambda *args,**kwargs:checks.append(copy.deepcopy(args)) or True
    with patch('mission.planning.time.monotonic_ns',return_value=now):
        expected=p.execute(request,lambda *args:sample)
        first_checks=len(checks)
        actual=p.execute(compact,lambda *args:sample)
        assert actual==expected
        assert len(checks)==2*first_checks
        p.validate_result(actual,lambda *args:sample,compact)
        sample['home_owner']['owner_session_id']='restarted'
        with pytest.raises(ValueError,match='HOME_OWNER_SESSION_CHANGED'):
            p.execute(compact,lambda *args:sample)


## @brief Verify that regulated angle is not mistaken for measured jaw start error.
def test_regulated_angle_is_not_mistaken_for_measured_jaw_start_error():
    p, sample, request, now = fixture()
    with patch('mission.planning.time.monotonic_ns', return_value=now):
        result = p.execute(request, lambda *args: sample)
        p.validate_result(result, lambda *args: sample, request)
    assert result['trajectory']['points'][0][6] == .163
    assert sample['home_owner']['q'][6] == .266
    assert 'home_replans' not in p.compute_metrics


## @brief Verify that changed hold target replans once and preserves geometry checks.
def test_changed_hold_target_replans_once_and_preserves_geometry_checks():
    p, sample, request, now = fixture()
    request['home_from_scan'] = False
    checks = []
    p.collision.check = lambda *args, **kwargs: checks.append(args) or True
    with patch('mission.planning.time.monotonic_ns', return_value=now):
        result = p.execute(request, lambda *args: sample)
        sample['home_owner']['gripper_hold_target'] = .20
        p.validate_result(result, lambda *args: sample, request)
    assert p.compute_metrics['home_replans'] == 1
    assert len(checks) == 2
    assert all(point[6] == .20 for point in result['trajectory']['points'])
    assert request['owner']['gripper_hold_target'] == .163


## @brief Verify that unheld changed jaw uses fresh measurement on single replan.
def test_unheld_changed_jaw_uses_fresh_measurement_on_single_replan():
    p, sample, request, now = fixture(False)
    with patch('mission.planning.time.monotonic_ns', return_value=now):
        result = p.execute(request, lambda *args: sample)
        sample['home_owner']['q'][6] = .327
        p.validate_result(result, lambda *args: sample, request)
    assert result['trajectory']['points'][0][6] == .327
    assert p.compute_metrics['home_replans'] == 1


## @brief Verify that recorded loss of regulation rejects home without reclosing.
# @param before_calculation Synthetic before calculation used to exercise this fixture specified
#   acceptance/rejection branch.
# @param wire Synthetic wire used to exercise this fixture specified acceptance/rejection branch.
@pytest.mark.parametrize('before_calculation', [True, False])
@pytest.mark.parametrize('wire', [True,False])
def test_recorded_loss_of_regulation_rejects_home_without_reclosing(before_calculation,wire):
    p, sample, request, now = fixture()
    if wire:request=json.loads(encode_request(request,lambda:now)[0])
    with patch('mission.planning.time.monotonic_ns', return_value=now):
        result = p.execute(request, lambda *args: sample)
        sample['home_owner'].update(gripper_command_active=False, grasp_assessment='UNKNOWN', q=[0.]*6+[.327])
        with pytest.raises(ValueError, match='HOME_GRIP_HOLD_LOST'):
            if before_calculation:p.execute(request, lambda *args: sample)
            else:p.validate_result(result, lambda *args: sample, request)
    assert 'home_replans' not in p.compute_metrics


## @brief Verify that replan cannot chase continually changing target.
def test_replan_cannot_chase_continually_changing_target():
    p, sample, request, now = fixture()
    calls = []
    original = p.execute
    ## @brief Supply the synthetic calculate behavior used by this regression fixture; delegates to
    #   `calls.append`.
    # @param args Additional positional values forwarded to the existing callable or retained by this
    #   fixture.
    # @return The computed or retained `result` value.
    def calculate(*args):
        calls.append(1)
        result = original(*args)
        sample['home_owner']['gripper_hold_target'] += .04
        return result
    p.execute = calculate
    with patch('mission.planning.time.monotonic_ns', return_value=now):
        result = p.execute(request, lambda *args: sample)
        with pytest.raises(ValueError, match='HOME_START_CHANGED_REPLAN_EXHAUSTED'):
            p.validate_result(result, lambda *args: sample, request)
    assert len(calls) == 2


## @brief Verify that live home guards.
# @param changes Changes supplied to `sample['home_owner'].update` by this helper.
# @param reason Retained diagnostic/rejection reason code.
@pytest.mark.parametrize('changes,reason', [
    ({'observed_ns': 1}, 'HOME_OWNER_STALE'),
    ({'frame_received_ns': 1}, 'HOME_OWNER_STALE'),
    ({'owner_session_id': 'other'}, 'HOME_OWNER_SESSION_CHANGED'),
    ({'feedback_ready': False}, 'HOME_OWNER_FEEDBACK_INVALID'),
    ({'target_valid': False}, 'HOME_OWNER_FEEDBACK_INVALID'),
    ({'grasp_assessment': 'UNKNOWN'}, 'HOME_GRASP_UNCONFIRMED'),
    ({'grasp_assessment': 'NOT_GRASPED'}, 'HOME_GRASP_LOST'),
])
def test_live_home_guards(changes, reason):
    p, sample, request, now = fixture()
    sample['home_owner'].update(changes)
    with patch('mission.planning.time.monotonic_ns', return_value=now):
        with pytest.raises(ValueError, match=reason):p.execute(request, lambda *args: sample)


## @brief Run the actual callbacks without a ROS node, SDK, or control output.
def test_perception_passes_fresh_owner_without_renewing_duplicate_or_lost_source():
    """Run the actual callbacks without a ROS node, SDK, or control output."""
    import ast
    import json
    from pathlib import Path
    import threading
    import time
    from types import SimpleNamespace as NS
    from unittest.mock import Mock
    import yaml
    from mission.scene import SceneBuffer
    from mission.scene_wait import transient_scene_error
    from mission.status_codec import decode_status

    _, sample, request, now = fixture()
    source = Path(__file__).parents[1]/'scripts/grasp_perception.py'
    cls = next(n for n in ast.parse(source.read_text()).body
               if isinstance(n, ast.ClassDef) and n.name == 'Perception')
    methods = [n for n in cls.body if isinstance(n, ast.FunctionDef)
               and n.name in ('owner', 'sample_context')]
    scope = dict(time=time, yaml=yaml, decode_status=decode_status,
                 take_batch=lambda subscription, msg, depth: [msg],
                 transient_scene_error=transient_scene_error)
    exec(compile(ast.Module(body=methods, type_ignores=[]), str(source), 'exec'), scope)
    cfg = {'frames': {'max_state_skew_s': .05, 'arm_history_depth':1},
           'execution': {'heartbeat_ttl_s': .25},
           'limits': {'sensor_age_s': .5, 'arm_age_s': .5, 'legs_age_s': .5}}
    scene = SceneBuffer(cfg)
    scene.bodies.append(sample['body'])
    scene.leg([0.]*12, now)
    node = NS(home_owner=None, owner_topic='arm', lock=threading.Lock(), backend=None,
              cfg=cfg, scene_buffer=scene, scene_error='',
              publisher_cache=NS(unique=Mock(return_value=True), reason=lambda _: ''),
              body_source=NS(provider=NS(fault='')))
    ## @brief Decode and retain one observed status or transport item.
    # @param owner Measured arm-owner status, including feedback validity, sessions and grip evidence.
    def receive(owner):
        scope['owner'](node, NS(data=json.dumps(owner)))
    owner = request['owner']
    with patch('time.monotonic_ns', return_value=now):
        receive(owner)
        saved = node.home_owner
        result = scope['sample_context'](node, None, None)
        assert result['home_owner'] is saved
        assert result['home_owner']['q'] == owner['q']
        assert result['home_owner']['q'] is not owner['q']
        receive(dict(owner, gripper_hold_target=.9))  # Same observed_ns is not new evidence.
        assert node.home_owner is saved
        node.publisher_cache.unique.return_value = False
        receive(owner)
        assert node.home_owner is None
        node.publisher_cache.unique.return_value = True
        receive(dict(owner, observed_ns=now-251_000_000))
        assert node.home_owner is None
        receive(dict(owner, feedback_ready=False))
        assert node.home_owner['feedback_ready'] is False
        scope['owner'](node, NS(data='invalid: [yaml'))
        assert node.home_owner is None
