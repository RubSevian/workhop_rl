## @file detection_delivery_test.py
# @brief Delayed detection recovery must never adopt an old target or move the arm.
"""Delayed detection recovery must never adopt an old target or move the arm."""
import json
import queue
import threading
import math
from types import SimpleNamespace as NS
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).parent))
import first_grasp_mission_test as integration
from grasp_perception import Perception
from mission.compute_cancel import ComputeCancellation
import pytest


## @brief Supply the synthetic search behavior used by this regression fixture; delegates to
#   `integration.Integration().observation_fixture`.
# @return Tuple of `f`, `r`.
def search():
    f,r=integration.Integration().observation_fixture()
    f.effects.clear();f.m.effects.clear()
    return f,r


## @brief Verify that configured 500ms boundary and recorded delays.
# @param age Original status observation age in seconds.
# @param found Synthetic found used to exercise this fixture specified acceptance/rejection branch.
@pytest.mark.parametrize('age',(.394169952,.428900672,.499,.500,.500000001,.501))
@pytest.mark.parametrize('found',(False,True))
def test_configured_500ms_boundary_and_recorded_delays(age,found):
    f,request=search();r=f.compute(request);r['found']=found
    now=float(math.ceil(f.now)+1)
    r['observed_ns']=round((now-age)*1e9)
    f.now=now-.02;f.feed()
    assert f.m.cfg['execution']['heartbeat_ttl_s']==.25
    assert f.m.cfg['execution']['detection_result_ttl_s']==.5
    accepted=f.m.result(r,now)
    assert accepted==(age<=.5)
    assert f.m.last_result_diagnostic['result_ttl_s']==.5
    if accepted:
        assert f.m.state!='BLOCKED'
    else:
        assert f.m.object_anchor is None and f.m.retry_operation=='detect'
        assert not any(kind=='trajectory' for kind,_ in f.m.effects)


## @brief Verify that stale positive is discarded and only one fresh request is allowed.
def test_stale_positive_is_discarded_and_only_one_fresh_request_is_allowed():
    f,request=search();r=f.compute(request)
    f.now+=.50;f.feed()
    assert not f.m.result(r,f.now)
    assert f.m.object_anchor is None and f.m.pending is None
    assert f.m.retry_operation=='detect' and not f.m.effects
    since=f.m.recovery_since
    assert not f.m.result(r,f.now)  # duplicate cannot consume retry or change target
    f.now+=.26;effects=f.tick(False)
    requests=[d for k,d in effects if k=='compute']
    assert len(requests)==1 and requests[0]['id']!=request['id']
    assert requests[0]['operation']=='detect'
    assert not any(k=='trajectory' for k,_ in effects)
    late=f.compute(requests[0]);f.now+=.50;f.feed()
    assert not f.m.result(late,f.now)
    assert f.m.state=='BLOCKED' and f.m.reason=='DETECTION_RESULT_RETRY_EXHAUSTED'
    assert f.m.object_anchor is None and since is not None


## @brief Verify that cancel prevents retry and late target admission.
def test_cancel_prevents_retry_and_late_target_admission():
    f,request=search();r=f.compute(request);f.now+=.50;f.feed()
    f.m.result(r,f.now);f.m.cancel(f.now,'OPERATOR_CANCEL')
    f.now+=.3;effects=f.tick(False)
    assert not any(k=='compute' for k,_ in effects)
    assert not f.m.result(r,f.now) and f.m.object_anchor is None


## @brief Verify that retry requires zero command and has existing recovery deadline.
def test_retry_requires_zero_command_and_has_existing_recovery_deadline():
    for fail in ('motion','deadline'):
        f,request=search();r=f.compute(request);f.now+=.50;f.feed();f.m.result(r,f.now)
        if fail=='motion':f.r3.update(phase='RL_ACTIVE',motion_command=[.1,0,0]);f.now+=.3
        else:f.now+=31
        effects=f.tick(False)
        assert f.m.state=='BLOCKED'
        assert not any(k=='compute' for k,_ in effects)


## @brief Verify that delivery preserves completion timestamp and honors cancellation.
def test_delivery_preserves_completion_timestamp_and_honors_cancellation():
    for cancelled in (False,True):
        sent=[];cancel=ComputeCancellation()
        r=dict(id=1,session_id='s',observed_ns=1,ok=True,found=False)
        cancel.begin(dict(r,operation='detect'))
        if cancelled:cancel.observe(dict(session_id='s',observed_ns=2,state='BLOCKED'))
        n=NS(completed=queue.Queue(1),busy=True,stop_event=threading.Event(),
            compute_cancel=cancel,controlled_stop=False,results=NS(publish=lambda msg:sent.append(json.loads(msg.data))))
        n.completed.put((r,json.dumps(r)))
        Perception.publish_completed(n)
        assert not n.busy
        assert len(sent)==(0 if cancelled else 1)
        if sent:
            assert sent[0]['observed_ns']==1 and sent[0]['publish_started_ns']>1


## @brief Verify that prepared motion is not current after cancel or replacement.
def test_prepared_motion_is_not_current_after_cancel_or_replacement():
    f,_=search();f.m.pending=None
    f.m.request('scan_step',f.now)
    compute=f.m.drain()[-1][1]
    assert f.m.effect_current('compute',compute)
    assert f.m.result(f.compute(compute),f.now)
    trajectory=next(data for kind,data in f.m.drain() if kind=='trajectory')
    assert not f.m.effect_current('compute',compute)
    assert f.m.effect_current('trajectory',trajectory)
    f.m.pending['id']+=1
    assert not f.m.effect_current('trajectory',trajectory)
    f.m.pending['id']-=1
    f.m.cancel(f.now,'OPERATOR_CANCEL')
    assert not f.m.effect_current('trajectory',trajectory)
