## @file compute_admission_test.py
# @brief Dropped compute requests cannot leave an unbounded PREGRASP wait.
"""Dropped compute requests cannot leave an unbounded PREGRASP wait."""
import copy
import ast,json,queue,time
from pathlib import Path
from types import SimpleNamespace
from compute_result_transport_test import pending
from mission.compute_admission import receipt,encode_request
from mission.publisher_cache import PublisherCache


## @brief Verify that wire request keeps selected approval and does not mutate full plan.
def test_wire_request_keeps_selected_approval_and_does_not_mutate_full_plan():
    plan=dict(world_grasp_anchor={'epoch':'original'},approved_segments={
        op:dict(points=[[i]*7]*500,collision_context={'epoch':op})
        for i,op in enumerate(('pregrasp','approach','retreat','close','return_scan'))})
    request=dict(operation='pregrasp',grasp_plan=plan,observed_ns=1)
    before=copy.deepcopy(request)
    wire,stamp=encode_request(request,lambda:42)
    decoded=json.loads(wire)
    assert stamp==decoded['observed_ns']==42 and request==before
    assert decoded['grasp_plan']['approved_segments']=={'pregrasp':plan['approved_segments']['pregrasp']}
    assert decoded['grasp_plan']['world_grasp_anchor']==plan['world_grasp_anchor']
    assert len(wire)<len(json.dumps(request))/3


## @brief Verify that home request omits completed segments but keeps identity and owner.
def test_home_request_omits_completed_segments_but_keeps_identity_and_owner():
    plan=dict(scan_q=[.1]*6,world_grasp_anchor={'epoch':'original'},approved_segments={
        op:dict(points=[[i]*7]*500) for i,op in enumerate(('pregrasp','approach','retreat','close'))})
    for from_scan in (False,True):
        request=dict(operation='home',id=7,session_id='mission',owner_session_id='owner',
            navigation_session_id='nav',goal_revision=3,home_from_scan=from_scan,grasp_plan=plan,
            owner={'gripper_command_active':True,'grasp_assessment':'GRASPED'},observed_ns=1)
        before=copy.deepcopy(request)
        wire,stamp=encode_request(request,lambda:42);decoded=json.loads(wire)
        assert request==before
        assert decoded==dict(request,observed_ns=stamp,
                             grasp_plan={'scan_q':plan['scan_q']} if from_scan else {})
        assert len(wire)<len(json.dumps(request))/20


## @brief Supply the synthetic dispatched behavior used by this regression fixture; delegates to `pending`.
# @return Tuple of `f`, `request`, `result`.
def dispatched():
    f,result=pending()
    request=f.m.effects[-1][1]
    request['observed_ns']=int(f.now*1e9)
    f.m.compute_dispatched(request,f.now)
    return f,request,result


## @brief Verify that missing receipt blocks without replaying any request.
def test_missing_receipt_blocks_without_replaying_any_request():
    f,request,_=dispatched()
    f.m.drain();f.now+=2.1
    effects=f.tick(False)
    assert f.m.state=='BLOCKED'
    assert f.m.reason=='COMPUTE_ACCEPTANCE_TIMEOUT:grasp_plan'
    assert not any(kind in ('compute','trajectory') for kind,_ in effects)


## @brief Verify that tf failure keeps original input evidence after recovery.
def test_tf_failure_keeps_original_input_evidence_after_recovery():
    f,_=pending()
    f.nav.update(navigation_ready=False,tf_error='pair_expired',
                 tf_pair={'tf_samples':0,'waiting_reason':'tf_missing'},health_ages={'odom':.62})
    f.tick(False)
    assert f.m.reason=='TF_ODOM_ARM_OR_PERCEPTION_INVALID'
    frozen=copy.deepcopy(f.m.invalid_input_diagnostic)
    f.nav.update(navigation_ready=True,tf_error='',tf_pair={'tf_samples':20})
    f.tick(False)
    assert f.m.state=='BLOCKED' and f.m.invalid_input_diagnostic==frozen
    assert frozen['tf_pair']['tf_samples']==0 and frozen['feedback_ready'] is True


## @brief Verify that accepted long compute and early result remain valid.
def test_accepted_long_compute_and_early_result_remain_valid():
    f,request,result=dispatched()
    ack=receipt(request,True,'ACCEPTED',int((f.now+.1)*1e9))
    assert f.m.compute_receipt(ack,f.now+.2)
    assert f.m.pending['accepted']
    result['observed_ns']=int((f.now+350)*1e9)
    assert f.m.result(result,f.now+350)
    assert f.m.state=='PREGRASP'
    f,request,result=dispatched()
    assert f.m.result(result,f.now+.1) # Result can overtake ACK on another topic.


## @brief Verify that wrong identity future stamp and duplicate receipts do not mutate pending.
def test_wrong_identity_future_stamp_and_duplicate_receipts_do_not_mutate_pending():
    for key in ('id','session_id','navigation_session_id','owner_session_id','goal_revision','operation','request_stamp_ns','observed_ns','accepted'):
        f,request,_=dispatched();before=copy.deepcopy(f.m.pending)
        ack=receipt(request,True,'ACCEPTED',int(f.now*1e9))
        ack[key]='wrong' if key!='observed_ns' else int((f.now+1)*1e9)
        assert not f.m.compute_receipt(ack,f.now)
        assert f.m.pending==before
    f,request,_=dispatched();ack=receipt(request,True,'ACCEPTED',int(f.now*1e9))
    assert f.m.compute_receipt(ack,f.now)
    ack.update(accepted=False,reason='REQUEST_NOT_NEW')
    assert not f.m.compute_receipt(ack,f.now)
    assert f.m.state=='PLAN_GRASP'


## @brief Verify that rejection and late response block and cancellation is final.
def test_rejection_and_late_response_block_and_cancellation_is_final():
    f,request,_=dispatched()
    assert f.m.compute_receipt(receipt(request,False,'REQUEST_STALE',int(f.now*1e9)),f.now)
    assert f.m.reason=='COMPUTE_REJECTED:REQUEST_STALE'
    f,request,result=dispatched()
    assert not f.m.result(result,f.now+2.1)
    assert f.m.reason=='COMPUTE_ACCEPTANCE_TIMEOUT:grasp_plan'
    assert not f.m.compute_receipt(receipt(request,True,'ACCEPTED',int(f.now*1e9)),f.now+2.2)


## @brief Verify that perception admission reports rejection and enqueues only once.
def test_perception_admission_reports_rejection_and_enqueues_only_once():
    # Execute the production callback with transport doubles, no ROS participants.
    tree=ast.parse((Path(__file__).parents[1]/'scripts/grasp_perception.py').read_text())
    cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Perception')
    callback=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='request')
    ns=dict(json=json,queue=queue,time=time,String=lambda **kw:SimpleNamespace(**kw),CONTROLLED_HOME_PHASES=())
    exec(compile(ast.Module(body=[callback],type_ignores=[]),'production_callback','exec'),ns)
    for reason in ('','BUSY','BACKEND_NOT_READY','REQUEST_STALE','QUEUE_FULL'):
        emitted=[]
        f,request,_=dispatched();request['observed_ns']=time.monotonic_ns()-(1_000_000_000 if reason=='REQUEST_STALE' else 0)
        obj=SimpleNamespace(backend=None if reason=='BACKEND_NOT_READY' else object(),busy=reason=='BUSY',publisher_cache=PublisherCache(('compute',)),
            count_publishers=lambda _:1,cfg=f.m.cfg,last_request=0,request_session='',jobs=queue.Queue(1),
            receipts=SimpleNamespace(publish=lambda msg:emitted.append(json.loads(msg.data))),
            compute_cancel=SimpleNamespace(begin=lambda _:None),short_journal=None)
        if reason=='QUEUE_FULL':obj.jobs.put({'existing':True})
        obj.refresh_publisher_cache=lambda:obj.publisher_cache.refresh(obj.count_publishers)
        ns['request'](obj,SimpleNamespace(data=json.dumps(request)))
        assert emitted[-1]['reason']==(reason or 'ACCEPTED')
        assert emitted[-1]['accepted']==(not reason)
        if not reason:
            assert obj.jobs.get_nowait()['id']==request['id']
            ns['request'](obj,SimpleNamespace(data=json.dumps(request)))
            assert emitted[-1]['accepted'] is False and obj.jobs.empty()
        elif reason!='QUEUE_FULL':assert obj.jobs.empty()


## @brief Verify that delivery deadline independent of heartbeat and duplicate publisher.
def test_delivery_deadline_independent_of_heartbeat_and_duplicate_publisher():
    tree=ast.parse((Path(__file__).parents[1]/'scripts/grasp_perception.py').read_text())
    cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Perception')
    callback=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='request')
    clock=SimpleNamespace(monotonic_ns=lambda:10_000_000_000,monotonic=lambda:10.)
    ns=dict(json=json,queue=queue,time=clock,String=lambda **kw:SimpleNamespace(**kw),CONTROLLED_HOME_PHASES=())
    exec(compile(ast.Module(body=[callback],type_ignores=[]),'production_callback','exec'),ns)
    for age,count,expected in ((.270,1,'ACCEPTED'),(1.,1,'ACCEPTED'),(1.001,1,'REQUEST_STALE'),
                               (-.001,1,'REQUEST_STALE'),(.1,2,'PUBLISHER_NOT_UNIQUE:compute:2')):
        emitted=[];f,request,_=dispatched();request['observed_ns']=10_000_000_000-round(age*1e9)
        cache=PublisherCache(('compute',))
        # Use the same deterministic monotonic clock for the graph observation.
        refresh=cache.refresh
        cache.refresh=lambda query:refresh(query,clock.monotonic_ns)
        obj=SimpleNamespace(backend=object(),busy=False,publisher_cache=cache,count_publishers=lambda _:count,
            cfg=f.m.cfg,last_request=0,request_session='',jobs=queue.Queue(1),
            receipts=SimpleNamespace(publish=lambda msg:emitted.append(json.loads(msg.data))),
            compute_cancel=SimpleNamespace(begin=lambda _:None),short_journal=None)
        obj.refresh_publisher_cache=lambda:obj.publisher_cache.refresh(obj.count_publishers)
        ns['request'](obj,SimpleNamespace(data=json.dumps(request)))
        assert emitted[-1]['reason']==expected
        assert obj.jobs.qsize()==(expected=='ACCEPTED')
        assert emitted[-1]['request_age_s']==age
