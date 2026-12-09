#!/usr/bin/env python3
## @file subscription_batch_test.py
# @brief Offline queue/measurement tests; no ROS graph or actuator connections.
"""Offline queue/measurement tests; no ROS graph or actuator connections."""
from collections import deque
from pathlib import Path
from types import SimpleNamespace as NS
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from mission.subscription_batch import take_batch, dispatch_pending


## @brief Expose finite queued samples and record take calls for subscription batch-limit assertions.
class Handle:
    ## @brief Build isolated Handle test state for `rows`, `calls`.
    # @param rows Rows supplied to `deque` by this helper.
    def __init__(self, rows):
        self.rows=deque(rows);self.calls=0
    ## @brief Enter the owned resource scope.
    # @return The computed or retained `self` value.
    def __enter__(self):return self
    ## @brief Leave the synthetic subscription scope; its no-op exit preserves normal exception propagation.
    # @param args Additional positional values forwarded to the existing callable or retained by this
    #   fixture.
    def __exit__(self,*args):pass
    ## @brief Supply the synthetic take message behavior used by this regression fixture; delegates to
    #   `self.rows.popleft`.
    # @param args Additional positional values forwarded to the existing callable or retained by this
    #   fixture.
    # @return The selected success/available result or the explicit fallback from the conditional branch.
    def take_message(self,*args):
        self.calls+=1
        return (self.rows.popleft(),None) if self.rows else None


## @brief Check subscription batch contracts, including bounded drain keeps history and newest status, empty
#   queue does not wait or create samples, health reads queued measurement before freshness check.
class Tests(unittest.TestCase):
    ## @brief Compute subscription using `NS` and the supplied data.
    # @param rows Rows supplied to `Handle` by this helper.
    # @return The result produced by `NS` after the preceding validation/projection steps.
    def subscription(self, rows):
        return NS(handle=Handle(rows),msg_type=object,raw=False)
    ## @brief Verify that bounded drain keeps history and newest status.
    def test_bounded_drain_keeps_history_and_newest_status(self):
        rows=[dict(frame_received_ns=10+i,q=i) for i in range(8)]
        sub=self.subscription(rows[1:])
        batch=take_batch(sub,rows[0],4)
        self.assertEqual(batch,rows[:4])
        self.assertIs(batch[-1],rows[3])
        self.assertEqual(list(sub.handle.rows),rows[4:])
        self.assertEqual(sub.handle.calls,3)
        self.assertEqual([m['frame_received_ns'] for m in batch],[10,11,12,13])
    ## @brief Verify that empty queue does not wait or create samples.
    def test_empty_queue_does_not_wait_or_create_samples(self):
        first=object();sub=self.subscription([])
        self.assertEqual(take_batch(sub,first,32),[first])
        self.assertEqual(sub.handle.calls,1)
    ## @brief Verify that health reads queued measurement before freshness check.
    def test_health_reads_queued_measurement_before_freshness_check(self):
        from first_grasp_mission_test import Fixture
        from mission.scene import SceneBuffer,BodyPose
        f=Fixture();f.feed();now=round(f.now*1e9)
        original=f.m.inputs['scene']
        for queued_age,fresh in ((10_000_000,True),(600_000_000,False)):
            scene=SceneBuffer(f.m.cfg)
            scene.bodies.append(BodyPose(**original['body']))
            scene.arm([0.]*7,now-700_000_000,'arm')
            scene.leg([0.]*12,now)
            with self.assertRaisesRegex(ValueError,'SCENE_SNAPSHOT_STALE:live_arm'):scene.snapshot(now)
            queued=dict(q=[0.]*7,frame_received_ns=now-queued_age)
            sub=self.subscription([queued])
            self.assertTrue(dispatch_pending(sub,lambda msg:scene.arm(msg['q'],msg['frame_received_ns'],'arm')))
            if fresh:
                result=scene.snapshot(now)
                self.assertEqual(result.live_feedback_ns,queued['frame_received_ns'])
            else:
                with self.assertRaisesRegex(ValueError,'SCENE_SNAPSHOT_STALE:live_arm'):scene.snapshot(now)
            self.assertFalse(dispatch_pending(sub,lambda msg:self.fail('empty queue fabricated data')))

    ## @brief Verify that dispatch uses original bounded callback.
    def test_dispatch_uses_original_bounded_callback(self):
        sub=self.subscription(list(range(8)));seen=[]
        self.assertTrue(dispatch_pending(sub,lambda first:seen.extend(take_batch(sub,first,4))))
        self.assertEqual(seen,[0,1,2,3]);self.assertEqual(list(sub.handle.rows),[4,5,6,7])
        self.assertFalse(dispatch_pending(None,lambda msg:self.fail('missing subscription')))

    ## @brief Verify that depth one and invalid bounds.
    def test_depth_one_and_invalid_bounds(self):
        sub=self.subscription([2])
        self.assertEqual(take_batch(sub,1,1),[1])
        self.assertEqual(sub.handle.calls,0)
        for limit in [0,401,True,2.5]:
            with self.assertRaises(ValueError):take_batch(sub,1,limit)

    ## @brief Verify that coordinator rechecks queued status after slow scene without renewing leases.
    def test_coordinator_rechecks_queued_status_after_slow_scene_without_renewing_leases(self):
        import ast,copy,json,time,yaml
        from types import MethodType
        from first_grasp_mission_test import Integration
        from mission.status_codec import decode_status
        from mission.health_contract import source_ttl
        source=Path(__file__).parents[1]/'scripts/grasp_mission.py'
        cls=next(n for n in ast.parse(source.read_text()).body if isinstance(n,ast.ClassDef) and n.name=='Coordinator')
        tick=copy.deepcopy(next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='tick'))
        # Exercise the actual receive/scene/step ordering, with inert DDS inboxes.
        end=next(i for i,n in enumerate(tick.body) if isinstance(n,ast.Expr)
            and isinstance(n.value,ast.Call) and isinstance(n.value.func,ast.Attribute)
            and n.value.func.attr=='mark' and n.value.args[0].value=='engine_step')
        tick.body=tick.body[:end]+[ast.Return(value=ast.Name(id='effects',ctx=ast.Load()))]
        observe=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='observe')
        for scenario in ('fresh','missing','expired','future','duplicate_publisher','changed_publisher','fault'):
            with self.subTest(scenario=scenario):
                f,_=Integration().observation_fixture();now=[f.now]
                # Recorded failure ages: 612 ms R3 / 682 ms NAV after 576 ms work.
                for name,age in (('r3',.036),('nav',.106)):
                    f.m.inputs[name]['observed_ns']=int((f.now-age)*1e9)
                    f.m.received[name]=f.m.inputs[name]['observed_ns']/1e9
                inboxes={n:self.subscription([]) for n in ('r3','nav','owner','perception')}
                ## @brief Supply the synthetic slow scene behavior used by this regression fixture;
                #   delegates to `f.feed`.
                def slow_scene():
                    old={n:(f.m.inputs[n],f.m.received[n]) for n in ('r3','nav')}
                    f.now+=.556;f.feed();now[0]=f.now # 576 ms including fixture's 20 ms
                    for name,(value,received) in old.items():
                        fresh=copy.deepcopy(f.m.inputs[name])
                        if scenario=='expired':fresh['observed_ns']=round((now[0]-.7)*1e9)
                        if scenario=='future':fresh['observed_ns']=round((now[0]+.1)*1e9)
                        if scenario=='fault' and name=='r3':fresh['fault_latched']=True
                        f.m.inputs[name]=value;f.m.received[name]=received
                        if scenario!='missing':inboxes[name].handle.rows.append(NS(data=json.dumps(fresh)))
                clock=NS(monotonic=lambda:now[0],monotonic_ns=lambda:round(now[0]*1e9),thread_time=time.thread_time)
                scope=dict(time=clock,dispatch_pending=dispatch_pending,json=json,yaml=yaml,
                    decode_status=decode_status,source_ttl=source_ttl,TERMINAL={'BLOCKED','CANCELLED'},
                    TickTiming=lambda **kwargs:NS(mark=lambda _:None))
                exec(compile(ast.fix_missing_locations(ast.Module(body=[tick,observe],type_ignores=[])),str(source),'exec'),scope)
                node=NS(engine=f.m,cfg=f.m.cfg,physical=True,blockers=[],status_subscriptions=inboxes,
                    native_leg_input=None,odometry_subscription=None,base=None,refresh_scene=slow_scene,
                    body_source=NS(listener=NS(tf_sub=None,callback=None)),
                    health_checkpoint=lambda *args:None,input_diagnostics=NS(tick=lambda _:None,callback=lambda *args:None),topics={'r3':'r3','nav':'nav'},
                    gids={n:bytes([1]*16) for n in ('r3','nav')},gid_since={'r3':0,'nav':0})
                count=2 if scenario=='duplicate_publisher' else 1
                gid=[2 if scenario=='changed_publisher' else 1]*16
                node.get_publishers_info_by_topic=lambda _:[NS(endpoint_gid=gid)]*count
                node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=round(now[0]*1e9)))
                node.observe=MethodType(scope['observe'],node)
                scope['tick'](node)
                if scenario=='fresh':
                    self.assertEqual(f.m.state,'ARM_SEARCH')
                    self.assertEqual(f.m.inputs['r3']['observed_ns'],int(now[0]*1e9))
                    self.assertIsNone(f.m.stale_input_diagnostic)
                else:
                    self.assertIn(f.m.state,('BLOCKED','CANCELLED'))
                    if scenario in ('missing','expired','future'):
                        self.assertEqual(f.m.stale_input_diagnostic['stale_sources'],['r3','nav'])

    ## @brief Verify that ready detection is ingested before slow scene or before step.
    def test_ready_detection_is_ingested_before_slow_scene_or_before_step(self):
        import ast,copy,time
        from first_grasp_mission_test import Integration
        source=Path(__file__).parents[1]/'scripts/grasp_mission.py'
        cls=next(n for n in ast.parse(source.read_text()).body if isinstance(n,ast.ClassDef) and n.name=='Coordinator')
        tick=copy.deepcopy(next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='tick'))
        end=next(i for i,n in enumerate(tick.body) if isinstance(n,ast.Expr)
            and isinstance(n.value,ast.Call) and isinstance(n.value.func,ast.Attribute)
            and n.value.func.attr=='mark' and n.value.args[0].value=='engine_step')
        tick.body=tick.body[:end]+[ast.Return(value=ast.Name(id='effects',ctx=ast.Load()))]
        for arrival in ('already_queued','during_scene'):
            with self.subTest(arrival=arrival):
                f,request=Integration().observation_fixture()
                f.m.effects.clear()
                result=f.compute(request);result['found']=False
                f.now+=.38;f.feed() # Completion is already 400 ms old.
                now=[f.now];inbox=self.subscription([result] if arrival=='already_queued' else [])
                handled=[]
                ## @brief Decode and retain one observed status or transport item.
                # @param message Received message or diagnostic text consumed by this adapter.
                def receive(message):
                    handled.append((now[0],f.m.result(message,now[0])))
                ## @brief Supply the synthetic slow scene behavior used by this regression fixture;
                #   delegates to `f.feed`.
                def slow_scene():
                    f.now+=.18;f.feed();now[0]=f.now # Another 200 ms.
                    if arrival=='during_scene':
                        # A newer completion arrives while scene work owns the executor.
                        newer=copy.deepcopy(result)
                        newer['observed_ns']=round((f.now-.40)*1e9)
                        inbox.handle.rows.append(newer)
                scope=dict(time=NS(monotonic=lambda:now[0],monotonic_ns=lambda:round(now[0]*1e9)),
                    dispatch_pending=dispatch_pending,TickTiming=lambda **kw:NS(mark=lambda _:None))
                exec(compile(ast.fix_missing_locations(ast.Module(body=[tick],type_ignores=[])),str(source),'exec'),scope)
                node=NS(engine=f.m,cfg=f.m.cfg,physical=True,blockers=[],status_subscriptions={},
                    compute_result_subscription=inbox,result=receive,native_leg_input=None,
                    odometry_subscription=None,base=None,refresh_scene=slow_scene,
                    body_source=NS(listener=NS(tf_sub=None,callback=None)),health_checkpoint=lambda *args:None,input_diagnostics=NS(tick=lambda _:None))
                node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=round(now[0]*1e9)))
                effects=scope['tick'](node)
                self.assertEqual(len(handled),1)
                self.assertTrue(handled[0][1])
                self.assertFalse(any(k=='trajectory' for k,_ in effects))
                self.assertNotEqual(f.m.state,'BLOCKED')
                self.assertEqual(f.m.cfg['execution']['detection_result_ttl_s'],.5)


if __name__=='__main__':unittest.main()
