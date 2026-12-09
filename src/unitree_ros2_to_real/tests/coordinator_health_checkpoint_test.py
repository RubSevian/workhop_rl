"""Offline replay of coordinator supervision; no ROS import or actuator access.

Recorded stage durations are retained, including the 815 ms tick and its tail.
Source messages are synthetic 50 Hz samples. This tests scheduling and lease
semantics; it does not reproduce Jetson scheduling or certify physical motion.
"""
import ast
import json
from pathlib import Path
import sys
import time
from types import MethodType, SimpleNamespace as NS
import unittest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE/'scripts'))
from mission.core import Mission, TERMINAL, ARM_PHASES
from mission.health_contract import source_ttl, CONTROLLED_HOME_PHASES
from mission.input_diagnostics import InputDiagnostics
from mission.publisher_cache import EndpointCache
from mission.status_codec import decode_status
from mission.stop_home import HomeDispatch
from mission.subscription_batch import dispatch_pending, take_batch

# 09.12 launch 745636266304, mission_tick_timing at PREGRASP.
STAGES = [
    dict(input_r3=.002346272,input_nav=.000059936,input_owner=.000043232,
         input_perception=.000015072,compute_early=.000026912,legs=.000732704,
         odometry=.000050464,tf=.000031392,scene=.007018720,input_recheck=.000150080,
         engine_step=.002408128,readiness=.000346752,health_encode=.000144160,
         health_publish=.001893568,effects_and_home=.000275168,status_encode=.007910112,
         status_publish=.002178752),
    dict(input_r3=.001655648,input_nav=.000030464,input_owner=.035489600,
         input_perception=.057283904,compute_early=.076744224,legs=.096264800,
         odometry=.065333216,tf=.125477280,scene=.136122336,input_recheck=.081467680,
         engine_step=.022527616,readiness=.011202624,health_encode=.003704064,
         health_publish=.006563584,effects_and_home=.072088736,status_encode=.017718464,
         status_publish=.005524544),
    dict(input_r3=.037882912,input_nav=.005280928,input_owner=.034520928,
         input_perception=.014764288,compute_early=.000312640,legs=.067584832,
         odometry=.049673344,tf=.036531584,scene=.147082112,input_recheck=.016301696,
         engine_step=.007149728,readiness=.000395872,health_encode=.000155872,
         health_publish=.000205824,effects_and_home=.001832512,status_encode=.003314816,
         status_publish=.000329088),
]
BETWEEN = [.030401984, .071924960]


class Replay:
    def __init__(self, *, checkpoints=True, overhead_s=.0):
        self.ns=483357982048;self.index=0;self.overhead_s=overhead_s
        self.mode='fresh';self.gid=bytes([1]*16);self.count=1;self.samples=[]
        clock=NS(monotonic=lambda:self.ns/1e9,monotonic_ns=lambda:self.ns,
                 thread_time=time.thread_time)
        replay=self
        class Timing:
            def __init__(self,**unused):self.health_samples=[]
            def mark(self,name):
                # Extra checkpoint work is explicit, rather than silently free.
                if name.endswith('_health_inputs'):replay.advance(replay.overhead_s)
                replay.advance(STAGES[replay.index].get(name,0.))
            def finish(self,node):self.mark('status_publish')
        source=ast.parse((PACKAGE/'scripts/grasp_mission.py').read_text())
        cls=next(n for n in source.body if isinstance(n,ast.ClassDef) and n.name=='Coordinator')
        names={'observe','publish_health','health_checkpoint','tick'}
        scope=dict(time=clock,json=json,yaml=yaml,TickTiming=Timing,String=NS,
                   dispatch_pending=dispatch_pending,take_batch=take_batch,
                   decode_status=decode_status,source_ttl=source_ttl,TERMINAL=TERMINAL,
                   ARM_PHASES=ARM_PHASES,CONTROLLED_HOME_PHASES=CONTROLLED_HOME_PHASES,
                   home_dispatch_blocker=lambda *args,**kw:'NOT_STOPPING',
                   physical_retreat_qualified=lambda cfg:False)
        exec(compile(ast.Module(body=[n for n in cls.body if isinstance(n,ast.FunctionDef)
                                     and n.name in names],type_ignores=[]),'actual-coordinator','exec'),scope)
        cfg=dict(execution=dict(heartbeat_ttl_s=.25,r3_status_ttl_s=.5,
                 nav_status_ttl_s=.6,perception_status_ttl_s=1.5,mission_health_ttl_s=.5),
                 frames=dict(arm_history_depth=32),collision=dict(payload_enabled=True,environment_enabled=True))
        e=Mission.__new__(Mission)
        e.cfg=cfg;e.inputs={};e.received={};e.input_rejections={};e.state='PREGRASP'
        e.session='mission';e.revision=1;e.wait_goal_stale_since=None;e.recovery_since=None
        e.stale_input_diagnostic=None;e.effects=[];e.pending=None;e.reason='';e.events=[]
        e.return_navigation=NS(request_ns=0,target=lambda:None)
        e.base_motion_window={'home_completed_ns':None}
        e.step=lambda *args:[];e.status=lambda now:{}
        templates=dict(r3=dict(state='ACTIVE',phase='RL_ZERO',fault_latched=False),
            nav=dict(session_id='nav'),
            owner=dict(owner_session_id='arm',q=[0.]*7,mission_capable=True,feedback_ready=True,target_valid=True),
            perception=dict(ready=True,reason='READY'))
        class Handle:
            def __init__(self,name):self.name=name;self.last=0;self.first=None
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def take_message(self,*args):
                if replay.mode=='missing':return None
                stamp=replay.ns//20000000*20000000
                if replay.mode=='expired':stamp-=2000000000
                if replay.mode=='future':stamp+=100000000
                if self.first is None:self.first=stamp
                if replay.mode=='duplicate':stamp=self.first
                if stamp==self.last:return None
                self.last=stamp
                value=dict(templates[self.name],observed_ns=stamp)
                if self.name=='owner':value['frame_received_ns']=stamp
                if replay.mode=='not_ready' and self.name=='perception':value['ready']=False
                return NS(data=json.dumps(value)),None
        subs={name:NS(handle=Handle(name),msg_type=object,raw=False) for name in templates}
        cache=EndpointCache(tuple(templates),1.)
        def refresh():cache.refresh(lambda topic:[NS(endpoint_gid=self.gid)]*self.count,now_ns=lambda:self.ns)
        refresh()
        client=NS(service_is_ready=lambda:True)
        self.node=NS(engine=e,cfg=cfg,physical=True,blockers=[],short_journal=None,
            input_diagnostics=InputDiagnostics(),status_subscriptions=subs,
            owner_subscription=subs['owner'],arm_state_transport='yaml',
            topics={n:n for n in templates},publisher_cache=cache,
            prioritized_graph_refresh=(.1,refresh),gids={n:self.gid for n in templates},
            gid_since={n:0 for n in templates},observe_gripper=lambda value:None,
            get_publishers_info_by_topic=lambda topic:cache.endpoints(topic,self.ns),
            count_publishers=lambda topic:len(cache.endpoints(topic,self.ns)),
            native_leg_input=None,odometry_subscription=None,base=None,
            body_source=NS(listener=NS(tf_sub=None,callback=None),diagnostics={}),
            scene_buffer=NS(arm=lambda *args:None,diagnostics=lambda now:{}),refresh_scene=lambda:None,
            scene_error='',stale_fault_reported=False,cancel=client,home=client,
            health_pub=NS(publish=lambda msg:self.samples.append(json.loads(msg.data))),
            status_pub=NS(publish=lambda msg:None),cancel_future=None,owner_cancel_ack=False,
            home_dispatch=HomeDispatch(),stop_home_status=None,stop_home_result='',
            get_logger=lambda:NS(info=lambda msg:None),grip_observer=None,grip_error='',grip_log=None,
            get_clock=lambda:NS(now=lambda:NS(nanoseconds=self.ns)))
        for name in names:setattr(self.node,name,MethodType(scope[name],self.node))
        if not checkpoints:self.node.health_checkpoint=lambda *args:None

    def advance(self,seconds):self.ns+=round(seconds*1e9)
    def run(self):
        for i in range(len(STAGES)):
            self.index=i
            if i:self.advance(BETWEEN[i-1])
            # The installed scheduler already refreshes the graph between ticks.
            self.node.prioritized_graph_refresh[1]()
            self.node.tick()
        return max((b['observed_ns']-a['observed_ns'])/1e9
                   for a,b in zip(self.samples,self.samples[1:]))


class CheckpointTests(unittest.TestCase):
    def test_recorded_trace_reproduces_failure_without_checkpoints(self):
        replay=Replay(checkpoints=False)
        gap=replay.run()
        self.assertAlmostEqual(gap,.741552736,places=4)
        gaps=[(b['observed_ns']-a['observed_ns'])/1e9 for a,b in zip(replay.samples,replay.samples[1:])]
        self.assertAlmostEqual(gaps[-1],.605820832,places=4)

    def test_recorded_stages_and_added_checkpoint_cost_fit_existing_lease(self):
        for overhead in (0.,.025,.05):
            with self.subTest(extra_checkpoint_s=overhead):
                replay=Replay(overhead_s=overhead)
                self.assertLess(replay.run(),.5)
                self.assertTrue(all(sample['ready'] for sample in replay.samples))
                self.assertTrue(all(sample['phase']=='PREGRASP' for sample in replay.samples))
                self.assertEqual(replay.node.engine.effects,[])

    def test_missing_expired_future_and_unready_inputs_cannot_renew_permission(self):
        for mode in ('missing','expired','future','not_ready'):
            with self.subTest(mode=mode):
                replay=Replay();replay.mode=mode;replay.run()
                self.assertFalse(any(sample['ready'] for sample in replay.samples))
                if mode!='not_ready':self.assertEqual(replay.node.engine.received,{})

    def test_repeated_samples_do_not_renew_original_source_leases(self):
        replay=Replay();replay.mode='duplicate';replay.run()
        self.assertTrue(replay.samples[0]['ready'])
        self.assertFalse(replay.samples[-1]['ready'])
        for name,sub in replay.node.status_subscriptions.items():
            self.assertEqual(replay.node.engine.inputs[name]['observed_ns'],sub.handle.first)
            self.assertEqual(replay.node.engine.received[name],sub.handle.first/1e9)

    def test_competing_publishers_remain_a_refusal(self):
        replay=Replay();replay.count=2;replay.node.prioritized_graph_refresh[1]()
        replay.run()
        self.assertFalse(any(sample['ready'] for sample in replay.samples))
        self.assertEqual(replay.node.engine.received,{})

    def test_checkpoints_are_throttled_and_do_not_dispatch_compute_or_motion(self):
        replay=Replay();timing=NS(mark=lambda name:None,health_samples=[])
        replay.node.compute_result_subscription=object()
        replay.node.result=lambda *args:self.fail('checkpoint consumed a compute result')
        replay.node.health_checkpoint(timing,'first')
        self.assertEqual(len(replay.samples),1)
        replay.node.health_checkpoint(timing,'same_time')
        self.assertEqual(len(replay.samples),1)
        self.assertEqual(replay.node.engine.effects,[])

    def test_expired_graph_is_not_renewed_if_refresh_fails(self):
        replay=Replay();replay.advance(2.)
        replay.node.prioritized_graph_refresh=(.1,lambda:None)
        replay.node.health_checkpoint(NS(mark=lambda name:None,health_samples=[]),'expired_graph')
        self.assertFalse(replay.samples[-1]['ready'])
        self.assertIn('publisher_graph',replay.samples[-1]['readiness_blockers'])

    def test_changed_publisher_cancels_the_session_during_a_checkpoint(self):
        replay=Replay();timing=NS(mark=lambda name:None,health_samples=[])
        replay.node.health_checkpoint(timing,'first')
        replay.advance(.12);replay.gid=bytes([2]*16)
        replay.node.health_checkpoint(timing,'changed_owner')
        self.assertEqual(replay.node.engine.state,'CANCELLED')
        self.assertEqual(replay.samples[-1]['phase'],'CANCELLED')
        self.assertIsNone(replay.node.engine.pending)

    def test_single_operation_over_the_lease_still_expires(self):
        # A cooperative checkpoint cannot certify an operation that blocks it.
        replay=Replay();original=STAGES[1]['tf']
        try:
            STAGES[1]['tf']=.7
            self.assertGreater(replay.run(),.5)
        finally:STAGES[1]['tf']=original


if __name__=='__main__':unittest.main()
