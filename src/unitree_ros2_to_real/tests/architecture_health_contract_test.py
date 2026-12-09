## @file architecture_health_contract_test.py
# @brief v4 status TTL boundaries; no ROS init, camera, serial or actuator output.
"""v4 status TTL boundaries; no ROS init, camera, serial or actuator output."""
import copy
import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[3]
sys.path.insert(0, str(PACKAGE/'scripts'))
from mission.config import load
from mission.core import Mission
from mission.health_contract import source_ttl
from mission.stop_home import geometry_home_ready

CONFIG = ROOT/'repos/rars01_graspnet/config/jetson_orin_nano.yaml'


## @brief Check architecture health contract contracts, including coordinator reports each gate and logs
#   only changes, mission lease is separate from other heartbeat limits, leg freshness uses configured
#   measurement age.
class HeartbeatContracts(unittest.TestCase):
    ## @brief Construct a fresh isolated fixture for each regression case.
    def setUp(self):
        self.cfg = load(CONFIG, ROOT)

    ## @brief Verify that coordinator reports each gate and logs only changes.
    def test_coordinator_reports_each_gate_and_logs_only_changes(self):
        import ast,json
        from types import SimpleNamespace as NS
        from unittest.mock import Mock
        tree=ast.parse((PACKAGE/'scripts/grasp_mission.py').read_text())
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Coordinator')
        tick=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='publish_health')
        start=next(i for i,n in enumerate(tick.body) if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='readiness_checks' for t in n.targets))
        end=next(i for i,n in enumerate(tick.body[start:],start) if isinstance(n,ast.Expr) and isinstance(n.value,ast.Call) and isinstance(n.value.func,ast.Attribute) and n.value.func.attr=='mark')
        code=compile(ast.Module(body=tick.body[start:end],type_ignores=[]),'actual-coordinator-readiness','exec')
        owner=dict(mission_capable=True,feedback_ready=True,target_valid=True)
        fresh={'owner':True,'perception':True}
        node=NS(physical=True,blockers=[],cancel=NS(service_is_ready=lambda:True),home=NS(service_is_ready=lambda:True),
            publisher_cache=NS(reason=lambda _:''),topics={'owner':'/owner'},count_publishers=lambda _:1,get_logger=Mock(return_value=Mock()),scene_error='')
        engine=NS(fresh=lambda name,now:fresh[name],inputs={'perception':{'reason':'READY'}})
        journal=Mock()
        scope=dict(prefix='',self=node,e=engine,now=100.,owner=owner,perception_ready=True,journal=journal,json=json,
            time=NS(monotonic_ns=lambda:100_000_000_000))
        exec(code,scope);self.assertTrue(scope['ready']);self.assertEqual(scope['readiness_blockers'],[])
        exec(code,scope);self.assertEqual(journal.put.call_count,1)
        for key in ('mission_capable','feedback_ready','target_valid'):
            owner[key]=False;exec(code,scope)
            self.assertFalse(scope['ready']);self.assertEqual(len(scope['readiness_blockers']),1)
            owner[key]=True
        fresh['perception']=False;exec(code,scope)
        self.assertEqual(scope['readiness_blockers'],['perception_fresh'])
        fresh['perception']=True;node.home.service_is_ready=lambda:False;exec(code,scope)
        self.assertEqual(scope['readiness_blockers'],['home_service'])
        node.home.service_is_ready=lambda:True;node.count_publishers=lambda _:2;exec(code,scope)
        self.assertEqual(scope['readiness_blockers'],['publisher:owner'])
        node.count_publishers=lambda _:1;exec(code,scope);self.assertTrue(scope['ready'])
        for reason in ('PUBLISHER_CHECK_STALE','PUBLISHER_NOT_UNIQUE:/computed:2'):
            node.publisher_cache.reason=lambda _,r=reason:r
            exec(code,scope)
            self.assertFalse(scope['ready'])
            self.assertEqual(scope['readiness_blockers'],['publisher_graph'])

    ## @brief Verify that mission lease is separate from other heartbeat limits.
    def test_mission_lease_is_separate_from_other_heartbeat_limits(self):
        self.assertEqual(self.cfg['execution']['heartbeat_ttl_s'],.25)
        self.assertEqual(self.cfg['execution']['mission_health_ttl_s'],.5)

    ## @brief Verify that leg freshness uses configured measurement age.
    def test_leg_freshness_uses_configured_measurement_age(self):
        for ttl in (.30, .50):
            cfg=copy.deepcopy(self.cfg)
            cfg['limits']['legs_age_s']=ttl
            m=Mission(cfg,'leg-age-boundary')
            stamp=100_000_000_000
            self.assertEqual(source_ttl(cfg,'legs'),ttl)
            self.assertTrue(m.observe('legs',dict(observed_ns=stamp,q=[0.]*12),100.))
            self.assertTrue(m.fresh('legs',100.+ttl-.000001))
            self.assertFalse(m.fresh('legs',100.+ttl+.000001))
            self.assertTrue(m.observe('legs',dict(observed_ns=stamp+1,q=[0.]*12),100.289))
            self.assertFalse(m.observe('legs',dict(observed_ns=stamp+2,q=[0.]*12),100.+ttl+.00001))
            self.assertFalse(m.observe('legs',dict(observed_ns=102_000_000_000,q=[0.]*12),101.))
            self.assertEqual(source_ttl(cfg,'compute'),.25)

    ## @brief Verify that recorded search tick delay does not use heartbeat for legs.
    def test_recorded_search_tick_delay_does_not_use_heartbeat_for_legs(self):
        from first_grasp_mission_test import Integration
        # 06.12: the logged tick spent at least 288.928 ms after ingesting
        # legs before checking the FSM. The precise batch stamp wasn't logged.
        for age,accepted in ((.288928,True),(.499,True),(.501,False)):
            with self.subTest(age=age):
                f,_=Integration().observation_fixture()
                f.m.pending=None
                f.feed()
                f.m.request('scan_step',f.now)
                request=f.m.effects[-1][1]
                self.assertTrue(f.m.result(f.compute(request),f.now))
                self.assertEqual(f.m.pending['kind'],'motion')
                stamp=round((f.now-age)*1e9)
                f.m.inputs['legs']['observed_ns']=stamp
                f.m.received['legs']=stamp/1e9
                # The coherent scene and other sources remain real fixture
                # measurements; only the separate leg-stream age is varied.
                f.m.step(f.now,round(f.now*1e9))
                if accepted:
                    self.assertEqual(f.m.state,'ARM_SEARCH')
                else:
                    self.assertEqual(f.m.reason,'COLLISION_LEGS_STALE')
                    self.assertEqual(f.m.stale_input_diagnostic['ttl_ms'],500.)
                    self.assertAlmostEqual(f.m.stale_input_diagnostic['status_age_ms'],501.)

    ## @brief Verify that perception timer publishes health with disabled and enabled timeout.
    def test_perception_timer_publishes_health_with_disabled_and_enabled_timeout(self):
        # Execute the real timer body without starting ROS, camera or motors.
        import ast,json,queue,threading
        from types import SimpleNamespace as NS
        from unittest.mock import Mock
        tree=ast.parse((PACKAGE/'scripts/grasp_perception.py').read_text())
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Perception')
        method=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='tick')
        scope=dict(time=NS(monotonic=lambda:10000.,monotonic_ns=lambda:10000000000000),
            dispatch_pending=lambda *args:None,report_scene=lambda *args:None,
            geometry_home_ready=geometry_home_ready,CONTROLLED_HOME_PHASES=(),String=NS,json=json,queue=queue,verified=lambda checks:True)
        exec(compile(ast.Module(body=[method],type_ignores=[]),'grasp_perception.tick','exec'),scope)
        for timeout,busy,camera_ok,scene_ok,graph_reason,expected in (
            (None,True,True,True,'',True),(None,False,True,True,'',True),
            (None,True,False,True,'',False),(None,True,True,False,'',False),
            (300.,True,True,True,'',False),(20000.,True,True,True,'',True),
            (None,False,True,True,'PUBLISHER_CHECK_STALE',False),
            (None,False,True,True,'PUBLISHER_NOT_UNIQUE:arm:2',False)):
            with self.subTest(timeout=timeout,busy=busy,camera_ok=camera_ok,scene_ok=scene_ok):
                snapshot=Mock(side_effect=None if scene_ok else ValueError('SCENE_STALE'))
                node=NS(cfg={'execution':{'state_timeout_s':timeout}},busy=busy,started=0.,reason='READY',controlled_stop=False,r3_phase='',vision_cancel_complete=False,vision_reloading=False,last_request=0,request_session='',
                    owner_subscription=None,owner=None,native_leg_input=None,odometry_subscription=None,odom=None,
                    mission_status_subscription=None,mission_status=None,navigation_session='nav',lock=threading.Lock(),
                    body_source=NS(listener=NS(tf_sub=None,callback=None),select_many=lambda _:[],diagnostics={}),
                    publisher_cache=NS(reason=lambda _:graph_reason,status=lambda _:{}),
                    scene_buffer=NS(readiness=snapshot,readiness_stats={},diagnostics=lambda _:{}),
                    backend=NS(readiness=lambda:dict(ready=camera_ok,reason='READY' if camera_ok else 'CAMERA_FRAME_STALE'),
                        camera_mode='active',startup_checks={},compute_metrics={},collision=NS()),
                    health=Mock(),last_compute={},startup_checks={},leg_reader=NS(status=lambda:{}),completed=queue.Queue())
                node.health_checkpoint=lambda stage:None;node.traceback_file=None;node.short_journal=None
                node.publish_completed=lambda:None;node.health_sequence=0;node.health_stage_times={}
                node.cfg['execution'].update(tick_s=.02,heartbeat_ttl_s=.25)
                scope['tick'](node)
                row=json.loads(node.health.publish.call_args.args[0].data)
                self.assertEqual(row['ready'],expected)
                self.assertEqual(row['busy'],busy)
                self.assertIn('last_tick_duration_s',vars(node))

    ## @brief Verify that queued arm feedback after slow tf is consumed before snapshot.
    def test_queued_arm_feedback_after_slow_tf_is_consumed_before_snapshot(self):
        import ast,json,queue,threading
        from types import SimpleNamespace as NS
        from unittest.mock import Mock
        source=(PACKAGE/'scripts/grasp_perception.py').read_text()
        # Compare the actual timer with its previous receive-before-TF order.
        old=source.replace('            dispatch_pending(self.owner_subscription,self.owner)\n','')
        for code,queued,expected in ((old,True,False),(source,True,True),(source,False,False)):
            now=[100.];last=[100.];pending=[];ages=[]
            ## @brief Supply the synthetic select behavior used by this regression fixture; delegates to
            #   `pending.append`.
            # @param _ Callback/service argument supplied by the existing interface; ignored when the body
            #   does not inspect it.
            def select(_):
                now[0]=100.7
                if queued:pending.append(100.69)
            ## @brief Supply the synthetic dispatch behavior used by this regression fixture; delegates to
            #   `callback`.
            # @param subscription Existing ROS subscription handle; no new graph owner is created.
            # @param callback Existing callback to invoke with currently queued data.
            def dispatch(subscription,callback):
                if subscription=='arm' and pending:callback(pending.pop())
            ## @brief Copy the currently retained evidence for the requesting diagnostic/planning operation.
            # @param stamp Original source timestamp retained by the surrounding adapter.
            # @throws ValueError when `SCENE_SNAPSHOT_STALE:live_arm`.
            def snapshot(stamp):
                age=stamp/1e9-last[0];ages.append(age)
                if age>.5:raise ValueError('SCENE_SNAPSHOT_STALE:live_arm')
            tree=ast.parse(code)
            cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Perception')
            method=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='tick')
            scope=dict(time=NS(monotonic=lambda:now[0],monotonic_ns=lambda:round(now[0]*1e9)),
                dispatch_pending=dispatch,report_scene=lambda *args:None,
                geometry_home_ready=geometry_home_ready,CONTROLLED_HOME_PHASES=(),String=NS,json=json,queue=queue,verified=lambda _:True)
            exec(compile(ast.Module(body=[method],type_ignores=[]),'timer-regression','exec'),scope)
            node=NS(cfg={'execution':{'state_timeout_s':None}},busy=False,started=0.,reason='READY',controlled_stop=False,r3_phase='',vision_cancel_complete=False,vision_reloading=False,last_request=0,request_session='',
                owner_subscription='arm',owner=lambda stamp:last.__setitem__(0,stamp),native_leg_input=None,
                odometry_subscription=None,odom=None,mission_status_subscription=None,mission_status=None,
                navigation_session='nav',lock=threading.Lock(),
                body_source=NS(listener=NS(tf_sub=None,callback=None),select_many=lambda n:(select(n) or []),diagnostics={}),
                publisher_cache=NS(reason=lambda _:'',status=lambda _:{}),
                    scene_buffer=NS(readiness=snapshot,readiness_stats={},diagnostics=lambda _:{}),
                backend=NS(readiness=lambda:dict(ready=True,reason='READY'),camera_mode='active',
                    startup_checks={},compute_metrics={},collision=NS()),
                health=Mock(),last_compute={},startup_checks={},leg_reader=NS(status=lambda:{}),completed=queue.Queue())
            node.health_checkpoint=lambda stage:None;node.traceback_file=None;node.short_journal=None
            node.publish_completed=lambda:None;node.health_sequence=0;node.health_stage_times={}
            node.cfg['execution'].update(tick_s=.02,heartbeat_ttl_s=.25)
            scope['tick'](node)
            result=json.loads(node.health.publish.call_args.args[0].data)
            self.assertEqual(result['ready'],expected)
            self.assertAlmostEqual(ages[-1],.01 if expected else .7)

    ## @brief Verify that arm scene budget is separate from owner watchdog.
    def test_arm_scene_budget_is_separate_from_owner_watchdog(self):
        self.assertEqual(self.cfg['limits']['arm_age_s'],.5)
        deployment=yaml.safe_load(Path(self.cfg['paths']['deployment']).read_text())['real_deployment']
        self.assertEqual(deployment['rars01']['feedback_timeout_s'],.25)
        raw=yaml.safe_load(CONFIG.read_text())
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'mission.yaml'
            for value in (True,0.,-.1,.501,float('nan')):
                data=copy.deepcopy(raw);data['go2_mission']['frames']['arm_feedback_max_age_s']=value
                path.write_text(yaml.safe_dump(data))
                with self.assertRaisesRegex(ValueError,'arm_feedback_max_age_s'):load(path,ROOT)

    ## @brief Verify that timing profile keeps compact gripper recording without changing control.
    def test_timing_profile_keeps_compact_gripper_recording_without_changing_control(self):
        self.assertFalse(self.cfg['execution']['diagnostic_recording_enabled'])
        self.assertTrue(self.cfg['gripper_observation']['recording_enabled'])
        self.assertTrue(self.cfg['gripper_observation']['enabled'])
        deployment=yaml.safe_load(Path(self.cfg['paths']['deployment']).read_text())['real_deployment']['r3_commissioning']
        self.assertFalse(deployment['control_latency']['enabled'])
        self.assertFalse(deployment['motion_diagnostics']['enabled'])
        self.assertFalse(deployment['guardian']['status_recording_enabled'])
        self.assertEqual(deployment['guardian']['priority'],20)
        self.assertEqual(deployment['guardian']['status_source_timeout_s'],.25)

    ## @brief Verify that source specific admission and later freshness share one clock.
    def test_source_specific_admission_and_later_freshness_share_one_clock(self):
        for name, ttl in [('nav', .60), ('perception', 1.50), ('r3', .50),
                          ('owner', .25), ('base', 2.00), ('scene', 2.00)]:
            with self.subTest(name=name):
                for age, accepted in [(ttl-.001, True), (ttl, True), (ttl+.001, False)]:
                    m=Mission(copy.deepcopy(self.cfg), 'test')
                    stamp=100_000_000_000
                    self.assertEqual(m.observe(name, {'observed_ns': stamp}, 100+age), accepted)
                    self.assertEqual(m.fresh(name, 100+age), accepted)
                    if accepted:
                        self.assertFalse(m.fresh(name, 100+ttl+.001))

    ## @brief Verify that nav jitter does not renew physical inputs.
    def test_nav_jitter_does_not_renew_physical_inputs(self):
        m=Mission(self.cfg, 'test')
        for delay in (.04, .08, .25, .50):
            self.assertTrue(m.observe('nav', {'observed_ns': int((100+delay)*1e9)}, 100+delay+.05))
        self.assertFalse(m.observe('nav', {'observed_ns': 101_000_000_000}, 101.65))
        self.assertTrue(m.observe('nav', {'observed_ns': 102_000_000_000}, 102.49))
        self.assertFalse(m.observe('base', {'observed_ns': 101_990_000_000}, 103.991))
        self.assertFalse(m.observe('owner', {'observed_ns': 102_000_000_000}, 102.251))

    ## @brief Verify that status alive does not make scene valid.
    def test_status_alive_does_not_make_scene_valid(self):
        m=Mission(self.cfg, 'test')
        self.assertTrue(m.observe('perception', {'observed_ns': 100_000_000_000, 'ready': False}, 100.49))
        self.assertFalse(m.perception_service_ready(100.49))
        self.assertFalse(m.fresh('perception', 101.501))
        self.assertFalse(m.observe('scene', {'observed_ns': 100_000_000_000}, 102.001))

    ## @brief Verify that future duplicate and out of order never renew lease.
    def test_future_duplicate_and_out_of_order_never_renew_lease(self):
        m=Mission(self.cfg, 'test')
        self.assertTrue(m.observe('nav', {'observed_ns': 100_000_000_000}, 100.1))
        for stamp in (100_000_000_000, 99_999_999_999, 101_000_000_000):
            self.assertFalse(m.observe('nav', {'observed_ns': stamp}, 100.2))
        self.assertEqual(m.received['nav'], 100.)
        self.assertFalse(m.fresh('nav', 100.601))

    ## @brief Verify that rejection names source and preserves actual age.
    def test_rejection_names_source_and_preserves_actual_age(self):
        m=Mission(self.cfg, 'test')
        self.assertFalse(m.observe('nav', {'observed_ns': 100_000_000_000,'session_id':'nav1'}, 100.65))
        d=m.input_rejections['nav']
        self.assertEqual(d['source_topic'], '/go2/navigation/status')
        self.assertAlmostEqual(d['status_age_ms'],650.)
        self.assertEqual(d['ttl_ms'],600.)
        self.assertEqual(d['session'],'nav1')
        self.assertEqual(d['action_taken'],'REJECT_INPUT')

    ## @brief Verify that legacy config falls back to 250ms without other changes.
    def test_legacy_config_falls_back_to_250ms_without_other_changes(self):
        cfg=copy.deepcopy(self.cfg)
        for key in ('r3_status_ttl_s','nav_status_ttl_s','perception_status_ttl_s'):cfg['execution'].pop(key)
        for name in ('r3','owner','nav','perception','compute'):
            self.assertEqual(source_ttl(cfg,name),.25)
        self.assertEqual(source_ttl(cfg,'scene'),2.00)
        self.assertEqual(cfg['execution']['camera_max_age_s'],2.00)

    ## @brief Verify that bad ttl is rejected and launch direct import still works.
    def test_bad_ttl_is_rejected_and_launch_direct_import_still_works(self):
        spec=importlib.util.spec_from_file_location('standalone_config',PACKAGE/'scripts/mission/config.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        raw=yaml.safe_load(CONFIG.read_text())
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'mission.yaml'
            for key, values in [('nav_status_ttl_s', (True,0.,float('nan'),.601)),
                                ('perception_status_ttl_s', (True,-1.,float('inf'),1.501))]:
                for value in values:
                    data=copy.deepcopy(raw);data['go2_mission']['execution'][key]=value
                    path.write_text(yaml.safe_dump(data))
                    with self.assertRaisesRegex(ValueError,key):module.load(path,ROOT)


if __name__ == '__main__':
    unittest.main()
