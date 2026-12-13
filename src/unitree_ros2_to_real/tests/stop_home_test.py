## @file stop_home_test.py
# @brief Stop handshake regression: no ROS graph, camera or motor commands.
"""Stop handshake regression: no ROS graph, camera or motor commands."""
import sys,unittest
from pathlib import Path
from types import SimpleNamespace as NS
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from mission.stop_home import HomeDispatch,home_dispatch_blocker,geometry_home_ready

## @brief Check stop home contracts, including deadline reserves execution and rejects late or long results,
#   shutdown window is not geometry ready, stop from planning approach and hold waits for idle.
class StopHomeTests(unittest.TestCase):
    ## @brief Verify that deadline reserves execution and rejects late or long results.
    def test_deadline_reserves_execution_and_rejects_late_or_long_results(self):
        from mission.stop_home import home_deadline,home_result_fits
        now=10_000_000_000
        for value in (None,True,0,now+5_000_000_000):
            with self.assertRaises(ValueError):home_deadline({'stop_home_deadline_ns':value},now)
        deadline=home_deadline({'stop_home_deadline_ns':now+30_000_000_000},now)
        request={'stop_home_deadline_ns':deadline}
        trajectory={'points':[[0]*7]*501,'collision_context':{'command_rate_hz':100}}
        self.assertTrue(home_result_fits(request,trajectory,now))
        self.assertFalse(home_result_fits(request,trajectory,deadline-5_000_000_000))
        self.assertFalse(home_result_fits({},trajectory,now))
        self.assertFalse(home_result_fits(request,{},now))

    ## @brief Construct a fresh isolated fixture for each regression case.
    def setUp(self):
        self.e=NS(inputs=dict(r3=dict(state='CONTROLLED_STOP',phase='ARM_RETURN_HOME',fault_latched=False),
            owner=dict(home_requested=True,mission_capable=True,feedback_ready=True,target_valid=True),
            perception=dict(home_compute_ready=True,busy=False,reason='READY')),fresh=lambda name,now:True)
        self.options=dict(physical=True,blockers=[],cancel_ack=True,services_ready=True,unique_publishers=True)
    ## @brief Compute gate using `home_dispatch_blocker` and the supplied data.
    # @return The result produced by `home_dispatch_blocker` after the preceding validation/projection
    #   steps.
    def gate(self):return home_dispatch_blocker(self.e,1.,**self.options)
    ## @brief Verify that shutdown window is not geometry ready.
    def test_shutdown_window_is_not_geometry_ready(self):
        args=dict(controlled_stop=True,phase='ARM_RETURN_HOME',cancel_complete=False,backend_ready=True,scene_error='')
        # Backend has stopped worker already, but shutdown handshake has not finished.
        self.assertFalse(geometry_home_ready(**args))
        args['cancel_complete']=True
        self.assertTrue(geometry_home_ready(**args))
        for key,value in [('phase','ARM_DISABLE'),('scene_error','STALE'),('backend_ready',False),('reloading',True),('controlled_stop',False)]:
            self.assertFalse(geometry_home_ready(**dict(args,**{key:value})))
    ## @brief Verify that stop from planning approach and hold waits for idle.
    def test_stop_from_planning_approach_and_hold_waits_for_idle(self):
        for previous in ('PLAN_GRASP','GRASP','WAIT_RETREAT_APPROVAL','RETREAT'):
            self.e.state=previous
            self.e.inputs['perception']['busy']=True
            self.assertEqual(self.gate(),'WAIT_PLANNER_IDLE')
            self.e.inputs['perception']['busy']=False
            self.assertEqual(self.gate(),'')
    ## @brief Verify that every gate reports and recovers.
    def test_every_gate_reports_and_recovers(self):
        for source in ('r3','owner','perception','nav'):
            self.e.fresh=lambda name,now: name!=source
            self.assertEqual(self.gate(),'STALE_'+source.upper())
        self.e.fresh=lambda name,now:True
        self.options['cancel_ack']=False;self.assertEqual(self.gate(),'WAIT_CANCEL_ACK')
        self.options['cancel_ack']=True
        for key in ('mission_capable','feedback_ready','target_valid'):
            self.e.inputs['owner'][key]=False;self.assertEqual(self.gate(),'OWNER_FEEDBACK_NOT_READY')
            self.e.inputs['owner'][key]=True
        self.e.inputs['perception']['home_compute_ready']=False
        self.assertTrue(self.gate().startswith('WAIT_GEOMETRY_READY'))
        self.e.inputs['perception']['home_compute_ready']=True
        self.assertEqual(self.gate(),'')
        self.e.inputs['r3']['fault_latched']=True;self.assertEqual(self.gate(),'FAULT_LATCHED')
    ## @brief Verify that lost publication retries identity until ack and never restarts.
    def test_lost_publication_retries_identity_until_ack_and_never_restarts(self):
        h=HomeDispatch();h.request=dict(id=12,session_id='m')
        self.assertTrue(h.due(1.,{},True));h.sent_at=1.
        self.assertFalse(h.due(1.1,{},True));self.assertFalse(h.due(2.,{},False))
        self.assertTrue(h.due(2.,{},True))
        self.assertTrue(h.due(2.,dict(active_request_id=12,active_request_session='other'),True))
        self.assertFalse(h.due(2.,dict(active_request_id=12,active_request_session='m'),True))
        self.assertFalse(h.due(8.,{},True))
    ## @brief Verify that result before ack prevents retry.
    def test_result_before_ack_prevents_retry(self):
        h=HomeDispatch();h.request=dict(id=12,session_id='m');h.sent_at=1.;h.finished=True
        self.assertFalse(h.due(8.,{},True))

if __name__=='__main__':unittest.main()
