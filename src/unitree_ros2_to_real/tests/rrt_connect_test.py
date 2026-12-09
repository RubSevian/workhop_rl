## @file rrt_connect_test.py
# @brief RRT topology, exact admission, exhaustion and Mission callback regression.
"""RRT topology, exact admission, exhaustion and Mission callback regression."""
import sys
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from mission.rrt_connect import connect,SearchBudget,SearchBudgetExceeded,fallback_pregrasp,validate_config
from mission.planning import CandidatePathRejected

CFG=dict(enabled=True,timeout_s=None,max_extensions=2000,range_rad=.35,seed=41,shortcut_checks=8)

## @brief Check rrt connect contracts, including detour exact endpoints both tree orders and repeatability,
#   unreachable is bounded not approximate, endpoint and input rejection.
class RRT(unittest.TestCase):
    ## @brief Supply the synthetic edge behavior used by this regression fixture; delegates to
    #   `np.linspace`.
    # @param a Operand used by `np.linspace(a, b, 201)`; keep the coordinate convention and units required
    #   by that expression.
    # @param b Operand used by `np.linspace(a, b, 201)`; keep the coordinate convention and units required
    #   by that expression.
    # @return Boolean result of the stated validation predicate.
    @staticmethod
    def edge(a,b):
        p=np.linspace(a,b,201)
        return not np.any((np.abs(p[:,0])<.15)&(np.abs(p[:,1])<.65))

    ## @brief Verify that detour exact endpoints both tree orders and repeatability.
    def test_detour_exact_endpoints_both_tree_orders_and_repeatability(self):
        a=np.array([-.8,0]);b=np.array([.8,0]);lo=np.array([-1.,-1.]);hi=-lo
        self.assertFalse(self.edge(a,b))
        for seed in range(8):
            path=connect(a,b,lo,hi,self.edge,lambda:None,SearchBudget(None,2000),seed=seed)
            np.testing.assert_array_equal(path[0],a);np.testing.assert_array_equal(path[-1],b)
            self.assertTrue(all(self.edge(x,y) for x,y in zip(path[:-1],path[1:])))
            self.assertTrue(np.all(path>=lo) and np.all(path<=hi))
            repeat=connect(a,b,lo,hi,self.edge,lambda:None,SearchBudget(None,2000),seed=seed)
            np.testing.assert_array_equal(path,repeat)

    ## @brief Verify that unreachable is bounded not approximate.
    def test_unreachable_is_bounded_not_approximate(self):
        ## @brief Evaluate whether wall satisfies `a[0] * b[0] > 0`.
        # @param a Operand used by `a[0] * b[0] > 0`; keep the coordinate convention and units required by
        #   that expression.
        # @param b Operand used by `a[0] * b[0] > 0`; keep the coordinate convention and units required by
        #   that expression.
        # @return Boolean result of the stated validation predicate.
        def wall(a,b):return a[0]*b[0]>0
        budget=SearchBudget(None,50)
        with self.assertRaisesRegex(SearchBudgetExceeded,'EXTENSION'):
            connect([-1,0],[1,0],[-2,-2],[2,2],wall,lambda:None,budget)
        self.assertEqual(budget.extensions,50)

    ## @brief Verify that endpoint and input rejection.
    def test_endpoint_and_input_rejection(self):
        self.assertIsNone(connect([0],[1],[-2],[2],lambda a,b:False,lambda:None,SearchBudget(None,10)))
        self.assertIsNone(connect([0],[3],[-2],[2],lambda a,b:True,lambda:None,SearchBudget(None,10)))
        with self.assertRaises(ValueError):connect([float('nan')],[1],[-2],[2],lambda a,b:True,lambda:None,SearchBudget(None,10))

    ## @brief Verify that cancel and scene error propagate.
    def test_cancel_and_scene_error_propagate(self):
        ## @brief Supply the synthetic cancel behavior used by this regression fixture; delegates to
        #   `RuntimeError`.
        # @throws RuntimeError when `authority_revoked`.
        def cancel():raise RuntimeError('authority_revoked')
        with self.assertRaisesRegex(RuntimeError,'authority_revoked'):
            connect([0],[1],[-2],[2],lambda a,b:True,cancel,SearchBudget(None,10))
        ## @brief Supply the synthetic stale behavior used by this regression fixture; delegates to
        #   `ValueError`.
        # @param a Synthetic a used to exercise this fixture specified acceptance/rejection branch.
        # @param b Synthetic b used to exercise this fixture specified acceptance/rejection branch.
        # @throws ValueError when `SCENE_STALE`.
        def stale(a,b):raise ValueError('SCENE_STALE')
        with self.assertRaisesRegex(ValueError,'SCENE_STALE'):
            connect([0],[1],[-2],[2],stale,lambda:None,SearchBudget(None,10))

    ## @brief Verify that time budget.
    def test_time_budget(self):
        with patch('mission.rrt_connect.time.monotonic',return_value=0):budget=SearchBudget(1,100)
        with patch('mission.rrt_connect.time.monotonic',return_value=2):
            with self.assertRaisesRegex(SearchBudgetExceeded,'TIME_BUDGET'):budget.check()

    ## @brief Supply the synthetic fixture behavior used by this regression fixture; delegates to `NS`.
    # @return Tuple of `p`, `start`, `candidate`, `seen`, `prior`.
    def fixture(self):
        prior=lambda:None
        collision=NS(cancel_check=prior)
        collision.check_deadline=lambda:collision.cancel_check()
        p=NS(collision=collision,_command_joint_bounds=np.array([[-1.,1.]]*6),
             cfg={'collision':{'sample_max_joint_step_rad':.005}})
        p.collision_scene=lambda current:dict(velocity_limits=[1.]*7,command_rate_hz=100)
        seen=[]
        ## @brief Supply the synthetic checked behavior used by this regression fixture; delegates to
        #   `collision.check_deadline`.
        # @param points Ordered trajectory or geometry samples used by the stated checker.
        # @param current Current measured joint configuration or retained observation.
        # @param payload Whether the trajectory collision model includes the held-object payload.
        # @param reference_ns Original reference timestamp in nanoseconds; None selects the operation
        #   default.
        # @throws CandidatePathRejected when `COLLISION:body`.
        def checked(points,current,payload,reference_ns):
            collision.check_deadline();seen.append(points.copy())
            self.assertEqual(reference_ns,123);self.assertFalse(payload)
            self.assertTrue(np.all(np.abs(np.diff(points,axis=0))*100<=1.+1e-9))
            self.assertTrue(np.all(points[:,6]==.4))
            if not self.edge(points[0,:2],points[-1,:2]):raise CandidatePathRejected('COLLISION:body')
        p.checked=checked
        start=np.array([-.8,0,0,0,0,0,.4])
        candidate=NS(pregrasp_joints=np.array([.8,0,0,0,0,0]),cost=.2)
        return p,start,candidate,seen,prior

    ## @brief Verify that adapter uses full checker and final validation.
    def test_adapter_uses_full_checker_and_final_validation(self):
        p,start,candidate,seen,prior=self.fixture();records=[];final=[]
        ## @brief Validate the supplied evidence against this component stated invariants.
        # @param c Synthetic c used to exercise this fixture specified acceptance/rejection branch.
        # @param path Input/output file or resource path explicitly selected by the caller.
        # @return Boolean predicate result for the acceptance/matching conditions stated above.
        def validate(c,path):
            self.assertIs(p.collision.cancel_check,prior)
            final.append(path);return True
        chosen=fallback_pregrasp(p,start,{},123,[candidate],validate,CFG,records)
        self.assertIs(chosen,candidate);self.assertTrue(seen);self.assertEqual(len(final),1)
        np.testing.assert_array_equal(final[0][-1],candidate.pregrasp_joints)
        self.assertEqual(records[-1]['status'],'SELECTED_COLLISION_CHECKED')

    ## @brief Verify that adapter final rejection cannot execute.
    def test_adapter_final_rejection_cannot_execute(self):
        p,start,candidate,_,prior=self.fixture();records=[]
        self.assertIsNone(fallback_pregrasp(p,start,{},123,[candidate],lambda *a:False,CFG,records))
        self.assertEqual(records[-1]['status'],'FINAL_PATH_REJECTED')
        self.assertIs(p.collision.cancel_check,prior)

    ## @brief Verify that adapter stale error restores hook.
    def test_adapter_stale_error_restores_hook(self):
        p,start,candidate,_,prior=self.fixture()
        ## @brief Supply the synthetic stale behavior used by this regression fixture; delegates to
        #   `ValueError`.
        # @param args Additional positional values forwarded to the existing callable or retained by this
        #   fixture.
        # @param kw Additional named values forwarded unchanged or attached to the diagnostic record.
        # @throws ValueError when `COLLISION_STATE_STALE`.
        def stale(*args,**kw):raise ValueError('COLLISION_STATE_STALE')
        p.checked=stale
        with self.assertRaisesRegex(ValueError,'COLLISION_STATE_STALE'):
            fallback_pregrasp(p,start,{},123,[candidate],lambda *a:True,CFG,[])
        self.assertIs(p.collision.cancel_check,prior)

    ## @brief Verify that adapter budget restores hook.
    def test_adapter_budget_restores_hook(self):
        p,start,candidate,_,prior=self.fixture();records=[]
        result=fallback_pregrasp(p,start,{},123,[candidate],lambda *a:self.fail('final'),
                                dict(CFG,max_extensions=1),records)
        self.assertIsNone(result);self.assertIs(p.collision.cancel_check,prior)
        self.assertEqual(records[-1]['status'],'EXTENSION_BUDGET')

    ## @brief Verify that config rejects invalid settings.
    def test_config_rejects_invalid_settings(self):
        validate_config(CFG)
        for key,value in [('enabled',1),('range_rad',0),('timeout_s',-1),('max_extensions',True),('seed',-1),('shortcut_checks',-1)]:
            with self.assertRaises(ValueError):validate_config(dict(CFG,**{key:value}))


## @brief Check rrt connect contracts, including sliced search preserves rng trees and connect progress,
#   reverse is admitted before any return search, return only search after reverse rejected.
class CompleteFallback(unittest.TestCase):
    ## @brief Supply the synthetic fixture behavior used by this regression fixture; delegates to
    #   `np.array`.
    # @param wall Synthetic wall used to exercise this fixture specified acceptance/rejection branch.
    # @param loaded_wall Synthetic loaded wall used to exercise this fixture specified acceptance/rejection
    #   branch.
    # @return Tuple of `planner`, `candidate`, `calls`, `run`.
    def fixture(self, *, wall=False, loaded_wall=False):
        from mission.rrt_connect import fallback_complete
        start=np.array([-.8,0,0,0,0,0,.4])
        calls=[]
        collision=NS(cancel_check=lambda:None)
        collision.check_deadline=lambda:collision.cancel_check()
        planner=NS(collision=collision,_command_joint_bounds=np.array([[-1.,1.]]*6),
            cfg={'collision':{'sample_max_joint_step_rad':.05}},
            collision_scene=lambda _:dict(velocity_limits=[10.]*7,command_rate_hz=10))
        ## @brief Supply the synthetic checked behavior used by this regression fixture; delegates to
        #   `collision.check_deadline`.
        # @param points Ordered trajectory or geometry samples used by the stated checker.
        # @param current Current measured joint configuration or retained observation.
        # @param payload Whether the trajectory collision model includes the held-object payload.
        # @param kwargs Additional named values forwarded unchanged or attached to the diagnostic record.
        # @throws CandidatePathRejected when `COLLISION:wall`.
        def checked(points,current,payload,**kwargs):
            collision.check_deadline();calls.append((payload,points.copy(),kwargs))
            q=np.asarray(points)
            blocked=(wall or (payload and loaded_wall)) and np.any(q[:,0]<0) and np.any(q[:,0]>0)
            if blocked:raise CandidatePathRejected('COLLISION:wall')
        planner.checked=checked
        candidate=NS(cost=1.,pregrasp_joints=np.array([.8,0,0,0,0,0]),retreat_joints=np.array([.8,0,0,0,0,0]))
        ## @brief Exercise complete-path fallback with the synthetic planner and return its result plus
        #   attempt records.
        # @param candidates Bounded candidate set checked against the unchanged scene/owner contracts.
        # @param validate Candidate/result validator retaining the original admission checks.
        # @param config Synthetic configuration mapping selecting the fixture scenario.
        # @return Pair (fallback result, diagnostic attempt-record list).
        def run(candidates,validate,config=None):
            records=[]
            result=fallback_complete(planner,start,{},123,candidates,validate,
                dict(CFG,max_extensions=200,shortcut_checks=0) if config is None else config,
                records,dict(motor_angle_rad=.9,model='open_gripper_approximation'))
            return result,records
        return planner,candidate,calls,run

    ## @brief Verify that sliced search preserves rng trees and connect progress.
    def test_sliced_search_preserves_rng_trees_and_connect_progress(self):
        from mission.rrt_connect import ConnectSearch
        args=([-.8,0],[.8,0],[-1,-1],[1,1],RRT.edge,lambda:None)
        expected=connect(*args,SearchBudget(None,2000),seed=5)
        budget=SearchBudget(None,2000);search=ConnectSearch(*args,budget,seed=5)
        while not search.done:
            previous=budget.extensions;search.advance(3)
            self.assertLessEqual(budget.extensions-previous,3)
        np.testing.assert_array_equal(search.path,expected)

    ## @brief Verify that reverse is admitted before any return search.
    def test_reverse_is_admitted_before_any_return_search(self):
        planner,candidate,calls,run=self.fixture()
        validations=[]
        ## @brief Validate the supplied evidence against this component stated invariants.
        # @param c Synthetic c used to exercise this fixture specified acceptance/rejection branch.
        # @param path Input/output file or resource path explicitly selected by the caller.
        # @param ret Synthetic ret used to exercise this fixture specified acceptance/rejection branch.
        # @param kw Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return Boolean predicate result for the acceptance/matching conditions stated above.
        def validate(c,path=None,ret=None,**kw):
            validations.append(kw)
            return True
        result,records=run([(candidate,'return_scan')],validate)
        self.assertIs(result,candidate);self.assertFalse(calls)
        self.assertEqual(records[0]['total_extensions'],0)
        self.assertTrue(validations[-1]['reverse'])

    ## @brief Verify that return only search after reverse rejected.
    def test_return_only_search_after_reverse_rejected(self):
        planner,candidate,calls,run=self.fixture()
        ## @brief Validate the supplied evidence against this component stated invariants.
        # @param c Synthetic c used to exercise this fixture specified acceptance/rejection branch.
        # @param path Input/output file or resource path explicitly selected by the caller.
        # @param ret Ret supplied to `np.testing.assert_array_equal` by this helper.
        # @param kw Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return Boolean predicate result for the acceptance/matching conditions stated above.
        def validate(c,path=None,ret=None,**kw):
            if kw.get('local_only'):return True
            if kw.get('reverse'):return False
            np.testing.assert_array_equal(ret[-1],[-.8,0,0,0,0,0])
            return True
        result,records=run([(candidate,'return_scan')],validate)
        self.assertIs(result,candidate)
        self.assertTrue(calls);self.assertTrue(all(payload for payload,_,_ in calls))
        self.assertTrue(all(options['gripper_reference']['motor_angle_rad']==.9 for _,_,options in calls))
        self.assertEqual([r['scope'] for r in records],['generation','return'])

    ## @brief Verify that impossible return and outbound share exact 200.
    def test_impossible_return_and_outbound_share_exact_200(self):
        planner,candidate,calls,run=self.fixture(wall=True)
        other=NS(**vars(candidate));other.cost=2.
        ## @brief Validate the supplied evidence against this component stated invariants.
        # @param c Synthetic c used to exercise this fixture specified acceptance/rejection branch.
        # @param args Additional positional values forwarded to the existing callable or retained by this
        #   fixture.
        # @param kw Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return Boolean predicate result for the supplied evidence.
        def validate(c,*args,**kw):return bool(kw.get('local_only'))
        result,records=run([(candidate,'pregrasp'),(other,'return_scan')],validate)
        self.assertIsNone(result);self.assertEqual(records[0]['total_extensions'],200)
        self.assertEqual(records[0]['status'],'EXTENSION_BUDGET')
        searches=records[1:]
        self.assertEqual(sum(r['extensions'] for r in searches),200)
        self.assertTrue(all(r['extensions']>0 for r in searches))

    ## @brief Verify that many outbound candidates cannot starve return direction.
    def test_many_outbound_candidates_cannot_starve_return_direction(self):
        planner,candidate,calls,run=self.fixture(wall=True)
        result,records=run([(candidate,'pregrasp')]*30+[(candidate,'return_scan')],
                          lambda *a,**kw:bool(kw.get('local_only')))
        self.assertIsNone(result);self.assertEqual(records[0]['total_extensions'],200)
        self.assertGreaterEqual(sum(r['extensions'] for r in records[1:] if r['scope']=='return'),48)
        self.assertTrue(all(r['extensions']>0 for r in records[1:] if r['scope']=='pregrasp'))

    ## @brief Verify that later candidate gets budget when first unreachable.
    def test_later_candidate_gets_budget_when_first_unreachable(self):
        planner,candidate,calls,run=self.fixture(wall=True)
        other=NS(cost=2.,pregrasp_joints=np.array([-.6,0,0,0,0,0]),retreat_joints=np.array([-.6,0,0,0,0,0]))
        ## @brief Validate the supplied evidence against this component stated invariants.
        # @param c Synthetic c used to exercise this fixture specified acceptance/rejection branch.
        # @param args Additional positional values forwarded to the existing callable or retained by this
        #   fixture.
        # @param kw Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return Boolean predicate result for the acceptance/matching conditions stated above.
        def validate(c,*args,**kw):return True
        result,records=run([(candidate,'pregrasp'),(other,'pregrasp')],validate)
        self.assertIs(result,other)
        self.assertTrue(all(r['extensions']>0 for r in records[1:]))
        self.assertLess(records[0]['total_extensions'],200)

    ## @brief Verify that fixed local failure skips search.
    def test_fixed_local_failure_skips_search(self):
        planner,candidate,calls,run=self.fixture()
        result,records=run([(candidate,'pregrasp')],lambda *a,**kw:False)
        self.assertIsNone(result);self.assertFalse(calls)
        self.assertEqual(records[0]['total_extensions'],0)

    ## @brief Verify that cancel and stale propagate and restore callback.
    def test_cancel_and_stale_propagate_and_restore_callback(self):
        for message in ('CANCELLED','SCENE_STALE'):
            planner,candidate,calls,run=self.fixture();prior=planner.collision.cancel_check
            ## @brief Supply the synthetic fail behavior used by this regression fixture; delegates to
            #   `ValueError`.
            # @param args Additional positional values forwarded to the existing callable or retained by
            #   this fixture.
            # @param kw Additional named values forwarded unchanged or attached to the diagnostic record.
            # @throws ValueError when the explicit error branch is reached.
            def fail(*args,**kw):raise ValueError(message)
            planner.checked=fail
            with self.assertRaisesRegex(ValueError,message):run([(candidate,'pregrasp')],lambda *a,**k:True)
            self.assertIs(planner.collision.cancel_check,prior)

    ## @brief Verify that final rejection does not execute and cache separates payload.
    def test_final_rejection_does_not_execute_and_cache_separates_payload(self):
        planner,candidate,calls,run=self.fixture()
        other=NS(**vars(candidate));other.cost=2.
        result,records=run([(candidate,'pregrasp'),(other,'pregrasp')],
            lambda *args,**kw:bool(kw.get('local_only')))
        self.assertIsNone(result)
        self.assertTrue(any(payload for payload,_,_ in calls))
        self.assertTrue(any(not payload for payload,_,_ in calls))
        self.assertGreater(records[0]['cache_hits'],0)

if __name__=='__main__':unittest.main()
