## @file return_navigation_test.py
# @brief Complete outbound/grasp/HOME/return flow and return-lease rejection; no ROS init.
"""Complete outbound/grasp/HOME/return flow and return-lease rejection; no ROS init."""
import copy
import json
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).parent))
from first_grasp_mission_test import Fixture
from mission_health import MissionHealth


## @brief Check return navigation contracts, including exact window and manual return no second grasp,
#   request rejected without home start or fresh localization, successful far cleanup finishes without cancel
#   or new arm motion.
class ReturnNavigationTests(unittest.TestCase):
    ## @brief Construct shared immutable/synthetic evidence used by this regression class.
    @classmethod
    def setUpClass(cls):
        cls.completed=Fixture();assert cls.completed.run()=='GRASP_PRESUMED_SUCCESS'

    ## @brief Construct a fresh isolated fixture for each regression case.
    def setUp(self):
        self.f=copy.deepcopy(self.completed)
        self.f.feed()

    ## @brief Supply the synthetic request behavior used by this regression fixture; delegates to
    #   `f.m.return_navigation.request`.
    # @return The computed or retained `goal` value.
    def request(self):
        f=self.f
        accepted,reason=f.m.return_navigation.request(f.m,f.now)
        self.assertTrue(accepted,reason)
        f.nav.update(base_locked=False,return_request_ns=f.m.return_navigation.request_ns)
        effects=f.tick(False)
        goal=next(d for k,d in effects if k=='return_navigation_goal')
        f.nav['goal']=dict(revision=2,stamp_ns=goal['stamp_ns'],state='ACTIVE',error_xy_m=.5,tolerance_m=.25)
        f.tick(False)
        self.assertEqual(f.m.state,'RETURN_NAVIGATING')
        return goal

    ## @brief Verify that exact window and manual return no second grasp.
    def test_exact_window_and_manual_return_no_second_grasp(self):
        f=self.f;window=dict(f.m.base_motion_window)
        self.assertLess(window['scan_started_ns'],window['home_completed_ns'])
        self.assertIsNotNone(f.m.return_navigation.start)
        before=f.commands;goal=self.request()
        self.assertEqual(goal['target'],f.m.return_navigation.target())
        f.nav['goal'].update(state='SUCCEEDED',error_xy_m=.01)
        for _ in range(300):
            f.tick()
            if f.m.state=='RETURNED_TO_START':break
        self.assertEqual(f.m.state,'RETURNED_TO_START')
        self.assertEqual(f.commands,before)
        self.assertEqual(f.m.base_motion_window,window)
        self.assertFalse(f.m.return_navigation.closure['orientation_restored'])
        self.assertFalse(f.m.return_navigation.request(f.m,f.now)[0])

    ## @brief Verify that request rejected without home start or fresh localization.
    def test_request_rejected_without_home_start_or_fresh_localization(self):
        for mutation,reason in [
            (lambda f:setattr(f.m.return_navigation,'start',None),'RETURN_START_POSE_UNAVAILABLE'),
            (lambda f:f.owner.update(arm_home_ready=False),'RETURN_ARM_NOT_HOME'),
            (lambda f:f.nav.update(cancel_latched=True),'RETURN_NAV_UNAVAILABLE_OR_CANCELLED'),
            (lambda f:f.owner.update(grasp_assessment='NOT_GRASPED'),'RETURN_GRASP_NO_LONGER_CONFIRMED'),
            (lambda f:setattr(f,'tf_revision','new-epoch'),'RETURN_LOCALIZATION_OR_OWNER_EPOCH_CHANGED')]:
            with self.subTest(reason=reason):
                f=copy.deepcopy(self.completed);mutation(f);f.feed()
                self.assertEqual(f.m.return_navigation.request(f.m,f.now),(False,reason))

    ## @brief Verify that successful far cleanup finishes without cancel or new arm motion.
    def test_successful_far_cleanup_finishes_without_cancel_or_new_arm_motion(self):
        # Trigger from mission fe8a0999: SUCCEEDED, 9.94 cm inside 10 cm,
        # cancel_latched=false, far_cancel_pending=true. The continuation is
        # synthetic: fresh feedback confirms a stopped base and held payload.
        for clear_cleanup in (False, True):
            with self.subTest(clear_cleanup=clear_cleanup):
                self.setUp();self.request();f=self.f
                before=f.commands;window=dict(f.m.base_motion_window)
                f.nav.update(far_cancel_pending=True,cancel_latched=False)
                f.nav['goal'].update(state='SUCCEEDED',error_xy_m=.09937727106341752,tolerance_m=.1)
                effects=f.tick()
                self.assertEqual(f.m.state,'RETURN_NAV_SETTLE')
                self.assertIsNone(f.m.return_navigation.finished_ns)
                if clear_cleanup:f.nav['far_cancel_pending']=False
                for _ in range(300):
                    effects+=f.tick()
                    if f.m.state=='RETURNED_TO_START':break
                self.assertEqual(f.m.state,'RETURNED_TO_START')
                self.assertFalse(any(k in ('cancel','trajectory','return_navigation_goal') for k,_ in effects))
                self.assertEqual(f.commands,before)
                self.assertEqual(f.m.base_motion_window,window)
                self.assertIsNotNone(f.m.return_navigation.finished_ns)
                self.assertEqual(f.owner['grasp_assessment'],'GRASPED')
                f.tick()
                self.assertEqual(f.m.state,'RETURNED_TO_START')

    ## @brief Verify that pending far cancel blocks admission and unfinished return.
    def test_pending_far_cancel_blocks_admission_and_unfinished_return(self):
        f=self.f;f.nav['far_cancel_pending']=True;f.feed()
        self.assertEqual(f.m.return_navigation.request(f.m,f.now),
                         (False,'RETURN_NAV_UNAVAILABLE_OR_CANCELLED'))
        self.setUp();self.request();f=self.f
        f.nav['far_cancel_pending']=True;f.tick(False)
        self.assertEqual((f.m.state,f.m.reason),('BLOCKED','RETURN_NAV_UNAVAILABLE_OR_CANCELLED'))

    ## @brief Verify that cleanup does not hide other return failures.
    def test_cleanup_does_not_hide_other_return_failures(self):
        cases=[
            (lambda f:f.nav.update(cancel_latched=True),'RETURN_NAV_UNAVAILABLE_OR_CANCELLED'),
            (lambda f:f.nav.update(navigation_ready=False),'RETURN_NAV_UNAVAILABLE_OR_CANCELLED'),
            (lambda f:f.nav['goal'].update(revision=999),'RETURN_NAV_UNAVAILABLE_OR_CANCELLED'),
            (lambda f:f.nav['goal'].update(stamp_ns=1),'RETURN_NAV_UNAVAILABLE_OR_CANCELLED'),
            (lambda f:f.owner.update(grasp_assessment='UNKNOWN'),'RETURN_GRASP_NO_LONGER_CONFIRMED'),
            (lambda f:f.owner.update(arm_home_ready=False),'RETURN_ARM_NOT_HOME'),
            (lambda f:setattr(f,'tf_revision','new-epoch'),'RETURN_LOCALIZATION_OR_OWNER_EPOCH_CHANGED'),
            (lambda f:f.nav['goal'].update(error_xy_m=.100001),'RETURN_LEFT_GOAL_TOLERANCE'),
        ]
        for mutation,reason in cases:
            with self.subTest(reason=reason,mutation=mutation):
                self.setUp();self.request();f=self.f
                f.nav.update(far_cancel_pending=True,cancel_latched=False)
                f.nav['goal'].update(state='SUCCEEDED',error_xy_m=.099,tolerance_m=.1)
                mutation(f);effects=f.tick(False)
                self.assertEqual((f.m.state,f.m.reason),('BLOCKED',reason))
                self.assertIn(('cancel',{'reason':reason}),effects)
                self.assertIsNone(f.m.return_navigation.finished_ns)

    ## @brief Verify that cleanup still requires fresh inputs and stopped base.
    def test_cleanup_still_requires_fresh_inputs_and_stopped_base(self):
        self.request();f=self.f
        f.nav['far_cancel_pending']=True
        f.nav['goal'].update(state='SUCCEEDED',error_xy_m=.01)
        f.r3.update(phase='RL_ACTIVE',motion_command=[.01,0,0])
        for _ in range(300):f.tick(False)
        self.assertEqual(f.m.state,'RETURN_NAV_SETTLE')
        self.assertIsNone(f.m.return_navigation.finished_ns)
        # No new observations: even a completed goal cannot bypass freshness.
        f.now+=10
        effects=f.m.step(f.now,int(f.now*1e9))
        self.assertEqual((f.m.state,f.m.reason),('BLOCKED','RETURN_INPUT_STALE'))
        self.assertIn(('cancel',{'reason':'RETURN_INPUT_STALE'}),effects)

    ## @brief Verify that loss during return cancels and does not resume.
    def test_loss_during_return_cancels_and_does_not_resume(self):
        self.request();f=self.f
        f.owner['grasp_assessment']='UNKNOWN';effects=f.tick(False)
        self.assertEqual(f.m.state,'BLOCKED');self.assertIn(('cancel',{'reason':'RETURN_GRASP_NO_LONGER_CONFIRMED'}),effects)
        f.owner['grasp_assessment']='GRASPED';f.tick(False)
        self.assertEqual(f.m.state,'BLOCKED')

    ## @brief Verify that new goal during return is rejected.
    def test_new_goal_during_return_is_rejected(self):
        self.request();f=self.f;f.nav['goal']['revision']=3;f.tick(False)
        self.assertEqual(f.m.reason,'RETURN_GOAL_REPLACED')

    ## @brief Verify that expired return never records completion.
    def test_expired_return_never_records_completion(self):
        self.request();f=self.f;r=f.m.return_navigation
        f.nav['goal'].update(state='SUCCEEDED',error_xy_m=.01)
        r.reached_at=r.zero_since=f.now-10
        f.m.cfg['execution']['navigation_timeout_s']=.001
        effects=f.tick(False)
        self.assertEqual((f.m.state,f.m.reason),('BLOCKED','RETURN_NAV_TIMEOUT'))
        self.assertIsNone(r.finished_ns);self.assertIsNone(r.closure)
        self.assertFalse(any(e['state']=='RETURNED_TO_START' for e in f.m.events))
        self.assertEqual([kind for kind,_ in effects],['cancel'])

    ## @brief Verify that return at deadline or with disabled timeout can finish.
    def test_return_at_deadline_or_with_disabled_timeout_can_finish(self):
        for enabled in (True,False):
            with self.subTest(enabled=enabled):
                self.setUp();self.request();f=self.f;r=f.m.return_navigation
                f.nav['goal'].update(state='SUCCEEDED',error_xy_m=.01)
                f.tick(False)  # Enter real confirmation before testing its deadline.
                f.now+=10
                f.feed()
                f.m.cfg['execution']['navigation_timeout_s']=f.now-r.request_ns/1e9 if enabled else None
                f.m.step(f.now,int(f.now*1e9))
                self.assertEqual(f.m.state,'RETURNED_TO_START')
                self.assertIsNotNone(r.finished_ns);self.assertIsNotNone(r.closure)

    ## @brief Verify that abort window never claims completed home.
    def test_abort_window_never_claims_completed_home(self):
        f=Fixture();f.start()
        for _ in range(300):
            f.tick()
            if f.m.state=='ARM_SCAN_POSE':break
        f.m.cancel(f.now,'OPERATOR_CANCEL')
        self.assertIsNone(f.m.base_motion_window['home_completed_ns'])


    ## @brief Supply the synthetic arrival behavior used by this regression fixture; delegates to
    #   `self.request`.
    # @param distance Measured geometric distance in metres.
    # @param quality Synthetic quality used to exercise this fixture specified acceptance/rejection branch.
    def arrival(self, distance=.09641007643528582, quality='DESIRED'):
        self.request()
        self.f.nav['goal'].update(state='SUCCEEDED', error_xy_m=distance,
            tolerance_m=.25 if quality=='ACCEPTABLE' else .1,
            desired_tolerance_m=.1, acceptable_tolerance_m=.25, completion_quality=quality)
        self.f.tick(False)

    ## @brief Verify that recorded boundary restarts confirmation and finishes acceptable.
    def test_recorded_boundary_restarts_confirmation_and_finishes_acceptable(self):
        self.arrival();f=self.f;r=f.m.return_navigation;before=f.commands
        f.now+=4.;f.tick(False)
        f.nav['goal']['error_xy_m']=.10326161788772;effects=f.tick(False)
        self.assertEqual(f.m.state,'RETURN_NAV_SETTLE')
        self.assertEqual(r.settle_quality,'ACCEPTABLE')
        self.assertIsNone(r.completion_quality)
        self.assertGreaterEqual(r.zero_since,f.now-.02)
        self.assertFalse(any(k in ('cancel','trajectory','return_navigation_goal') for k,_ in effects))
        f.now+=4.9;f.tick(False)
        self.assertEqual(f.m.state,'RETURN_NAV_SETTLE')
        f.now+=.11;f.tick(False)
        self.assertEqual((f.m.state,f.m.reason),('RETURNED_TO_START','RETURN_ARRIVED_ACCEPTABLE'))
        self.assertEqual(r.completion_quality,'ACCEPTABLE')
        self.assertEqual(f.commands,before)
        self.assertEqual(r.status()['acceptable_tolerance_m'],.25)

    ## @brief Verify that desired return keeps exact quality.
    def test_desired_return_keeps_exact_quality(self):
        self.arrival();f=self.f
        for _ in range(260):f.tick(False)
        self.assertEqual(f.m.state,'RETURNED_TO_START')
        self.assertEqual(f.m.return_navigation.completion_quality,'DESIRED')

    ## @brief Verify that acceptable arrival does not upgrade when distance improves.
    def test_acceptable_arrival_does_not_upgrade_when_distance_improves(self):
        self.arrival(.07,'ACCEPTABLE');f=self.f
        for i in range(260):
            f.nav['goal']['error_xy_m']=.099 if i%2 else .103
            f.tick(False)
        self.assertEqual(f.m.state,'RETURNED_TO_START')
        self.assertEqual(f.m.return_navigation.completion_quality,'ACCEPTABLE')

    ## @brief Verify that outer radius is inclusive and exceeding it cancels.
    def test_outer_radius_is_inclusive_and_exceeding_it_cancels(self):
        for error,allowed in ((.25,True),(.250001,False)):
            with self.subTest(error=error):
                self.setUp();self.arrival();f=self.f
                f.nav['goal']['error_xy_m']=error;effects=f.tick(False)
                self.assertEqual(f.m.state,'RETURN_NAV_SETTLE' if allowed else 'BLOCKED')
                self.assertEqual(any(k=='cancel' for k,_ in effects),not allowed)

    ## @brief Verify that current scene cannot be outside outer radius.
    def test_current_scene_cannot_be_outside_outer_radius(self):
        self.arrival();f=self.f;f.base['pose'][0]+=.26
        effects=f.tick(False)
        self.assertEqual((f.m.state,f.m.reason),('BLOCKED','RETURN_LEFT_GOAL_TOLERANCE'))
        self.assertTrue(any(k=='cancel' for k,_ in effects))

    ## @brief Verify that current scene deviation is also reported acceptable.
    def test_current_scene_deviation_is_also_reported_acceptable(self):
        self.arrival();f=self.f;f.base['pose'][0]+=.12
        f.tick(False)
        self.assertEqual(f.m.state,'RETURN_NAV_SETTLE')
        self.assertEqual(f.m.return_navigation.settle_quality,'ACCEPTABLE')

    ## @brief Verify that tolerances cannot expand after arrival.
    def test_tolerances_cannot_expand_after_arrival(self):
        self.arrival();f=self.f;f.nav['goal']['acceptable_tolerance_m']=.3
        f.tick(False)
        self.assertEqual((f.m.state,f.m.reason),('BLOCKED','RETURN_GOAL_TOLERANCE_CHANGED'))

    ## @brief Verify that invalid arrival metadata cannot confirm return.
    def test_invalid_arrival_metadata_cannot_confirm_return(self):
        for key,value in [('error_xy_m',float('nan')),('error_xy_m',-.01),
                          ('acceptable_tolerance_m',True),('acceptable_tolerance_m',float('inf')),
                          ('acceptable_tolerance_m',.05),('desired_tolerance_m',0),
                          ('tolerance_m',.2),('completion_quality','UNKNOWN')]:
            with self.subTest(key=key,value=value):
                self.setUp();self.request();f=self.f
                f.nav['goal'].update(state='SUCCEEDED',error_xy_m=.09,tolerance_m=.1,
                    desired_tolerance_m=.1,acceptable_tolerance_m=.25,completion_quality='DESIRED')
                f.nav['goal'][key]=value;f.tick(False)
                self.assertEqual((f.m.state,f.m.reason),('BLOCKED','RETURN_ARRIVAL_EVIDENCE_INVALID'))

    ## @brief Verify that outer radius does not finish an active approach.
    def test_outer_radius_does_not_finish_an_active_approach(self):
        self.request();f=self.f;f.nav['goal'].update(error_xy_m=.15,
            desired_tolerance_m=.1,acceptable_tolerance_m=.25)
        for _ in range(260):f.tick(False)
        self.assertEqual(f.m.state,'RETURN_NAVIGATING')
        self.assertIsNone(f.m.return_navigation.finished_ns)

    ## @brief Verify that quality change requires a new zero acknowledgment.
    def test_quality_change_requires_a_new_zero_acknowledgment(self):
        self.arrival();f=self.f;f.nav['goal']['error_xy_m']=.11;f.feed()
        f.m.inputs['r3']['observed_ns']=int((f.now-.01)*1e9)
        f.m.step(f.now,int(f.now*1e9))
        self.assertIsNone(f.m.return_navigation.zero_since)
        f.tick(False)
        self.assertIsNotNone(f.m.return_navigation.zero_since)

    ## @brief Verify that no zero does not complete and has bounded wait.
    def test_no_zero_does_not_complete_and_has_bounded_wait(self):
        self.arrival();f=self.f;f.nav['goal']['error_xy_m']=.11
        f.r3.update(phase='RL_ACTIVE',motion_command=[.01,0,0])
        f.now+=6;f.tick(False)
        self.assertEqual(f.m.state,'RETURN_NAV_SETTLE')
        self.assertIsNone(f.m.return_navigation.finished_ns)
        f.now+=10;f.tick(False)
        self.assertEqual((f.m.state,f.m.reason),('BLOCKED','RETURN_SETTLE_TIMEOUT'))

    ## @brief Verify that acceptable confirmation keeps grasp and freshness guards.
    def test_acceptable_confirmation_keeps_grasp_and_freshness_guards(self):
        for failure in ('grasp','stale'):
            self.setUp();self.arrival(.11);f=self.f
            if failure=='grasp':
                f.owner['grasp_assessment']='UNKNOWN';f.tick(False)
                expected='RETURN_GRASP_NO_LONGER_CONFIRMED'
            else:
                f.now+=2;f.m.step(f.now,int(f.now*1e9));expected='RETURN_INPUT_STALE'
            self.assertEqual((f.m.state,f.m.reason),('BLOCKED',expected))
            self.assertIsNone(f.m.return_navigation.completion_quality)


## @brief Check return navigation contracts, including only explicit same owner return can unlock once,
#   ordinary unlock stale wrong home and new owner are rejected.
class ReturnLeaseTests(unittest.TestCase):
    ## @brief Supply the synthetic health behavior used by this regression fixture; delegates to
    #   `MissionHealth`.
    # @return Tuple of `h`, `data`.
    def health(self):
        h=MissionHealth(.25);h.graph([b'a'],1)
        data=dict(observed_ns=1_000_000_000,session_id='m',navigation_session_id='n',ready=True,
                  physical=True,phase='RETURN_HOME',base_locked=True)
        h.observe(json.dumps(data),b'a',1_000_000_001,'n')
        self.assertTrue(h.base_locked)
        return h,data

    ## @brief Supply the synthetic grant behavior used by this regression fixture; delegates to `dict`.
    # @param h H object/mapping supplying `observe`, `gid`.
    # @param d D object/mapping supplying `update`.
    # @param changes Additional named values forwarded unchanged or attached to the diagnostic record.
    # @return The computed or retained `d` value.
    def grant(self,h,d,**changes):
        d=dict(d,observed_ns=1_100_000_000,phase='RETURN_NAV_PREPARE',base_locked=False,
               return_request_ns=1_090_000_000,home_completed_ns=1_050_000_000,
               arm_home_ready=True,return_target=[1.,2.,0.]);d.update(changes)
        h.observe(json.dumps(d),h.gid,1_100_000_001,'n');return d

    ## @brief Verify that only explicit same owner return can unlock once.
    def test_only_explicit_same_owner_return_can_unlock_once(self):
        h,d=self.health();d=self.grant(h,d)
        self.assertFalse(h.base_locked);self.assertEqual(h.return_target,(1.,2.,0.))
        d.update(observed_ns=1_200_000_000,phase='RETURNED_TO_START',base_locked=True)
        h.observe(json.dumps(d),b'a',1_200_000_001,'n');self.assertTrue(h.base_locked)
        self.grant(h,d,observed_ns=1_300_000_000,return_request_ns=1_290_000_000)
        self.assertTrue(h.base_locked)

    ## @brief Verify that ordinary unlock stale wrong home and new owner are rejected.
    def test_ordinary_unlock_stale_wrong_home_and_new_owner_are_rejected(self):
        for changes in [dict(phase='NAVIGATING'),dict(ready=False),dict(arm_home_ready=False),
                        dict(home_completed_ns=None),dict(return_request_ns=0),dict(observed_ns=1)]:
            h,d=self.health();self.grant(h,d,**changes);self.assertTrue(h.base_locked)
        h,d=self.health();h.graph([b'b'],1_010_000_000);self.grant(h,d)
        self.assertTrue(h.base_locked)


if __name__=='__main__':unittest.main()
