## @file architecture_planning_contract_test.py
# @brief Attempt snapshot and approved path reuse; fake geometry, no hardware IO.
"""Attempt snapshot and approved path reuse; fake geometry, no hardware IO."""
import copy
from pathlib import Path
import sys
from types import SimpleNamespace as NS, ModuleType
import unittest
from unittest.mock import patch
from contextlib import nullcontext
import numpy as np
sys.path.insert(0,str(Path(__file__).parent))
from first_grasp_mission_test import Fixture
from mission.planning import Planning
from mission.scene import BodyPose, WorldGraspAnchor


## @brief Check architecture planning contract contracts, including intentional camera close keeps geometry
#   ready, object motion uses existing duration and motor velocity limits, only search joint one is capped
#   other motion uses motor limits.
class PlanningContracts(unittest.TestCase):
    ## @brief Verify that intentional camera close keeps geometry ready.
    def test_intentional_camera_close_keeps_geometry_ready(self):
        p=Planning.__new__(Planning);p.camera_mode='active';p.last_detection=object()
        p.startup_checks={'geometry':True,'camera':True,'yolo':True,'graspnet':True}
        p.worker=NS(is_alive=lambda:True);p.yolo_worker=NS(is_alive=lambda:True)
        observations=[]
        ## @brief Release the resources owned by this component and stop its background work.
        def close():
            observations.append(p.readiness())
            self.assertIsNone(p.camera)
        p.camera=NS(close=close)
        p.pause_camera()
        self.assertEqual(observations,[dict(ready=True,reason='READY')])
        self.assertEqual(p.camera_mode,'standby')
        ## @brief Supply the synthetic fail behavior used by this regression fixture; delegates to
        #   `RuntimeError`.
        # @throws RuntimeError when `close failed`.
        def fail():raise RuntimeError('close failed')
        p.camera=NS(close=fail)
        with self.assertRaisesRegex(RuntimeError,'close failed'):p.pause_camera()
        self.assertFalse(p.readiness()['ready'])

    ## @brief Verify that object motion uses existing duration and motor velocity limits.
    def test_object_motion_uses_existing_duration_and_motor_velocity_limits(self):
        p,_=self.setup_planner()
        p._command_joint_bounds=np.array([[-3.,3.]]*6)
        p.grasp['robot']['ready_pose']={'duration':3.}
        p.grasp['robot']['rars01']['position_velocity_limits_rad_s']=[1.]*7
        start=np.zeros(7);target=np.ones(6)*.5
        points=p.samples(start,[target],1.5,object_motion=True)
        speed=np.abs(np.diff(points[:,:6],axis=0))*100.
        self.assertAlmostEqual((len(points)-1)/100.,3.5)
        self.assertGreater(speed.max(),.1)
        self.assertLessEqual(speed.max(),.8+1e-6)
        np.testing.assert_allclose(points[-1,:6],target)
        regular=p.samples(start,[target],3.)
        np.testing.assert_array_equal(regular,points)
        # A restrictive motor limit stretches the duration instead of being bypassed.
        p.grasp['robot']['rars01']['position_velocity_limits_rad_s']=[.05]*7
        limited=p.samples(start,[target],1.5,object_motion=True)
        self.assertGreater((len(limited)-1)/100.,3.5)
        self.assertLessEqual((np.abs(np.diff(limited[:,:6],axis=0))*100.).max(),.04+1e-6)

    ## @brief Verify that only search joint one is capped other motion uses motor limits.
    def test_only_search_joint_one_is_capped_other_motion_uses_motor_limits(self):
        p,_=self.setup_planner()
        p._command_joint_bounds=np.array([[-3.,3.]]*6)
        p.cfg['search']['speed_rad_s']=.2
        start=np.zeros(7);target=np.array([.5,0,0,0,0,0])
        peak=lambda points:np.abs(np.diff(points[:,:6],axis=0)).max()*100.
        self.assertGreater(peak(p.samples(start,[target],3.,scan_pose=True)),.2)
        self.assertLessEqual(peak(p.samples(start,[target],3.,search=True)),.2+1e-6)
        self.assertGreater(peak(p.samples(start,[target],3.)),.2)
        other_joint=np.array([0,.5,0,0,0,0])
        self.assertGreater(peak(p.samples(start,[other_joint],3.,search=True)),.2)
        p.grasp['robot']['rars01']['position_velocity_limits_rad_s']=[.05]*7
        self.assertLessEqual(peak(p.samples(start,[target],3.,scan_pose=True)),.05+1e-6)

    ## @brief Verify that position moves have configurable three point five second floor.
    def test_position_moves_have_configurable_three_point_five_second_floor(self):
        p,_=self.setup_planner();p.grasp['robot']['ready_pose']={'duration':1.}
        for options in ({},{'search':True},{'scan_pose':True},{'object_motion':True}):
            points=p.samples(np.zeros(7),[np.array([.01,0,0,0,0,0])],.1,**options)
            self.assertGreaterEqual((len(points)-1)/100.,3.5)

        p.grasp['robot']['motion']['minimum_duration_s']=6.
        points=p.samples(np.zeros(7),[np.array([.01,0,0,0,0,0])],.1)
        self.assertAlmostEqual((len(points)-1)/100.,6.)

    ## @brief Verify that home from scan preserves hold and skips geometry.
    def test_home_from_scan_preserves_hold_and_skips_geometry(self):
        p,sample=self.setup_planner();p.grasp['robot']['ready_pose']={'duration':3.};p.compute_metrics={}
        sample['q7']=[.1,.2,0,0,0,0,.4];sample['q']=sample['q7'][:6]
        request=dict(operation='home',owner_session_id='arm',navigation_session_id='nav',owner=dict(gripper_command_active=True,gripper_hold_target=.35),
            home_from_scan=True,grasp_plan=dict(scan_q=sample['q'][:]))
        import time
        stamp=time.monotonic_ns()
        sample['home_owner']=dict(request['owner'],observed_ns=stamp,frame_received_ns=stamp,
            owner_session_id='arm',feedback_ready=True,target_valid=True,q=sample['q7'],grasp_assessment='GRASPED')
        result=p.execute(request,lambda *a:sample)['trajectory']
        self.assertFalse(result['collision_checked'])
        self.assertEqual(result['collision_policy'],'scan_to_home_unchecked')
        np.testing.assert_array_equal(result['points'][-1][:6],np.zeros(6))
        self.assertTrue(all(point[6]==.35 for point in result['points']))
        self.assertGreaterEqual((len(result['points'])-1)/100.,3.5)
        request['grasp_plan']['scan_q'][0]+=.1
        with self.assertRaisesRegex(ValueError,'SCAN_RETURN_UNCONFIRMED'):p.execute(request,lambda *a:sample)

    ## @brief Verify that closed zero does not rewrite positive command or feedback.
    def test_closed_zero_does_not_rewrite_positive_command_or_feedback(self):
        from mission.gripper_measurement import gripper_start_error
        p,_=self.setup_planner();p._command_joint_bounds=np.array([[-3.,3.]]*6)
        p.cfg['collision']['gripper_closed_measurement_tolerance_rad']=.025
        for value in (-.025,0.,.025):
            start=np.zeros(7);start[6]=value
            points=p.samples(start,[np.zeros(6)],1.)
            self.assertEqual(start[6],value)
            self.assertEqual(points[0,6],max(0.,value))
            self.assertEqual(gripper_start_error(value,.02,.025),0.)
        self.assertGreater(gripper_start_error(.025001,0.,.025),.025)
        self.assertGreater(gripper_start_error(-.025001,0.,.025),.025)

    ## @brief Verify that stage profiler preserves timeout and records inclusive work.
    def test_stage_profiler_preserves_timeout_and_records_inclusive_work(self):
        from mission.collision import timed_collision_stage, CollisionComputeTimeout
        ## @brief Nest timed operations and inject a timeout for inclusive stage-profiler regression
        #   coverage.
        class Probe:
            _profiling=True
            ## @brief Build isolated Probe test state for `last_stats`.
            def __init__(self):self.last_stats={}
            ## @brief Compute outer using `self.inner` and the supplied data.
            # @return The result produced by `self.inner` after the preceding validation/projection steps.
            @timed_collision_stage
            def outer(self):return self.inner()
            ## @brief Supply the synthetic inner behavior used by this regression fixture; delegates to
            #   `CollisionComputeTimeout`.
            # @throws CollisionComputeTimeout when `test timeout`.
            @timed_collision_stage
            def inner(self):raise CollisionComputeTimeout('test timeout')
        p=Probe()
        with self.assertRaisesRegex(CollisionComputeTimeout,'test timeout'):p.outer()
        self.assertEqual(p.last_stats['exception_stage'],'inner')
        self.assertEqual(p.last_stats['inner']['calls'],1)
        self.assertEqual(p.last_stats['outer']['calls'],1)
        self.assertGreaterEqual(p.last_stats['outer']['wall_s'],p.last_stats['inner']['wall_s'])
        self.assertIsNone(p.last_stats['active_stage'])

    ## @brief Verify that cancel is distinct from timeout.
    def test_cancel_is_distinct_from_timeout(self):
        from mission.collision import Collision, CollisionCancelled, CollisionComputeTimeout
        c=Collision.__new__(Collision);c._check_deadline_ns=0;c.work_deadline_ns=0
        c.cancel_reason='CONTROLLED_STOP'
        with self.assertRaisesRegex(CollisionCancelled,'COLLISION_CANCELLED:CONTROLLED_STOP'):c.check_deadline()
        c.cancel_reason=''
        with self.assertRaises(CollisionComputeTimeout):c.check_deadline()

    ## @brief Supply the synthetic setup planner behavior used by this regression fixture; delegates to
    #   `Fixture`.
    # @return Tuple of `p`, `sample`.
    def setup_planner(self):
        f=Fixture();f.feed();scene=copy.deepcopy(f.m.inputs['scene'])
        body=BodyPose(**scene['body'])
        sample=dict(q=list(scene['q7'][:6]),q7=list(scene['q7']),legs=list(scene['legs']),
                    legs_ns=scene['legs_ns'],feedback_ns=scene['feedback_ns'],
                    owner_session_id='arm',body=body,odom_vehicle=body.map_vehicle,
                    odom_mono_ns=body.mono_ns,scene_snapshot=scene,capture_ns=body.mono_ns)
        p=Planning.__new__(Planning);p.cfg=copy.deepcopy(f.m.cfg);p.frames=f.frames
        p.cfg['refinement']['full_view_enabled']=False # Legacy contracts; full-view admission has dedicated tests.
        p.grasp={'robot':{'motion':{'pregrasp_duration_s':1.,'grasp_duration_s':1.,'retreat_duration_s':1.},
                         'rars01':{'command_rate_hz':100.,'position_velocity_limits_rad_s':[1.]*7},
                         'gripper':{'rars01':{'closed_position_rad':0.}}}}
        p.grasp['robot'].setdefault('gripper',{'rars01':{'closed_position_rad':0.}})
        p.grasp['robot'].setdefault('motion',{}).setdefault('minimum_duration_s',3.5)
        p.collision=NS(check_deadline=lambda:None,validated_scene=lambda *a,**k:None,
                       check=lambda *a,**k:(_ for _ in ()).throw(AssertionError('geometry rerun')))
        return p,sample

    ## @brief Verify that scan pose keeps acquisition reference and live admission.
    def test_scan_pose_keeps_acquisition_reference_and_live_admission(self):
        from mission.scene import validate_scene_data
        p,sample=self.setup_planner();p.compute_metrics={};p.resume_camera=lambda:None
        acquired=sample['body'].mono_ns;clock=[acquired]
        p.grasp['robot']['ready_pose']=dict(x=0,y=0,z=0,roll=0,pitch=0,duration=1.)
        p.grasp['robot']['rars01']['max_grasp_width_m']=.1
        p.geometry=NS(motor_angle_for_width=lambda width:0.)
        p.angles=[0.];p.samples=lambda start,*a,**k:np.vstack([start,start])
        ## @brief Compute solve using `NS` and the supplied data.
        # @param a Additional positional values forwarded to the existing callable or retained by this
        #   fixture.
        # @param k Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return The result produced by `NS` after the preceding validation/projection steps.
        def solve(*a,**k):
            clock[0]+=2_000_000_000
            return NS(success=True,joints=np.zeros(6))
        p.ik=NS(solve=solve)
        ## @brief Validate the supplied evidence against this component stated invariants.
        # @param scene Coherent measured body, arm and leg geometry with original source stamps.
        # @param payload Whether the trajectory collision model includes the held-object payload.
        # @param reference_ns Original reference timestamp in nanoseconds; None selects the operation
        #   default.
        def validate(scene,payload,reference_ns=None):
            validate_scene_data(scene['scene_snapshot'],p.cfg,
                clock[0] if reference_ns is None else reference_ns,'nav','arm')
        ## @brief Check the supplied measured/configured evidence against the local predicate.
        # @param points Ordered trajectory or geometry samples used by the stated checker.
        # @param scene Coherent measured body, arm and leg geometry with original source stamps.
        # @param payload Whether the trajectory collision model includes the held-object payload.
        # @param options Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return Boolean predicate result for the acceptance/matching conditions stated above.
        def check(points,scene,payload,**options):
            validate(scene,payload,**options);return True
        p.collision=NS(validated_scene=validate,check=lambda *a,**k: self.fail('preset ran collision'))
        request=dict(id=1,operation='scan_pose',owner={},owner_session_id='arm',navigation_session_id='nav')
        with patch('mission.planning.time.monotonic_ns',side_effect=lambda:clock[0]):
            result=p.execute(request,lambda *a:copy.deepcopy(sample))
            self.assertEqual(p.compute_metrics['planning_reference_ns'],acquired)
            self.assertEqual(p.compute_metrics['scan_pose_ik_elapsed_s'],2.)
            self.assertFalse(result['trajectory']['collision_checked'])
            self.assertEqual(result['trajectory']['collision_policy'],'preset_search_unchecked')
            # Successful planning is not permission to admit an old live scene.
            with self.assertRaisesRegex(ValueError,'SCENE_SNAPSHOT_STALE:live_feedback_ns'):
                p.validate_result(result,lambda *a:copy.deepcopy(sample),request)
            fresh=copy.deepcopy(sample)
            fresh['scene_snapshot']['body']['mono_ns']=clock[0]
            fresh['scene_snapshot']['live_feedback_ns']=clock[0]
            fresh['scene_snapshot']['live_legs_ns']=clock[0]
            fresh['scene_snapshot']['feedback_ns']=clock[0]
            fresh['scene_snapshot']['legs_ns']=clock[0]
            p.validate_result(result,lambda *a:fresh,request)
            fresh['scene_snapshot']['live_legs_ns']=acquired
            with self.assertRaisesRegex(ValueError,'SCENE_SNAPSHOT_STALE:live_legs_ns'):
                p.validate_result(result,lambda *a:fresh,request)
            # An already stale acquisition must fail before IK/collision work.
            with self.assertRaisesRegex(ValueError,'SCENE_SNAPSHOT_STALE:live_feedback_ns'):
                p.execute(request,lambda *a:copy.deepcopy(sample))
        self.assertEqual(result['trajectory']['approval_collision_context']['legs'],sample['legs'])

    ## @brief Verify that refine only joint one without collision or ik.
    def test_refine_only_joint_one_without_collision_or_ik(self):
        p,sample=self.setup_planner();p.compute_metrics={}
        p.scan_joints=np.asarray(sample['q7'][:6]).copy();p.angles=[-2.5,2.5]
        p.grasp['robot']['ready_pose']={'duration':3.}
        p.last_detection=(None,None,None,None,np.array([.2,0.,1.]))
        ## @brief Supply the synthetic chain behavior used by this regression fixture; delegates to
        #   `np.eye`.
        # @param capture Synthetic capture used to exercise this fixture specified acceptance/rejection
        #   branch.
        # @param feedback Synthetic feedback used to exercise this fixture specified acceptance/rejection
        #   branch.
        # @param q Measured or candidate joint-angle vector in radians.
        # @param args Additional positional values forwarded to the existing callable or retained by this
        #   fixture.
        # @return Tuple of `pose`, `np.eye(4)`.
        def chain(capture,feedback,q,*args):
            pose=np.eye(4);a=q[0]-sample['q7'][0]
            pose[:3,:3]=[[np.cos(a),0,np.sin(a)],[0,1,0],[-np.sin(a),0,np.cos(a)]]
            return pose,np.eye(4)
        p.eye=NS(chain=chain)
        p.ik=NS(joint_limits=lambda:(-np.ones(6)*3,np.ones(6)*3))
        p.samples=lambda start,targets,*a,**k:np.vstack([start,np.r_[targets[0],start[6]]])
        p.collision=NS(validated_scene=lambda *a,**k:None)
        request=dict(operation='refine',owner={},owner_session_id='arm',navigation_session_id='nav')
        result=p.execute(request,lambda *a:copy.deepcopy(sample))['trajectory']
        self.assertFalse(result['collision_checked'])
        self.assertEqual(result['preset_operation'],'refine')
        points=np.array(result['points'])
        np.testing.assert_array_equal(points[0,1:],points[-1,1:])
        self.assertLess(p.compute_metrics['refinement']['after_rad'],.02)
        p.scan_joints[2]+=.1
        with self.assertRaisesRegex(ValueError,'REFINE_SCAN_POSE_CHANGED'):
            p.execute(request,lambda *a:copy.deepcopy(sample))

    ## @brief Verify that search sweep moves only first joint without collision.
    def test_search_sweep_moves_only_first_joint_without_collision(self):
        p,sample=self.setup_planner();p.compute_metrics={}
        p.scan_joints=np.ones(6);p.angles=[0.,.4]
        p.grasp['robot']['ready_pose']={'duration':1.}
        p.samples=lambda start,targets,*a,**k:np.vstack([start,np.r_[targets[0],start[6]]])
        for op in ('scan_step','scan_return'):
            request=dict(operation=op,scan_index=1,owner={},owner_session_id='arm',navigation_session_id='nav')
            result=p.execute(request,lambda *a:copy.deepcopy(sample))
            p.validate_result(result,lambda *a:copy.deepcopy(sample))
            trajectory=result['trajectory'];points=np.asarray(trajectory['points'])
            self.assertFalse(trajectory['collision_checked'])
            np.testing.assert_array_equal(points[0,1:],points[-1,1:])
            self.assertEqual(points[-1,0],.4 if op=='scan_step' else 0.)

    ## @brief Verify that cached path survives leg motion without ik or collision.
    def test_cached_path_survives_leg_motion_without_ik_or_collision(self):
        p,sample=self.setup_planner();old=p.collision_scene(sample)
        points=np.zeros((2,7));points[-1,0]=.01
        trajectory=dict(points=points.tolist(),collision_context=copy.deepcopy(old),
                        scene_snapshot=copy.deepcopy(sample['scene_snapshot']),collision_checked=True,payload_checked=False)
        world=WorldGraspAnchor(np.eye(4).tolist(),sample['body'].mono_ns,sample['body'].ros_ns,'nav','synthetic-tf-r1',1,.9)
        plan=dict(approved_segments={'pregrasp':trajectory},world_grasp_anchor=world.data())
        request=dict(operation='pregrasp',owner={},owner_session_id='arm',navigation_session_id='nav',goal_revision=1,grasp_plan=plan)
        changed=copy.deepcopy(sample);changed['legs'][0]+=.01
        changed['scene_snapshot']['legs']=tuple(changed['legs'])
        with patch('mission.planning.time.monotonic_ns',return_value=sample['body'].mono_ns):
            result=p.execute(request,lambda *a:changed)
            p.validate_result(result,lambda *a:changed,request)
        self.assertEqual(result['trajectory']['points'],points.tolist())
        self.assertTrue(result['trajectory']['reused_approval'])
        self.assertEqual(result['trajectory']['approval_collision_context'],old)
        self.assertEqual(plan['approved_segments']['pregrasp'],trajectory)
        changed['q7'][0]=changed['q'][0]=.03
        with patch('mission.planning.time.monotonic_ns',return_value=sample['body'].mono_ns):
            with self.assertRaisesRegex(ValueError,'START_CHANGED'):p.execute(request,lambda *a:changed)
        changed['q7'][0]=changed['q'][0]=0.
        changed['owner_session_id']='new-owner'
        with self.assertRaisesRegex(ValueError,'SESSION_CHANGED'):p.execute(request,lambda *a:changed)

    ## @brief Verify that open jaw collision reference preserves command and original result.
    def test_open_jaw_collision_reference_preserves_command_and_original_result(self):
        p,sample=self.setup_planner();checked=[]
        p.collision.check=lambda points,*a,**k:checked.append(np.asarray(points).copy()) or True
        points=np.zeros((2,7));points[:,6]=.4;points[-1,0]=.01
        reference=dict(model='open_gripper_approximation',opening_width_m=.1,motor_angle_rad=.9)
        result=p.checked(points,sample,False,gripper_reference=reference)
        np.testing.assert_array_equal(checked[0][:,6],[.9,.9])
        self.assertEqual(result['points'],points.tolist())
        self.assertEqual(result['collision_points'],checked[0].tolist())
        self.assertFalse(result['physical_geometry_qualified'])
        reference['opening_width_m']=0.;self.assertEqual(result['collision_gripper_reference']['opening_width_m'],.1)

    ## @brief Verify that retreat reuses arm path after close without rechecking q7 or legs.
    def test_retreat_reuses_arm_path_after_close_without_rechecking_q7_or_legs(self):
        p,sample=self.setup_planner();points=np.zeros((2,7));points[:,6]=.9;points[-1,0]=.01
        trajectory=dict(points=points.tolist(),collision_context=p.collision_scene(sample),collision_checked=True,
            scene_snapshot=copy.deepcopy(sample['scene_snapshot']),payload_checked=False,
            collision_points=points.tolist(),collision_gripper_reference=dict(model='open_gripper_approximation',opening_width_m=.1,motor_angle_rad=.9))
        original=copy.deepcopy(trajectory)
        world=WorldGraspAnchor(np.eye(4).tolist(),sample['body'].mono_ns,sample['body'].ros_ns,'nav','synthetic-tf-r1',1,.9)
        request=dict(operation='retreat',owner=dict(gripper_command_active=True,gripper_hold_target=.4),
            owner_session_id='arm',navigation_session_id='nav',goal_revision=1,
            grasp_plan=dict(approved_segments={'retreat':trajectory},world_grasp_anchor=world.data()))
        sample['q7'][6]=.4;sample['scene_snapshot']['q7']=tuple(sample['q7'])
        sample['legs'][0]+=.01;sample['scene_snapshot']['legs']=tuple(sample['legs'])
        p.grasp['robot']['rars01']['max_grasp_width_m']=.1
        p.geometry=NS(opening_width=lambda angle:angle/9)
        with patch('mission.planning.time.monotonic_ns',return_value=sample['body'].mono_ns):
            result=p.execute(request,lambda *a:sample);p.validate_result(result,lambda *a:sample,request)
        actual=result['trajectory']
        np.testing.assert_array_equal(np.array(actual['points'])[:,:6],points[:,:6])
        np.testing.assert_array_equal(np.array(actual['points'])[:,6],[.4,.4])
        self.assertEqual(actual['collision_points'],original['collision_points'])
        self.assertEqual(trajectory,original);self.assertTrue(actual['reused_approval'])
        self.assertFalse(actual['physical_geometry_qualified']);self.assertEqual(actual['operation'],'retreat')
        sample['q7'][0]=sample['q'][0]=.03
        with patch('mission.planning.time.monotonic_ns',return_value=sample['body'].mono_ns):
            with self.assertRaisesRegex(ValueError,'START_CHANGED'):p.execute(request,lambda *a:sample)

    ## @brief Verify that physical retreat requires clearance evidence even if torque qualified.
    def test_physical_retreat_requires_clearance_evidence_even_if_torque_qualified(self):
        from mission.config import blockers,physical_retreat_qualified
        p,_=self.setup_planner();cfg=p.cfg;cfg['test_mode']='full';cfg['execution']['automatic_retreat']=False;cfg['operator_trial']=False
        cfg['grasp_verification'].update(motor_torque_cap_validated=True,motor_torque_cap_evidence='synthetic fixture')
        self.assertIn('physical_retreat_clearance_unqualified',blockers(cfg))
        cfg['collision']['retreat_physical_clearance_validated']=True
        for evidence in ('','   ',False,None):
            cfg['collision']['retreat_physical_clearance_evidence']=evidence
            self.assertFalse(physical_retreat_qualified(cfg['collision']))
        cfg['collision']['retreat_physical_clearance_evidence']='synthetic qualification fixture; NOT hardware evidence'
        self.assertTrue(physical_retreat_qualified(cfg['collision']))

    ## @brief Verify that frozen geometry reference cannot renew live admission.
    def test_frozen_geometry_reference_cannot_renew_live_admission(self):
        from mission.collision import Collision
        p,sample=self.setup_planner();scene=p.collision_scene(sample);original=copy.deepcopy(scene)
        collision=Collision.__new__(Collision);collision.cfg=p.cfg;collision.environment_enabled=False
        acquisition=sample['body'].mono_ns
        with patch('mission.collision.time.monotonic_ns',return_value=acquisition+2_000_000_000):
            collision.validated_scene(scene,False,reference_ns=acquisition)
            with self.assertRaisesRegex(ValueError,'STALE'):collision.validated_scene(scene,False)
        self.assertEqual(scene,original)

    ## @brief Verify that candidates share one snapshot and next attempt acquires another.
    def test_candidates_share_one_snapshot_and_next_attempt_acquires_another(self):
        p,sample=self.setup_planner();p.resume_camera=lambda:None;p.compute_metrics={}
        p.eye=NS(chain=lambda *a:(np.eye(4),np.eye(4)));p.geometry=NS(motor_angle_for_width=lambda width:.9);p.ik=object()
        at=copy.deepcopy(sample);at.update(capture_mono_ns=sample['body'].mono_ns,
                    capture_ros_ns=sample['body'].ros_ns,odom_arm=np.eye(4),arm_camera=np.eye(4))
        p.detect=lambda *a:(None,None,NS(conf=.9,bbox_xyxy=[0,0,1,1],mask=np.ones((1,1),bool),mask_source='segmentation',class_name='synthetic'),at,np.array([.1,.2,.3]))
        ## @brief Compute infer using `dict` and the supplied data.
        # @param a Additional positional values forwarded to the existing callable or retained by this
        #   fixture.
        # @param k Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return New dictionary with `grasps`, `elapsed_s` fields.
        def infer(*a,**k):
            self.assertEqual(p.observation_verified['id'],12)
            self.assertEqual(p.observation_verified['session_id'],'test')
            self.assertEqual(k['mask_source'],'segmentation')
            np.testing.assert_array_equal(k['target_mask'],np.ones((1,1),bool))
            return dict(grasps=np.zeros((1,17)),elapsed_s=.1)
        p.worker=NS(infer=infer);p.camera=NS(K=np.eye(3))
        # This test isolates snapshot admission; membership has its own RGB-D tests.
        p.cfg['target_binding']=dict(p.cfg['target_binding'],enabled=False)
        p.grasp['graspnet']=dict(num_point=1,min_depth=.1,max_depth=2.,collision_thresh=.01,
                                voxel_size=.01,target_margin_px=0,target_expand_ratio=1.,worker_timeout_s=1.)
        p.grasp['robot']['rars01'].update(max_grasp_width_m=.1,max_grasp_depth_m=.1)
        p.grasp['grasp_pipeline']={'grasp':dict(pregrasp_offset_m=.1,insertion_depth_m=0.,min_base_z_m=0.,
                min_jaw_z_m=0.,position_compensation_base_m=dict(x=0,y=0,z=0),ik_candidate_limit=2,cartesian_ik={},candidate_selection={})}
        p.samples=lambda start,targets,*a,**k:np.vstack([start,*[np.r_[q,start[6]] for q in targets]])
        passes=[];reads=[];acquisitions=[]
        ## @brief Supply the synthetic context behavior used by this regression fixture; delegates to
        #   `copy.deepcopy`.
        # @param a Additional positional values forwarded to the existing callable or retained by this
        #   fixture.
        # @return The computed or retained `value` value.
        def context(*a):
            value=copy.deepcopy(sample);value['legs'][0]+=.001*len(reads)
            value['scene_snapshot']['legs']=tuple(value['legs']);reads.append(value)
            return value
        ## @brief Compute checked using `dict` and the supplied data.
        # @param points Ordered trajectory or geometry samples used by the stated checker.
        # @param scene Coherent measured body, arm and leg geometry with original source stamps.
        # @param payload Whether the trajectory collision model includes the held-object payload.
        # @param kind Trajectory/effect category selecting the existing validation or rendering path.
        # @param options Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return New dictionary with `points`, `collision_points`, `scene_snapshot`, `collision_context`,
        #   `collision_checked`, `payload_checked`, `kind` fields.
        def checked(points,scene,payload,kind='move',**options):
            passes.append((copy.deepcopy(scene),options['reference_ns'],copy.deepcopy(options.get('gripper_reference'))))
            return dict(points=np.asarray(points).tolist(),collision_points=np.asarray(points).tolist(),scene_snapshot=copy.deepcopy(scene['scene_snapshot']),
                        collision_context=p.collision_scene(scene),collision_checked=True,payload_checked=False,kind=kind)
        p.checked=checked
        p.collision.validated_scene=lambda scene,payload,**k:acquisitions.append(copy.deepcopy(scene))
        candidates=[NS(pregrasp_joints=np.zeros(6),grasp_joints=np.zeros(6),retreat_joints=np.zeros(6),
                       approach_joint_waypoints=[np.zeros(6)],retreat_joint_waypoints=[np.zeros(6)],
                       pregrasp6d=[0.]*6,grasp6d=[0.]*6,retreat6d=[0.]*6,cost=i) for i in [1.,2.]]
        selection=ModuleType('rars01_graspnet.real_grasp_selection')
        ## @brief Supply the synthetic select behavior used by this regression fixture; delegates to
        #   `self.assertTrue`.
        # @param a Additional positional values forwarded to the existing callable or retained by this
        #   fixture.
        # @param kw Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return The computed or retained `candidates[0]` value.
        def select(*a,**kw):
            for candidate in candidates:self.assertTrue(kw['path_validator'](candidate))
            return candidates[0]
        selection._select_executable_grasp=select
        api=ModuleType('graspnetAPI')
        ## @brief Retain a deterministic candidate order and expose the minimal synthetic GraspGroup
        #   interface.
        class Group:
            ## @brief Build isolated Group test state for `grasp_group_array`.
            # @param value Measured/configured value checked or projected by this helper.
            def __init__(self,value):self.grasp_group_array=np.asarray(value)
            ## @brief Preserve the prearranged synthetic grasp order; this fake deliberately performs no
            #   sorting.
            def sort_by_score(self):pass
        api.GraspGroup=Group
        utils=ModuleType('utils.grasp_geometry');utils.nms_grasp_group=lambda group:group
        request=dict(id=12,session_id='test',operation='grasp_plan',owner={},owner_session_id='arm',navigation_session_id='nav',goal_revision=1)
        with patch.dict(sys.modules,{'graspnetAPI':api,'utils.grasp_geometry':utils,'rars01_graspnet.real_grasp_selection':selection}),patch('mission.planning.time.monotonic_ns',return_value=sample['body'].mono_ns):
            first=p.execute(request,context);second=p.execute(request,context)
        self.assertEqual(p.observation_verified['id'],12)
        self.assertEqual(p.observation_verified['session_id'],'test')
        self.assertEqual(p.observation_verified['verified_ns'],sample['body'].mono_ns)
        self.assertEqual(len(passes),20)
        self.assertEqual(sum(reference is not None for _,_,reference in passes),12)
        self.assertTrue(all(reference['opening_width_m']==.1 for _,_,reference in passes if reference is not None))
        for begin in (0,10):
            for scene,reference,_ in passes[begin:begin+10]:
                self.assertEqual(scene['legs'],passes[begin][0]['legs'])
                self.assertEqual(reference,sample['body'].mono_ns)
        self.assertNotEqual(passes[0][0]['legs'],passes[10][0]['legs'])
        self.assertEqual(len(acquisitions),4) # pre-generation admission plus frozen path scene per request
        self.assertEqual(len(reads),10) # initial, baseline, live pre-generation, frozen selection, final admission
        p.detect=lambda *a:None
        with self.assertRaisesRegex(ValueError,'OBJECT_LOST_AFTER_REFINEMENT'):
            p.execute(request,context)
        self.assertEqual(p.observation_verified,{})
        self.assertEqual(set(first['grasp_plan']['approved_segments']),{'pregrasp','approach','retreat','close'})
        retreat=first['grasp_plan']['approved_segments']['retreat']
        self.assertTrue(retreat['returns_to_scan'])
        np.testing.assert_array_equal(retreat['points'][-1][:6],first['grasp_plan']['scan_q'])
        self.assertEqual(len(retreat['points']),len(retreat['collision_points']))
        self.assertNotIn('collision_home',[row['stage'] for row in p.compute_metrics.get('planning_stages',[])])
        self.assertNotEqual(first['grasp_plan']['planning_scene_snapshot']['legs'],second['grasp_plan']['planning_scene_snapshot']['legs'])


    ## @brief Supply the synthetic fallback scenario behavior used by this regression fixture; delegates to
    #   `self.setup_planner`.
    # @param mode Configured camera/adapter processing mode.
    def _fallback_scenario(self, mode):
        p,sample=self.setup_planner();p.resume_camera=lambda:None;p.compute_metrics={}
        p.eye=NS(chain=lambda *a:(np.eye(4),np.eye(4)));p.geometry=NS(motor_angle_for_width=lambda width:.9);p.ik=object()
        at=copy.deepcopy(sample);at.update(capture_mono_ns=sample['body'].mono_ns,
                    capture_ros_ns=sample['body'].ros_ns,odom_arm=np.eye(4),arm_camera=np.eye(4))
        p.detect=lambda *a:(None,None,NS(conf=.9,bbox_xyxy=[0,0,1,1],mask=np.ones((1,1),bool),mask_source='segmentation',class_name='synthetic'),at,np.array([.1,.2,.3]))
        ## @brief Compute infer using `dict` and the supplied data.
        # @param a Additional positional values forwarded to the existing callable or retained by this
        #   fixture.
        # @param k Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return New dictionary with `grasps`, `elapsed_s` fields.
        def infer(*a,**k):
            self.assertEqual(p.observation_verified['id'],12)
            self.assertEqual(p.observation_verified['session_id'],'test')
            self.assertEqual(k['mask_source'],'segmentation')
            np.testing.assert_array_equal(k['target_mask'],np.ones((1,1),bool))
            return dict(grasps=np.zeros((1,17)),elapsed_s=.1)
        p.worker=NS(infer=infer);p.camera=NS(K=np.eye(3))
        # This test isolates snapshot admission; membership has its own RGB-D tests.
        p.cfg['target_binding']=dict(p.cfg['target_binding'],enabled=False)
        p.grasp['graspnet']=dict(num_point=1,min_depth=.1,max_depth=2.,collision_thresh=.01,
                                voxel_size=.01,target_margin_px=0,target_expand_ratio=1.,worker_timeout_s=1.)
        p.grasp['robot']['rars01'].update(max_grasp_width_m=.1,max_grasp_depth_m=.1)
        p.grasp['grasp_pipeline']={'grasp':dict(pregrasp_offset_m=.1,insertion_depth_m=0.,min_base_z_m=0.,
                min_jaw_z_m=0.,position_compensation_base_m=dict(x=0,y=0,z=0),ik_candidate_limit=2,cartesian_ik={},candidate_selection={})}
        p.cfg['compute']['grasp_generation_count']=1
        p.cfg['compute']['rrt_connect']=dict(enabled=True,timeout_s=None,max_extensions=200,range_rad=.35,seed=42,shortcut_checks=8)
        p._command_joint_bounds=np.array([[-1.,1.]]*6)
        p.samples=lambda start,targets,*a,**k:np.vstack([start,*[np.r_[q,start[6]] for q in targets]])
        passes=[];reads=[];acquisitions=[]
        ## @brief Supply the synthetic context behavior used by this regression fixture; delegates to
        #   `copy.deepcopy`.
        # @param a Additional positional values forwarded to the existing callable or retained by this
        #   fixture.
        # @return The computed or retained `value` value.
        def context(*a):
            value=copy.deepcopy(sample);value['legs'][0]+=.001*len(reads)
            value['scene_snapshot']['legs']=tuple(value['legs']);reads.append(value)
            return value
        ## @brief Compute checked using `dict` and the supplied data.
        # @param points Ordered trajectory or geometry samples used by the stated checker.
        # @param scene Coherent measured body, arm and leg geometry with original source stamps.
        # @param payload Whether the trajectory collision model includes the held-object payload.
        # @param kind Trajectory/effect category selecting the existing validation or rendering path.
        # @param options Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return New dictionary with `points`, `collision_points`, `scene_snapshot`, `collision_context`,
        #   `collision_checked`, `payload_checked`, `kind` fields.
        def checked(points,scene,payload,kind='move',**options):
            passes.append((copy.deepcopy(scene),options['reference_ns'],copy.deepcopy(options.get('gripper_reference'))))
            return dict(points=np.asarray(points).tolist(),collision_points=np.asarray(points).tolist(),scene_snapshot=copy.deepcopy(scene['scene_snapshot']),
                        collision_context=p.collision_scene(scene),collision_checked=True,payload_checked=False,kind=kind)
        events=[]
        original_checked=checked
        ## @brief Compute selective checked using `original_checked` and the supplied data.
        # @param points Ordered trajectory or geometry samples used by the stated checker.
        # @param scene Coherent measured body, arm and leg geometry with original source stamps.
        # @param payload Whether the trajectory collision model includes the held-object payload.
        # @param kind Trajectory/effect category selecting the existing validation or rendering path.
        # @param options Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return The result produced by `original_checked` after the preceding validation/projection
        #   steps.
        # @throws CandidatePathRejected when `COLLISION:test_wall`.
        # @throws ValueError when `SCENE_STALE`.
        # @throws CandidatePathRejected when `COLLISION:body`.
        def selective_checked(points,scene,payload,kind='move',**options):
            if mode in ('real_rrt','impossible_return','return_rrt'):
                from mission.planning import CandidatePathRejected
                for a,b in zip(points[:-1],points[1:]):
                    q=np.linspace(a,b,51)
                    wall=(q[:,0]>.25)&(q[:,0]<.55)
                    if mode!='impossible_return' or not payload:wall &= np.abs(q[:,1])<.35
                    if mode=='return_rrt' and not payload:wall[:]=False
                    if np.any(wall):raise CandidatePathRejected('COLLISION:test_wall')
                return original_checked(points,scene,payload,kind,**options)
            if len(events) and events[-1].startswith('direct'):
                if mode=='stale':raise ValueError('SCENE_STALE')
                if mode!='direct_success' or events[-1]=='direct0':
                    from mission.planning import CandidatePathRejected
                    raise CandidatePathRejected('COLLISION:body')
            return original_checked(points,scene,payload,kind,**options)
        p.checked=selective_checked
        p.collision.validated_scene=lambda scene,payload,**k:acquisitions.append(copy.deepcopy(scene))
        candidates=[NS(pregrasp_joints=np.zeros(6),grasp_joints=np.zeros(6),retreat_joints=np.zeros(6),
                       approach_joint_waypoints=[np.zeros(6)],retreat_joint_waypoints=[np.zeros(6)],
                       pregrasp6d=[0.]*6,grasp6d=[0.]*6,retreat6d=[0.]*6,cost=i) for i in [1.,2.]]
        if mode in ('real_rrt','impossible_return','return_rrt'):
            for c in candidates:
                c.pregrasp_joints=np.array([.8,0,0,0,0,0]);c.grasp_joints=c.pregrasp_joints.copy()
                c.retreat_joints=c.pregrasp_joints.copy()
                c.approach_joint_waypoints=[c.grasp_joints];c.retreat_joint_waypoints=[c.retreat_joints]
        selection=ModuleType('rars01_graspnet.real_grasp_selection')
        ## @brief Supply the synthetic select behavior used by this regression fixture; delegates to
        #   `enumerate`.
        # @param a Additional positional values forwarded to the existing callable or retained by this
        #   fixture.
        # @param kw Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return The computed or retained `candidate` value. None on a bare/no-result return or if
        #   execution falls through.
        def select(*a,**kw):
            for i,candidate in enumerate(candidates):
                events.append('direct'+str(i))
                if kw['path_validator'](candidate):return candidate
            return None
        selection._select_executable_grasp=select
        api=ModuleType('graspnetAPI')
        ## @brief Retain prearranged synthetic grasp candidates for direct and fallback planning scenarios.
        class Group:
            ## @brief Build isolated Group test state for `grasp_group_array`.
            # @param value Measured/configured value checked or projected by this helper.
            def __init__(self,value):self.grasp_group_array=np.asarray(value)
            ## @brief Preserve the prearranged fallback candidates; this synthetic GraspGroup hook
            #   intentionally does nothing.
            def sort_by_score(self):pass
        api.GraspGroup=Group
        utils=ModuleType('utils.grasp_geometry');utils.nms_grasp_group=lambda group:group
        request=dict(id=12,session_id='test',operation='grasp_plan',owner={},owner_session_id='arm',navigation_session_id='nav',goal_revision=1)
        ## @brief Supply the synthetic fallback behavior used by this regression fixture; delegates to
        #   `self.assertEqual`.
        # @param planner Synthetic planner used to exercise this fixture specified acceptance/rejection
        #   branch.
        # @param start Start configuration or original observation time used by the surrounding
        #   calculation.
        # @param current Current measured joint configuration or retained observation.
        # @param reference Synthetic reference used to exercise this fixture specified acceptance/rejection
        #   branch.
        # @param blocked Whether cancellation records a blocked result rather than an operator
        #   cancellation.
        # @param validate Candidate/result validator retaining the original admission checks.
        # @param config Synthetic configuration mapping selecting the fixture scenario.
        # @param records Diagnostic attempt records updated by the bounded search/generation.
        # @param gripper_reference Measured/approved gripper state against which the checked path is
        #   admitted.
        # @return The computed or retained `candidate` value.
        def fallback(planner,start,current,reference,blocked,validate,config,records,gripper_reference):
            self.assertEqual(events,['direct0','direct1'])
            self.assertEqual(blocked,[(c,'pregrasp') for c in candidates])
            events.append('fallback')
            candidate=blocked[0][0]
            via=np.array([.1,.2,.3,0,0,0])
            candidate.retreat_joints=np.ones(6)*.05
            candidate.retreat_joint_waypoints=[candidate.retreat_joints]
            self.assertTrue(validate(candidate,[via,candidate.pregrasp_joints],reverse=True))
            return candidate
        with patch.dict(sys.modules,{'graspnetAPI':api,'utils.grasp_geometry':utils,'rars01_graspnet.real_grasp_selection':selection}),patch('mission.planning.time.monotonic_ns',return_value=sample['body'].mono_ns),(nullcontext() if mode in ('real_rrt','impossible_return','return_rrt') else patch('mission.rrt_connect.fallback_complete',side_effect=fallback)) as reserve:
            if mode=='stale':
                with self.assertRaisesRegex(ValueError,'SCENE_STALE'):p.execute(request,context)
                reserve.assert_not_called()
                return
            if mode=='impossible_return':
                with self.assertRaisesRegex(ValueError,'NO_COLLISION_FREE_CANDIDATE'):p.execute(request,context)
                self.assertLessEqual(p.compute_metrics['rrt_connect'][0]['total_extensions'],200)
                return
            result=p.execute(request,context)
            if mode in ('real_rrt','return_rrt'):
                approved=result['grasp_plan']['approved_segments']
                self.assertEqual(approved['retreat']['return_planner'],'rrt_connect' if mode=='return_rrt' else 'checked_reverse')
                if mode=='real_rrt':self.assertGreater(len(approved['pregrasp']['waypoints']),2)
                else:self.assertEqual({r['scope'] for r in p.compute_metrics['rrt_connect']},{'generation','return'})
                np.testing.assert_array_equal(approved['retreat']['points'][-1][:6],result['grasp_plan']['scan_q'])
                self.assertLessEqual(p.compute_metrics['rrt_connect'][0]['total_extensions'],200)
                return
            if mode=='direct_success':reserve.assert_not_called()
            else:
                reserve.assert_called_once()
                self.assertEqual(result['grasp_plan']['approved_segments']['pregrasp']['planner'],'rrt_connect')
                self.assertEqual(set(result['grasp_plan']['approved_segments']),{'pregrasp','approach','retreat','close'})
                retreat=result['grasp_plan']['approved_segments']['retreat']
                self.assertEqual(retreat['return_planner'],'checked_reverse')
                np.testing.assert_array_equal(retreat['return_waypoints'][0],candidates[0].pregrasp_joints)
                np.testing.assert_array_equal(retreat['return_waypoints'][1],[.1,.2,.3,0,0,0])
                np.testing.assert_array_equal(retreat['points'][-1][:6],result['grasp_plan']['scan_q'])
                self.assertEqual(passes[-1][2]['model'],'open_gripper_approximation')

    ## @brief Verify that full generation uses real rrt and checks round trip.
    def test_full_generation_uses_real_rrt_and_checks_round_trip(self):
        self._fallback_scenario('real_rrt')

    ## @brief Verify that full generation can search return after direct outbound.
    def test_full_generation_can_search_return_after_direct_outbound(self):
        self._fallback_scenario('return_rrt')

    ## @brief Verify that full generation never admits impossible loaded return.
    def test_full_generation_never_admits_impossible_loaded_return(self):
        self._fallback_scenario('impossible_return')

    ## @brief Verify that payload collision is retryable but missing contact model is not.
    def test_payload_collision_is_retryable_but_missing_contact_model_is_not(self):
        from mission.planning import CandidatePathRejected
        p,sample=self.setup_planner()
        p.cfg['collision']['payload_enabled']=True
        for reason in ('PAYLOAD_COLLISION:body','PAYLOAD_ENVIRONMENT_COLLISION','PAYLOAD_CONTACT_MODEL_MISSING'):
            p.collision=NS(check=lambda *a,**kw:False,last_reason=reason,last_failure=reason)
            expected=ValueError if reason=='PAYLOAD_CONTACT_MODEL_MISSING' else CandidatePathRejected
            with self.assertRaises(expected):p.checked(np.zeros((2,7)),sample,True)

    ## @brief Verify that rrt waits until all direct candidates rejected.
    def test_rrt_waits_until_all_direct_candidates_rejected(self):
        self._fallback_scenario('fallback')

    ## @brief Verify that rrt skipped when later direct candidate passes.
    def test_rrt_skipped_when_later_direct_candidate_passes(self):
        self._fallback_scenario('direct_success')

    ## @brief Verify that rrt does not recover stale scene.
    def test_rrt_does_not_recover_stale_scene(self):
        self._fallback_scenario('stale')


if __name__=='__main__':unittest.main()
