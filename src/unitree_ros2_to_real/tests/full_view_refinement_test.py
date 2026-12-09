## @file full_view_refinement_test.py
# @brief Framing, cancellation, path admission and bounded-search regressions. No robot IO.
"""Framing, cancellation, path admission and bounded-search regressions. No robot IO."""
import copy
import sys
from pathlib import Path
import unittest
from types import SimpleNamespace as NS
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from mission.refinement import frame_bounds,select_full_view,distant_view_candidates
import architecture_planning_contract_test as contracts
from first_grasp_mission_test import Fixture

K=np.array([[100.,0,100],[0,100.,100],[0,0,1.]])
## @brief Supply the synthetic pose behavior used by this regression fixture; delegates to `np.array`.
# @param q Measured or candidate joint-angle vector in radians.
# @return The computed or retained `T` value.
def pose(q):
    a,b=q[0],q[3]
    ry=np.array([[np.cos(a),0,np.sin(a)],[0,1,0],[-np.sin(a),0,np.cos(a)]])
    rx=np.array([[1,0,0],[0,np.cos(b),-np.sin(b)],[0,np.sin(b),np.cos(b)]])
    T=np.eye(4);T[:3,:3]=ry@rx;return T

## @brief Compute solve using `select_full_view` and the supplied data.
# @param corners Corners supplied to `select_full_view` and `np.array` by this helper.
# @param cancel Per-request cancellation state checked by the isolated worker.
# @param kwargs Additional named values forwarded unchanged or attached to the diagnostic record.
# @return The result produced by `select_full_view` after the preceding validation/projection steps.
def solve(corners,cancel=lambda:None,**kwargs):
    return select_full_view(np.zeros(6),pose,np.array(corners),K,(200,200),
        -np.ones(6),np.ones(6),(-.5,.5),0.,.5,.35,.05,.05,cancel,**kwargs)

## @brief Check full view refinement contracts, including horizontal and vertical centering, cancel
#   propagates, unseen extent requires new frame.
class Framing(unittest.TestCase):
    ## @brief Verify that horizontal and vertical centering.
    def test_horizontal_and_vertical_centering(self):
        q,d=solve([[.5,.6,1],[.9,.6,1],[.9,1.,1],[.5,1.,1]])
        self.assertFalse(d['before']['predicted_full_view'])
        self.assertTrue(d['after']['predicted_full_view'])
        self.assertLess(d['after']['center_error_fraction'],d['before']['center_error_fraction'])
        self.assertLessEqual(abs(q[0]),.5);self.assertLessEqual(abs(q[3]),.35)
        np.testing.assert_array_equal(q[[1,2,4,5]],np.zeros(4))
    ## @brief Verify that cancel propagates.
    def test_cancel_propagates(self):
        ## @brief Supply the synthetic cancel behavior used by this regression fixture; delegates to
        #   `ValueError`.
        # @throws ValueError when `CANCELLED`.
        def cancel():raise ValueError('CANCELLED')
        with self.assertRaisesRegex(ValueError,'CANCELLED'):solve([[0,0,1],[1,0,1],[1,1,1],[0,1,1]],cancel)
    ## @brief Verify that unseen extent requires new frame.
    def test_unseen_extent_requires_new_frame(self):
        mask=np.zeros((200,200),bool);mask[90:200,70:130]=True
        v=frame_bounds(mask,[70,90,129,199],mask.shape,.05)
        self.assertFalse(v['full_view']);self.assertTrue(v['clipped'])
        mask[:]=False;mask[40:160,70:130]=True
        self.assertTrue(frame_bounds(mask,[70,40,129,159],mask.shape,.05)['full_view'])
        # Mask extends beyond a misleadingly small detection box.
        mask[199,100]=True
        self.assertFalse(frame_bounds(mask,[70,40,129,159],mask.shape,.05)['full_view'])
    ## @brief Verify that impossible field of view not reported full.
    def test_impossible_field_of_view_not_reported_full(self):
        _,d=solve([[-4,-4,1],[4,-4,1],[4,4,1],[-4,4,1]])
        self.assertFalse(d['after']['predicted_full_view'])
    ## @brief Verify that absolute pitch and translation bounds.
    def test_absolute_pitch_and_translation_bounds(self):
        q=np.zeros(6);q[3]=-.34
        ## @brief Supply the synthetic translated behavior used by this regression fixture; delegates to
        #   `pose`.
        # @param q Measured or candidate joint-angle vector in radians.
        # @return The computed or retained `T` value.
        def translated(q):
            T=pose(q);T[0,3]=q[3];return T
        result,d=select_full_view(q,translated,np.array([[.5,.6,1],[.9,.6,1],[.9,1,1],[.5,1,1]]),K,(200,200),
            -np.ones(6),np.ones(6),(-.5,.5),0.,.5,.35,.02,.05)
        self.assertLessEqual(abs(result[3]),.35)
        self.assertLessEqual(d['after']['camera_translation_m'],.02+1e-9)

    ## @brief Verify that runtime can exceed old pitch and camera displacement caps.
    def test_runtime_can_exceed_old_pitch_and_camera_displacement_caps(self):
        ## @brief Supply the synthetic translated behavior used by this regression fixture; delegates to
        #   `pose`.
        # @param q Measured or candidate joint-angle vector in radians.
        # @return The computed or retained `T` value.
        def translated(q):
            T=pose(q);T[0,3]=q[3]*.2;return T
        q,d=select_full_view(np.zeros(6),translated,np.array([[.2,1.2,1],[.6,1.2,1],[.6,1.6,1],[.2,1.6,1]]),K,(200,200),
            -np.ones(6)*2,np.ones(6)*2,(-.5,.5),0.,.5,None,None,.05)
        self.assertTrue(d['after']['predicted_full_view'])
        self.assertGreater(abs(q[3]),.35)
        self.assertGreater(d['after']['camera_translation_m'],.05)

    ## @brief Verify that farther camera uses ik and reduces projected size.
    def test_farther_camera_uses_ik_and_reduces_projected_size(self):
        ## @brief Supply the synthetic camera behavior used by this regression fixture; delegates to
        #   `np.eye`.
        # @param q Measured or candidate joint-angle vector in radians.
        # @return The computed or retained `T` value.
        def camera(q):
            T=np.eye(4);T[2,3]=q[1];return T
        calls=[]
        ## @brief Supply the synthetic ik behavior used by this regression fixture; delegates to
        #   `calls.append`.
        # @param T T object/mapping supplying `copy`.
        # @param reference Reference object/mapping supplying `copy`.
        # @return The computed or retained `q` value.
        def ik(T,reference):
            calls.append(T.copy());q=reference.copy();q[1]=T[2,3];return q
        corners=np.array([[-1.2,-1.2,1],[1.2,-1.2,1],[1.2,1.2,1],[-1.2,1.2,1]])
        choices=distant_view_candidates(np.zeros(6),camera,ik,corners,K,(200,200),-np.ones(6)*3,np.ones(6)*3,(-.5,.5),.5,.05,3.)
        self.assertTrue(choices);self.assertLessEqual(len(calls),3)
        for q,d in choices:
            self.assertTrue(d['predicted_full_view']);self.assertGreater(d['camera_distance_after_m'],d['camera_distance_before_m'])
            self.assertGreater(d['camera_translation_m'],.05)

    ## @brief Verify that farther camera rejects unreachable and outside yaw.
    def test_farther_camera_rejects_unreachable_and_outside_yaw(self):
        camera=lambda q:np.eye(4)
        corners=np.array([[-1.2,-1.2,1],[1.2,-1.2,1],[1.2,1.2,1],[-1.2,1.2,1]])
        for ik in (lambda *a:None,lambda T,q:np.ones(6)*10):
            self.assertEqual(distant_view_candidates(np.zeros(6),camera,ik,corners,K,(200,200),-np.ones(6),np.ones(6),(-.5,.5),.5,.05,3.),[])

    ## @brief Verify that farther camera cancel stops ik.
    def test_farther_camera_cancel_stops_ik(self):
        ## @brief Supply the synthetic cancel behavior used by this regression fixture; delegates to
        #   `RuntimeError`.
        # @throws RuntimeError when `CANCELLED`.
        def cancel():raise RuntimeError('CANCELLED')
        with self.assertRaisesRegex(RuntimeError,'CANCELLED'):
            distant_view_candidates(np.zeros(6),lambda q:np.eye(4),lambda *a:self.fail('IK after cancel'),
                np.array([[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]]),K,(200,200),-np.ones(6),np.ones(6),(-.5,.5),.5,.05,3.,cancel)

## @brief Check full view refinement contracts, including vertical refine requires checked path, retreat
#   tries next ik route only after geometry rejection, next scan restores pitch with checked path.
class Admission(unittest.TestCase):
    ## @brief Supply the synthetic planner behavior used by this regression fixture; delegates to
    #   `contracts.PlanningContracts().setup_planner`.
    # @return Tuple of `p`, `s`.
    def planner(self):
        p,s=contracts.PlanningContracts().setup_planner();p.compute_metrics={}
        p.cfg['refinement'].update(full_view_enabled=True,max_pitch_rad=.35,max_camera_translation_m=.05,frame_margin_fraction=.05)
        p.scan_joints=np.array(s['q7'][:6]);p.angles=[-2.5,2.5]
        p.grasp['robot']['ready_pose']={'duration':4.5}
        p.grasp['graspnet']={'min_depth':.05,'max_depth':1.}
        p.camera=NS(K=K)
        q0=np.array(s['q7'][:6])
        p.eye=NS(chain=lambda a,b,q,*args:(pose(q-q0),np.eye(4)))
        p.ik=NS(joint_limits=lambda:(-np.ones(6)*3,np.ones(6)*3))
        p.samples=lambda start,targets,*a,**k:np.vstack([start,np.r_[targets[0],start[6]]])
        depth=np.full((200,200),700,dtype=np.uint16);mask=np.zeros(depth.shape,bool);mask[150:200,150:190]=True
        det=NS(mask=mask,bbox_xyxy=[150,150,189,199])
        p.last_detection=(np.zeros((200,200,3)),depth,det,dict(odom_arm=np.eye(4),arm_camera=np.eye(4)),np.array([.5,.6,.7]))
        return p,s
    ## @brief Verify that vertical refine requires checked path.
    def test_vertical_refine_requires_checked_path(self):
        p,s=self.planner();calls=[]
        ## @brief Compute checked using `dict` and the supplied data.
        # @param points Ordered trajectory or geometry samples used by the stated checker.
        # @param a Additional positional values forwarded to the existing callable or retained by this
        #   fixture.
        # @param k Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return New dictionary with `points`, `collision_checked` fields.
        def checked(points,*a,**k):
            calls.append(points);return dict(points=points.tolist(),collision_checked=True)
        p.checked=checked
        request=dict(operation='refine',owner={},owner_session_id='arm',navigation_session_id='nav')
        t=p.execute(request,lambda *a:copy.deepcopy(s))['trajectory']
        self.assertTrue(t['collision_checked']);self.assertNotIn('preset_operation',t)
        self.assertEqual(len(calls),1);self.assertNotEqual(calls[0][0,3],calls[0][-1,3])
        ## @brief Supply the synthetic reject behavior used by this regression fixture; delegates to
        #   `ValueError`.
        # @param a Additional positional values forwarded to the existing callable or retained by this
        #   fixture.
        # @param k Additional named values forwarded unchanged or attached to the diagnostic record.
        # @throws ValueError when `COLLISION_REJECTED`.
        def reject(*a,**k):raise ValueError('COLLISION_REJECTED')
        p.checked=reject
        with self.assertRaisesRegex(ValueError,'COLLISION_REJECTED'):p.execute(request,lambda *a:copy.deepcopy(s))
        from mission.planning import CandidatePathRejected
        ## @brief Supply the synthetic geometry reject behavior used by this regression fixture; delegates
        #   to `CandidatePathRejected`.
        # @param a Additional positional values forwarded to the existing callable or retained by this
        #   fixture.
        # @param k Additional named values forwarded unchanged or attached to the diagnostic record.
        # @throws CandidatePathRejected when `COLLISION:arm`.
        def geometry_reject(*a,**k):raise CandidatePathRejected('COLLISION:arm')
        p.checked=geometry_reject
        with self.assertRaisesRegex(ValueError,'TARGET_VIEW_UNREACHABLE'):p.execute(request,lambda *a:copy.deepcopy(s))
    ## @brief Verify that retreat tries next ik route only after geometry rejection.
    def test_retreat_tries_next_ik_route_only_after_geometry_rejection(self):
        from unittest.mock import patch
        from mission.planning import CandidatePathRejected
        p,s=self.planner();calls=[]
        q=np.array(s['q7'][:6]);q[1]+=.1
        choices=[(q.copy(),{'mode':'farther_camera_ik'}),(q.copy()+.01,{'mode':'farther_camera_ik'})]
        ## @brief Compute checked using `dict` and the supplied data.
        # @param points Ordered trajectory or geometry samples used by the stated checker.
        # @param a Additional positional values forwarded to the existing callable or retained by this
        #   fixture.
        # @param k Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return New dictionary with `points`, `collision_checked` fields.
        # @throws CandidatePathRejected when `COLLISION:arm`.
        def checked(points,*a,**k):
            calls.append(points)
            if len(calls)==1:raise CandidatePathRejected('COLLISION:arm')
            return dict(points=points.tolist(),collision_checked=True)
        p.checked=checked
        request=dict(operation='refine',view_retreat=True,owner={},owner_session_id='arm',navigation_session_id='nav')
        with patch('mission.refinement.distant_view_candidates',return_value=choices):
            t=p.execute(request,lambda *a:copy.deepcopy(s))['trajectory']
        self.assertEqual(len(calls),2);self.assertTrue(t['collision_checked'])
        p.checked=lambda *a,**k:(_ for _ in ()).throw(ValueError('SCENE_SNAPSHOT_STALE:legs'))
        with patch('mission.refinement.distant_view_candidates',return_value=choices):
            with self.assertRaisesRegex(ValueError,'SCENE_SNAPSHOT_STALE:legs'):
                p.execute(request,lambda *a:copy.deepcopy(s))

    ## @brief Verify that next scan restores pitch with checked path.
    def test_next_scan_restores_pitch_with_checked_path(self):
        p,s=self.planner();s['q7'][3]-=.2
        calls=[]
        p.checked=lambda points,*a,**k:(calls.append(points) or dict(points=points.tolist(),collision_checked=True))
        request=dict(operation='scan_step',scan_index=1,owner={},owner_session_id='arm',navigation_session_id='nav')
        t=p.execute(request,lambda *a:copy.deepcopy(s))['trajectory']
        self.assertTrue(t['collision_checked']);self.assertAlmostEqual(calls[0][-1,3],p.scan_joints[3])
    ## @brief Verify that next scan restores repositioned arm joints.
    def test_next_scan_restores_repositioned_arm_joints(self):
        p,s=self.planner();s['q7'][1]+=.2;s['q7'][2]+=.2;s['q7'][4]+=.1
        p.checked=lambda points,*a,**k:dict(points=points.tolist(),collision_checked=True)
        request=dict(operation='scan_step',scan_index=1,owner={},owner_session_id='arm',navigation_session_id='nav')
        t=p.execute(request,lambda *a:copy.deepcopy(s))['trajectory']
        np.testing.assert_allclose(t['points'][-1][1:6],p.scan_joints[1:6])
        self.assertTrue(t['collision_checked'])

    ## @brief Verify that home from repositioned scan requires checked path.
    def test_home_from_repositioned_scan_requires_checked_path(self):
        p,s=self.planner();s['q7'][1]+=.2;s['q']=s['q7'][:6]
        calls=[]
        p.checked=lambda points,*a,**k:(calls.append(points) or dict(points=points.tolist(),collision_checked=True))
        import time
        stamp=time.monotonic_ns()
        s['home_owner']=dict(observed_ns=stamp,frame_received_ns=stamp,owner_session_id='arm',feedback_ready=True,target_valid=True,q=list(s['q7']),gripper_command_active=False)
        request=dict(operation='home',owner={},owner_session_id='arm',navigation_session_id='nav',home_from_scan=True,grasp_plan=dict(scan_q=s['q']))
        t=p.execute(request,lambda *a:copy.deepcopy(s))['trajectory']
        self.assertTrue(t['collision_checked']);self.assertEqual(len(calls),1)

    ## @brief Verify that clipped fresh frame never calls graspnet.
    def test_clipped_fresh_frame_never_calls_graspnet(self):
        p,s=self.planner();p.resume_camera=lambda:None;p.detect=lambda *a:p.last_detection
        p.worker=NS(infer=lambda *a,**k:self.fail('GraspNet called for clipped target'))
        request=dict(id=1,operation='grasp_plan',owner={},owner_session_id='arm',navigation_session_id='nav',session_id='mission',goal_revision=1)
        with self.assertRaisesRegex(ValueError,'TARGET_VIEW_INCOMPLETE'):p.execute(request,lambda *a:copy.deepcopy(s))
    ## @brief Verify that retreat used in initial refine is counted.
    def test_retreat_used_in_initial_refine_is_counted(self):
        f=Fixture();f.start()
        for _ in range(1000):
            if f.m.state=='VIEW_REFINEMENT' and f.m.pending and f.m.pending['kind']=='compute':break
            f.tick()
        p=f.m.pending;self.assertEqual(p['operation'],'refine')
        result=f.compute(dict(p,session_id=f.m.session,navigation_session_id=f.m.nav_session,
            owner_session_id=f.m.owner_session,goal_revision=f.m.revision,owner=copy.deepcopy(f.owner)))
        result['view_retreat_used']=True
        self.assertTrue(f.m.result(result,f.now));self.assertTrue(f.m.view_retreat_attempted)

    ## @brief Verify that incomplete view gets one retreat then home.
    def test_incomplete_view_gets_one_retreat_then_home(self):
        f=Fixture();f.start()
        for _ in range(1000):
            if f.m.state=='PLAN_GRASP':break
            f.tick()
        for _ in range(100):
            f.tick(False)
            if f.m.pending:break
        ## @brief Supply the synthetic fail behavior used by this regression fixture; delegates to `dict`.
        # @param reason Retained diagnostic/rejection reason code.
        def fail(reason):
            p=f.m.pending
            result=dict(id=p['id'],session_id=f.m.session,navigation_session_id=f.m.nav_session,
                        owner_session_id=f.m.owner_session,goal_revision=f.m.revision,observed_ns=int(f.now*1e9),ok=False,reason=reason)
            self.assertTrue(f.m.result(result,f.now))
        fail('TARGET_VIEW_INCOMPLETE')
        self.assertEqual(f.m.state,'VIEW_REFINEMENT')
        self.assertTrue(f.m.view_retreat_attempted)
        self.assertEqual(f.m.pending['operation'],'refine')
        self.assertTrue(f.m.effects[-1][1]['view_retreat'])
        fail('TARGET_VIEW_UNREACHABLE')
        self.assertEqual(f.m.state,'RETURN_HOME')
        self.assertEqual(f.m.pending['operation'],'home')
        self.assertEqual(f.m.result_after_home,'GRASP_UNREACHABLE')

if __name__=='__main__':unittest.main()
