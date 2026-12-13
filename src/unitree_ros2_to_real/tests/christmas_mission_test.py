"""Synthetic mode transitions. No ROS, cameras, serial connections or policy IO."""
import copy
import unittest
from first_grasp_mission_test import Fixture
from mission.christmas import ChristmasMission


def fixture():
    f = Fixture()
    cfg = copy.deepcopy(f.m.cfg)
    cfg['task_mode'] = 'christmas'
    cfg['christmas'] = dict(scan_joints_rad=[0, .2, .2, .1, 0, 0], face_clearance_m=.01)
    f.m = ChristmasMission(cfg, 'box-session')
    f.r3['operation_profile'] = 'christmas'
    return f


def reach_box():
    f = fixture()
    f.tick()
    assert f.m.start_box(f.now)[0]
    for _ in range(1200):
        f.tick()
        if f.m.state == 'BOX_PUSH_READY':
            return f
        assert f.m.state not in ('BLOCKED', 'CANCELLED'), f.m.reason
    raise AssertionError(f.m.status(f.now))


class ChristmasTests(unittest.TestCase):
    def test_only_the_box_profile_can_start_without_graspnet(self):
        from mission.startup import verified
        checks = dict(geometry=True, camera=True, yolo=True, graspnet=False)
        self.assertFalse(verified(checks))
        self.assertFalse(verified(dict(checks, task_mode='grasp')))
        checks['task_mode'] = 'christmas'
        self.assertTrue(verified(checks))
        for required in ('camera', 'geometry', 'yolo'):
            self.assertFalse(verified({**checks, required: False}))

    def test_camera_during_scan_and_box_approach(self):
        from mission.camera_intent import camera_requested
        status = dict(state='ARM_SCAN_POSE', pending=dict(kind='motion', operation='scan_pose'))
        self.assertTrue(camera_requested(status))
        status['task_mode'] = 'christmas'
        self.assertFalse(camera_requested(status))
        status.update(state='ARM_SEARCH', pending=dict(kind='compute', operation='box_approach'))
        self.assertTrue(camera_requested(status))
        status['pending']['kind'] = 'motion'
        self.assertFalse(camera_requested(status))
        self.assertFalse(camera_requested(dict(task_mode='christmas', state='BOX_PUSH_READY')))

    def test_waits_for_explicit_request_and_ignores_map_goal(self):
        f = fixture()
        f.tick()
        f.nav['goal'] = dict(revision=99, stamp_ns=int(f.now*1e9), state='SUCCEEDED')
        for _ in range(30):
            self.assertEqual(f.tick(), [])
        self.assertEqual(f.m.state, 'WAIT_GOAL')
        self.assertEqual(f.commands, 0)
        self.assertTrue(f.m.start_box(f.now)[0])
        self.assertFalse(f.m.start_box(f.now)[0])

    def test_only_scan_and_open_approach_no_close_or_retreat(self):
        f = reach_box()
        operations = [d['operation'] for k, d in f.effects if k == 'compute']
        self.assertEqual(operations, ['scan_pose', 'box_approach'])
        self.assertTrue(f.m.status(f.now)['manual_rl_allowed'])
        for forbidden in ('close', 'grasp_plan', 'retreat', 'scan_step'):
            with self.assertRaises(ValueError):
                f.m.request(forbidden, f.now)

    def test_manual_walk_retains_pose_without_stationary_anchor_limit(self):
        f = reach_box()
        f.r3.update(phase='RL_ACTIVE', motion_command=[.1, 0, 0])
        f.base['pose'][0] = 1.
        self.assertEqual(f.tick(), [])
        self.assertEqual(f.m.state, 'BOX_PUSH_READY')
        self.assertTrue(f.m.status(f.now)['manual_rl_allowed'])

    def test_feedback_session_pose_and_completed_plan_gate(self):
        for change in ('feedback', 'session', 'pose', 'gripper', 'plan', 'fault'):
            with self.subTest(change=change):
                f = reach_box()
                if change == 'feedback': f.owner['feedback_ready'] = False
                elif change == 'session': f.owner['owner_session_id'] = 'other-owner'
                elif change == 'pose': f.owner['q'][2] += .04
                elif change == 'gripper': f.owner['q'][6] += .04
                elif change == 'plan': f.owner['mission_id'] += 1
                else: f.r3['fault_latched'] = True
                f.tick()
                self.assertEqual(f.m.state, 'BLOCKED')
                self.assertFalse(f.m.status(f.now)['manual_rl_allowed'])

    def test_stale_health_never_allows_walking(self):
        f = reach_box()
        f.m.step(f.now+3, int((f.now+3)*1e9))
        self.assertEqual(f.m.reason, 'BOX_HOLD_INPUT_STALE')

    def test_home_refresh_does_not_reuse_the_pre_push_face(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from mission.box_planning import refresh_home_plane
        old = dict(point_map=[.5, 0, .3])
        fresh = dict(point_map=[.8, 0, .3])
        closed = []
        planner = SimpleNamespace(box_plane=old, pause_camera=lambda: closed.append(True))
        with patch('mission.box_planning.observe_plane', return_value=fresh):
            refresh_home_plane(planner, None)
        self.assertIs(planner.box_plane, fresh)
        with patch('mission.box_planning.observe_plane', side_effect=ValueError('BOX_NOT_CONFIRMED')):
            with self.assertRaisesRegex(ValueError, 'BOX_HOME_REOBSERVATION_REQUIRED'):
                refresh_home_plane(planner, None)
        self.assertEqual(len(closed), 2)
        self.assertIs(planner.box_plane, fresh)

    def test_stop_revokes_and_has_no_unchecked_home(self):
        f = reach_box()
        f.r3.update(state='CONTROLLED_STOP', phase='ARM_RETURN_HOME')
        f.tick()
        self.assertEqual(f.m.state, 'BLOCKED')
        self.assertIsNone(f.m.scan_home_plan())
        self.assertFalse(f.m.status(f.now)['manual_rl_allowed'])


if __name__ == '__main__':
    unittest.main()
