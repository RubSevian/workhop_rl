## @file compute_cancel_test.py
# @brief Cancellation identity, late-result suppression and recovery; no ROS or motors.
"""Cancellation identity, late-result suppression and recovery; no ROS or motors."""
import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from mission.compute_cancel import ComputeCancellation
from mission.collision import Collision,CollisionCancelled,CollisionComputeTimeout
from unittest.mock import patch

## @brief Check compute cancel contracts, including controller deadline stops collision work at boundary,
#   stale and foreign status do not cancel, cancel blocks collision and queued result then new request
#   recovers.
class CancellationTests(unittest.TestCase):
    ## @brief Verify that controller deadline stops collision work at boundary.
    def test_controller_deadline_stops_collision_work_at_boundary(self):
        c=Collision.__new__(Collision)
        c.cancel_check=None
        c._check_deadline_ns=None
        c.work_deadline_ns=100
        with patch('mission.collision.time.monotonic_ns',return_value=99):c.check_deadline()
        with patch('mission.collision.time.monotonic_ns',return_value=100):
            with self.assertRaises(CollisionComputeTimeout):c.check_deadline()
    ## @brief Construct a fresh isolated fixture for each regression case.
    def setUp(self):
        self.g=ComputeCancellation()
        self.r=dict(id=3,session_id='a',observed_ns=100,operation='grasp_plan')
        self.g.begin(self.r)
    ## @brief Verify that stale and foreign status do not cancel.
    def test_stale_and_foreign_status_do_not_cancel(self):
        for status in (dict(session_id='b',observed_ns=101,state='BLOCKED'),
                       dict(session_id='a',observed_ns=99,state='BLOCKED')):
            self.assertFalse(self.g.observe(status));self.g.check()
        self.assertTrue(self.g.allows(self.r))
    ## @brief Verify that cancel blocks collision and queued result then new request recovers.
    def test_cancel_blocks_collision_and_queued_result_then_new_request_recovers(self):
        for state in ('BLOCKED','CANCELLED'):
            self.g.begin(self.r)
            self.assertTrue(self.g.observe(dict(session_id='a',observed_ns=101,state=state)))
            c=Collision.__new__(Collision);c.cancel_check=self.g.check
            with self.assertRaises(CollisionCancelled):c.check_deadline()
            self.assertFalse(self.g.allows(self.r))
            self.g.observe(dict(session_id='a',observed_ns=102,state='PLAN_GRASP'))
            self.assertFalse(self.g.allows(self.r))
            new=self.r|dict(id=4,observed_ns=103)
            self.g.begin(new);self.g.check()
            self.assertTrue(self.g.allows(new));self.assertFalse(self.g.allows(self.r))
    ## @brief Verify that terminal mission does not cancel controlled stop home.
    def test_terminal_mission_does_not_cancel_controlled_stop_home(self):
        self.g.begin(self.r|dict(operation='home'))
        self.assertFalse(self.g.observe(dict(session_id='a',observed_ns=101,state='CANCELLED')))
        self.g.check()

if __name__=='__main__':unittest.main()
