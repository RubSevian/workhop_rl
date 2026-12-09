#!/usr/bin/env python3
## @file scene_wait_test.py
# @brief Deterministic delayed-observation tests; no camera or robot.
"""Deterministic delayed-observation tests; no camera or robot."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from mission.scene_wait import camera_context, select_camera_frame


## @brief Check scene wait contracts, including wait for real delayed pair keeps exposure, timeout cannot
#   refresh exposure, epoch fault is immediate.
class Tests(unittest.TestCase):
    ## @brief Construct a fresh isolated fixture for each regression case.
    def setUp(self):
        self.now=1_000_000_000
        self.capture=self.now
    ## @brief Supply the synthetic sleep behavior used by this regression fixture; delegates to `round`.
    # @param seconds Seconds supplied to `round` by this helper.
    def sleep(self, seconds):
        self.now+=round(seconds*1e9)
    ## @brief Compute run context using `camera_context` and the supplied data.
    # @param read Callable reading current measured context without changing the fixed exposure time.
    # @return The result produced by `camera_context` after the preceding validation/projection steps.
    def run_context(self, read):
        with patch('mission.scene_wait.time.monotonic_ns',side_effect=lambda:self.now),patch('mission.scene_wait.time.sleep',side_effect=self.sleep):
            return camera_context(read,self.capture,.6,.02)
    ## @brief Verify that wait for real delayed pair keeps exposure.
    def test_wait_for_real_delayed_pair_keeps_exposure(self):
        ## @brief Read the requested source through the configured adapter without inventing a new
        #   measurement timestamp.
        # @return New dictionary with `capture_ns` fields.
        # @throws ValueError when `SCENE_SNAPSHOT_SKEW`.
        def read():
            if self.now<self.capture+200_000_000:raise ValueError('SCENE_SNAPSHOT_SKEW')
            return dict(capture_ns=self.capture)
        result=self.run_context(read)
        self.assertEqual(result['capture_ns'],1_000_000_000)
        self.assertEqual(self.now,1_200_000_000)
    ## @brief Verify that timeout cannot refresh exposure.
    def test_timeout_cannot_refresh_exposure(self):
        ## @brief Read the requested source through the configured adapter without inventing a new
        #   measurement timestamp.
        # @throws ValueError when `SCENE_SNAPSHOT_STALE:body`.
        def read():raise ValueError('SCENE_SNAPSHOT_STALE:body')
        with self.assertRaisesRegex(ValueError,'RGBD_STALE'):self.run_context(read)
        self.assertEqual(self.now,self.capture+600_000_000)
    ## @brief Verify that epoch fault is immediate.
    def test_epoch_fault_is_immediate(self):
        ## @brief Read the requested source through the configured adapter without inventing a new
        #   measurement timestamp.
        # @throws ValueError when `ODOMETRY_TIME_RESET`.
        def read():raise ValueError('ODOMETRY_TIME_RESET')
        with self.assertRaisesRegex(ValueError,'ODOMETRY_TIME_RESET'):self.run_context(read)
        self.assertEqual(self.now,self.capture)
    ## @brief Verify that success after deadline is rejected.
    def test_success_after_deadline_is_rejected(self):
        ## @brief Read the requested source through the configured adapter without inventing a new
        #   measurement timestamp.
        # @return The result produced by `object` after the preceding validation/projection steps.
        def read():
            self.now+=601_000_000
            return object()
        with self.assertRaisesRegex(ValueError,'RGBD_STALE'):self.run_context(read)

    ## @brief Compute run burst using `select_camera_frame` and the supplied data.
    # @param frames Bounded camera candidates or coordinate-frame adapter used by this operation.
    # @param admit Callable validating one camera or path candidate.
    # @param deadline Deadline supplied to `select_camera_frame` by this helper.
    # @return The result produced by `select_camera_frame` after the preceding validation/projection steps.
    def run_burst(self, frames, admit, deadline=lambda:None):
        with patch('mission.scene_wait.time.monotonic_ns',side_effect=lambda:self.now),patch('mission.scene_wait.time.sleep',side_effect=self.sleep):
            return select_camera_frame(frames,admit,deadline,.6,.02)
    ## @brief Verify that burst selects newest matching real exposure.
    def test_burst_selects_newest_matching_real_exposure(self):
        calls=[]
        ## @brief Supply the synthetic admit behavior used by this regression fixture; delegates to
        #   `calls.append`.
        # @param frame Camera/transport frame carrying the original acquisition metadata.
        # @return The computed or retained `frame` value.
        # @throws ValueError when `SCENE_SNAPSHOT_SKEW`.
        def admit(frame):
            calls.append(frame)
            if frame=='newest':raise ValueError('SCENE_SNAPSHOT_SKEW')
            return frame
        frames=[(800_000_000,'oldest'),(850_000_000,'matching'),(900_000_000,'newest')]
        self.assertEqual(self.run_burst(frames,admit),'matching')
        self.assertEqual(calls,['newest','matching'])
        self.assertEqual(self.now,1_000_000_000)
    ## @brief Verify that burst waits for delayed history but keeps stamps.
    def test_burst_waits_for_delayed_history_but_keeps_stamps(self):
        ## @brief Supply the synthetic admit behavior used by this regression fixture; delegates to
        #   `ValueError`.
        # @param frame Camera/transport frame carrying the original acquisition metadata.
        # @return The computed or retained `frame` value.
        # @throws ValueError when `BODY_SNAPSHOT_MISSING`.
        def admit(frame):
            if self.now<1_100_000_000:raise ValueError('BODY_SNAPSHOT_MISSING')
            return frame
        frame={'exposure':900_000_000}
        result=self.run_burst([(900_000_000,frame)],admit)
        self.assertIs(result,frame);self.assertEqual(result['exposure'],900_000_000)
    ## @brief Verify that burst each candidate has own expiry.
    def test_burst_each_candidate_has_own_expiry(self):
        seen=[]
        ## @brief Supply the synthetic admit behavior used by this regression fixture; delegates to
        #   `seen.append`.
        # @param frame Camera/transport frame carrying the original acquisition metadata.
        # @return The computed or retained `frame` value.
        def admit(frame):seen.append(frame);return frame
        self.assertEqual(self.run_burst([(300_000_000,'expired'),(900_000_000,'valid')],admit),'valid')
        self.assertEqual(seen,['valid'])
        ## @brief Advance the synthetic monotonic clock by 601 milliseconds before returning the unchanged
        #   camera frame.
        # @param frame Camera/transport frame carrying the original acquisition metadata.
        # @return The original frame, now older on the synthetic monotonic clock.
        def late(frame):self.now+=601_000_000;return frame
        with self.assertRaisesRegex(ValueError,'RGBD_STALE'):self.run_burst([(self.now,'late')],late)
    ## @brief Verify that older expiry does not discard still valid newer candidate.
    def test_older_expiry_does_not_discard_still_valid_newer_candidate(self):
        ## @brief Supply the synthetic admit behavior used by this regression fixture; delegates to
        #   `ValueError`.
        # @param frame Camera/transport frame carrying the original acquisition metadata.
        # @return The computed or retained `frame` value.
        # @throws ValueError when `SCENE_SNAPSHOT_SKEW`.
        # @throws ValueError when `RGBD_STALE_OR_REPEATED`.
        def admit(frame):
            if frame=='new':
                if self.now<1_050_000_000:raise ValueError('SCENE_SNAPSHOT_SKEW')
                return frame
            self.now+=100_000_000
            raise ValueError('RGBD_STALE_OR_REPEATED')
        self.assertEqual(self.run_burst([(450_000_000,'old'),(900_000_000,'new')],admit),'new')

    ## @brief Verify that burst does not hide epoch or operation deadline.
    def test_burst_does_not_hide_epoch_or_operation_deadline(self):
        ## @brief Supply the synthetic fail behavior used by this regression fixture; delegates to
        #   `ValueError`.
        # @param frame Camera/transport frame carrying the original acquisition metadata.
        # @throws ValueError when `ODOMETRY_TIME_RESET`.
        def fail(frame):raise ValueError('ODOMETRY_TIME_RESET')
        with self.assertRaisesRegex(ValueError,'ODOMETRY_TIME_RESET'):self.run_burst([(self.now,'frame')],fail)
        ## @brief Supply the synthetic expired behavior used by this regression fixture; delegates to
        #   `RuntimeError`.
        # @throws RuntimeError when `operation deadline`.
        def expired():raise RuntimeError('operation deadline')
        with self.assertRaisesRegex(RuntimeError,'operation deadline'):self.run_burst([(self.now,'frame')],lambda f:f,expired)


if __name__=='__main__':unittest.main()
