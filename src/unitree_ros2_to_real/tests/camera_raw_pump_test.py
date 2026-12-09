## @file camera_raw_pump_test.py
# @brief Bounded raw acquisition and unchanged sample age; no camera/ROS/serial.
"""Bounded raw acquisition and unchanged sample age; no camera/ROS/serial."""
import sys,time,unittest,threading
from pathlib import Path
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from mission.planning import CameraPump

## @brief Simulate separate raw camera acquisition and decoding to test acquisition-pump independence.
class Source:
    _fps=30;_FRAME_FAIL_LIMIT=3
    ## @brief Build isolated Source test state for `K`, `closed`, `raw`, `decoded`, `stamp`.
    def __init__(self):
        self.K=np.eye(3);self.closed=False;self.raw=0;self.decoded=[];self.stamp=None;self.last_frame_timing=None;self.fail=False
    ## @brief Compute acquire frames using `dict` and the supplied data.
    # @return New dictionary with `index`, `stamp` fields. None on a bare/no-result return or if execution
    #   falls through.
    def acquire_frames(self):
        time.sleep(.003)
        if self.fail:return None
        self.raw+=1
        return dict(index=self.raw,stamp=self.stamp or time.time_ns())
    ## @brief Compute frame timing using `dict` and the supplied data.
    # @param frame Camera/transport frame carrying the original acquisition metadata.
    # @return New dictionary with `color_system_ns`, `depth_system_ns`, `color_global_ns`,
    #   `depth_global_ns` fields. None on a bare/no-result return or if execution falls through.
    def frame_timing(self,frame):
        if frame is None:return None
        return dict(color_system_ns=frame['stamp'],depth_system_ns=frame['stamp'],color_global_ns=frame['stamp'],depth_global_ns=frame['stamp'])
    ## @brief Supply the synthetic decode frames behavior used by this regression fixture; delegates to
    #   `self.decoded.append`.
    # @param frame Camera/transport frame carrying the original acquisition metadata.
    # @return Tuple of `np.full((2, 2, 3), frame['index'])`, `np.full((2, 2), frame['index'])`.
    def decode_frames(self,frame):
        self.decoded.append(frame['index']);self.last_frame_timing=self.frame_timing(frame)
        return np.full((2,2,3),frame['index']),np.full((2,2),frame['index'])
    ## @brief Release the resources owned by this component and stop its background work.
    def close(self):self.closed=True

## @brief Check camera raw pump contracts, including continuous acquisition decodes only requested fresh
#   samples, original stale stamp is not renewed by continuous receipt, raw dropout invalidates health and
#   wakes consumer.
class RawPumpTests(unittest.TestCase):
    ## @brief Verify that continuous acquisition decodes only requested fresh samples.
    def test_continuous_acquisition_decodes_only_requested_fresh_samples(self):
        source=Source();pump=CameraPump(source,2.,'latest_raw',1.)
        try:
            time.sleep(.025);self.assertGreater(source.raw,3);self.assertEqual(source.decoded,[])
            self.assertFalse(pump.fresh(.6)) # Stream alone is not a successful image probe.
            a,b=pump.get_frame();first=source.decoded[-1];self.assertTrue(pump.fresh(.6))
            time.sleep(.025);self.assertEqual(source.decoded,[first]);self.assertGreater(source.raw,first+2)
            c,d=pump.get_frame();self.assertGreater(source.decoded[-1],first)
            np.testing.assert_array_equal(a[:,:,0],b);np.testing.assert_array_equal(c[:,:,0],d)
            self.assertEqual(pump.stats()['processed_frames'],2)
        finally:pump.close()
        self.assertTrue(source.closed);self.assertFalse(pump.thread.is_alive());self.assertIsNone(pump.latest)
    ## @brief Verify that original stale stamp is not renewed by continuous receipt.
    def test_original_stale_stamp_is_not_renewed_by_continuous_receipt(self):
        source=Source();source.stamp=time.time_ns()-2_000_000_000;pump=CameraPump(source,2.,'latest_raw',1.)
        try:
            pump.get_frame();self.assertEqual(pump.last_frame_timing['color_system_ns'],source.stamp)
            self.assertFalse(pump.fresh(.6))
            diagnostics=pump.acquisition_snapshot()
            self.assertEqual(diagnostics['last_raw_timing']['color_global_ns'],source.stamp)
            self.assertEqual(diagnostics['consecutive_failures'],0)
            self.assertGreater(diagnostics['raw_frames'],0)
        finally:pump.close()
    ## @brief Verify that raw dropout invalidates health and wakes consumer.
    def test_raw_dropout_invalidates_health_and_wakes_consumer(self):
        source=Source();pump=CameraPump(source,2.,'latest_raw',1.)
        try:
            pump.get_frame();source.fail=True
            deadline=time.monotonic()+1
            while not pump.error and time.monotonic()<deadline:time.sleep(.005)
            self.assertFalse(pump.fresh(.6))
            with self.assertRaisesRegex(ValueError,'RGBD_ACQUISITION_FAILED'):pump.get_frame()
            diagnostics=pump.acquisition_snapshot()
            self.assertEqual(diagnostics['consecutive_failures'],source._FRAME_FAIL_LIMIT)
            self.assertEqual(diagnostics['acquire_failures'],source._FRAME_FAIL_LIMIT)
            self.assertEqual(diagnostics['last_acquire_error'],'RGBD_RAW_TIMING_INVALID')
            self.assertIsNone(diagnostics['last_raw_timing'])
            self.assertGreater(diagnostics['acquire_completed_ns'],diagnostics['acquire_started_ns'])
        finally:pump.close()
    ## @brief Verify that close interrupts waiting consumer.
    def test_close_interrupts_waiting_consumer(self):
        source=Source();pump=CameraPump(source,2.,'latest_raw',1.);pump.close()
        with self.assertRaisesRegex(ValueError,'RGBD_CLOSED'):pump.get_frame()
    ## @brief Verify that unsupported camera is not silently switched.
    def test_unsupported_camera_is_not_silently_switched(self):
        with self.assertRaisesRegex(ValueError,'RAW_INTERFACE'):CameraPump(object(),2.,'latest_raw',1.)

if __name__=='__main__':unittest.main()
