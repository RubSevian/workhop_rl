## @file camera_process_test.py
# @brief Only synthetic camera children; never imports a hardware driver or ROS node.
"""Only synthetic camera children; never imports a hardware driver or ROS node."""
import ctypes
import os
import sys
import threading
import time
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
sys.path.insert(0,str(Path(__file__).resolve().parent))
from mission.camera_process import CameraProcess
from mission.camera_lifecycle import CameraLifecycle
from mission.compute_scheduling import inference_thread_nice,inference_thread_status

## @brief Simulate RGB-D acquisition, decoding, timestamps and lifecycle without opening a camera.
class FakeCamera:
    _fps=30;_FRAME_FAIL_LIMIT=3
    ## @brief Build isolated Fake Camera test state for `cfg`, `K`, `last_frame_timing`.
    # @param cfg Synthetic configuration mapping selecting the fixture scenario.
    def __init__(self,cfg):self.cfg=cfg;self.K=np.eye(3);self.last_frame_timing=None
    ## @brief Supply the synthetic open behavior used by this regression fixture; delegates to
    #   `ctypes.PyDLL(None).usleep`.
    # @throws RuntimeError when `synthetic open failure`.
    def open(self):
        # PyDLL deliberately holds the child GIL like a blocking native SDK.
        ctypes.PyDLL(None).usleep(int(self.cfg.get('open_s',0)*1e6))
        if self.cfg.get('fail'):raise RuntimeError('synthetic open failure')
    ## @brief Simulate a delayed 2x2 RGB-D acquisition and retain equal source timestamps for camera IPC
    #   checks.
    # @return Pair of 2x2 RGB uint8 and depth float32 arrays filled with ones.
    def get_frame(self):
        time.sleep(.01)
        stamp=self.cfg.get('stamp',time.time_ns())
        self.last_frame_timing=dict(color_system_ns=stamp,depth_system_ns=stamp,color_global_ns=stamp,depth_global_ns=stamp)
        return np.ones((2,2,3),dtype=np.uint8),np.ones((2,2),dtype=np.float32)
    ## @brief Compute acquire frames using `self.cfg.get` and the supplied data.
    # @return The result produced by `self.cfg.get` after the preceding validation/projection steps.
    def acquire_frames(self):
        time.sleep(.01);return self.cfg.get('stamp',time.time_ns())
    ## @brief Compute frame timing using `dict` and the supplied data.
    # @param stamp Original source timestamp retained by the surrounding adapter.
    # @return New dictionary with `color_system_ns`, `depth_system_ns`, `color_global_ns`,
    #   `depth_global_ns` fields.
    def frame_timing(self,stamp):return dict(color_system_ns=stamp,depth_system_ns=stamp,color_global_ns=stamp,depth_global_ns=stamp)
    ## @brief Supply the synthetic decode frames behavior used by this regression fixture; delegates to
    #   `self.frame_timing`.
    # @param stamp Original source timestamp retained by the surrounding adapter.
    # @return Tuple of `np.ones((2, 2, 3), dtype=np.uint8)`, `np.ones((2, 2), dtype=np.float32)`.
    def decode_frames(self,stamp):
        self.last_frame_timing=self.frame_timing(stamp)
        return np.ones((2,2,3),dtype=np.uint8),np.ones((2,2),dtype=np.float32)
    ## @brief Release the resources owned by this component and stop its background work.
    def close(self):ctypes.PyDLL(None).usleep(int(self.cfg.get('close_s',0)*1e6))

## @brief Construct the synthetic camera selected by the isolated-worker test factory.
# @param cfg Synthetic configuration mapping selecting the fixture scenario.
# @return Synthetic FakeCamera instance configured for the requested test branch.
def make_fake(cfg):return FakeCamera(cfg)

## @brief Check camera process contracts, including camera keeps original priority after planner is lowered
#   and reopens, lifecycle recovers after failed open and rejects work after close, diagnostics distinguish
#   freshness and process faults.
class Tests(unittest.TestCase):
    ## @brief Verify that camera keeps original priority after planner is lowered and reopens.
    # @throws errors[0] when the explicit error branch is reached.
    def test_camera_keeps_original_priority_after_planner_is_lowered_and_reopens(self):
        lifecycle=CameraLifecycle()
        baseline=inference_thread_status()
        errors=[];samples=[]
        ## @brief Supply the synthetic planner behavior used by this regression fixture; delegates to
        #   `inference_thread_nice`.
        def planner():
            try:
                inference_thread_nice(min(19,baseline['nice']+5))
                planning=inference_thread_status()
                for _ in range(2):
                    camera=lifecycle.call(lambda:CameraProcess({},10.,.3,'latest_raw',
                        'camera_process_test:make_fake',frame_wait_timeout_s=1.,ipc_poll_s=.02))
                    try:
                        camera.get_frame()
                        deadline=time.monotonic()+2
                        while not camera.diagnostics(2.)['acquisition'].get('scheduling') and time.monotonic()<deadline:
                            time.sleep(.01)
                        samples.append((planning,camera.diagnostics(2.)))
                    finally:lifecycle.call(camera.close)
                    self.assertFalse(camera.process.is_alive())
                    self.assertFalse(camera.receiver.is_alive())
            except BaseException as error:errors.append(error)
        thread=threading.Thread(target=planner)
        try:
            thread.start();thread.join(30)
            self.assertFalse(thread.is_alive())
            if errors:raise errors[0]
            self.assertEqual(len(samples),2)
            for planning,camera in samples:
                self.assertEqual(planning['nice'],min(19,baseline['nice']+5))
                for actual in (lifecycle.scheduling,camera['scheduling']['process'],
                               camera['scheduling']['receiver'],camera['acquisition']['scheduling']):
                    self.assertEqual(actual['nice'],baseline['nice'])
                    self.assertEqual(actual['scheduler'],baseline['scheduler'])
                    self.assertEqual(actual['cpu_affinity'],baseline['cpu_affinity'])
            self.assertEqual(os.getpriority(os.PRIO_PROCESS,baseline['tid']),baseline['nice'])
        finally:lifecycle.close()

    ## @brief Verify that lifecycle recovers after failed open and rejects work after close.
    def test_lifecycle_recovers_after_failed_open_and_rejects_work_after_close(self):
        lifecycle=CameraLifecycle()
        try:
            with self.assertRaisesRegex(ValueError,'synthetic open failure'):
                lifecycle.call(lambda:self.camera({'fail':True}))
            camera=lifecycle.call(lambda:self.camera({}))
            lifecycle.call(camera.close)
            self.assertFalse(camera.process.is_alive())
        finally:lifecycle.close()
        lifecycle.close()
        with self.assertRaises(RuntimeError):lifecycle.call(lambda:None)

    ## @brief Verify that diagnostics distinguish freshness and process faults.
    def test_diagnostics_distinguish_freshness_and_process_faults(self):
        from types import SimpleNamespace as NS
        c=CameraProcess.__new__(CameraProcess);c.condition=threading.Condition()
        c.closed=False;c.error='';c.process=NS(is_alive=lambda:True)
        stamp=time.time_ns();c.health=({'color_system_ns':stamp,'depth_system_ns':stamp,'color_global_ns':stamp,'depth_global_ns':stamp},True,'')
        self.assertTrue(c.diagnostics(.6)['ready'])
        c.health=({'color_system_ns':stamp-1_000_000_000,'depth_system_ns':stamp,'color_global_ns':stamp-1_000_000_000,'depth_global_ns':stamp},True,'')
        d=c.diagnostics(.6);self.assertEqual(d['reason'],'CAMERA_FRAME_STALE')
        self.assertGreater(d['color_age_s'],.6);self.assertLess(d['depth_age_s'],.6)
        c.health=({'color_system_ns':time.time_ns()+10_000_000_000,'depth_system_ns':stamp,'color_global_ns':time.time_ns()+10_000_000_000,'depth_global_ns':stamp},True,'')
        self.assertEqual(c.diagnostics(.6)['reason'],'CAMERA_TIMESTAMP_FUTURE')
        stamp=time.time_ns()-1_500_000_000
        c.health=({'color_system_ns':stamp,'depth_system_ns':stamp,'color_global_ns':stamp,'depth_global_ns':stamp},True,'')
        self.assertTrue(c.diagnostics(2.)['ready'])
        self.assertEqual(c.diagnostics(2.)['source_timestamps']['color_system_ns'],stamp)
        stamp=time.time_ns()-2_100_000_000
        c.health=({'color_system_ns':stamp,'depth_system_ns':stamp,'color_global_ns':stamp,'depth_global_ns':stamp},True,'')
        self.assertEqual(c.diagnostics(2.)['reason'],'CAMERA_FRAME_STALE')
        c.health=(None,False,'');self.assertEqual(c.diagnostics(.6)['reason'],'CAMERA_DECODE_INVALID')
        c.health=(None,True,'SDK error');self.assertEqual(c.diagnostics(.6)['reason'],'CAMERA_ACQUISITION_ERROR')
        c.health=None;self.assertEqual(c.diagnostics(.6)['reason'],'CAMERA_HEALTH_MISSING')
        c.process=NS(is_alive=lambda:False);self.assertEqual(c.diagnostics(.6)['reason'],'CAMERA_PROCESS_EXITED')

    ## @brief Compute camera using `CameraProcess` and the supplied data.
    # @param cfg Synthetic configuration mapping selecting the fixture scenario.
    # @param timeout Optional bounded lookup timeout; no source timestamps are renewed.
    # @return The result produced by `CameraProcess` after the preceding validation/projection steps.
    def camera(self,cfg,timeout=10.):
        return CameraProcess(cfg,timeout,.3,'continuous','camera_process_test:make_fake',frame_wait_timeout_s=1.,ipc_poll_s=.02)
    ## @brief Verify that blocking open does not block parent heartbeat.
    def test_blocking_open_does_not_block_parent_heartbeat(self):
        ticks=[];stop=threading.Event()
        ## @brief Publish the retained evaluator readiness/diagnostic heartbeat.
        def heartbeat():
            while not stop.wait(.01):ticks.append(time.monotonic())
        t=threading.Thread(target=heartbeat);t.start()
        try:
            camera=self.camera({'open_s':1.})
            try:
                color,depth=camera.get_frame()
                self.assertEqual(color.shape,(2,2,3));self.assertEqual(depth.shape,(2,2))
                deadline=time.monotonic()+1
                while not camera.fresh(.5) and time.monotonic()<deadline:time.sleep(.01)
                self.assertTrue(camera.fresh(.5))
                self.assertLess(time.time_ns()-camera.last_frame_timing['color_system_ns'],500_000_000)
            finally:camera.close()
            self.assertFalse(camera.process.is_alive());self.assertFalse(camera.receiver.is_alive())
        finally:stop.set();t.join()
        self.assertGreater(len(ticks),20)
        self.assertLess(max(b-a for a,b in zip(ticks,ticks[1:])),.5)
    ## @brief Verify that original stale exposure is not refreshed by ipc.
    def test_original_stale_exposure_is_not_refreshed_by_ipc(self):
        stamp=time.time_ns()-10_000_000_000
        camera=self.camera({'stamp':stamp})
        try:
            camera.get_frame();time.sleep(.05)
            self.assertEqual(camera.last_frame_timing['color_system_ns'],stamp)
            self.assertFalse(camera.fresh(.5))
        finally:camera.close()
    ## @brief Verify that open failure and timeout.
    def test_open_failure_and_timeout(self):
        with self.assertRaisesRegex(ValueError,'synthetic open failure'):self.camera({'fail':True})
        with self.assertRaisesRegex(ValueError,'CAMERA_OPEN_TIMEOUT'):self.camera({'open_s':10},.4)
    ## @brief Verify that hung close reaps only child.
    def test_hung_close_reaps_only_child(self):
        camera=self.camera({'close_s':10})
        camera.close();camera.close()
        self.assertFalse(camera.process.is_alive());self.assertFalse(camera.receiver.is_alive())
        self.assertFalse(camera.fresh(.5))
    ## @brief Verify that latest raw mode preserves frame and freshness.
    def test_latest_raw_mode_preserves_frame_and_freshness(self):
        camera=CameraProcess({},10.,.3,'latest_raw','camera_process_test:make_fake',frame_wait_timeout_s=1.,ipc_poll_s=.02)
        try:
            camera.get_frame();first=camera.last_frame_timing['color_system_ns']
            time.sleep(.04);camera.get_frame()
            self.assertGreater(camera.last_frame_timing['color_system_ns'],first)
            time.sleep(.04);self.assertTrue(camera.fresh(.5))
            diagnostics=camera.diagnostics(.5)
            self.assertGreater(diagnostics['acquisition']['max_frame_wait_s'],0.)
            self.assertGreater(diagnostics['acquisition']['max_frame_send_s'],0.)
            self.assertGreaterEqual(diagnostics['ipc_timing']['acquisition_transport_s'],0.)
            self.assertGreater(diagnostics['ipc_timing']['max_health_receive_gap_s'],0.)

        finally:camera.close()

    ## @brief Verify that child exit invalidates health.
    def test_child_exit_invalidates_health(self):
        camera=self.camera({})
        try:
            camera.get_frame();camera.process.terminate();camera.process.join(1)
            self.assertFalse(camera.fresh(.5))
        finally:camera.close()

if __name__=='__main__':unittest.main()
