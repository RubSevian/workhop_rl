## @file camera_timing_test.py
# @brief Capture time is never synthesized from SDK receipt time.
"""Capture time is never synthesized from SDK receipt time."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
import pytest
from mission.camera_timing import capture_times
from types import SimpleNamespace as NS
from unittest.mock import patch


## @brief Verify that receipt or missing global time is not capture.
# @param timing Local wall/thread-CPU measurements and original health publication stamps.
@pytest.mark.parametrize('timing',[None,{},dict(color_system_ns=1,depth_system_ns=1),
    dict(color_global_ns=0,depth_global_ns=10),dict(color_global_ns=True,depth_global_ns=10)])
def test_receipt_or_missing_global_time_is_not_capture(timing):
    with pytest.raises(ValueError,match='CAMERA_CAPTURE_TIMESTAMP_UNAVAILABLE'):capture_times(timing)


## @brief Verify that capture is distinct from later receipt.
def test_capture_is_distinct_from_later_receipt():
    timing=dict(color_system_ns=1_200_000_000,depth_system_ns=1_210_000_000,
        color_global_ns=1_000_000_000,depth_global_ns=1_001_000_000)
    assert capture_times(timing)==(1_000_000_000,1_001_000_000)


## @brief Supply the synthetic planner behavior used by this regression fixture; delegates to
#   `Planning.__new__`.
# @return The computed or retained `p` value.
def planner():
    from mission.planning import Planning
    p=Planning.__new__(Planning)
    p.cfg=dict(frames=dict(max_state_skew_s=.15),
        execution=dict(camera_max_age_s=.5,camera_admission_attempts=3,camera_admission_candidates=1))
    p.grasp=dict(camera=dict(fps=30));p.compute_metrics={};p.last_frame_mono_ns=0
    p.camera=NS(get_frame=lambda:('color','depth'),last_frame_timing=dict(
        color_global_ns=9_800_000_000,depth_global_ns=9_800_000_000,
        color_system_ns=10_000_000_000,depth_system_ns=10_000_000_000,
        color_device_us=1_000_000,depth_device_us=1_000_000))
    p.collision=NS(check_deadline=lambda:None)
    return p


## @brief Verify that actual capture path maps capture not later receipt and records latency.
def test_actual_capture_path_maps_capture_not_later_receipt_and_records_latency():
    p=planner()
    with patch('mission.planning.time.monotonic_ns',side_effect=[5_000_000_000,5_000_000_000]),\
            patch('mission.planning.time.time_ns',return_value=10_000_000_000):
        frame=p._capture_frame()
    assert frame[2:4]==(4_800_000_000,9_800_000_000)
    assert p.compute_metrics['camera_timing']['capture_to_sdk_receive_s']==pytest.approx(.2)
    assert p.compute_metrics['camera_timing']['capture_to_application_s']==pytest.approx(.2)
    p.camera.last_frame_timing.pop('depth_global_ns')
    with pytest.raises(ValueError,match='CAMERA_CAPTURE_TIMESTAMP_UNAVAILABLE'):p._capture_frame()


## @brief Verify that stale capture with fresh receipt is rejected.
def test_stale_capture_with_fresh_receipt_is_rejected():
    p=planner();p.camera.last_frame_timing.update(color_global_ns=9_400_000_000,depth_global_ns=9_400_000_000)
    with patch('mission.planning.time.monotonic_ns',return_value=5_000_000_000),\
            patch('mission.planning.time.time_ns',return_value=10_000_000_000):
        with pytest.raises(ValueError,match='RGBD_STALE_OR_REPEATED'):p._capture_frame()


## @brief Verify that host clock sample uncertainty is retried but bounded.
def test_host_clock_sample_uncertainty_is_retried_but_bounded():
    p=planner()
    with patch('mission.planning.time.monotonic_ns',side_effect=[5_000_000_000,5_150_000_001]),\
            patch('mission.planning.time.time_ns',return_value=10_000_000_000):
        with pytest.raises(ValueError,match='RGBD_CLOCK_SAMPLE_UNCERTAIN'):p._capture_frame()
    p._frame_once=lambda _:(_ for _ in ()).throw(ValueError('RGBD_CLOCK_SAMPLE_UNCERTAIN'))
    with pytest.raises(ValueError,match='RGBD_CLOCK_SAMPLE_UNCERTAIN'):p.frame(None)
    assert p.compute_metrics['camera_admission_discarded']==3


## @brief Verify that each rgbd stream must be fresh and not in the future.
# @param color RGB image, or rendering colour when used by a plotting helper.
# @param depth Measured depth image retained with its capture timing.
@pytest.mark.parametrize('color,depth',[(9_500_000_000,9_490_000_000),(9_999_000_000,10_001_000_000)])
def test_each_rgbd_stream_must_be_fresh_and_not_in_the_future(color,depth):
    p=planner();p.camera.last_frame_timing.update(color_global_ns=color,depth_global_ns=depth)
    with patch('mission.planning.time.monotonic_ns',return_value=5_000_000_000),\
            patch('mission.planning.time.time_ns',return_value=10_000_000_000):
        with pytest.raises(ValueError,match='RGBD_STALE_OR_REPEATED'):p._capture_frame()
