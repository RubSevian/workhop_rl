## @file perception_cache_test.py
# @brief Freshness and ownership failures survive telemetry-work caching.
"""Freshness and ownership failures survive telemetry-work caching."""
import copy
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
import pytest
from mission.publisher_cache import PublisherCache
from mission.scene import SceneBuffer,BodyPose,validate_scene_data
from mission.compute_admission import request_max_age


## @brief Verify that publisher cache blocks missing duplicates expiry and slow refresh.
def test_publisher_cache_blocks_missing_duplicates_expiry_and_slow_refresh():
    cache=PublisherCache(('arm','legs'),.5)
    now=1_000_000_000
    assert cache.reason(now)=='PUBLISHER_CHECK_MISSING'
    counts=dict(arm=1,legs=1)
    cache.refresh(counts.get,lambda:now)
    assert cache.unique('arm',now) and not cache.reason(now)
    counts['arm']=2
    cache.refresh(counts.get,lambda:now)
    assert cache.reason(now)=='PUBLISHER_NOT_UNIQUE:arm:2'
    assert not cache.unique('arm',now)
    assert cache.reason(now+500_000_001)=='PUBLISHER_CHECK_STALE'
    counts['arm']=1
    cache.refresh(counts.get,lambda:now)
    assert not cache.reason(now)
    times=iter((now,now+600_000_000))
    cache.refresh(counts.get,lambda:next(times))
    assert cache.reason(now+600_000_000)=='PUBLISHER_CHECK_STALE'
    cache.refresh(lambda _:(_ for _ in ()).throw(RuntimeError()),lambda:now)
    assert cache.reason(now).startswith('PUBLISHER_NOT_UNIQUE:')


CFG=dict(limits=dict(sensor_age_s=2.,arm_age_s=.5,legs_age_s=.5),
         frames=dict(max_state_skew_s=.05),execution=dict(camera_max_age_s=2.))


## @brief Supply the synthetic scene behavior used by this regression fixture; delegates to `SceneBuffer`.
# @return Tuple of `s`, `now`.
def scene():
    s=SceneBuffer(copy.deepcopy(CFG));now=10_000_000_000
    s.arm([0.]*7,now,'owner');s.leg([0.]*12,now)
    s.bodies.append(BodyPose(now,now,'nav','tf',np.eye(4).tolist(),np.eye(4).tolist()))
    return s,now


## @brief Verify that cached readiness preserves measurements and execution resamples.
def test_cached_readiness_preserves_measurements_and_execution_resamples():
    s,now=scene();initial=s.readiness(now)
    for i in range(1,10):
        t=now+i*10_000_000
        s.arm([.1]*7,t,'owner');s.leg([.2]*12,t)
        cached=s.readiness(t)
        assert cached.body is initial.body and cached.feedback_ns==initial.feedback_ns
        assert cached.live_feedback_ns==t
        validate_scene_data(cached.data(),s.cfg,t,'nav','owner')
    assert s.readiness_stats==dict(rebuilds=1,reused=9)
    t=now+100_000_000
    s.bodies.append(BodyPose(t,t,'nav','tf',np.eye(4).tolist(),np.eye(4).tolist()))
    live=s.snapshot(t)
    assert live.q7==tuple([.1]*7) and live.feedback_ns>initial.feedback_ns
    s.readiness(t)
    assert s.readiness_stats['rebuilds']==2


## @brief Verify that cached scene cannot hide stopped joint or body streams.
def test_cached_scene_cannot_hide_stopped_joint_or_body_streams():
    s,now=scene();s.readiness(now)
    with pytest.raises(ValueError,match='live_arm'):s.readiness(now+500_000_001)
    t=now+2_000_000_001;s.arm([0.]*7,t,'owner');s.leg([0.]*12,t)
    with pytest.raises(ValueError,match='STALE:body'):s.readiness(t)


## @brief Verify that newer incomplete body is retried when delayed joints arrive.
def test_newer_incomplete_body_is_retried_when_delayed_joints_arrive():
    s,now=scene();s.readiness(now)
    t=now+100_000_000
    s.bodies.append(BodyPose(t,t,'nav','tf',np.eye(4).tolist(),np.eye(4).tolist()))
    assert s.readiness(t).body.mono_ns==now
    s.arm([.1]*7,t,'owner');s.leg([.1]*12,t)
    assert s.readiness(t).body.mono_ns==t


## @brief Verify that owner change and leg source replacement invalidate readiness.
def test_owner_change_and_leg_source_replacement_invalidate_readiness():
    s,now=scene();s.readiness(now)
    s.arm([0.]*7,now+1,'other')
    with pytest.raises(ValueError,match='EPOCH_CHANGED'):s.readiness(now+1)
    s,now=scene();s.readiness(now)
    s.legs.clear();s.invalidate_readiness();s.leg([0.]*12,now+1)
    with pytest.raises(ValueError,match='COHERENT_JOINT'):s.readiness(now+1)


## @brief Verify that request age config cannot exceed ack deadline.
# @param value Measured/configured value checked or projected by this helper.
@pytest.mark.parametrize('value',[True,0,-1,float('nan'),float('inf'),2.,3.])
def test_request_age_config_cannot_exceed_ack_deadline(value):
    with pytest.raises(ValueError,match='INVALID_COMPUTE_REQUEST_MAX_AGE'):
        request_max_age(dict(execution=dict(compute_request_max_age_s=value,compute_acceptance_timeout_s=2.)))


## @brief Verify that disabled scheduler counters are unknown not zero.
# @param monkeypatch Monkeypatch object/mapping supplying `setattr`.
def test_disabled_scheduler_counters_are_unknown_not_zero(monkeypatch):
    from mission import compute_scheduling as scheduling
    before=dict(wall_ns=1_000_000_000,cpu_ns=500_000_000)
    monkeypatch.setattr(scheduling,'thread_counters',lambda **kwargs:dict(wall_ns=3_000_000_000,cpu_ns=1_000_000_000))
    result=scheduling.thread_elapsed(before)
    assert result['off_cpu_s']==1.5 and result['runqueue_wait_s'] is None
    assert result['schedstats_available'] is False
