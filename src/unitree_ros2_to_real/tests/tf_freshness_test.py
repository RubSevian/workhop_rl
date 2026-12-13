## @file tf_freshness_test.py
# @brief Offline regression helpers and assertions for tf freshness.
import copy
import pytest
from first_grasp_mission_test import Fixture
from mission.scene import validate_scene_data


## @brief Verify that body measurement age two seconds without relaxing live feedback.
def test_body_measurement_age_two_seconds_without_relaxing_live_feedback():
    f=Fixture();f.feed();cfg=f.m.cfg
    assert cfg['limits']['sensor_age_s']==2.
    assert cfg['frames']['odometry_history_s']>=2.
    scene=copy.deepcopy(f.m.inputs['scene']);now=int(f.now*1e9)
    for age,valid in ((1.99,True),(2.,True),(2.001,False)):
        old=now-int(age*1e9)
        scene['body']['mono_ns']=old
        scene['feedback_ns']=scene['legs_ns']=old
        scene['live_feedback_ns']=scene['live_legs_ns']=now
        if valid:validate_scene_data(scene,cfg,now,'nav','arm')
        else:
            with pytest.raises(ValueError,match='STALE:body'):
                validate_scene_data(scene,cfg,now,'nav','arm')
    scene['body']['mono_ns']=scene['feedback_ns']=scene['legs_ns']=now
    scene['live_feedback_ns']=now-510_000_000
    with pytest.raises(ValueError,match='STALE:live_feedback'):
        validate_scene_data(scene,cfg,now,'nav','arm')
