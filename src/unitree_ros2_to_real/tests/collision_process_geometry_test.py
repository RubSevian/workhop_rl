## @file collision_process_geometry_test.py
# @brief Actual dense Coal checker across IPC, including production startup wiring.
"""Actual dense Coal checker across IPC, including production startup wiring.

Preload is replaced by inert doubles; no camera, GPU model, ROS or SDK opens.
The recorded fixture is a geometry reconstruction, not live scene permission.
"""
import copy
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np

ROOT=Path(__file__).resolve().parents[5]
sys.path[:0]=[str(ROOT/'repos/workhop_rl/src/unitree_ros2_to_real/scripts'),str(ROOT/'repos/rars01_graspnet')]
from mission.config import load
from mission.planning import Planning
from mission.collision_process import CollisionProcess


## @brief Verify that real geometry matches local and rejects stale scene.
def test_real_geometry_matches_local_and_rejects_stale_scene():
    cfg=load(ROOT/'repos/rars01_graspnet/config/jetson_orin_nano.yaml',ROOT)
    cfg['physical_enabled']=False;cfg['compute']['collision_process']=True
    ## @brief Supply the synthetic preload behavior used by this regression fixture; delegates to
    #   `self.startup_checks.update`.
    # @param report Diagnostic callback or explicit report path selected by the enclosing operation.
    def preload(self,report):
        self.startup_checks.update(dict.fromkeys(('geometry','camera','yolo','graspnet'),True))
        self.camera_mode='standby'
        self.worker=self.yolo_worker=SimpleNamespace(is_alive=lambda:True,close=lambda **kw:None)
    with patch.object(Planning,'_preload_perception',preload):planner=Planning(cfg)
    try:
        assert isinstance(planner.collision,CollisionProcess)
        assert planner.readiness()['ready']
        # Deterministic synthetic dense HOME path; fixed measured fixture legs.
        from collision_alignment_test import LEGS
        reference=10_000_000_000
        scene=dict(legs=LEGS,legs_ns=reference,feedback_ns=reference,base_ns=reference,
            map_body=np.eye(4).tolist(),command_rate_hz=100,velocity_limits=[1.]*7)
        points=np.zeros((31,7));points[:,0]=np.linspace(0,.01,len(points))
        from mission.collision import Collision
        local=Collision(cfg,planner.geometry)
        np.testing.assert_array_equal(planner.collision.validated_scene(scene,False,reference_ns=reference),
                                      local.validated_scene(scene,False,reference_ns=reference))
        before=local.check(points,copy.deepcopy(scene),False,reference_ns=reference)
        failure=copy.deepcopy(local.last_failure);stats=copy.deepcopy(local.last_stats)
        assert planner.collision.check(points,scene,False,reference_ns=reference)==before
        assert planner.collision.last_failure==failure
        for key in ('samples','duplicate_samples','narrowphase_queries','broadphase_skipped','sample_index'):
            assert planner.collision.last_stats.get(key)==stats.get(key)
        stale=dict(scene,legs_ns=0)
        import pytest
        with pytest.raises(ValueError,match='COLLISION_STATE_STALE:legs_ns'):
            planner.collision.validated_scene(stale,False,reference_ns=reference)
        assert not planner.collision.check(points,stale,False,reference_ns=reference)
        assert planner.collision.last_reason=='COLLISION_STATE_STALE:legs_ns'
        planner.collision.process.kill();planner.collision.process.join(timeout=2.)
        assert planner.readiness()==dict(ready=False,reason='COLLISION_PROCESS_EXITED')
    finally:planner.close()
    assert not planner.collision.process.is_alive()
