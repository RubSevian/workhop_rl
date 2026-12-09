## @file collision_clearance_reuse_test.py
# @brief Certified reuse must keep every sampled collision verdict and failure index.
"""Certified reuse must keep every sampled collision verdict and failure index."""
import copy
from types import SimpleNamespace
import numpy as np
from collision_alignment_test import Collision,CFG,GEOMETRY


## @brief Supply the synthetic spheres behavior used by this regression fixture; delegates to `Collision`.
# @return The computed or retained `c` value.
def spheres():
    c=Collision(CFG,GEOMETRY)
    c.geom=SimpleNamespace(geometryObjects=[SimpleNamespace(geometry=c.fcl.Sphere(1.)) for _ in range(2)])
    c.links=['a','b'];c.arm_links={'a'};c.pairs=[(0,1)];c.zero_contact_pairs=set();c._pair_relations={}
    c.topology=SimpleNamespace(relation=lambda *args:'moving_chain')
    c._local_corners=np.stack([c.local_corners(o.geometry) for o in c.geom.geometryObjects])
    c._placements_ref=None;c._clear_cache=None;c._motion_clear_cache={};c.last_stats={}
    return c


## @brief Verify that certified reuse matches dense check through contact.
def test_certified_reuse_matches_dense_check_through_contact():
    c=spheres();paths=[]
    for x in np.linspace(1.5,1.35,151):
        poses=np.stack([np.eye(4),np.eye(4)]);poses[1,:2,3]=[x,x];paths.append(poses)
    results=[]
    for enabled in (False,True):
        c.clearance_reuse_enabled=enabled;c._motion_clear_cache={};c.last_stats={}
        failures=[c.self_failure(p,i) for i,p in enumerate(paths)]
        results.append(failures)
        if enabled:
            assert c.last_stats.get('clearance_pair_reused',0)>0
            assert c.last_stats['narrowphase_queries']<len(paths)
    assert results[0]==results[1]
    assert any(f is None for f in results[1]) and any(f is not None for f in results[1])


## @brief Verify that containment after large motion is not reused.
def test_containment_after_large_motion_is_not_reused():
    c=spheres();c.geom.geometryObjects[0].geometry=c.fcl.Box(4,4,4)
    c._local_corners=np.stack([c.local_corners(o.geometry) for o in c.geom.geometryObjects])
    first=np.stack([np.eye(4),np.eye(4)]);first[1,:3,3]=[2.8,2.8,0]
    assert c.self_failure(first) is None
    assert c._motion_clear_cache
    assert c.self_failure(np.stack([np.eye(4),np.eye(4)]),1) is not None


## @brief Verify that custom query cannot use native clearance evidence.
def test_custom_query_cannot_use_native_clearance_evidence():
    c=spheres();p=np.stack([np.eye(4),np.eye(4)]);p[1,:2,3]=[1.5,1.5]
    assert c.self_failure(p) is None
    assert c._motion_clear_cache
    c.query=lambda *args:(-1.,True)
    assert c.self_failure(p,1) is not None
