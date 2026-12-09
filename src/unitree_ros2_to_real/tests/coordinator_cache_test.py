## @file coordinator_cache_test.py
# @brief Endpoint identity/freshness and actual Coordinator cache, no ROS init.
"""Endpoint identity/freshness and actual Coordinator cache, no ROS init."""
from pathlib import Path
import sys
from types import SimpleNamespace as NS
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
from mission.publisher_cache import EndpointCache


## @brief Verify that expiry duplicates errors and slow query remain rejections.
def test_expiry_duplicates_errors_and_slow_query_remain_rejections():
    now=10_000_000_000;c=EndpointCache(['topic'],1.)
    assert c.reason(now)=='PUBLISHER_CHECK_MISSING'
    one=NS(endpoint_gid=b'one');c.refresh(lambda _:[one],lambda:now)
    assert not c.reason(now+1_000_000_000)
    assert not c.endpoints('topic',now+1_000_000_001)
    c.refresh(lambda _:[one,NS(endpoint_gid=b'two')],lambda:now)
    assert c.reason(now)=='PUBLISHER_NOT_UNIQUE:topic:2'
    clock=iter([now,now+1_000_000_001]);c.refresh(lambda _:[one],lambda:next(clock))
    assert c.reason(now+1_000_000_001)=='PUBLISHER_CHECK_STALE'
    c.refresh(lambda _:(_ for _ in ()).throw(RuntimeError('graph failed')),lambda:now)
    assert c.reason(now)=='PUBLISHER_NOT_UNIQUE:topic:0'


## @brief Verify that coordinator queries graph only on refresh and tracks gid without message.
def test_coordinator_queries_graph_only_on_refresh_and_tracks_gid_without_message():
    from grasp_mission import Coordinator
    from rclpy.node import Node
    from first_grasp_mission_test import Fixture
    f=Fixture();f.m.state='ARM_SEARCH'
    node=Coordinator.__new__(Coordinator)
    node.topics={'r3':'topic'};node.gids={};node.gid_since={};node.engine=f.m
    node.publisher_cache=EndpointCache(['topic'],1.)
    with patch.object(Node,'get_publishers_info_by_topic',return_value=[NS(endpoint_gid=b'one')]) as query:
        node.refresh_publisher_cache()
        for _ in range(100):assert node.count_publishers('topic')==1
        assert query.call_count==1 and node.gids['r3']==b'one'
        query.return_value=[NS(endpoint_gid=b'two')]
        node.refresh_publisher_cache()
        assert f.m.state=='CANCELLED' and f.m.reason=='PUBLISHER_CHANGED:r3'
        assert node.gids['r3']==b'two'


## @brief Verify that expired graph or duplicate blocks operator return before service or fsm.
def test_expired_graph_or_duplicate_blocks_operator_return_before_service_or_fsm():
    from grasp_mission import Coordinator
    node=Coordinator.__new__(Coordinator);node.physical=True;node.blockers=[]
    node.publisher_cache=EndpointCache(['topic'],1.)
    now=10_000_000_000
    node.publisher_cache.refresh(lambda _:[NS(endpoint_gid=b'one')],lambda:now)
    with patch('grasp_mission.time.monotonic_ns',return_value=now+1_000_000_001):
        reply=node.return_to_start(None,NS())
    assert not reply.success and reply.message=='RETURN_PUBLISHER_CHECK_STALE'
    node.publisher_cache.refresh(lambda _:[NS(endpoint_gid=b'one'),NS(endpoint_gid=b'two')],lambda:now)
    with patch('grasp_mission.time.monotonic_ns',return_value=now):reply=node.return_to_start(None,NS())
    assert not reply.success and reply.message=='RETURN_PUBLISHER_NOT_UNIQUE:topic:2'
