## @file ros_node_test.py
# @brief Suppress implicit warnings only; preserve explicit event handlers and QoS.
"""Suppress implicit warnings only; preserve explicit event handlers and QoS."""
from pathlib import Path
import sys
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from mission.ros_node import MissionNode
from rclpy.event_handler import SubscriptionEventCallbacks


## @brief Verify that message parameters are unchanged and explicit events are preserved.
# @details Uses existing ROS endpoints `/fixture`.
def test_message_parameters_are_unchanged_and_explicit_events_are_preserved():
    node=MissionNode.__new__(MissionNode)
    kind,callback,qos=object(),object(),object()
    for method in ('create_subscription','create_publisher'):
        args=(kind,'/fixture',callback,qos) if method=='create_subscription' else (kind,'/fixture',qos)
        with patch('rclpy.node.Node.'+method) as create:
            getattr(node,method)(*args)
            assert create.call_args.args==args
            assert create.call_args.kwargs['event_callbacks'].use_default_callbacks is False
    explicit=SubscriptionEventCallbacks(message_lost=lambda event:None)
    with patch('rclpy.node.Node.create_subscription') as create:
        node.create_subscription(kind,'/fixture',callback,qos,event_callbacks=explicit,raw=True)
        assert create.call_args.kwargs==dict(event_callbacks=explicit,raw=True)
