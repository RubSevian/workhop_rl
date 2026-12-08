"""ROS adapters with freshness/owner guards, without implicit warning waitables.

rclpy otherwise adds two logging-only events to every publisher/subscription.
Those events enlarge every executor wait-set iteration at sensor frequencies.
Explicit event callbacks remain supported; message QoS and graph discovery are
unchanged. Data loss/incompatible peers still fail the existing freshness gates.
"""
from rclpy.node import Node
from rclpy.event_handler import PublisherEventCallbacks, SubscriptionEventCallbacks


class MissionNode(Node):
    def create_publisher(self, *args, **kwargs):
        if kwargs.get('event_callbacks') is None:
            kwargs['event_callbacks'] = PublisherEventCallbacks(use_default_callbacks=False)
        return super().create_publisher(*args, **kwargs)

    def create_subscription(self, *args, **kwargs):
        if kwargs.get('event_callbacks') is None:
            kwargs['event_callbacks'] = SubscriptionEventCallbacks(use_default_callbacks=False)
        return super().create_subscription(*args, **kwargs)
