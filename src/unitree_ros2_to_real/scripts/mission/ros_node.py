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


class ObserverNode(MissionNode):
    """Keep custom ROS interfaces, without unused parameter/introspection RPCs.

    This is for observers configured by their application. Local parameter
    declarations and overrides remain available; parameter services can be
    explicitly enabled by a caller. Existing MissionNode users are unaffected.
    """
    def __init__(self,*args,**kwargs):
        from rclpy.parameter import Parameter
        kwargs.setdefault('start_parameter_services',False)
        overrides=list(kwargs.get('parameter_overrides') or ())
        if not any(item.name=='start_type_description_service' for item in overrides):
            overrides.append(Parameter('start_type_description_service',value=False))
        kwargs['parameter_overrides']=overrides
        super().__init__(*args,**kwargs)
