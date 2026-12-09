"""!
@brief Keep explicit ROS freshness/owner guards while avoiding implicit logging-only waitables.

@details Default publisher/subscription warning callbacks enlarge each executor wait set. Explicit
    callbacks remain supported, and message QoS, graph discovery and freshness checks remain
    unchanged.
"""
from rclpy.node import Node
from rclpy.event_handler import PublisherEventCallbacks, SubscriptionEventCallbacks


class MissionNode(Node):
    """!
    @brief Create ROS endpoints without automatically adding logging-only event callbacks.
    """
    def create_publisher(self, *args, **kwargs):
        """!
        @brief Forward publisher creation while supplying quiet event defaults when omitted.
        @param args Positional Node.create_publisher arguments, including message type, topic and
            QoS.
        @param kwargs Keyword arguments; an explicitly supplied event_callbacks object is preserved.
        @return The publisher created by the parent Node implementation.
        """
        if kwargs.get('event_callbacks') is None:
            kwargs['event_callbacks'] = PublisherEventCallbacks(use_default_callbacks=False)
        return super().create_publisher(*args, **kwargs)

    def create_subscription(self, *args, **kwargs):
        """!
        @brief Forward subscription creation while supplying quiet event defaults when omitted.
        @param args Positional Node.create_subscription arguments, including topic, callback and
            QoS.
        @param kwargs Keyword arguments; an explicitly supplied event_callbacks object is preserved.
        @return The subscription created by the parent Node implementation.
        """
        if kwargs.get('event_callbacks') is None:
            kwargs['event_callbacks'] = SubscriptionEventCallbacks(use_default_callbacks=False)
        return super().create_subscription(*args, **kwargs)


class ObserverNode(MissionNode):
    """!
    @brief Keep application ROS interfaces while disabling unused parameter/introspection RPC
        defaults.

    @details Local parameter declarations and overrides remain available. Callers may explicitly
        enable parameter services or supply a type-description override; other MissionNode users
        retain their original defaults.
    """
    def __init__(self,*args,**kwargs):
        """!
        @brief Initialize an application-configured observer with optional service overrides.
        @param args Positional arguments forwarded to the ROS Node constructor.
        @param kwargs Node keyword arguments; explicit service settings and parameter overrides take
            precedence.
        """
        from rclpy.parameter import Parameter
        kwargs.setdefault('start_parameter_services',False)
        overrides=list(kwargs.get('parameter_overrides') or ())
        if not any(item.name=='start_type_description_service' for item in overrides):
            overrides.append(Parameter('start_type_description_service',value=False))
        kwargs['parameter_overrides']=overrides
        super().__init__(*args,**kwargs)
