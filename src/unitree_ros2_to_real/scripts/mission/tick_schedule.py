"""Run a due health tick before taking another ROS subscription callback."""
import math
import time


def spin_with_tick(node, executor, ok, monotonic=time.monotonic):
    period = node.prioritized_tick_period_s
    if type(period) not in (int, float) or not math.isfinite(period) or period <= 0:
        raise ValueError('invalid prioritized tick period')
    deadline = monotonic()
    graph_refresh = getattr(node, 'prioritized_graph_refresh', None)
    graph_deadline = deadline
    if graph_refresh is not None:
        graph_period, refresh = graph_refresh
        if type(graph_period) not in (int, float) or not math.isfinite(graph_period) or graph_period <= 0:
            raise ValueError('invalid prioritized graph period')
    while ok():
        if graph_refresh is not None and monotonic() >= graph_deadline:
            refresh()
            graph_deadline = monotonic() + graph_period
        if monotonic() >= deadline:
            node.tick()
            after = monotonic()
            # Missed slots do not cause a burst of old health decisions.
            deadline += max(1, math.floor((after - deadline) / period) + 1) * period
            if not ok():
                break
        remaining = deadline - monotonic()
        if graph_refresh is not None:
            remaining = min(remaining, graph_deadline - monotonic())
        if remaining > 0:
            executor.spin_once(timeout_sec=remaining)
