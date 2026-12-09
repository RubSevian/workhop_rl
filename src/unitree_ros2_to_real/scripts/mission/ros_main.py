## @file ros_main.py
# @brief Bounded shutdown of non-actuator Python nodes under ROS launch signals.
"""Bounded shutdown of non-actuator Python nodes under ROS launch signals."""
import signal
import threading
import os
import sys
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

## @brief Create and spin the configured mission ROS node with bounded health scheduling and explicit
#   shutdown handling.
# @param node_type ROS node class constructed only when this explicit spin entry point is called.
def spin(node_type):
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping=False
    ## @brief Request shutdown from the signal handler without running ROS teardown inside the handler.
    # @param unused Additional positional values forwarded to the existing callable or retained by this
    #   fixture.
    # @throws KeyboardInterrupt when the explicit error branch is reached.
    def interrupt(*unused):
        nonlocal stopping
        stopping=True
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT,interrupt);signal.signal(signal.SIGTERM,interrupt)
    node=None;executor=None
    try:
        node=node_type()
        if getattr(node, 'prioritized_tick_period_s', None) is None:
            rclpy.spin(node)
        else:
            from .tick_schedule import spin_with_tick
            executor=SingleThreadedExecutor()
            executor.add_node(node)
            spin_with_tick(node, executor, rclpy.ok)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    except RuntimeError:
        # Pybind can translate an interrupt inside take_message to RuntimeError.
        # Suppress only after an explicit shutdown signal, never a runtime fault.
        if not stopping:raise
    finally:
        signal.signal(signal.SIGINT,signal.SIG_IGN);signal.signal(signal.SIGTERM,signal.SIG_IGN)
        outcome=[]
        ## @brief Release the node and executor in the bounded shutdown worker and record whether ROS
        #   cleanup completed.
        def cleanup():
            try:
                if executor is not None:
                    executor.remove_node(node)
                    executor.shutdown(timeout_sec=0)
                if node is not None:node.destroy_node()
                rclpy.try_shutdown();outcome.append(True)
            except Exception:outcome.append(False)
        worker=threading.Thread(target=cleanup,daemon=True,name='passive-dds-cleanup')
        worker.start();worker.join(getattr(node,'shutdown_budget_s',5.))
        if not outcome or not outcome[0] or worker.is_alive():
            print('Passive ROS cleanup exceeded budget or failed; exiting this process only',file=sys.stderr,flush=True)
            os._exit(70)
        if stopping:
            # Avoid middleware/global-object destructors running a second time.
            sys.stdout.flush();sys.stderr.flush();os._exit(0)
