"""Ciclo de vida dos nós com parada publicada antes de fechar o contexto ROS."""
import signal

import rclpy
from rclpy.signals import SignalHandlerOptions

NS_PER_S = 1_000_000_000


def stamp_ns(stamp):
    return stamp.sec * NS_PER_S + stamp.nanosec


def now_s(node):
    return node.get_clock().now().nanoseconds / NS_PER_S


def run_node(factory, args=None):
    interrupted = False

    def stop(*_):
        nonlocal interrupted
        interrupted = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    handlers = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    node = None
    try:
        node = factory()
        while rclpy.ok() and not interrupted:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        try:
            if node is not None:
                try:
                    if hasattr(node, "stop"):
                        node.stop()
                finally:
                    node.destroy_node()
        finally:
            rclpy.try_shutdown()
            for sig, handler in handlers.items():
                signal.signal(sig, handler)
