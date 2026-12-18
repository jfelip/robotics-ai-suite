# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""One ROS node for the suite: topic recorders, services, parameters and TF."""

import collections
import threading
import time
from typing import Any, Callable, Deque, List, Optional, Tuple

import numpy as np


class Recorder:
    """Keeps the messages of one topic with their arrival time (time.monotonic).

    Args:
        maxlen: Messages kept; the oldest go first.
        transform: Applied to each message before it is kept, to keep only what
            a check needs from large messages.
    """

    def __init__(self, maxlen: int, transform: Optional[Callable[[Any], Any]] = None) -> None:
        self._items: Deque[Tuple[float, Any]] = collections.deque(maxlen=maxlen)
        self._transform = transform
        self._lock = threading.Lock()
        self.count = 0

    def __call__(self, message: Any) -> None:
        item = self._transform(message) if self._transform else message
        with self._lock:
            self._items.append((time.monotonic(), item))
            self.count += 1

    def latest(self) -> Optional[Any]:
        """The newest kept item, or None."""
        with self._lock:
            return self._items[-1][1] if self._items else None

    def since(self, start: float, end: float = float('inf')) -> List[Tuple[float, Any]]:
        """Kept items that arrived in [start, end)."""
        with self._lock:
            return [(t, m) for t, m in self._items if start <= t < end]

    def stamps(self, start: float = 0.0, end: float = float('inf')) -> List[float]:
        """Arrival times in [start, end)."""
        return [t for t, _ in self.since(start, end)]

    def clear(self) -> None:
        """Drop every kept item."""
        with self._lock:
            self._items.clear()


class RosClient:
    """rclpy node on a background multi-threaded executor."""

    def __init__(self, name: str = 'rpp_integration_tests') -> None:
        import rclpy  # noqa: PLC0415 (ROS only when live)
        from rclpy.executors import MultiThreadedExecutor  # noqa: PLC0415
        import tf2_ros  # noqa: PLC0415

        self._rclpy = rclpy
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node(name)
        self._executor = MultiThreadedExecutor(num_threads=4)
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()
        self.tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.node)
        self._clients = {}

    def close(self) -> None:
        """Stop the executor and destroy the node."""
        self._executor.shutdown(timeout_sec=2.0)
        self.node.destroy_node()
        if self._rclpy.ok():
            self._rclpy.shutdown()

    def record(self, topic: str, message_type: Any, maxlen: int = 20000,
               transform: Optional[Callable[[Any], Any]] = None, qos: Any = None,
               ) -> Recorder:
        """Subscribe and keep the messages of a topic."""
        from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: PLC0415
        recorder = Recorder(maxlen, transform)
        profile = qos or QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node.create_subscription(message_type, topic, recorder, profile)
        return recorder

    def wait_for(self, predicate: Callable[[], Any], timeout: float, period: float = 0.1
                 ) -> Any:
        """Poll the predicate until it is truthy; its last value (falsy on timeout)."""
        deadline = time.monotonic() + timeout
        value = predicate()
        while not value and time.monotonic() < deadline:
            time.sleep(period)
            value = predicate()
        return value

    def call(self, service_type: Any, name: str, request: Any = None,
             timeout: float = 30.0) -> Any:
        """Call a service and return its response; raise TimeoutError otherwise."""
        client = self._clients.get(name)
        if client is None:
            client = self.node.create_client(service_type, name)
            self._clients[name] = client
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(f'service {name} is not available')
        future = client.call_async(request if request is not None else service_type.Request())
        deadline = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > deadline:
                raise TimeoutError(f'service {name} did not answer within {timeout} s')
            time.sleep(0.01)
        return future.result()

    def get_parameter(self, node: str, name: str, timeout: float = 10.0) -> Any:
        """The value of another node's parameter, as a Python value."""
        from rcl_interfaces.srv import GetParameters  # noqa: PLC0415
        from rclpy.parameter import parameter_value_to_python  # noqa: PLC0415
        response = self.call(GetParameters, f'{node}/get_parameters',
                             GetParameters.Request(names=[name]), timeout)
        if not response.values:
            raise KeyError(f'{node} has no parameter {name}')
        return parameter_value_to_python(response.values[0])

    def set_parameter(self, node: str, name: str, value: Any, timeout: float = 10.0) -> None:
        """Set another node's parameter; raise RuntimeError when it is refused."""
        from rcl_interfaces.srv import SetParameters  # noqa: PLC0415
        from rclpy.parameter import Parameter  # noqa: PLC0415
        request = SetParameters.Request(
            parameters=[Parameter(name, value=value).to_parameter_msg()])
        response = self.call(SetParameters, f'{node}/set_parameters', request, timeout)
        result = response.results[0]
        if not result.successful:
            raise RuntimeError(f'{node} refused {name}={value!r}: {result.reason}')

    def lookup(self, parent: str, child: str, timeout: float = 1.0
               ) -> Tuple[np.ndarray, np.ndarray]:
        """Latest transform parent <- child: position and xyzw orientation."""
        _, position, orientation = self.lookup_stamped(parent, child, timeout)
        return position, orientation

    def lookup_stamped(self, parent: str, child: str, timeout: float = 1.0
                       ) -> Tuple[float, np.ndarray, np.ndarray]:
        """Latest transform parent <- child: its stamp (s), position, orientation."""
        from rclpy.duration import Duration  # noqa: PLC0415
        from rclpy.time import Time  # noqa: PLC0415
        stamped = self.tf_buffer.lookup_transform(
            parent, child, Time(), timeout=Duration(seconds=timeout))
        t, q = stamped.transform.translation, stamped.transform.rotation
        stamp = stamped.header.stamp.sec + stamped.header.stamp.nanosec * 1e-9
        return stamp, np.array([t.x, t.y, t.z]), np.array([q.x, q.y, q.z, q.w])

    def topic_types(self, topic: str) -> List[str]:
        """Message types advertised on a topic (empty when nobody publishes it)."""
        return dict(self.node.get_topic_names_and_types()).get(topic, [])

    def node_names(self) -> List[str]:
        """Fully qualified names of the nodes in the graph."""
        return [f"{ns.rstrip('/')}/{name}" for name, ns in
                self.node.get_node_names_and_namespaces()]
