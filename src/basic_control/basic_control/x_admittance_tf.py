"""TF ingestion on a private node/executor, independent of control callbacks."""

import threading
import time

from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


class _ObservedListener(TransformListener):
    def __init__(self, receiver):
        self.receiver = receiver
        self._unregistered = False
        super().__init__(receiver.buffer, receiver.node)

    def unregister(self):
        if not self._unregistered:
            self._unregistered = True
            super().unregister()

    def callback(self, data):
        super().callback(data)
        stamps = [int(t.header.stamp.sec) * 10**9 + int(t.header.stamp.nanosec)
                  for t in data.transforms]
        if stamps:
            now = time.monotonic()
            previous = self.receiver._latest
            self.receiver._latest = {
                "messages": previous["messages"] + 1,
                "arrival_mono": now,
                "minimum_stamp_ns": min(stamps), "maximum_stamp_ns": max(stamps),
                "last_receive_interval_sec": (None if previous["arrival_mono"] is None
                                               else now - previous["arrival_mono"]),
            }


class DedicatedTFReceiver:
    def __init__(self, parent):
        self._latest = {"messages": 0, "arrival_mono": None,
                        "minimum_stamp_ns": None, "maximum_stamp_ns": None,
                        "last_receive_interval_sec": None}
        self._closed = False
        # Preserve TF remaps but do not inherit the parent's node-name remap or
        # control parameters. Only this node belongs to the private executor.
        remaps = ["--ros-args", "-r", "/tf:=" + parent.resolve_topic_name("/tf"),
                  "-r", "/tf_static:=" + parent.resolve_topic_name("/tf_static")]
        self.node = Node(parent.get_name() + "_tf_receiver",
                         namespace=parent.get_namespace(), context=parent.context,
                         use_global_arguments=False, cli_args=remaps,
                         enable_rosout=False, start_parameter_services=False)
        self.buffer = Buffer()
        self.listener = _ObservedListener(self)
        self.executor = SingleThreadedExecutor(context=parent.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True,
                                       name="admittance-tf-receiver")
        self.thread.start()

    def status(self):
        latest = self._latest
        now = time.monotonic()
        stamp = latest["minimum_stamp_ns"]
        return {"executor": "dedicated_single_thread", "messages": latest["messages"],
                "thread_alive": self.thread.is_alive(),
                "last_arrival_age_sec": (None if latest["arrival_mono"] is None
                                          else now - latest["arrival_mono"]),
                "last_message_stamp_ns": stamp,
                "last_message_age_sec": (None if stamp is None else
                    (self.node.get_clock().now().nanoseconds - stamp) / 1e9),
                "last_receive_interval_sec": latest["last_receive_interval_sec"]}

    def close(self):
        if self._closed:
            return
        self._closed = True
        self.executor.shutdown()
        self.thread.join(timeout=1.)
        self.executor.remove_node(self.node)
        self.listener.unregister()
        self.node.destroy_node()
