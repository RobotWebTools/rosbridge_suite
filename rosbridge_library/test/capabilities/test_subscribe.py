#!/usr/bin/env python3
from __future__ import annotations

import time
import unittest
from json import dumps, loads
from threading import Thread
from typing import Any
from unittest import mock

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosbridge_library.capabilities import subscribe
from rosbridge_library.internal.exceptions import (
    InvalidArgumentException,
    MissingArgumentException,
)
from rosbridge_library.internal.subscription_modifiers import QueueMessageHandler
from rosbridge_library.internal.topics import (
    TopicNotEstablishedException,
    TypeConflictException,
)
from rosbridge_library.protocol import Protocol
from std_msgs.msg import String


class TestSubscribe(unittest.TestCase):
    def setUp(self) -> None:
        rclpy.init()
        self.executor = SingleThreadedExecutor()
        self.node = Node("test_subscribe")
        self.executor.add_node(self.node)

        self.exec_thread = Thread(target=self.executor.spin)
        self.exec_thread.start()

    def tearDown(self) -> None:
        self.executor.remove_node(self.node)
        self.node.destroy_node()
        self.executor.shutdown()
        rclpy.shutdown()

    def test_update_params(self) -> None:
        """
        Test the update_params method of the Subscription class.

        Adds a bunch of random clients to the subscription and sees whether
        the correct parameters are chosen as the min.
        """
        client_id = "client_test_update_params"
        topic = "/test_update_params"
        msg_type = "std_msgs/String"

        subscription: subscribe.Subscription[String] = subscribe.Subscription(
            client_id, topic, None, self.node
        )

        min_throttle_rate = 5
        min_queue_length = 2
        min_frag_size = 20

        for throttle_rate in range(min_throttle_rate, min_throttle_rate + 10):
            for queue_length in range(min_queue_length, min_queue_length + 10):
                for frag_size in range(min_frag_size, min_frag_size + 10):
                    sid = throttle_rate * 100 + queue_length * 10 + frag_size
                    subscription.subscribe(
                        str(sid), msg_type, throttle_rate, queue_length, frag_size
                    )

        subscription.update_params()

        try:
            self.assertEqual(subscription.throttle_rate, min_throttle_rate)
            self.assertEqual(subscription.queue_length, min_queue_length)
            self.assertEqual(subscription.fragment_size, min_frag_size)
            self.assertEqual(subscription.compression, "none")

            next(iter(subscription.clients.values()))["compression"] = "png"

            subscription.update_params()

            self.assertEqual(subscription.throttle_rate, min_throttle_rate)
            self.assertEqual(subscription.queue_length, min_queue_length)
            self.assertEqual(subscription.fragment_size, min_frag_size)
            self.assertEqual(subscription.compression, "png")
        finally:
            subscription.unregister()

    def test_missing_arguments(self) -> None:
        proto = Protocol("test_missing_arguments", self.node)
        sub = subscribe.Subscribe(proto)
        msg = {"op": "subscribe"}
        self.assertRaises(MissingArgumentException, sub.subscribe, msg)

    def test_invalid_arguments(self) -> None:
        proto = Protocol("test_invalid_arguments", self.node)
        sub = subscribe.Subscribe(proto)

        msg = {"op": "subscribe", "topic": 3}
        self.assertRaises(InvalidArgumentException, sub.subscribe, msg)

        msg = {"op": "subscribe", "topic": "/jon", "type": 3}
        self.assertRaises(InvalidArgumentException, sub.subscribe, msg)

        msg = {"op": "subscribe", "topic": "/jon", "throttle_rate": "fast"}
        self.assertRaises(InvalidArgumentException, sub.subscribe, msg)

        msg = {"op": "subscribe", "topic": "/jon", "fragment_size": "five cubits"}
        self.assertRaises(InvalidArgumentException, sub.subscribe, msg)

        msg = {"op": "subscribe", "topic": "/jon", "queue_length": "long"}
        self.assertRaises(InvalidArgumentException, sub.subscribe, msg)

        msg = {"op": "subscribe", "topic": "/jon", "compression": 9000}
        self.assertRaises(InvalidArgumentException, sub.subscribe, msg)

    def test_subscribe_works(self) -> None:
        proto = Protocol("test_subscribe_works", self.node)
        sub = subscribe.Subscribe(proto)
        topic = "/test_subscribe_works"
        msg = String()
        msg.data = "test test_subscribe_works works"
        msg_type = "std_msgs/String"

        received: dict[str, Any] = {"msg": None}

        def send(
            message: dict[str, Any] | bytes,
            cid: str | None = None,  # noqa: ARG001
            compression: str = "none",  # noqa: ARG001
        ) -> None:
            received["msg"] = message

        proto.send = send  # type: ignore[method-assign]

        sub.subscribe(loads(dumps({"op": "subscribe", "topic": topic, "type": msg_type})))

        publisher_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        pub = self.node.create_publisher(String, topic, publisher_qos)
        pub.publish(msg)
        time.sleep(0.1)
        self.assertEqual(received["msg"]["msg"]["data"], msg.data)

    def test_subscribe_nonexistent_topic_no_type(self) -> None:
        proto = Protocol("test_subscribe_nonexistent_topic_no_type", self.node)
        sub = subscribe.Subscribe(proto)
        topic = "/test_subscribe_nonexistent_topic_no_type"

        with mock.patch.object(proto, "log") as mock_log:
            proto.incoming(
                dumps({"op": "subscribe", "topic": topic, "id": "s1", "queue_length": 5})
            )

        self.assertNotIn(topic, sub._subscriptions)
        error_calls = [call for call in mock_log.call_args_list if call.args[0] == "error"]
        self.assertEqual(len(error_calls), 1)
        self.assertIn(topic, error_calls[0].args[1])
        self.assertEqual(error_calls[0].args[2], "s1")

        # Direct Subscription.subscribe failure should also roll back client and handler state.
        subscription: subscribe.Subscription[String] = subscribe.Subscription(
            "client_nonexistent_direct", topic, None, self.node
        )
        self.assertRaises(
            TopicNotEstablishedException,
            subscription.subscribe,
            "s1",
            None,
            0,
            5,
        )
        self.assertTrue(subscription.is_empty())
        self.assertNotIsInstance(subscription.handler, QueueMessageHandler)

    def test_subscribe_failed_preserves_existing_client(self) -> None:
        proto = Protocol("test_subscribe_failed_preserves_existing_client", self.node)
        sub = subscribe.Subscribe(proto)
        topic = "/test_subscribe_failed_preserves_existing_client"

        try:
            sub.subscribe(
                {
                    "op": "subscribe",
                    "topic": topic,
                    "type": "std_msgs/String",
                    "id": "s1",
                    "throttle_rate": 100,
                    "queue_length": 0,
                }
            )
            self.assertRaises(
                TypeConflictException,
                sub.subscribe,
                {
                    "op": "subscribe",
                    "topic": topic,
                    "type": "std_msgs/Int32",
                    "id": "s2",
                    "throttle_rate": 5,
                    "queue_length": 5,
                },
            )

            subscription = sub._subscriptions[topic]
            self.assertEqual(set(subscription.clients.keys()), {"s1"})
            self.assertEqual(subscription.throttle_rate, 100)
            self.assertEqual(subscription.queue_length, 0)
            self.assertNotIsInstance(subscription.handler, QueueMessageHandler)
        finally:
            sub.finish()


if __name__ == "__main__":
    unittest.main()
