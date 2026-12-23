#!/usr/bin/env python3
from __future__ import annotations

import time
import unittest
from threading import Thread
from typing import TYPE_CHECKING, Any

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosbridge_library.internal.subscribers import manager
from rosbridge_library.internal.topics import (
    TopicNotEstablishedException,
    TypeConflictException,
)
from rosbridge_library.util.ros import is_topic_subscribed, wait_for_executor_idle
from std_msgs.msg import String

if TYPE_CHECKING:
    from rosbridge_library.internal.outgoing_message import OutgoingMessage


class TestSubscriberManager(unittest.TestCase):
    def setUp(self) -> None:
        rclpy.init()
        self.executor = SingleThreadedExecutor()
        self.node = Node("test_subscriber_manager")
        self.executor.add_node(self.node)

        self.exec_thread = Thread(target=self.executor.spin)
        self.exec_thread.start()

    def tearDown(self) -> None:
        self.executor.remove_node(self.node)
        self.node.destroy_node()
        self.executor.shutdown()
        rclpy.shutdown()

    def test_subscribe(self) -> None:
        """Register a publisher on a clean topic with a good msg type."""
        topic = "/test_subscribe"
        msg_type = "std_msgs/String"
        client = "client_test_subscribe"

        self.assertFalse(topic in manager._subscribers)
        self.assertFalse(is_topic_subscribed(self.node, topic))
        manager.subscribe(client, topic, lambda _: None, self.node, msg_type)
        self.assertTrue(topic in manager._subscribers)
        self.assertTrue(is_topic_subscribed(self.node, topic))

        manager.unsubscribe(client, topic)
        # manager.unsubscribe schedules destroy_subscription on the executor;
        # drain the executor before asserting the entity is gone.
        wait_for_executor_idle(self.executor)
        self.assertFalse(topic in manager._subscribers)
        self.assertFalse(is_topic_subscribed(self.node, topic))

    def test_register_subscriber_multiclient(self) -> None:
        topic = "/test_register_subscriber_multiclient"
        msg_type = "std_msgs/String"
        client1 = "client_test_register_subscriber_multiclient_1"
        client2 = "client_test_register_subscriber_multiclient_2"

        self.assertFalse(topic in manager._subscribers)
        self.assertFalse(is_topic_subscribed(self.node, topic))
        manager.subscribe(client1, topic, lambda _: None, self.node, msg_type)
        self.assertTrue(topic in manager._subscribers)
        self.assertTrue(is_topic_subscribed(self.node, topic))

        manager.subscribe(client2, topic, lambda _: None, self.node, msg_type)
        self.assertTrue(topic in manager._subscribers)
        self.assertTrue(is_topic_subscribed(self.node, topic))

        manager.unsubscribe(client1, topic)
        self.assertTrue(topic in manager._subscribers)
        self.assertTrue(is_topic_subscribed(self.node, topic))

        manager.unsubscribe(client2, topic)
        wait_for_executor_idle(self.executor)
        self.assertFalse(topic in manager._subscribers)
        self.assertFalse(is_topic_subscribed(self.node, topic))

    def test_register_publisher_conflicting_types(self) -> None:
        topic = "/test_register_publisher_conflicting_types"
        msg_type = "std_msgs/String"
        msg_type_bad = "std_msgs/Int32"
        client = "client_test_register_publisher_conflicting_types"

        self.assertFalse(topic in manager._subscribers)
        self.assertFalse(is_topic_subscribed(self.node, topic))
        manager.subscribe(client, topic, lambda _: None, self.node, msg_type)
        self.assertTrue(topic in manager._subscribers)
        self.assertTrue(is_topic_subscribed(self.node, topic))

        self.assertRaises(
            TypeConflictException,
            manager.subscribe,
            "client2",
            topic,
            None,
            self.node,
            msg_type_bad,
        )
        self.assertNotIn("client2", manager._subscribers[topic].new_subscriptions)
        self.assertNotIn("client2", manager._subscribers[topic].subscriptions)

    def test_register_multiple_publishers(self) -> None:
        topic1 = "/test_register_multiple_publishers1"
        topic2 = "/test_register_multiple_publishers2"
        msg_type = "std_msgs/String"
        client = "client_test_register_multiple_publishers"

        self.assertFalse(topic1 in manager._subscribers)
        self.assertFalse(topic2 in manager._subscribers)
        self.assertFalse(is_topic_subscribed(self.node, topic1))
        self.assertFalse(is_topic_subscribed(self.node, topic2))

        manager.subscribe(client, topic1, lambda _: None, self.node, msg_type)
        self.assertTrue(topic1 in manager._subscribers)
        self.assertTrue(is_topic_subscribed(self.node, topic1))
        self.assertFalse(topic2 in manager._subscribers)
        self.assertFalse(is_topic_subscribed(self.node, topic2))

        manager.subscribe(client, topic2, lambda _: None, self.node, msg_type)
        self.assertTrue(topic1 in manager._subscribers)
        self.assertTrue(is_topic_subscribed(self.node, topic1))
        self.assertTrue(topic2 in manager._subscribers)
        self.assertTrue(is_topic_subscribed(self.node, topic2))

        manager.unsubscribe(client, topic1)
        wait_for_executor_idle(self.executor)
        self.assertFalse(topic1 in manager._subscribers)
        self.assertFalse(is_topic_subscribed(self.node, topic1))
        self.assertTrue(topic2 in manager._subscribers)
        self.assertTrue(is_topic_subscribed(self.node, topic2))

        manager.unsubscribe(client, topic2)
        wait_for_executor_idle(self.executor)
        self.assertFalse(topic1 in manager._subscribers)
        self.assertFalse(is_topic_subscribed(self.node, topic1))
        self.assertFalse(topic2 in manager._subscribers)
        self.assertFalse(is_topic_subscribed(self.node, topic2))

    def test_register_no_msgtype(self) -> None:
        topic = "/test_register_no_msgtype"
        client = "client_test_register_no_msgtype"

        self.assertFalse(topic in manager._subscribers)
        self.assertFalse(is_topic_subscribed(self.node, topic))
        self.assertRaises(
            TopicNotEstablishedException, manager.subscribe, client, topic, None, self.node
        )

    def test_register_infer_topictype(self) -> None:
        topic = "/test_register_infer_topictype"
        client = "client_test_register_infer_topictype"

        self.assertFalse(is_topic_subscribed(self.node, topic))

        subscriber_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.node.create_subscription(String, topic, lambda *_args: None, subscriber_qos)

        self.assertTrue(is_topic_subscribed(self.node, topic))
        self.assertFalse(topic in manager._subscribers)

        manager.subscribe(client, topic, lambda _: None, self.node)
        self.assertTrue(topic in manager._subscribers)
        self.assertTrue(is_topic_subscribed(self.node, topic))

        manager.unsubscribe(client, topic)
        wait_for_executor_idle(self.executor)
        self.assertFalse(topic in manager._subscribers)
        # The direct create_subscription above still holds the topic.
        self.assertTrue(is_topic_subscribed(self.node, topic))

    def test_register_multiple_notopictype(self) -> None:
        topic = "/test_register_multiple_notopictype"
        msg_type = "std_msgs/String"
        client1 = "client_test_register_multiple_notopictype_1"
        client2 = "client_test_register_multiple_notopictype_2"

        self.assertFalse(topic in manager._subscribers)
        self.assertFalse(is_topic_subscribed(self.node, topic))

        manager.subscribe(client1, topic, lambda _: None, self.node, msg_type)
        self.assertTrue(topic in manager._subscribers)
        self.assertTrue(is_topic_subscribed(self.node, topic))

        manager.subscribe(client2, topic, lambda _: None, self.node)
        self.assertTrue(topic in manager._subscribers)
        self.assertTrue(is_topic_subscribed(self.node, topic))

        manager.unsubscribe(client1, topic)
        self.assertTrue(topic in manager._subscribers)
        self.assertTrue(is_topic_subscribed(self.node, topic))

        manager.unsubscribe(client2, topic)
        wait_for_executor_idle(self.executor)
        self.assertFalse(topic in manager._subscribers)
        self.assertFalse(is_topic_subscribed(self.node, topic))

    def test_subscribe_not_registered(self) -> None:
        topic = "/test_subscribe_not_registered"
        client = "client_test_subscribe_not_registered"

        self.assertFalse(topic in manager._subscribers)
        self.assertFalse(is_topic_subscribed(self.node, topic))
        self.assertRaises(
            TopicNotEstablishedException, manager.subscribe, client, topic, None, self.node
        )

    def test_publisher_manager_publish(self) -> None:
        topic = "/test_publisher_manager_publish"
        msg_type = "std_msgs/String"
        client = "client_test_publisher_manager_publish"

        msg = String()
        msg.data = "dsajfadsufasdjf"

        publisher_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        pub = self.node.create_publisher(String, topic, publisher_qos)
        received: dict[str, Any] = {"msg": None}

        def cb(msg: OutgoingMessage[String]) -> None:
            received["msg"] = msg.get_json_values()

        manager.subscribe(client, topic, cb, self.node, msg_type)
        time.sleep(0.1)
        pub.publish(msg)
        time.sleep(0.1)
        self.assertEqual(msg.data, received["msg"]["data"])


if __name__ == "__main__":
    unittest.main()
