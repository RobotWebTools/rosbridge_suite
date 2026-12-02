from __future__ import annotations

import unittest
from unittest import mock

import rclpy
from rclpy.node import Node

from rosapi import proxy
from rosapi_msgs.msg import TypeDef
from rosapi_msgs.srv import NodeDetails

NODE_NAME = "/test_channel_info"


class TestChannelInfo(unittest.TestCase):
    """A node listed by get_nodes() may exit before its endpoints are queried."""

    def setUp(self) -> None:
        rclpy.init()
        self.node = Node("test_channel_info")
        self.node.create_publisher(TypeDef, "/test_pub", 1)
        self.node.create_subscription(TypeDef, "/test_sub", lambda _: None, 1)
        self.node.create_service(NodeDetails, "/test_srv", lambda _req, res: res)
        proxy.init(self.node)
        # A node that is listed but no longer exists, so the real rclpy getter
        # raises NodeNameNonExistentError for it.
        patcher = mock.patch.object(proxy, "get_nodes", return_value=["/gone_node", NODE_NAME])
        patcher.start()
        self.addCleanup(patcher.stop)

    def tearDown(self) -> None:
        self.node.destroy_node()
        rclpy.shutdown()

    def test_publishers(self) -> None:
        self.assertEqual(proxy.get_publishers("/test_pub", None), [NODE_NAME])

    def test_subscribers(self) -> None:
        self.assertEqual(proxy.get_subscribers("/test_sub", None), [NODE_NAME])

    def test_service_providers(self) -> None:
        self.assertEqual(
            proxy.get_service_providers("rosapi_msgs/srv/NodeDetails", None), [NODE_NAME]
        )

    def test_service_node(self) -> None:
        self.assertEqual(proxy.get_service_node("/test_srv", None), NODE_NAME)


if __name__ == "__main__":
    unittest.main()
